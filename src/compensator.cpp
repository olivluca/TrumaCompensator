#include "compensator.hpp"
#include "driver/ledc.h"

#define PULSE_DURATION 40000 //40ms
//the output burst is gated on the same 3ms pwm grid: the counter is reset
//when the burst starts, but the new duty is only latched at the next
//overflow, so the burst loses one period at the head.  43ms is therefore
//14 complete periods (42ms) every time, never shorter than the nominal 40ms.
#define OUTPUT_PULSE_DURATION 43000 //43ms
#define MIN_PULSE_INTERVAL (PULSE_DURATION*2)
#define ONESECOND 1000000
//vTaskDelay() takes ticks, the durations above are microseconds.  Round to
//the nearest millisecond: truncating would shorten every cycle by up to 1ms,
//always in the same direction, which biases the output frequency high.
#define US_TO_TICKS(us) pdMS_TO_TICKS(((us) + 500) / 1000)
//poll interval while no burst is scheduled: waiting for the first pulse or for
//the idle timeout to expire
#define IDLE_POLL_MS 10

// The generated pwm (output side) always runs at the fixed PWM_PERIOD; the
// input pwm period and on-time are measured from the actual input edges.  The
// LEDC peripheral generates the output waveform, so its timing does not depend
// on the scheduling of the software loop.
#define PWM_FREQUENCY (1000000UL / PWM_PERIOD)
#define PWM_RESOLUTION_BITS 10
#define PWM_FULL_DUTY ((1UL << PWM_RESOLUTION_BITS) - 1)
// channels 0 and 2 use different LEDC timers on all supported chips
#define OUTPUT_PWM_CHANNEL 0
#define TEST_PWM_CHANNEL 2
//ledcSetup() derives the group from the channel (channel / 8), so channels 0
//and 2 always land in group 0, which is the high speed group only on the chips
//that have one; on the others group 0 is the low speed group.
#if SOC_LEDC_SUPPORT_HS_MODE
#define PWM_SPEED_MODE LEDC_HIGH_SPEED_MODE
#else
#define PWM_SPEED_MODE LEDC_LOW_SPEED_MODE
#endif
//channels 0 and 2 always use timers 0 and 1, so resetting one never disturbs
//the other
#define OUTPUT_PWM_TIMER LEDC_TIMER_0
#define TEST_PWM_TIMER LEDC_TIMER_1

// pwm measurement (input side) is based on the measured on-time and period;
// the generated pwm (output side) always runs at the fixed PWM_PERIOD.
static inline uint32_t UsToDuty(unsigned long on_us)
{
  if (on_us >= PWM_PERIOD) {
    return PWM_FULL_DUTY;
  }
  return (uint32_t)((on_us * PWM_FULL_DUTY + PWM_PERIOD / 2) / PWM_PERIOD);
}

static inline uint32_t RatioToDuty(unsigned long on_us, unsigned long period_us)
{
  if (period_us == 0 || on_us >= period_us) {
    return PWM_FULL_DUTY;
  }
  uint32_t duty = (uint32_t)(((uint64_t)on_us * PWM_FULL_DUTY +
                              period_us / 2) / period_us);
  return (duty > PWM_FULL_DUTY) ? PWM_FULL_DUTY : duty;
}

// GPIO interrupt handler. attachInterruptArg() passes the instance pointer so
// no global static is needed anymore.
static void im(void *arg)
{
  static_cast<TCompensator*>(arg)->InterruptManager();
}

TCompensator::TCompensator(int input, int output, int testpin, int ledpin,
                           bool led_active_low)
{
    Finput=input;
    Foutput=output;
    Ftestpin=testpin;
    Fledpin=ledpin;
    Fled_active_low=led_active_low;

    portMUX_INITIALIZE(&Fmutex);

    Fidle=true;
    Finput_frequency=0;
    Foutput_frequency=0;
    Fserial_debug=false;
    Fcompensation=0;

    //bootstrap state, so the first edges never use uninitialised values
    Finput_pulse_start=0;
    Finput_pulse_interval=2*ONESECOND;
    Flast_input_start=0;
    FPulseCount=0;
    FRisingEdgeTime=micros();
    ResetPwm();
}

void TCompensator::Begin()
{
    if (Fledpin >= 0) {
        pinMode(Fledpin, OUTPUT);
        //start with the led off
        digitalWrite(Fledpin, Fled_active_low ? HIGH : LOW);
    }
    pinMode(Finput, INPUT_PULLUP);

    //normal output: hardware pwm, starts with the pin held low (0% duty)
    pinMode(Foutput, OUTPUT);
    digitalWrite(Foutput, LOW);
    ledcSetup(OUTPUT_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
    ledcAttachPin(Foutput, OUTPUT_PWM_CHANNEL);
    ledcWrite(OUTPUT_PWM_CHANNEL, 0);

    //test output: hardware pwm, start at its idle level
    pinMode(Ftestpin, OUTPUT);
    digitalWrite(Ftestpin, LOW);
    ledcSetup(TEST_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
    ledcAttachPin(Ftestpin, TEST_PWM_CHANNEL);
    ledcWrite(TEST_PWM_CHANNEL, (Ftest_pulse_on == HIGH) ? 0 : PWM_FULL_DUTY);

    attachInterruptArg(Finput, im, this, CHANGE);
}

// Runs in interrupt context.  micros() and digitalRead() are safe here, but
// keep this function free of Serial/blocking calls.  Debug output is queued
// and printed later by FlushDebugEvents().
//
// The whole body is protected by Fmutex.  Loop() takes the same mutex when it
// reads or writes the related variables, so the ISR cannot interleave with a
// multi-variable update.
void TCompensator::InterruptManager() {
  unsigned long now=micros();

  portENTER_CRITICAL_ISR(&Fmutex);

  int in = digitalRead(Finput);
    if (in==LOW) { //new pulse
      if (Fidle) {
        if (Fserial_debug) {
          PushDebugEvent(DEBUG_INITIAL_PULSE);
        }
        FPulseCount=0;
        ResetPwm();
        Finput_pulse_start=now;
        Finput_pulse_interval=2 * ONESECOND; //unknown, start with 2 seconds
        Fidle=false;
      } else {
        if (now-Finput_pulse_start>=MIN_PULSE_INTERVAL) { 
          //real pulse for the pump, not part of the pwm cycle
          //if less than two sub-pulses counted the duty cycle is 100%
          if (FPulseCount<2) {
            ResetPwm();
          }
          FPulseCount=0;
          Finput_pulse_interval=now-Finput_pulse_start;
          Finput_pulse_start=now;
          //frequencies in Hz*1000, maybe it's excessive.  The compensated
          //output frequency is derived in Loop(), so that a compensation
          //change is applied without waiting for the next input pulse.
          Finput_frequency = ONESECOND * 1000 / Finput_pulse_interval;
        } else {
          //not a real pulse, part of the pwm cycle: measure the period between
          //the two sub-pulses, the on-time is measured on the falling edge below
          if (FPulseCount==2) {
            FNextPwmTime=now-FRisingEdgeTime;
          }
        }
      }
      FRisingEdgeTime=now;
      FPulseCount++;
    } else { //falling edge
      if (FPulseCount==2) {  //change the pwm parameters with the second pulse
        FPwmOnTime=now-FRisingEdgeTime;
        FPwmTime=FNextPwmTime;
        CheckPwm();
      }
    }

  portEXIT_CRITICAL_ISR(&Fmutex);
}

void TCompensator::CalcTestDutyCycle() {
  if (Ftest_pulse_duty_cycle<1) {
    Ftest_pulse_duty_cycle=1;
  }
  if (Ftest_pulse_duty_cycle>100) {
    Ftest_pulse_duty_cycle=100;
  }
  Ftest_pulse_duty_on=PWM_PERIOD * Ftest_pulse_duty_cycle / 100;
  if (Fserial_debug) {
    Serial.printf("Test pulse duty on %d over %d\r\n",(int)Ftest_pulse_duty_on, PWM_PERIOD);
  }
}

void TCompensator::ResetPwm()
{
  //100% duty: the output stays high for the whole burst.
  //PWM_PERIOD is only the bootstrap value for the first period measurement;
  //afterwards the actual measured period is used.
  FPwmTime=PWM_PERIOD;
  FNextPwmTime=FPwmTime;
  FPwmOnTime=FPwmTime;
  FDutyCycle=100;
}

// Called from InterruptManager(), with Fmutex already held.
void TCompensator::CheckPwm()
{
  if (FPwmTime==0) {
    ResetPwm();
    if (Fserial_debug) {
      PushDebugEvent(DEBUG_PWM_ZERO);
    }
    return;
  }
  unsigned long percent=FPwmOnTime * 100 / FPwmTime;
  if (percent<10) {
    FPwmOnTime = FPwmTime * 10 / 100;
    FDutyCycle=10;
    if (Fserial_debug) {
      PushDebugEvent(DEBUG_PWM_CLAMPED, percent);
    }
    return;
  }
  if (percent>95) {
    ResetPwm();
    if (Fserial_debug) {
      PushDebugEvent(DEBUG_PWM_RESET, percent);
    }
    return;
  }
  FDutyCycle=percent;
  if (Fserial_debug) {
    PushDebugEvent(DEBUG_PWM_MEASURED, FPwmTime, FPwmOnTime, percent);
  }
}

// Queue one debug message.  Must be called with Fmutex held (ISR or Loop).
void TCompensator::PushDebugEvent(uint8_t type, uint32_t a, uint32_t b,
                                  uint32_t c, uint32_t d)
{
  uint8_t next = (Fdebug_head + 1) % DEBUG_EVENT_COUNT;
  if (next == Fdebug_tail) {
    // queue full, drop the message
    return;
  }
  Fdebug_events[Fdebug_head].type = type;
  Fdebug_events[Fdebug_head].a = a;
  Fdebug_events[Fdebug_head].b = b;
  Fdebug_events[Fdebug_head].c = c;
  Fdebug_events[Fdebug_head].d = d;
  Fdebug_head = next;
}

// Print the messages queued by the ISR.  This must run in task context (the
// main loop), never in the ISR, because Serial can block.
void TCompensator::FlushDebugEvents()
{
  TDebugEvent events[DEBUG_EVENT_COUNT];
  uint8_t count = 0;

  portENTER_CRITICAL(&Fmutex);
  while (Fdebug_tail != Fdebug_head && count < DEBUG_EVENT_COUNT) {
    events[count++] = Fdebug_events[Fdebug_tail];
    Fdebug_tail = (Fdebug_tail + 1) % DEBUG_EVENT_COUNT;
  }
  portEXIT_CRITICAL(&Fmutex);

  if (!Fserial_debug) {
    return;
  }

  for (uint8_t i = 0; i < count; i++) {
    switch (events[i].type) {
      case DEBUG_INITIAL_PULSE:
        Serial.println("initial pulse");
        break;
      case DEBUG_PWM_ZERO:
        Serial.println("**** FPwmTime 0");
        break;
      case DEBUG_PWM_CLAMPED:
        Serial.printf("**** Pwm %lu%%, clamped to 10%%\r\n",
                      (unsigned long)events[i].a);
        break;
      case DEBUG_PWM_RESET:
        Serial.printf("**** Pwm %lu%%, set to 100%%\r\n",
                      (unsigned long)events[i].a);
        break;
      case DEBUG_PWM_MEASURED:
        Serial.printf("pwm %lu on %lu  %lu%%\r\n",
                      (unsigned long)events[i].a, (unsigned long)events[i].b,
                      (unsigned long)events[i].c);
        break;
      case DEBUG_INTERVAL:
        Serial.printf("in interval %lu us, freq %lu.%03lu Hz, out freq %lu.%03lu Hz, interval %lu us\r\n",
                      (unsigned long)events[i].a,
                      (unsigned long)events[i].b/1000, (unsigned long)events[i].b%1000,
                      (unsigned long)events[i].c/1000, (unsigned long)events[i].c%1000,
                      (unsigned long)events[i].d);
        break;
      case DEBUG_OUTPUT_LOW:
        Serial.printf("output_freq %lu less than 0\r\n", (unsigned long)events[i].a);
        break;
      case DEBUG_NO_PULSES:
        Serial.printf("no more pulses (gap %lu us, interval %lu us)\r\n",
                      (unsigned long)events[i].a,
                      (unsigned long)events[i].b);
        break;
      default:
        break;
    }
  }
}

void TCompensator::Loop()
{
  // Check for a timeout and take a consistent snapshot in one critical
  // section.  The timestamp has to be taken *inside* the section: if it were
  // sampled before portENTER_CRITICAL(), the ISR could advance
  // Finput_pulse_start between the two, making now - Finput_pulse_start
  // underflow to a huge unsigned value and fire the timeout spuriously.  The
  // next sub-pulse of the same burst would then be seen as an "initial pulse".
  portENTER_CRITICAL(&Fmutex);
  unsigned long now=micros();
  if (!Fidle && now - Finput_pulse_start > 2 * Finput_pulse_interval) {
    Fidle=true;
    Finput_frequency=0;
    Foutput_frequency=0;
    if (Fserial_debug) {
      PushDebugEvent(DEBUG_NO_PULSES, now - Finput_pulse_start,
                     Finput_pulse_interval);
    }
  }
  boolean idle = Fidle;
  unsigned long inFreq = Finput_frequency;
  unsigned long inInterval = Finput_pulse_interval;
  unsigned long inStart = Finput_pulse_start;
  unsigned long pwmTime = FPwmTime;
  unsigned long pwmOn = FPwmOnTime;
  portEXIT_CRITICAL(&Fmutex);

  //The compensated output frequency depends on the compensation, which the
  //main thread can change at any time, so it is derived here instead of in
  //the ISR: a change is applied on the next burst rather than at the next
  //input pulse.  Until the first interval is measured the input frequency is
  //0 and the output interval stays 0, which blocks the output.
  Foutput_frequency = (inFreq > 0) ?
      inFreq - inFreq * Fcompensation / 1000 : 0; //compensation is % x 10
  unsigned long outInterval = (Foutput_frequency > 0) ?
      ONESECOND * 1000 / Foutput_frequency : 0;
  //report each new measurement once in the debug log
  if (inFreq > 0 && inStart != Flast_input_start) {
    Flast_input_start = inStart;
    if (Fserial_debug) {
      //the queue is also written by the ISR, so it still needs the lock
      portENTER_CRITICAL(&Fmutex);
      if (Foutput_frequency > 0) {
        PushDebugEvent(DEBUG_INTERVAL, inInterval, inFreq,
                       Foutput_frequency, outInterval);
      } else {
        PushDebugEvent(DEBUG_OUTPUT_LOW, Foutput_frequency);
      }
      portEXIT_CRITICAL(&Fmutex);
    }
  }
  
  if (idle || outInterval == 0) {
    //nothing to emit: poll for the first pulse or for the idle timeout
    vTaskDelay(pdMS_TO_TICKS(IDLE_POLL_MS));
    return;
  }

  // --- normal output: hardware pwm, gated for the 43ms burst ---
  //restart the counter so every burst starts on the same pwm phase: the duty
  //written below is latched at the next overflow, so the first pulse begins
  //one PWM_PERIOD from here and the burst always spans the same number of
  //complete periods instead of 14 or 15 depending on where the burst landed.
  ledc_timer_rst(PWM_SPEED_MODE, OUTPUT_PWM_TIMER);
  ledcWrite(OUTPUT_PWM_CHANNEL, RatioToDuty(pwmOn, pwmTime));
  if (Fledpin >= 0) {
    digitalWrite(Fledpin, Fled_active_low ? LOW : HIGH);
  }
  vTaskDelay(US_TO_TICKS(OUTPUT_PULSE_DURATION));
  ledcWrite(OUTPUT_PWM_CHANNEL, 0);
  if (Fledpin >= 0) {
    digitalWrite(Fledpin, Fled_active_low ? HIGH : LOW);
  }
  //burst and gap together make one output period.  The guard matters because
  //the subtraction is unsigned: an interval shorter than the burst would wrap
  //and sleep for hours.
  unsigned long rest = outInterval > OUTPUT_PULSE_DURATION
                     ? outInterval - OUTPUT_PULSE_DURATION : 0;
  vTaskDelay(US_TO_TICKS(rest));
}

bool TCompensator::TestLoop()
{
  //intervals below 100ms (zero included) mean the test output is off; the
  //100ms floor also guarantees a gap longer than the burst below.
  unsigned long interval = Ftest_pulse_interval;
  if (interval < TEST_PULSE_MIN_INTERVAL) {
    return false;
  }

  uint32_t testDuty = UsToDuty(Ftest_pulse_duty_on);
  if (Ftest_pulse_on == LOW) {
    testDuty = PWM_FULL_DUTY - testDuty;
  }
  //same phase lock as the normal output: the duty below is latched at the
  //next overflow, so the pulse always starts one PWM_PERIOD after the reset
  //instead of at whatever phase the free running timer happened to be in
  ledc_timer_rst(PWM_SPEED_MODE, TEST_PWM_TIMER);
  ledcWrite(TEST_PWM_CHANNEL, testDuty);
  vTaskDelay(US_TO_TICKS(PULSE_DURATION));
  ledcWrite(TEST_PWM_CHANNEL, Ftest_pulse_on == LOW ? PWM_FULL_DUTY : 0);
  vTaskDelay(US_TO_TICKS(interval - PULSE_DURATION));
  return true;
}
