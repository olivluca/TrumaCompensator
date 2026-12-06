#include "compensator.hpp"

#define PULSE_DURATION 40000 //40ms
//the output burst is gated on the same 3ms pwm grid, so its real high time is
//always an integer number of periods (39.0 or 42.0ms for a 40ms request).
//43ms spans 14 or 15 periods, so the burst is never shorter than the nominal
//40ms, at the cost of a small deliberate increase in the energisation time.
#define OUTPUT_PULSE_DURATION 43000 //43ms
#define MIN_PULSE_INTERVAL (PULSE_DURATION*2)
#define ONESECOND 1000000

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
    Fidle_memory=true;
    Ftest_pulse_start=micros();
    Finput_frequency=0;
    Foutput_frequency=0;
    Fserial_debug=false;
    Fcompensation=0;

    //bootstrap state, so the first edges never use uninitialised values
    Finput_pulse_start=0;
    Finput_pulse_interval=2*ONESECOND;
    Foutput_pulse_start=0;
    Foutput_pulse_interval=10*ONESECOND;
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
    Foutput_duty_written = 0;

    //test output: hardware pwm, start at its idle level
    pinMode(Ftestpin, OUTPUT);
    digitalWrite(Ftestpin, LOW);
    ledcSetup(TEST_PWM_CHANNEL, PWM_FREQUENCY, PWM_RESOLUTION_BITS);
    ledcAttachPin(Ftestpin, TEST_PWM_CHANNEL);
    uint32_t test_idle = (Ftest_pulse_on == HIGH) ? 0 : PWM_FULL_DUTY;
    ledcWrite(TEST_PWM_CHANNEL, test_idle);
    Ftest_duty_written = test_idle;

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
        Foutput_pulse_interval=10 * ONESECOND; //unknown, start with ten seconds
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
          //frequencies in Hz*1000, maybe it's excessive
          Finput_frequency = ONESECOND * 1000 / Finput_pulse_interval;
          Foutput_frequency = Finput_frequency - Finput_frequency * Fcompensation / 1000; //compensation is % x 10 
          if (Foutput_frequency>0) {
            //convert frequency back to interval
            Foutput_pulse_interval=ONESECOND * 1000/Foutput_frequency;
            if (Fserial_debug) {
              PushDebugEvent(DEBUG_INTERVAL, Finput_pulse_interval,
                             Finput_frequency, Foutput_frequency,
                             Foutput_pulse_interval);
            }
          } else {
            if (Fserial_debug) {
              PushDebugEvent(DEBUG_OUTPUT_LOW, Foutput_frequency);
            }
          }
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
  if (Fidle_memory && !Fidle) {
    Foutput_pulse_start = now;
  }
  Fidle_memory = Fidle;
  unsigned long outInterval = Foutput_pulse_interval;
  unsigned long pwmTime = FPwmTime;
  unsigned long pwmOn = FPwmOnTime;
  portEXIT_CRITICAL(&Fmutex);

  // --- normal output: hardware pwm, gated for the 40ms burst ---
  bool outBurst = false;
  if (!Fidle_memory) {
    if (now-Foutput_pulse_start>=outInterval) {
      Foutput_pulse_start=now;
    }
    outBurst = (now-Foutput_pulse_start) < OUTPUT_PULSE_DURATION;
  }
  uint32_t outDuty = outBurst ? RatioToDuty(pwmOn, pwmTime) : 0;
  if (outDuty != Foutput_duty_written) {
    ledcWrite(OUTPUT_PWM_CHANNEL, outDuty);
    Foutput_duty_written = outDuty;
  }
  if (Fledpin >= 0) {
    bool ledOn = outBurst;
    if (Fled_active_low) {
      ledOn = !ledOn;
    }
    digitalWrite(Fledpin, ledOn ? HIGH : LOW);
  }

  // --- test output: hardware pwm, same 40ms bursts, polarity selectable ---
  uint8_t testOn = Ftest_pulse_on;
  unsigned long testInterval = Ftest_pulse_interval;
  unsigned long testOnTime = Ftest_pulse_duty_on;

  bool testBurst;
  if (testInterval<100000) {
    Ftest_pulse_start=now;
    testBurst = false;
  } else {
    if (now-Ftest_pulse_start>=testInterval) {
      Ftest_pulse_start=now;
    }
    testBurst = (now-Ftest_pulse_start) < PULSE_DURATION;
  }
  uint32_t testDuty;
  if (testBurst) {
    testDuty = UsToDuty(testOnTime);
    if (testOn == LOW) {
      testDuty = PWM_FULL_DUTY - testDuty;
    }
  } else {
    testDuty = (testOn == HIGH) ? 0 : PWM_FULL_DUTY;
  }
  if (testDuty != Ftest_duty_written) {
    ledcWrite(TEST_PWM_CHANNEL, testDuty);
    Ftest_duty_written = testDuty;
  }
}
