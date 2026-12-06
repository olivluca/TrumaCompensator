#pragma once
#include <Arduino.h>
#include "freertos/FreeRTOS.h"

#define PWM_PERIOD 3000 //3ms
#define DEBUG_EVENT_COUNT 16

class TCompensator {
    private:
        //input pin
        int Finput;
        //output pin
        int Foutput;
        //test pulses 
        int Ftestpin;
        //status led, -1 disables it
        int Fledpin;
        bool Fled_active_low;
        unsigned long Foutput_pulse_start;
        boolean Fidle_memory;

        // --- state shared between the ISR and Loop() ---
        //micros when the last incoming pulse started
        volatile unsigned long Finput_pulse_start;
        //interval between the two last input pulses
        volatile unsigned long Finput_pulse_interval;
        //compensated interval between two output pulses
        volatile unsigned long Foutput_pulse_interval;
        //measured input frequency * 1000
        volatile unsigned long Finput_frequency;
        //calculated output frequency * 1000
        volatile unsigned long Foutput_frequency;
        //waiting for the first input pulse
        volatile boolean Fidle;
        //measured pwm period and on-time in us
        volatile unsigned long FPwmTime;
        volatile unsigned long FPwmOnTime;
        volatile int FDutyCycle;

        // --- only touched by the ISR ---
        unsigned long FNextPwmTime;
        unsigned long FRisingEdgeTime;
        int FPulseCount;

        //last duty values written to the LEDC hardware (task context only)
        uint32_t Foutput_duty_written;
        uint32_t Ftest_duty_written;

        // --- test pulse state, shared between Loop() and the MQTT setters ---
        //micros when the last test pulse started
        unsigned long Ftest_pulse_start;
        //interval of the test pulses
        volatile unsigned long Ftest_pulse_interval=500*1000;
        //duty cycle of the test pulses
        volatile unsigned int Ftest_pulse_duty_cycle=100;
        volatile uint8_t Ftest_pulse_on=LOW; //to mimic the inversion by the optocoupler
        volatile unsigned long Ftest_pulse_duty_on=PWM_PERIOD;

        //percentage x 10 of output frequency reduction
        volatile int Fcompensation; //output frequency = input frequency

        volatile boolean Fserial_debug;

        //serializes the ISR and the two tasks that touch the shared state
        portMUX_TYPE Fmutex;

        //debug messages are queued by the ISR (no Serial there!) and printed
        //by the main loop task
        enum {
          DEBUG_INITIAL_PULSE,
          DEBUG_PWM_ZERO,
          DEBUG_PWM_CLAMPED,
          DEBUG_PWM_RESET,
          DEBUG_PWM_MEASURED,
          DEBUG_INTERVAL,
          DEBUG_OUTPUT_LOW,
          DEBUG_NO_PULSES
        };
        struct TDebugEvent {
          uint8_t type;
          uint32_t a, b, c, d;
        };
        TDebugEvent Fdebug_events[DEBUG_EVENT_COUNT];
        volatile uint8_t Fdebug_head = 0;
        volatile uint8_t Fdebug_tail = 0;

        void CalcTestDutyCycle();
        void ResetPwm();
        void CheckPwm();
        void PushDebugEvent(uint8_t type, uint32_t a = 0, uint32_t b = 0,
                            uint32_t c = 0, uint32_t d = 0);

    public:
        TCompensator(int input, int output, int testpin, int ledpin = -1,
                     bool led_active_low = false);
        void Begin();
        void Loop();
        void InterruptManager();
        void FlushDebugEvents();
        void SetCompensation(float AValue) { Fcompensation = trunc(AValue*10); }
        void SetTestPulseInterval(int Avalue) {
            if (Avalue>0) {
                  Ftest_pulse_interval = Avalue;
                  Ftest_pulse_on = HIGH;
                } else {
                  Ftest_pulse_interval = -Avalue;
                  Ftest_pulse_on = LOW;
                }
                CalcTestDutyCycle();
        }
        void SetTestPulseDutyCycle(int Avalue) { Ftest_pulse_duty_cycle=Avalue; CalcTestDutyCycle(); }
        void SetTestPulseLevel(int Alevel) { Ftest_pulse_on = Alevel; }
        void SetSerialDebug(boolean Avalue) {Fserial_debug = Avalue; }
        unsigned long InputFrequency() { return Finput_frequency; }
        unsigned long OutputFrequency() { return Foutput_frequency; }
        int DutyCycle() { return FDutyCycle; }
};
