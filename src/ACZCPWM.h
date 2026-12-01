#pragma once

#include <stdint.h>

class ACZCPWM
{
 public: ACZCPWM();
 public: ~ACZCPWM();

 public: void setup(uint8_t _zeroCrossDetectPin,
                    uint8_t _ssrControlPin,
                    uint16_t _period=60,
                    uint8_t _dither=0,
                    bool _fullCycle=true);
 public: void setSigmaDelta(bool enable=true);
 public: void setDutyFixed16_16(uint32_t value);
 public: void setDuty(double value);
 public: double getDuty() const;
 public: double getResolution() const;

 // True while zero crosses are arriving (the AC source is present).  False
 // at power-up and whenever the fail-safe has turned the outputs off.
 public: static bool acPresent();

 // Internal: called from the Timer0 compare-B interrupt.  Do not call.
 public: static void tick();

 private: uint8_t zeroCrossDetectPin;
 private: uint8_t ssrControlPin;
 private: uint16_t period;
 private: uint8_t dither;
 private: uint16_t crossCounter;
 private: uint16_t ditherCounter;
 private: volatile uint32_t duty;
 private: static ACZCPWM *head;
 private: ACZCPWM *chain;
 private: void pulse();
 private: uint32_t level;   // requested duty, 16.16, 0..0x10000
 private: bool sigmaDelta;  // first-order sigma-delta instead of dithered PWM
 private: uint32_t sigma;   // sigma-delta accumulator, 16.16, below 0x10000
 private: bool fullCycle;   // switch whole AC cycles (no DC component)
 private: bool secondHalf;  // full-cycle mode: hold the output this crossing
 private: volatile bool active;
 private: static volatile bool armed;
 private: static volatile bool failsafe;
 private: static volatile bool primed;
 private: static volatile uint32_t lastCrossMicros;
 private: static void cross();
};


