#pragma once

#include <stdint.h>

class ACZCPWM
{
 public: ACZCPWM();
 public: ~ACZCPWM();

 public: void setup(uint8_t _zeroCrossDetectPin,
                    uint8_t _ssrControlPin,
                    uint16_t _period=120,
                    uint8_t _dither=0);
 public: void setDutyFixed16_16(uint32_t value);
 public: void setDuty(double value);
 public: double getDuty() const;
 public: double getResolution() const;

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
 private: static uint8_t countdown;
 private: static void timeout();
 private: static void cross();
};
