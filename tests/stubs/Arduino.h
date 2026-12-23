#pragma once
// Host stand-in for the parts of Arduino.h the CMOSTEK driver uses. The test that
// includes it provides the clock.

#include <cstdint>

extern "C" {
uint32_t millis();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
}
