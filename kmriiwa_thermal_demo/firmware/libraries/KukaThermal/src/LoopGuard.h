#pragma once

#include <Arduino.h>

namespace KukaThermal {

// Timer2 is reserved for this guard. Configure safe outputs before begin.
void beginLoopGuard(uint8_t heaterPin, uint8_t motorEnablePin = 255,
                    uint8_t stepPin = 255, uint16_t timeoutMs = 1000);
void kickLoopGuard();
bool loopGuardTripped();
// Call only for an explicit RESET after validating a fresh sensor sample.
bool resetLoopGuard(bool sensorValid);

#if defined(KUKA_THERMAL_HOST_TEST)
void testLoopGuardTick();
#endif

}  // namespace KukaThermal
