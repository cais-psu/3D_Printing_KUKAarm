#include "LoopGuard.h"

#if defined(__AVR__)
#include <avr/interrupt.h>
#include <util/atomic.h>
#else
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(mode) for (bool once = true; once; once = false)
#endif

namespace {
volatile uint16_t elapsedMs = 0;
volatile uint16_t deadlineMs = 1000;
volatile bool armed = false;
volatile bool tripped = false;
uint8_t heater = 255;
uint8_t motorEnable = 255;
uint8_t step = 255;

void forceOff() {
  if (heater != 255) digitalWrite(heater, LOW);
  if (motorEnable != 255) digitalWrite(motorEnable, HIGH);
  if (step != 255) digitalWrite(step, LOW);
}

void tick() {
  if (!armed) return;
  if (elapsedMs < 65535) ++elapsedMs;
  if (elapsedMs >= deadlineMs) tripped = true;
  if (tripped) forceOff();
}
}  // namespace

#if defined(__AVR__)
ISR(TIMER2_COMPA_vect) { tick(); }
#endif

namespace KukaThermal {

void beginLoopGuard(uint8_t heaterPin, uint8_t motorEnablePin,
                    uint8_t stepPin, uint16_t timeoutMs) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    heater = heaterPin;
    motorEnable = motorEnablePin;
    step = stepPin;
    deadlineMs = timeoutMs ? timeoutMs : 1000;
    elapsedMs = 0;
    tripped = false;
    armed = true;
#if defined(__AVR__)
    // Mega Timer2 compare runs every millisecond. OC2A/B stay disconnected
    // so CS9 and CS10 remain ordinary GPIO outputs.
    TCCR2B = 0;
    TCCR2A = _BV(WGM21);
    TCNT2 = 0;
    OCR2A = F_CPU / 64UL / 1000UL - 1;
    TIFR2 = _BV(OCF2A);
    TIMSK2 = _BV(OCIE2A);
    TCCR2B = _BV(CS22);
#endif
  }
}

void kickLoopGuard() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { elapsedMs = 0; }
}

bool loopGuardTripped() {
  bool result;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { result = tripped; }
  return result;
}

bool resetLoopGuard(bool sensorValid) {
  if (!sensorValid || (heater != 255 && digitalRead(heater) != LOW) ||
      (motorEnable != 255 && digitalRead(motorEnable) != HIGH) ||
      (step != 255 && digitalRead(step) != LOW)) return false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    elapsedMs = 0;
    tripped = false;
  }
  return true;
}

#if defined(KUKA_THERMAL_HOST_TEST)
void testLoopGuardTick() { tick(); }
#endif

}  // namespace KukaThermal
