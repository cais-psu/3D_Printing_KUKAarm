/*
  extruder_node.ino
  Toolhead controller for the 6-axis robotic AM cell.

  Based on cais-psu/3D_Printing_KUKAarm at
  0933da52dc42983a0212b5a4731fdb199820c6cf. The additions implement timed
  and leased manual feed and retain D18/A0 control for external operation.

  Hardware
    Arduino Mega 2560 + W5100 Ethernet shield
    D18  interrupt from PC817 optocoupler   <- IRC5 digital output, extrude gate
    A0   0-5 V from the AO divider          <- IRC5 analog output, extrusion rate
    D5   TMC2209 STEP        D6  DIR        D7  EN   (EN is active LOW)
    D9   MAX31865 CS, SPI shared on 50/51/52
    D11  MOSFET 1 SIG+, heater cartridge
    D12  MOSFET 2 SIG+, part cooling fan

  Pins taken by the shield: 4, 10, 50, 51, 52, 53. Do not reuse.

  Library required: "Adafruit MAX31865" via Library Manager.

  Serial 115200. Same commands over Ethernet on port 8888.
    SET <celsius>   hotend target, e.g. SET 210
    OFF             heater off
    FAN <0-100>     part cooling fan percent
    E <mm>          jog the extruder, e.g. E 100   (used for E-step calibration)
    COLDJOG <mm>    bench test only, turns the motor with NO FILAMENT loaded
    ESTEP <n>       set steps per mm at runtime
    JOG <mm/s> <ms> one bounded forward feed with the external gate inactive
    FEED <mm/s> <8-hex-token>  start manual feed with a 1500 ms lease
    KEEP <8-hex-token>         renew an active lease with the same token
    STOP            stop manual feed, timed or continuous
    STATUS          one status line
    NETSTATUS       read current network registers and uptime
    RESET           clear a latched abort

  V5 (2026-11-01): heater now driven through a NOYITO PC817 opto into the
  HiLetgo MOSFET Control plug (D11 HIGH = heater on, unchanged).
  Isolated MAX31865 faults are cleared and their readings are discarded.
  Five faults within a rolling three-second window latch heat off.
  D11 uses a one-second time-proportional heater window.
  MAX31865 wiring diagnostics use explicit manual timing with filter settling.
  STATUS reports RTDERR=<count>/<last fault code>, STOP_REASON=<code>,
  and PAUSE=<none|rtd_fault> for the leased manual feed.
*/

#include <SPI.h>
#include <KukaThermal.h>
#include <Adafruit_MAX31865.h>
#include <util/atomic.h>

// =====================================================================
//  BENCH MODE SWITCH
// =====================================================================
//  1 = bench testing with a broken or missing RTD.
//        The temperature sensor is ignored entirely.
//        The heater is HARD DISABLED. SET is refused. PWM is forced to 0.
//        tempC is faked at 25 C so the cold-extrude interlock still blocks
//        the automatic gate path and the E command.
//        Only COLDJOG turns the motor. That is the whole point of this mode.
//
//  0 = normal operation. Set this back to 0 the moment the correct
//      MAX31865 board (Adafruit PID 3648, 4300 ohm reference) is fitted.
//      You cannot print in bench mode. The heater will not come on.
// =====================================================================
#define BENCH_NO_RTD 0

// ---------------- pins ----------------
const uint8_t PIN_GATE   = 18;   // hardware interrupt pin. ACTIVE LOW via the PC817.
const uint8_t PIN_RATE   = A0;
const uint8_t PIN_STEP   = 5;
const uint8_t PIN_DIR    = 6;
const uint8_t PIN_EN     = 7;
const uint8_t PIN_MAXCS  = 9;
const uint8_t PIN_HEATER = 11;
const uint8_t PIN_FAN    = 12;
const uint8_t PIN_ETH_CS = 10;
const uint8_t PIN_SD_CS  = 4;
const uint8_t PIN_HW_SS  = 53;

// ---------------- extruder ----------------
// MEASURED 2026-10-18 on the APUS 2, not inherited. Bench method: mark the
// filament past the extruder outlet, measure outlet-to-mark, COLDJOG 50,
// measure again. First pass fed 147 mm for a commanded 50, giving
//   829 * 50 / 147 = 282
// Re-run at 282 fed 50.0 mm for a commanded 50. The 829 it replaced was the
// APUS 1 figure and was out by almost 3x.
// To recalibrate: new = old * commanded / measured. ESTEP sets it at runtime.
float    stepsPerMM     = 282.0;
const float MAX_FEED_MM_S = 10.0;   // what full scale on the analog input means
const float MIN_FEED_MM_S = 0.4;    // below this the timer cannot divide far enough
const uint16_t MAX_JOG_MS = 5000;
const uint16_t FEED_LEASE_MS = 1500;
const uint16_t MANUAL_SENSOR_MAX_AGE_MS = 500;
const uint16_t MANUAL_RTD_PAUSE_MS = 500;
const uint32_t STEP_TIMER_HZ = 2000000UL;

// Direction. Measured on the bench 2026-10-18: with the coils wired
// black-A2 / orange-A1 / red-B1 / blue-B2, DIR LOW is what feeds filament
// INTO the hotend. Everything above talks in "forward = positive mm" and
// this one flag does the translation, so the robot-driven path, the E
// command and COLDJOG all agree. Flip it if you ever rewire the coils.
const bool DIR_INVERT = true;

inline void setDir(bool forward) {
  digitalWrite(PIN_DIR, (forward != DIR_INVERT) ? HIGH : LOW);
}

// ---------------- PT1000 / MAX31865 ----------------
Adafruit_MAX31865 rtd = Adafruit_MAX31865(PIN_MAXCS);
const float RREF      = 4300.0;   // must match the board marking 4301
const float RNOMINAL  = 1000.0;   // PT1000 at 0 C

// ---------------- limits ----------------
const float    T_TARGET_MAX = 300.0;
const float    T_ABORT      = 320.0;
const float    T_JUMP_ABORT = 25.0;
const float    T_SENSOR_MIN = -20.0;
const float    T_SENSOR_MAX = 450.0;
const float    T_COLD_EXTRUDE = 170.0;   // refuse to step below this
const uint32_t RUNAWAY_MS   = 20000;
const float    RUNAWAY_RISE = 2.0;
const uint8_t  RUNAWAY_PWM_MIN = 204;   // strictly greater than 80% demand
const uint32_t HEATER_WINDOW_MS = 1000;
const uint16_t RTD_SWITCH_QUIET_MS = 30;
// Manual fault detection needs >=5 input RC time constants in each phase.
// 11 ms includes margin for the chip's internal switch-opening delay when
// the diagnostic RC time constant is <=2 ms. The conversion also retains
// the Adafruit library's separate input-settling requirements.
const uint16_t RTD_BIAS_SETTLE_MS = 11;
const uint16_t RTD_FAULT_SETTLE_MS = 11;
const uint16_t RTD_FAULT_COMPLETE_MS = 1;
const uint8_t  RTD_WINDOW_FAULT_LIMIT = 5;
const uint32_t RTD_FAULT_WINDOW_MS = 3000;

// ---------------- PID ----------------
float Kp = 18.0;
float Ki = 1.2;
float Kd = 90.0;
const float I_CLAMP = 120.0;

// ---------------- network ----------------
byte      MAC[]  = { 0xDE, 0xAD, 0xBE, 0xEF, 0xBE, 0x10 };
IPAddress IP(192, 168, 1, 10);
KukaThermal::CooperativeEthernet net;

// ---------------- state ----------------
enum ManualFeedMode : uint8_t { MANUAL_INACTIVE, MANUAL_TIMED, MANUAL_LEASED };
enum FeedStopReason : uint8_t {
  STOP_NONE, STOP_RTD_FAULT, STOP_TEMPERATURE_LOW, STOP_INVALID_TEMPERATURE,
  STOP_TEMPERATURE_JUMP, STOP_OVER_TEMPERATURE, STOP_SENSOR_STALE,
  STOP_LEASE_TIMEOUT, STOP_GATE, STOP_OPERATOR, STOP_HEAT_OFF, STOP_TARGET_LOW,
  STOP_TIMED_DONE, STOP_HEATER_RUNAWAY, STOP_RESET, STOP_ABORTED
};
bool startManualFeed(float rate, uint16_t duration, ManualFeedMode mode,
                     uint32_t token, Print &out);
void stopManualFeedLocked(FeedStopReason reason);
void stopManualFeed(FeedStopReason reason);
FeedStopReason manualTimeStopReason(uint32_t now);
FeedStopReason manualTemperatureStopReason();
const __FlashStringHelper *feedStopReasonCode(FeedStopReason reason);
void doAbort(const char *why, FeedStopReason reason);

volatile bool  gateOpen   = false;
volatile int32_t stepsLeft = 0;    // for manual jog, -1 means continuous
volatile bool  stepping   = false;
volatile ManualFeedMode manualMode = MANUAL_INACTIVE;
volatile bool manualPaused = false;
volatile FeedStopReason lastFeedStop = STOP_NONE;
volatile bool  inhibitAnalogGate = false;
volatile uint32_t manualDeadline = 0;
volatile uint32_t manualPauseDeadline = 0;
volatile uint32_t lastGoodRtd = 0;
uint32_t leaseToken = 0;           // retained until the next accepted manual feed
bool     rtdSampleValid = false;
float    manualRate = 0.0;

float    target   = 0.0;
float    tempC    = 0.0;
float    tempPrev = 0.0;
float    iTerm    = 0.0;
float    lastErr  = 0.0;
uint8_t  heatPwm  = 0;
uint8_t  lastValidHeatPwm = 0;
bool     heaterOn = false;
bool     heaterEdgeSeen = false;
uint32_t heaterWindowStart = 0;
uint32_t lastHeaterEdge = 0;
uint8_t  fanPwm   = 0;
float    feedNow  = 0.0;
bool     aborted  = false;
char     abortMsg[48] = "";

uint8_t  rtdFaultRun   = 0;
uint16_t rtdFaultCount = 0;
uint8_t  rtdLastFault  = 0;
uint16_t rtdFilteredCount = 0;
uint8_t  rtdLastFilteredFault = 0;
uint32_t rtdFaultTimes[RTD_WINDOW_FAULT_LIMIT] = {};
uint8_t  rtdWindowCount = 0;
uint8_t  rtdWindowNext = 0;
bool     rtdFaultLatched = false;

uint32_t lastPid      = 0;
uint32_t lastReport   = 0;
uint32_t lastRate     = 0;
uint32_t runawayStart = 0;
float    runawayRef   = 0.0;
bool     runawayTracking = false;

char    inBuf[32];
uint8_t inLen = 0;
bool    serialOverflow = false;
bool actuatorsIdle() {
  bool motorIdle;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    motorIdle = manualMode == MANUAL_INACTIVE && !manualPaused && !stepping &&
                stepsLeft == 0 && !gateOpen && digitalRead(PIN_GATE) == HIGH;
  }
  return motorIdle && target == 0.0 && heatPwm == 0 && feedNow == 0.0 &&
         digitalRead(PIN_HEATER) == LOW && digitalRead(PIN_EN) == HIGH &&
         digitalRead(PIN_STEP) == LOW;
}

// ---------------- step timer (Timer5, CTC) ----------------
// NOT Timer1. On the Mega, pins 11 and 12 are OC1A and OC1B. Putting the step
// period in OCR1A meant every analogWrite() to the heater or the fan silently
// overwrote the step rate, and every step-rate change moved the heater duty.
// Timer5 owns pins 44/45/46, which this board does not use, so the two are
// now independent. Do not move the heater or the fan onto 11/12/13 of Timer1
// without checking this again.
void stepTimerStop() {
  TCCR5B &= ~((1 << CS52) | (1 << CS51) | (1 << CS50));
  stepping = false;
}

// Call with interrupts masked. Only the first stop of active manual feed wins.
void stopManualFeedLocked(FeedStopReason reason) {
  if (manualMode == MANUAL_INACTIVE) return;
  manualMode = MANUAL_INACTIVE;
  manualPaused = false;
  if (digitalRead(PIN_GATE) == LOW) inhibitAnalogGate = true;
  stepTimerStop();
  stepsLeft = 0;
  digitalWrite(PIN_EN, HIGH);
  lastFeedStop = reason;
}

void stopManualFeed(FeedStopReason reason) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    stopManualFeedLocked(reason);
  }
}

// Called only from an ISR or with interrupts masked; deadlines are 32-bit.
FeedStopReason manualTimeStopReason(uint32_t now) {
  if ((int32_t)(now - manualDeadline) >= 0) {
    return manualMode == MANUAL_TIMED ? STOP_TIMED_DONE : STOP_LEASE_TIMEOUT;
  }
  if (manualPaused && (int32_t)(now - manualPauseDeadline) >= 0) return STOP_SENSOR_STALE;
  if (!manualPaused && now - lastGoodRtd >= MANUAL_SENSOR_MAX_AGE_MS) return STOP_SENSOR_STALE;
  return STOP_NONE;
}

void handleRtdFault() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    rtdSampleValid = false;
    if (manualMode == MANUAL_INACTIVE) {
      stepTimerStop();
      stepsLeft = 0;
      digitalWrite(PIN_EN, HIGH);
      feedNow = 0.0;
    } else if (manualMode == MANUAL_TIMED) {
      stopManualFeedLocked(STOP_RTD_FAULT);
    } else if (!manualPaused) {
      const uint32_t now = millis();
      const FeedStopReason reason = manualTimeStopReason(now);
      if (reason != STOP_NONE) {
        stopManualFeedLocked(reason);
      } else if (gateOpen || digitalRead(PIN_GATE) == LOW) {
        stopManualFeedLocked(STOP_GATE);
      } else {
        // Keep Timer5 active for watchdogs. Its ISR must suppress all pulses.
        manualPaused = true;
        manualPauseDeadline = now + MANUAL_RTD_PAUSE_MS;
        stepping = false;
        digitalWrite(PIN_EN, HIGH);
      }
    }
  }
}

void resumeManualAfterRtdSample(uint32_t sampledAt) {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (manualMode == MANUAL_LEASED && manualPaused) {
      const uint32_t now = millis();
      FeedStopReason reason = manualTimeStopReason(now);
      if (reason == STOP_NONE && (gateOpen || digitalRead(PIN_GATE) == LOW)) reason = STOP_GATE;
      // The deadline only permits automatic recovery. Keep the motor disabled
      // while waiting for the fault count, even after this window closes.
      if (reason == STOP_NONE && (int32_t)(now - manualPauseDeadline) >= 0) reason = STOP_SENSOR_STALE;
      if (reason == STOP_NONE) reason = manualTemperatureStopReason();
      if (reason == STOP_NONE && now - sampledAt >= MANUAL_SENSOR_MAX_AGE_MS) reason = STOP_SENSOR_STALE;
      if (reason != STOP_NONE) {
        stopManualFeedLocked(reason);
      } else {
        // Restart the pulse period and discard any pending Timer5 comparison.
        lastGoodRtd = sampledAt;
        digitalWrite(PIN_EN, LOW);
        TCNT5 = 0;
        TIFR5 = (1 << OCF5A);
        stepping = true;
        manualPaused = false;
      }
    }
  }
}

void stepTimerStart(float mmPerSec) {
  if (mmPerSec < MIN_FEED_MM_S) { stepTimerStop(); return; }
  float sps = mmPerSec * stepsPerMM;
  uint32_t ocr = (uint32_t)(2000000.0 / sps) - 1;   // 16 MHz / prescaler 8
  if (ocr > 65535) ocr = 65535;
  if (ocr < 40)    ocr = 40;                        // ceiling on step rate
  noInterrupts();
  OCR5A  = (uint16_t)ocr;
  TCNT5  = 0;
  TCCR5B = (1 << WGM52) | (1 << CS51);              // CTC, prescaler 8
  TIMSK5 |= (1 << OCIE5A);
  interrupts();
  stepping = true;
}

ISR(TIMER5_COMPA_vect) {
  if (manualMode != MANUAL_INACTIVE) {
    const FeedStopReason reason = manualTimeStopReason(millis());
    if (reason != STOP_NONE) {
      stopManualFeedLocked(reason);
      return;
    }
    if (manualPaused) return;
  }
  if (stepsLeft == 0) return;
  PORTE |= (1 << PE3);            // D5 high
  __asm__ __volatile__("nop\n\tnop\n\tnop\n\tnop\n\t");
  PORTE &= ~(1 << PE3);           // D5 low
  if (stepsLeft > 0) stepsLeft--;
  if (manualMode == MANUAL_TIMED && stepsLeft == 0) stopManualFeedLocked(STOP_TIMED_DONE);
}

// ---------------- gate interrupt ----------------
void onGateChange() {
  // PC817 collector pulls the pin DOWN when the IRC5 output is on, so the
  // gate signal arrives inverted. LOW means extrude.
  gateOpen = (digitalRead(PIN_GATE) == LOW);
  if (gateOpen && manualMode != MANUAL_INACTIVE) {
    // A conflict must release the gate before analog feed can start again.
    inhibitAnalogGate = true;
    stopManualFeedLocked(STOP_GATE);
  }
  if (!gateOpen) inhibitAnalogGate = false;
}

// ---------------- abort ----------------
void setHeaterOutput(bool on) {
  if (on == heaterOn) return;
  digitalWrite(PIN_HEATER, on ? HIGH : LOW);
  heaterOn = on;
  lastHeaterEdge = millis();
  heaterEdgeSeen = true;
}

void updateHeaterOutput(uint32_t now) {
  const uint32_t elapsed = now - heaterWindowStart;
  if (elapsed >= HEATER_WINDOW_MS) {
    heaterWindowStart += (elapsed / HEATER_WINDOW_MS) * HEATER_WINDOW_MS;
  }
  const uint32_t onTime = (uint32_t)heatPwm * HEATER_WINDOW_MS / 255;
  const bool on = !BENCH_NO_RTD && !aborted && target > 0.0 &&
                  now - heaterWindowStart < onTime;
  setHeaterOutput(on);
}

bool heaterQuietForRtd(uint32_t now) {
  return !heaterEdgeSeen || now - lastHeaterEdge >= RTD_SWITCH_QUIET_MS;
}

uint8_t readSettledRtdFaults() {
  // Adafruit 1.6.2 temperature() switches bias off after its conversion.
  // readFault() with no argument would immediately run the fast AUTO test.
  // Preserve conversion faults, then run the complete wiring diagnostic with
  // settled bias and a manual delay while the FORCE- switch is open.
  const uint8_t conversionFaults = rtd.readFault(MAX31865_FAULT_NONE);
  // The library already switched bias off. Reject a known bad conversion
  // immediately rather than delaying the motor pause for another diagnostic.
  if (conversionFaults) return conversionFaults;
  // The wiring diagnostic briefly compares the FORCE-/REFIN-/RTDIN- voltages.
  // With the TMC2209 enabled its chopper noise on the shared cable makes those
  // comparisons fail although the conversion is valid (observed 2026-12-07:
  // 0 filtered faults holding 200 C, a confirmed trip within seconds of feed).
  // So run the diagnostic only while the driver is disabled and no feed is
  // pending. While feeding, the conversion fault bits above plus the existing
  // range (open > T_SENSOR_MAX, short < T_SENSOR_MIN), jump and runaway checks
  // still apply. Skipping also avoids ~23 ms of extra loop blocking.
  bool motorMayRun;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    motorMayRun = stepping || stepsLeft != 0 || manualMode != MANUAL_INACTIVE;
  }
  if (motorMayRun || digitalRead(PIN_EN) == LOW) return conversionFaults;
  rtd.enableBias(true);
  delay(RTD_BIAS_SETTLE_MS);
  rtd.readFault(MAX31865_FAULT_MANUAL_RUN);
  delay(RTD_FAULT_SETTLE_MS);
  rtd.readFault(MAX31865_FAULT_MANUAL_FINISH);
  delay(RTD_FAULT_COMPLETE_MS);
  // No clearFault() between conversion and diagnosis: neither set of fault
  // bits may be discarded. MANUAL_RUN/FINISH returning zero is not a pass.
  const uint8_t faults = conversionFaults | rtd.readFault(MAX31865_FAULT_NONE);
  rtd.enableBias(false);
  return faults;
}

void doAbort(const char *why, FeedStopReason reason) {
  if (aborted) return;
  stopManualFeed(reason);
  aborted = true;
  target = 0.0;
  heatPwm = 0;
  lastValidHeatPwm = 0;
  setHeaterOutput(false);
  runawayTracking = false;
  stepTimerStop();
  stepsLeft = 0;
  digitalWrite(PIN_EN, HIGH);     // release the motor
  strncpy(abortMsg, why, sizeof(abortMsg) - 1);
  Serial.print(F("ABORT: ")); Serial.println(abortMsg);
}

void recordRtdFault(uint8_t fault, uint32_t sampledAt) {
  rtd.clearFault();
  rtdSampleValid = false;
  if (rtdFaultLatched) return;
  // Track recovery for PID handling; only the rolling window confirms a fault.
  if (rtdFaultRun < 255) ++rtdFaultRun;
  rtdFaultTimes[rtdWindowNext] = sampledAt;
  rtdWindowNext = (rtdWindowNext + 1) % RTD_WINDOW_FAULT_LIMIT;
  if (rtdWindowCount < RTD_WINDOW_FAULT_LIMIT) ++rtdWindowCount;
  const bool repeatedInWindow = rtdWindowCount == RTD_WINDOW_FAULT_LIMIT &&
      sampledAt - rtdFaultTimes[rtdWindowNext] <= RTD_FAULT_WINDOW_MS;
  if (repeatedInWindow) {
    rtdFaultLatched = true;
    rtdLastFault = fault;
    if (rtdFaultCount < 65535) ++rtdFaultCount;
    if (!aborted) {
      doAbort("rtd_fault", STOP_RTD_FAULT);
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        lastFeedStop = STOP_RTD_FAULT;
      }
    }
  } else {
    if (rtdFilteredCount < 65535) ++rtdFilteredCount;
    rtdLastFilteredFault = fault;
    handleRtdFault();
  }
}

void checkHeaterRunaway(uint32_t now) {
  if (aborted || target <= 0.0 || heatPwm <= RUNAWAY_PWM_MIN) {
    runawayTracking = false;
    return;
  }
  if (!runawayTracking) {
    runawayTracking = true;
    runawayStart = now;
    runawayRef = tempC;
  } else if (now - runawayStart >= RUNAWAY_MS) {
    if (tempC - runawayRef < RUNAWAY_RISE) {
      doAbort("no rise under full drive", STOP_HEATER_RUNAWAY);
    } else {
      runawayStart = now;
      runawayRef = tempC;
    }
  }
}

// ---------------- commands ----------------
void reply(Print &out, const char *s) { out.println(s); }

const __FlashStringHelper *feedStopReasonCode(FeedStopReason reason) {
  switch (reason) {
    case STOP_NONE: return F("none");
    case STOP_RTD_FAULT: return F("rtd");
    case STOP_TEMPERATURE_LOW: return F("temperature_low");
    case STOP_INVALID_TEMPERATURE: return F("invalid_temperature");
    case STOP_TEMPERATURE_JUMP: return F("temperature_jump");
    case STOP_OVER_TEMPERATURE: return F("over_temperature");
    case STOP_SENSOR_STALE: return F("sensor_stale");
    case STOP_LEASE_TIMEOUT: return F("lease_timeout");
    case STOP_GATE: return F("gate");
    case STOP_OPERATOR: return F("operator_stop");
    case STOP_HEAT_OFF: return F("heat_off");
    case STOP_TARGET_LOW: return F("target_low");
    case STOP_TIMED_DONE: return F("timed_done");
    case STOP_HEATER_RUNAWAY: return F("heater_runaway");
    case STOP_RESET: return F("reset");
    case STOP_ABORTED: return F("aborted");
  }
  return F("unknown");
}

void statusLine(Print &out) {
  out.print(F("T="));    out.print(tempC, 1);
  out.print(F(" SET=")); out.print(target, 1);
  out.print(F(" PWM=")); out.print(heatPwm);
  out.print(F(" GATE=")); out.print(gateOpen ? 1 : 0);
  out.print(F(" FEED=")); out.print(feedNow, 2);
  out.print(F(" FAN="));  out.print(fanPwm);
  out.print(F(" RTDERR=")); out.print(rtdFaultCount);
  if (rtdFaultCount) { out.print(F("/0x")); out.print(rtdLastFault, HEX); }
  FeedStopReason reason;
  bool paused;
  float activeRate;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    reason = lastFeedStop;
    paused = manualPaused;
    activeRate = manualMode != MANUAL_INACTIVE && !paused ? manualRate : 0.0;
  }
  out.print(F(" JOG=1 LEASE=1 ACTIVE=")); out.print(activeRate, 3);
  out.print(F(" STOP_REASON=")); out.print(feedStopReasonCode(reason));
  out.print(F(" PAUSE=")); out.print(paused ? F("rtd_fault") : F("none"));
#if BENCH_NO_RTD
  out.print(F(" STATE=")); out.print(aborted ? abortMsg : "BENCH heater disabled");
#else
  out.print(F(" STATE=")); out.print(aborted ? abortMsg : "ok");
#endif
  out.print(F(" RTDFILT=")); out.print(rtdFilteredCount);
  if (rtdFilteredCount) { out.print(F("/0x")); out.print(rtdLastFilteredFault, HEX); }
  out.println();
}

bool parseManualRate(const char *&args, float &rate) {
  // Accept an unsigned decimal speed with a following argument.
  while (*args == ' ') args++;
  const char *rateStart = args;
  while (*args >= '0' && *args <= '9') args++;
  if (*args == '.') {
    args++;
    const char *fractionStart = args;
    while (*args >= '0' && *args <= '9') args++;
    if (args == fractionStart) return false;
  }
  if (args == rateStart || *args != ' ') return false;
  rate = atof(rateStart);
  if (!isfinite(rate) || rate < MIN_FEED_MM_S || rate > MAX_FEED_MM_S) return false;
  while (*args == ' ') args++;
  return true;
}

bool parseJogDuration(const char *args, uint16_t &duration) {
  if (*args < '0' || *args > '9') return false;
  uint16_t value = 0;
  while (*args >= '0' && *args <= '9') {
    const uint32_t next = 10UL * value + (*args++ - '0');
    if (next > MAX_JOG_MS) return false;
    value = (uint16_t)next;
  }
  while (*args == ' ') args++;
  if (*args != '\0' || value == 0) return false;
  duration = value;
  return true;
}

bool parseLeaseToken(const char *args, uint32_t &token) {
  while (*args == ' ') args++;
  uint32_t value = 0;
  for (uint8_t i = 0; i < 8; i++, args++) {
    const char digit = *args;
    uint8_t nibble;
    if (digit >= '0' && digit <= '9') nibble = digit - '0';
    else if (digit >= 'A' && digit <= 'F') nibble = digit - 'A' + 10;
    else return false;
    value = (value << 4) | nibble;
  }
  if (*args != '\0' || value == 0) return false;
  token = value;
  return true;
}

FeedStopReason manualTemperatureStopReason() {
  if (aborted) return STOP_ABORTED;
  if (!rtdSampleValid || !isfinite(tempC) || !isfinite(target)) return STOP_INVALID_TEMPERATURE;
  if (tempC < T_COLD_EXTRUDE) return STOP_TEMPERATURE_LOW;
  if (target < T_COLD_EXTRUDE) return STOP_TARGET_LOW;
  return STOP_NONE;
}

bool startManualFeed(float rate, uint16_t duration, ManualFeedMode mode,
                     uint32_t token, Print &out) {
  if (manualTemperatureStopReason() != STOP_NONE) {
    reply(out, "ERR manual feed requires a valid, hot nozzle and target");
    return false;
  }

  // Round the period up, so Timer5 does not exceed the requested speed.
  const float ticks = ceilf(STEP_TIMER_HZ / (rate * stepsPerMM));
  if (!isfinite(ticks) || ticks < 41 || ticks > 65536.0) {
    reply(out, "ERR manual feed speed outside timer range for E-steps");
    return false;
  }
  const uint32_t period = (uint32_t)ticks;
  const int32_t steps = mode == MANUAL_LEASED ? -1 : (int32_t)((2000UL * duration) / period);
  if (steps == 0) {
    reply(out, "ERR JOG duration too short for one step");
    return false;
  }
  const float actualRate = STEP_TIMER_HZ / (ticks * stepsPerMM);
  bool started = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    const uint32_t now = millis();
    if (manualMode == MANUAL_INACTIVE && stepsLeft == 0 && !gateOpen && digitalRead(PIN_GATE) == HIGH &&
        now - lastGoodRtd < MANUAL_SENSOR_MAX_AGE_MS) {
      setDir(true);
      digitalWrite(PIN_EN, LOW);
      stepsLeft = steps;
      manualDeadline = now + duration;
      manualRate = actualRate;
      leaseToken = token;
      lastFeedStop = STOP_NONE;
      manualPaused = false;
      manualMode = mode;
      stepping = true;
      OCR5A = (uint16_t)(period - 1);
      TCNT5 = 0;
      TIFR5 = (1 << OCF5A);
      TIMSK5 |= (1 << OCIE5A);
      TCCR5B = (1 << WGM52) | (1 << CS51);
      started = true;
    }
  }
  reply(out, started ? "OK" : "ERR manual feed requires an idle motor, inactive gate, and fresh sensor");
  return started;
}

bool keepManualFeed(const char *args, Print &out) {
  uint32_t token;
  if (!parseLeaseToken(args, token)) {
    reply(out, "ERR KEEP requires an eight-digit hex lease token");
    return false;
  }
  // leaseToken is changed only by an accepted start in this foreground loop.
  if (leaseToken != token) {
    reply(out, "ERR KEEP token mismatch");
    return false;
  }
  FeedStopReason reason = manualTemperatureStopReason();
  FeedStopReason pauseReason = STOP_NONE;
  if (aborted) pauseReason = STOP_ABORTED;
  else if (!isfinite(target)) pauseReason = STOP_INVALID_TEMPERATURE;
  else if (target < T_COLD_EXTRUDE) pauseReason = STOP_TARGET_LOW;
  bool renewed = false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (manualMode == MANUAL_LEASED) {
      const uint32_t now = millis();
      if (manualPaused) reason = pauseReason;
      if (reason == STOP_NONE) reason = manualTimeStopReason(now);
      if (reason == STOP_NONE && (gateOpen || digitalRead(PIN_GATE) == LOW)) reason = STOP_GATE;
      if (reason == STOP_NONE) {
        manualDeadline = now + FEED_LEASE_MS;
        renewed = true;
      } else {
        stopManualFeedLocked(reason);
      }
    }
    reason = lastFeedStop;
  }
  if (renewed) {
    reply(out, "OK");
  } else if (reason != STOP_NONE) {
    out.print(F("ERR feed stopped: "));
    out.println(feedStopReasonCode(reason));
  } else {
    reply(out, "ERR KEEP lease inactive");
  }
  return renewed;
}

bool handleCommand(char *line, Print &out) {
  while (*line == ' ') line++;
  char *end = line + strlen(line);
  while (end > line && end[-1] == ' ') *--end = '\0';
  for (char *p = line; *p; p++) if (*p >= 'a' && *p <= 'z') *p -= 32;

  if (strncmp(line, "JOG ", 4) == 0 || strcmp(line, "JOG") == 0) {
    const char *args = line + 3;
    float rate;
    uint16_t duration;
    if (parseManualRate(args, rate) && parseJogDuration(args, duration)) {
      return startManualFeed(rate, duration, MANUAL_TIMED, 0, out);
    } else {
      reply(out, "ERR JOG requires 0.4-10 mm/s and 1-5000 ms");
      return false;
    }
  }
  else if (strncmp(line, "FEED ", 5) == 0 || strcmp(line, "FEED") == 0) {
    const char *args = line + 4;
    float rate;
    uint32_t token;
    if (parseManualRate(args, rate) && parseLeaseToken(args, token)) {
      return startManualFeed(rate, FEED_LEASE_MS, MANUAL_LEASED, token, out);
    } else {
      reply(out, "ERR FEED requires 0.4-10 mm/s and an eight-digit hex lease token");
      return false;
    }
  }
  else if (strncmp(line, "KEEP ", 5) == 0 || strcmp(line, "KEEP") == 0) {
    return keepManualFeed(line + 4, out);
  }
  else if (strcmp(line, "STOP") == 0) {
    stopManualFeed(STOP_OPERATOR);
    reply(out, "OK");
  }
  else if (strncmp(line, "SET", 3) == 0) {
#if BENCH_NO_RTD
    reply(out, "ERR bench mode, heater disabled, no temperature sensor");
    return false;
#else
    float v = atof(line + 3);
    if (aborted)                   { reply(out, "ERR aborted, send RESET"); return false; }
    if (!isfinite(v) || v < 0 || v > T_TARGET_MAX) { reply(out, "ERR setpoint out of range"); return false; }
    if (v < T_COLD_EXTRUDE) stopManualFeed(v == 0.0 ? STOP_HEAT_OFF : STOP_TARGET_LOW);
    target = v; iTerm = 0.0;
    if (v == 0.0) {
      heatPwm = 0; lastValidHeatPwm = 0;
      runawayTracking = false;
      setHeaterOutput(false);
    }
    reply(out, "OK");
#endif
  }
  else if (strncmp(line, "OFF", 3) == 0) {
    stopManualFeed(STOP_HEAT_OFF);
    target = 0.0; iTerm = 0.0; heatPwm = 0; lastValidHeatPwm = 0;
    runawayTracking = false;
    setHeaterOutput(false);
    reply(out, "OK");
  }
  else if (strncmp(line, "FAN", 3) == 0) {
    int v = atoi(line + 3);
    if (v < 0) v = 0; if (v > 100) v = 100;
    fanPwm = (uint8_t)(v * 255L / 100);
    analogWrite(PIN_FAN, fanPwm);
    reply(out, "OK");
  }
  else if (line[0] == 'E' && line[1] == ' ') {
    if (manualMode != MANUAL_INACTIVE) { reply(out, "ERR manual feed active"); return false; }
    if (aborted)               { reply(out, "ERR aborted"); return false; }
    if (!rtdSampleValid)       { reply(out, "ERR invalid temperature sample"); return false; }
    if (tempC < T_COLD_EXTRUDE) { reply(out, "ERR cold extrude blocked"); return false; }
    float mm = atof(line + 2);
    digitalWrite(PIN_EN, LOW);
    setDir(mm >= 0);
    noInterrupts();
    stepsLeft = (int32_t)(fabs(mm) * stepsPerMM);
    interrupts();
    stepTimerStart(3.0);
    reply(out, "OK");
  }
  else if (strncmp(line, "COLDJOG", 7) == 0) {
    if (manualMode != MANUAL_INACTIVE) { reply(out, "ERR manual feed active"); return false; }
    // Bench test only. Turns the motor with the cold-extrude interlock bypassed,
    // so there must be NO FILAMENT loaded. Cold extrusion chews the drive gears.
    if (aborted) { reply(out, "ERR aborted"); return false; }
    float mm = atof(line + 7);
    if (fabs(mm) > 50.0) { reply(out, "ERR coldjog limited to 50 mm"); return false; }
    digitalWrite(PIN_EN, LOW);
    setDir(mm >= 0);
    noInterrupts();
    stepsLeft = (int32_t)(fabs(mm) * stepsPerMM);
    interrupts();
    stepTimerStart(2.0);
    reply(out, "OK coldjog, no filament should be loaded");
  }
  else if (strncmp(line, "ESTEP", 5) == 0) {
    if (manualMode != MANUAL_INACTIVE) { reply(out, "ERR manual feed active"); return false; }
    float v = atof(line + 5);
    if (v > 10 && v < 5000) { stepsPerMM = v; reply(out, "OK"); }
    else { reply(out, "ERR out of range"); return false; }
  }
  else if (strcmp(line, "NETSTATUS") == 0) net.status(out);
  else if (strncmp(line, "STATUS", 6) == 0) statusLine(out);
  else if (strncmp(line, "RESET", 5) == 0) {
    if (KukaThermal::loopGuardTripped()) {
      const bool fresh = rtdSampleValid && millis() - lastGoodRtd < MANUAL_SENSOR_MAX_AGE_MS;
      if (!actuatorsIdle() || !fresh || !KukaThermal::resetLoopGuard(fresh)) {
        reply(out, "ERR RESET requires fresh temperature and all actuators off");
        return false;
      }
    }
    stopManualFeed(STOP_RESET);
    rtdSampleValid = false;
    aborted = false; abortMsg[0] = 0; iTerm = 0.0; rtdFaultRun = 0;
    rtdWindowCount = 0; rtdWindowNext = 0; rtdFaultLatched = false;
    runawayTracking = false;
    reply(out, "OK");
  }
  else { reply(out, "ERR unknown"); return false; }
  return true;
}

void readCommands(Stream &stream, char *buffer, uint8_t &length, bool &overflow) {
  // Bound input work per loop. Discard the whole line on overflow or NUL.
  for (uint8_t count = 0; count < 32 && stream.available(); count++) {
    const int input = stream.read();
    if (input < 0) return;
    const char c = (char)input;
    if (c == '\n' || c == '\r') {
      if (overflow) reply(stream, "ERR invalid or overlong command");
      else if (length) {
        buffer[length] = '\0';
        handleCommand(buffer, stream);
      }
      length = 0;
      overflow = false;
    } else if (c == '\0' || length >= sizeof(inBuf) - 1) {
      overflow = true;
    } else if (!overflow) {
      buffer[length++] = c;
    }
  }
}

// ---------------- setup ----------------
void setup() {
  pinMode(PIN_STEP, OUTPUT);   digitalWrite(PIN_STEP, LOW);
  pinMode(PIN_DIR, OUTPUT);    setDir(true);
  pinMode(PIN_EN, OUTPUT);     digitalWrite(PIN_EN, HIGH);   // disabled at boot
  pinMode(PIN_HEATER, OUTPUT); digitalWrite(PIN_HEATER, LOW);
  pinMode(PIN_FAN, OUTPUT);    analogWrite(PIN_FAN, 0);
  pinMode(PIN_GATE, INPUT_PULLUP);   // no external pull-up fitted

  Serial.begin(115200);
  Serial.println(F("extruder node starting"));
#if BENCH_NO_RTD
  Serial.println(F("*****************************************************"));
  Serial.println(F("*  BENCH MODE. RTD IGNORED. HEATER HARD DISABLED.   *"));
  Serial.println(F("*  Motor test only, via COLDJOG. NO FILAMENT.       *"));
  Serial.println(F("*  Set BENCH_NO_RTD back to 0 before any printing.  *"));
  Serial.println(F("*****************************************************"));
#endif

  // Configure the Ethernet device while the RTD and SD chip selects are idle.
  net.begin(MAC, IP, 8888);
  rtd.begin(MAX31865_2WIRE);

  TCCR5A = 0; TCCR5B = 0; TIMSK5 = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    attachInterrupt(digitalPinToInterrupt(PIN_GATE), onGateChange, CHANGE);
    gateOpen = (digitalRead(PIN_GATE) == LOW);
    // A gate held active at boot must release before analog feed can start.
    inhibitAnalogGate = gateOpen;
  }

#if BENCH_NO_RTD
  tempC = 25.0;                 // fake, keeps the cold-extrude interlock armed
#else
  tempC = rtd.temperature(RNOMINAL, RREF);
  if (isnan(tempC)) tempC = 20.0;
#endif
  tempPrev = tempC;
  lastPid = millis();
  KukaThermal::beginLoopGuard(PIN_HEATER, PIN_EN, PIN_STEP, 1000);
}

// ---------------- loop ----------------
void loop() {
  uint32_t now = millis();
  if (KukaThermal::loopGuardTripped()) {
    doAbort("loop_stall", STOP_ABORTED);
    target = 0.0; heatPwm = 0; lastValidHeatPwm = 0;
    setHeaterOutput(false);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      stepTimerStop();
      stepsLeft = 0;
    }
    digitalWrite(PIN_EN, HIGH);
    digitalWrite(PIN_STEP, LOW);
  }
  updateHeaterOutput(now);

  // --- temperature + PID at 4 Hz ---
  // Normal heater edges occur only in this foreground loop, so conversion
  // and the settled diagnostic share one quiet period. The library conversion
  // plus bounded diagnostic waits leave interrupts and motor watchdogs active.
  if (now - lastPid >= 250 && heaterQuietForRtd(now)) {
    float dt = (now - lastPid) / 1000.0;
    lastPid = now;
    bool validSample = false;
    uint32_t sampledAt = 0;
    const bool recoveringFromRtdFault = rtdFaultRun != 0;

#if BENCH_NO_RTD
    // Sensor ignored completely. Hold a fake 25 C so the cold-extrude
    // interlock stays armed and only COLDJOG can turn the motor.
    rtd.clearFault();
    tempC = 25.0; tempPrev = 25.0; target = 0.0;
    rtdSampleValid = false;
    stopManualFeed(STOP_INVALID_TEMPERATURE);
#else
    float t = rtd.temperature(RNOMINAL, RREF);
    const uint32_t convertedAt = millis();
    uint8_t fault = readSettledRtdFaults();
    if (fault) {
      recordRtdFault(fault, millis());
      // faulted read is not trusted: keep the last good tempC
    } else {
      rtdFaultRun = 0;
      if (!isfinite(t) || t < T_SENSOR_MIN || t > T_SENSOR_MAX) {
        rtdSampleValid = false;
        doAbort("sensor out of range", STOP_INVALID_TEMPERATURE);
      } else if (fabs(t - tempPrev) > T_JUMP_ABORT) {
        rtdSampleValid = false;
        doAbort("temperature jump", STOP_TEMPERATURE_JUMP);
      } else {
        if (t < T_COLD_EXTRUDE) stopManualFeed(STOP_TEMPERATURE_LOW);
        else if (t > T_ABORT) stopManualFeed(STOP_OVER_TEMPERATURE);
        tempPrev = t; tempC = t;
        rtdSampleValid = true;
        validSample = true;
        // Diagnostic settling must not make an older conversion look newer.
        sampledAt = convertedAt;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
          if (!manualPaused) lastGoodRtd = sampledAt;
        }
      }
    }

    if (tempC > T_ABORT) doAbort("over temperature", STOP_OVER_TEMPERATURE);
#endif

    // Run the hard thermal checks above before re-enabling a paused driver.
    if (validSample && manualPaused) resumeManualAfterRtdSample(sampledAt);

    if (aborted || target <= 0.0) { heatPwm = 0; lastValidHeatPwm = 0; iTerm = 0.0; }
    else if (validSample) {
      float err = target - tempC;
      iTerm += Ki * err * dt;
      if (iTerm > I_CLAMP) iTerm = I_CLAMP;
      if (iTerm < 0)       iTerm = 0;
      float dTerm = recoveringFromRtdFault ? 0.0 : Kd * (err - lastErr) / dt;
      lastErr = err;
      float out = Kp * err + iTerm + dTerm;
      if (out < 0)   out = 0;
      if (out > 255) out = 255;
      heatPwm = (uint8_t)out;
      lastValidHeatPwm = heatPwm;
    }
#if BENCH_NO_RTD
    heatPwm = 0;                       // belt and braces, never drive the heater
#endif
  }
  checkHeaterRunaway(millis());
  updateHeaterOutput(millis());

  // --- extrusion gate + rate at 50 Hz ---
  if (manualMode == MANUAL_INACTIVE && now - lastRate >= 20) {
    lastRate = now;
    bool manualJog;
    noInterrupts(); manualJog = (stepsLeft > 0); interrupts();

    if (!manualJog) {
      if (aborted || !rtdSampleValid || !gateOpen || inhibitAnalogGate || tempC < T_COLD_EXTRUDE) {
        stepTimerStop();
        noInterrupts(); stepsLeft = 0; interrupts();
        digitalWrite(PIN_EN, HIGH);
        feedNow = 0.0;
      } else {
        int raw = analogRead(PIN_RATE);
        feedNow = (raw / 1023.0) * MAX_FEED_MM_S;
        digitalWrite(PIN_EN, LOW);
        setDir(true);
        noInterrupts(); stepsLeft = -1; interrupts();   // continuous
        stepTimerStart(feedNow);
      }
    } else {
      int32_t remaining;
      noInterrupts(); remaining = stepsLeft; interrupts();
      if (remaining == 0) { stepTimerStop(); digitalWrite(PIN_EN, HIGH); }
    }
  }

  // --- serial ---
  readCommands(Serial, inBuf, inLen, serialOverflow);

  // --- ethernet ---
  net.poll(handleCommand);
  net.retryIfIdle(actuatorsIdle());

  if (now - lastReport >= 2000) { lastReport = now; statusLine(Serial); }
  KukaThermal::kickLoopGuard();
}
