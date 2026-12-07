"""Exercise the sketch's actual thermal functions with host-side fake hardware."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
SKETCH = ROOT / "kmriiwa_thermal_demo/firmware/extruder_node/extruder_node.ino"


def function(source, name):
    expression = r"^ISR\(TIMER5_COMPA_vect\)\s*\{" if name == "TIMER5_COMPA_vect" else (
        r"^[^\n;{}]*\b" + re.escape(name) + r"\([^;{}]*\)\s*\{")
    match = re.search(expression, source, re.MULTILINE)
    if not match:
        raise AssertionError("Missing sketch function " + name)
    depth = 1
    index = match.end()
    while depth:
        depth += (source[index] == "{") - (source[index] == "}")
        index += 1
    return source[match.start():index]


FAKE_HARDWARE = r'''
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
using std::isfinite;
struct __FlashStringHelper {};
#define F(s) reinterpret_cast<const __FlashStringHelper *>(s)
#define ATOMIC_RESTORESTATE 0
#define ATOMIC_BLOCK(mode) for (bool once = true; once; once = false)
#define ISR(name) void name()
#define BENCH_NO_RTD 0
#define HIGH 1
#define LOW 0
#define HEX 16
#define CS52 2
#define CS51 1
#define CS50 0
#define WGM52 3
#define OCIE5A 1
#define OCF5A 1
#define PE3 3
#define A0 54
float stepsPerMM = 282.0;
float Kp = 18.0, Ki = 1.2, Kd = 90.0;
uint8_t TCCR5B = 0, TIMSK5 = 0, TIFR5 = 0, PORTE = 0;
uint16_t OCR5A = 0, TCNT5 = 0;
uint32_t nowMs = 0;
int pins[64] = {};
int heaterAnalogWrites = 0;
uint32_t millis() { return nowMs; }
void delay(uint32_t duration) { nowMs += duration; }
void noInterrupts() {}
void interrupts() {}
void digitalWrite(uint8_t pin, int value) { pins[pin] = value; }
int digitalRead(uint8_t pin) { return pins[pin]; }
int analogRead(uint8_t) { return 0; }
void analogWrite(uint8_t pin, int value) {
  if (pin == 11) ++heaterAnalogWrites;
  pins[pin] = value != 0;
}
class Print {
 public:
  std::string text;
  void print(const char *value) { text += value; }
  void print(char *value) { text += value; }
  void print(const __FlashStringHelper *value) { print(reinterpret_cast<const char *>(value)); }
  template<class T> void print(T value) { text += std::to_string(value); }
  void print(float value, int precision) {
    std::ostringstream out; out << std::fixed << std::setprecision(precision) << value; text += out.str();
  }
  void print(uint8_t value, int base) {
    std::ostringstream out; if (base == HEX) out << std::hex << std::uppercase;
    out << static_cast<unsigned>(value); text += out.str();
  }
  template<class T> void println(T value) { print(value); text += '\n'; }
  void println() { text += '\n'; }
};
class Stream : public Print {};
Stream Serial;
enum max31865_fault_cycle_t {
  MAX31865_FAULT_NONE = 0,
  MAX31865_FAULT_AUTO,
  MAX31865_FAULT_MANUAL_RUN,
  MAX31865_FAULT_MANUAL_FINISH
};
class FakeRtd {
 public:
  float nextTemperature = 200;
  uint8_t nextFault = 0;
  // Keep conversion faults separate from faults discovered by the completed
  // wiring diagnostic; either source must invalidate the temperature sample.
  bool useFinalFault = false;
  uint8_t finalFault = 0;
  bool biasEnabled = false, manualStarted = false, manualFinished = false;
  unsigned reads = 0, clears = 0;
  unsigned autoFaultReads = 0, passiveReads = 0, manualRuns = 0, manualFinishes = 0;
  uint32_t biasOnAt = 0, manualRunAt = 0, manualFinishAt = 0, finalPassiveAt = 0;
  float temperature(float, float) {
    ++reads; manualStarted = manualFinished = false;
    nowMs += 75;
    return nextTemperature;
  }
  void enableBias(bool enabled) {
    biasEnabled = enabled;
    if (enabled) { biasOnAt = nowMs; manualStarted = manualFinished = false; }
  }
  uint8_t readFault(max31865_fault_cycle_t cycle = MAX31865_FAULT_AUTO) {
    if (cycle == MAX31865_FAULT_MANUAL_RUN) {
      assert(biasEnabled);
      ++manualRuns; manualStarted = true; manualRunAt = nowMs;
      return 0;  // The real library returns zero here, not a completed result.
    }
    if (cycle == MAX31865_FAULT_MANUAL_FINISH) {
      assert(biasEnabled && manualStarted);
      ++manualFinishes; manualFinished = true; manualFinishAt = nowMs;
      return 0;
    }
    if (cycle == MAX31865_FAULT_AUTO) ++autoFaultReads;
    else ++passiveReads;
    if (manualFinished) {
      finalPassiveAt = nowMs;
      if (useFinalFault) return finalFault;
    }
    return nextFault;
  }
  void clearFault() { ++clears; nextFault = 0; }
} rtd;
void readCommands(Stream &, char *, uint8_t &, bool &) {}
namespace KukaThermal {
bool guardTripped = false;
unsigned guardKicks = 0;
bool loopGuardTripped() { return guardTripped; }
bool resetLoopGuard(bool valid) { if (valid) guardTripped = false; return valid; }
void kickLoopGuard() { ++guardKicks; }
class CooperativeEthernet {
 public:
  void status(Print &) {}
  void poll(bool (*)(char *, Print &)) {}
  void retryIfIdle(bool) {}
};
}
KukaThermal::CooperativeEthernet net;
char inBuf[32]; uint8_t inLen = 0; bool serialOverflow = false;
'''


CASES = r'''
void fixture() {
  pins[PIN_GATE] = HIGH; pins[PIN_EN] = HIGH;
  target = 230; tempC = tempPrev = 200;
  heatPwm = lastValidHeatPwm = 128;
  rtdSampleValid = true; lastGoodRtd = 0;
}
int main(int argc, char **argv) {
  assert(argc == 2); fixture();
  const std::string test = argv[1];
  if (test == "single_noise") {
    updateHeaterOutput(0);
    nowMs = 250; rtd.nextTemperature = 999; rtd.nextFault = 0x04;
    rtd.useFinalFault = true; rtd.finalFault = 0;
    loop();
    assert(tempC == 200 && target == 230 && heatPwm == 128);
    assert(!aborted && !rtdSampleValid && lastGoodRtd == 0);
    assert(rtdFaultCount == 0 && rtdFilteredCount == 1 && rtdLastFilteredFault == 4);
    assert(rtd.clears == 1 && heaterAnalogWrites == 0);
  } else if (test == "settled_diagnostic_sequence") {
    nowMs = 2000;
    assert(readSettledRtdFaults() == 0);
    assert(rtd.autoFaultReads == 0 && rtd.passiveReads == 2);
    assert(rtd.manualRuns == 1 && rtd.manualFinishes == 1);
    assert(rtd.manualRunAt - rtd.biasOnAt >= RTD_BIAS_SETTLE_MS);
    assert(rtd.manualFinishAt - rtd.manualRunAt >= RTD_FAULT_SETTLE_MS);
    assert(rtd.finalPassiveAt - rtd.manualFinishAt >= RTD_FAULT_COMPLETE_MS);
    assert(!rtd.biasEnabled && rtd.clears == 0);
  } else if (test == "conversion_fault_short_circuit") {
    nowMs = 2000;
    rtd.nextFault = 0x04; rtd.useFinalFault = true; rtd.finalFault = 0;
    assert(readSettledRtdFaults() == 0x04);
    assert(nowMs == 2000 && rtd.passiveReads == 1);
    assert(rtd.manualRuns == 0 && rtd.manualFinishes == 0);
    assert(rtd.clears == 0 && rtd.autoFaultReads == 0 && !rtd.biasEnabled);
  } else if (test == "diagnostic_fault_bits_preserved") {
    rtd.nextFault = 0; rtd.useFinalFault = true; rtd.finalFault = 0x14;
    assert(readSettledRtdFaults() == 0x14);
    assert(rtd.clears == 0 && rtd.autoFaultReads == 0 && !rtd.biasEnabled);
  } else if (test == "manual_diagnostic_fault") {
    updateHeaterOutput(0);
    nowMs = 250; rtd.useFinalFault = true; rtd.finalFault = 0x10;
    loop();
    assert(!aborted && !rtdSampleValid && lastGoodRtd == 0);
    assert(rtdFaultCount == 0 && rtdFilteredCount == 1 && rtdLastFilteredFault == 0x10);
    assert(rtd.manualRuns == 1 && rtd.manualFinishes == 1 && rtd.clears == 1);
  } else if (test == "diagnostic_timestamp") {
    heaterOn = true; pins[PIN_HEATER] = HIGH;
    heaterEdgeSeen = true; lastHeaterEdge = 0;
    nowMs = 250; loop();
    assert(rtdSampleValid && !aborted && rtd.reads == 1);
    assert(lastGoodRtd == 325 && nowMs == 348);
    assert(nowMs - lastGoodRtd == RTD_BIAS_SETTLE_MS + RTD_FAULT_SETTLE_MS + RTD_FAULT_COMPLETE_MS);
  } else if (test == "consecutive_faults") {
    for (unsigned i = 0; i < 4; ++i) {
      nowMs = 100 + i * 250; recordRtdFault(0x10, nowMs);
      assert(!aborted && rtdFaultCount == 0 && rtdFilteredCount == i + 1);
    }
    nowMs = 1100; recordRtdFault(0x10, nowMs);
    assert(aborted && std::string(abortMsg) == "rtd_fault");
    assert(target == 0 && heatPwm == 0 && pins[PIN_HEATER] == LOW);
    assert(rtdFaultCount == 1 && rtdFilteredCount == 4 && lastFeedStop == STOP_RTD_FAULT);
    recordRtdFault(0x04, 1400);
    assert(rtdFaultCount == 1 && rtdFilteredCount == 4 && rtdLastFault == 0x10);
    Print out; statusLine(out);
    assert(out.text.find("RTDERR=1/0x10") != std::string::npos);
    assert(out.text.find("STOP_REASON=rtd") != std::string::npos);
    assert(out.text.find("STATE=rtd_fault RTDFILT=4/0x10\n") != std::string::npos);
  } else if (test == "rolling_faults") {
    for (uint32_t at : {100U, 700U, 1500U, 2300U, 3100U}) {
      rtdFaultRun = 0; nowMs = at; recordRtdFault(4, at);
    }
    assert(aborted && rtdFaultCount == 1 && rtdFilteredCount == 4);
  } else if (test == "window_expires") {
    for (uint32_t at : {100U, 900U, 1700U, 2500U, 3101U}) {
      nowMs = at; recordRtdFault(4, at);
    }
    assert(!aborted && rtdFaultCount == 0 && rtdFilteredCount == 5);
  } else if (test == "freshness") {
    manualMode = MANUAL_LEASED; manualDeadline = 2000; manualRate = 1.5;
    stepsLeft = -1; lastGoodRtd = 50; nowMs = 250;
    recordRtdFault(4, nowMs);
    assert(manualPaused && pins[PIN_EN] == HIGH && lastGoodRtd == 50);
    nowMs = 749; TIMER5_COMPA_vect(); assert(manualMode == MANUAL_LEASED);
    nowMs = 750; TIMER5_COMPA_vect();
    assert(manualMode == MANUAL_INACTIVE && lastFeedStop == STOP_SENSOR_STALE);
  } else if (test == "valid_recovery") {
    manualMode = MANUAL_LEASED; manualDeadline = 2000; manualRate = 1.5;
    stepsLeft = -1; lastGoodRtd = 50; nowMs = 250;
    recordRtdFault(4, nowMs);
    rtdSampleValid = true; nowMs = 500;
    resumeManualAfterRtdSample(nowMs);
    assert(!manualPaused && manualMode == MANUAL_LEASED && lastGoodRtd == 500);
    assert(pins[PIN_EN] == LOW);
  } else if (test == "reset_latch") {
    for (unsigned i = 0; i < 5; ++i) recordRtdFault(4, i * 250);
    Print out; char reset[] = "RESET"; handleCommand(reset, out);
    assert(!aborted && !rtdFaultLatched && !rtdSampleValid && target == 0 && heatPwm == 0);
    assert(rtdFaultRun == 0 && rtdWindowCount == 0 && rtdWindowNext == 0);
    assert(rtdFaultCount == 1 && rtdFilteredCount == 4);
    recordRtdFault(4, 1400); assert(!aborted && rtdFilteredCount == 5);
  } else if (test == "runaway") {
    heatPwm = 205; checkHeaterRunaway(0);
    checkHeaterRunaway(19999); assert(!aborted);
    tempC = 201.9; checkHeaterRunaway(20000);
    assert(aborted && target == 0 && heatPwm == 0 && lastFeedStop == STOP_NONE);
  } else if (test == "runaway_rise_and_reset") {
    heatPwm = 204; checkHeaterRunaway(0); checkHeaterRunaway(30000); assert(!aborted);
    heatPwm = 205; checkHeaterRunaway(30001); tempC += 2;
    checkHeaterRunaway(50001); assert(!aborted);
    heatPwm = 200; checkHeaterRunaway(50002); assert(!runawayTracking);
    heatPwm = 205; checkHeaterRunaway(60000); checkHeaterRunaway(79999); assert(!aborted);
    checkHeaterRunaway(80000); assert(aborted);
  } else if (test == "heater_window") {
    updateHeaterOutput(0); assert(pins[PIN_HEATER] == HIGH);
    assert(!heaterQuietForRtd(29) && heaterQuietForRtd(30));
    nowMs = 500; updateHeaterOutput(nowMs); assert(pins[PIN_HEATER] == HIGH);
    nowMs = 501; updateHeaterOutput(nowMs); assert(pins[PIN_HEATER] == LOW);
    assert(!heaterQuietForRtd(530) && heaterQuietForRtd(531));
    nowMs = 1000; updateHeaterOutput(nowMs); assert(pins[PIN_HEATER] == HIGH);
    nowMs = 6000; updateHeaterOutput(nowMs); assert(heaterWindowStart == 6000);
    target = 0; updateHeaterOutput(nowMs); assert(pins[PIN_HEATER] == LOW);
    assert(heaterAnalogWrites == 0);
  } else if (test == "quiet_no_deadlock") {
    updateHeaterOutput(0);
    lastPid = 700; nowMs = 1000; heaterOn = false; pins[PIN_HEATER] = LOW;
    loop(); assert(rtd.reads == 0);
    nowMs = 1029; loop(); assert(rtd.reads == 0);
    nowMs = 1030; loop(); assert(rtd.reads == 1 && lastGoodRtd == 1105);
    assert(nowMs == 1128);  // The 23 ms diagnostic does not refresh sample age.
    assert(heaterAnalogWrites == 0);
  } else if (test == "clock_wrap") {
    const uint32_t start = UINT32_MAX - 100;
    for (uint32_t elapsed : {0U, 750U, 1500U, 2250U}) {
      rtdFaultRun = 0; nowMs = start + elapsed; recordRtdFault(4, nowMs);
      assert(!aborted);
    }
    rtdFaultRun = 0; nowMs = start + 3000U; recordRtdFault(4, nowMs);
    assert(aborted && rtdFaultCount == 1 && rtdFilteredCount == 4);
  } else if (test == "loop_guard") {
    KukaThermal::guardTripped = true;
    nowMs = 1000; lastPid = nowMs;
    loop();
    assert(aborted && std::string(abortMsg) == "loop_stall");
    assert(heatPwm == 0 && target == 0 && pins[PIN_HEATER] == LOW && pins[PIN_EN] == HIGH);
    Print out; char reset[] = "RESET";
    assert(!handleCommand(reset, out) && aborted && KukaThermal::guardTripped);
    lastGoodRtd = nowMs; rtdSampleValid = true;
    assert(handleCommand(reset, out) && !aborted && !KukaThermal::guardTripped);
  } else if (test == "feed_skips_wiring_diagnostic") {
    // Leased feed running: a diagnostic would report 0x18, but it must not run.
    updateHeaterOutput(0);
    manualMode = MANUAL_LEASED; manualDeadline = 5000; manualRate = 1.0;
    stepping = true; stepsLeft = -1; pins[PIN_EN] = LOW;
    rtd.useFinalFault = true; rtd.finalFault = 0x18;
    nowMs = 250; loop();
    assert(rtd.reads == 1 && rtd.manualRuns == 0 && rtd.manualFinishes == 0);
    assert(rtd.autoFaultReads == 0 && rtd.passiveReads == 1 && !rtd.biasEnabled);
    assert(rtdSampleValid && !aborted && rtdFilteredCount == 0 && !manualPaused);
    assert(lastGoodRtd == 325 && nowMs == 325);  // no 23 ms diagnostic wait
  } else if (test == "feed_conversion_fault_still_pauses") {
    updateHeaterOutput(0);
    manualMode = MANUAL_LEASED; manualDeadline = 5000; manualRate = 1.0;
    stepping = true; stepsLeft = -1; pins[PIN_EN] = LOW;
    rtd.nextFault = 0x04;
    nowMs = 250; loop();
    assert(rtd.manualRuns == 0 && rtdFilteredCount == 1 && rtdLastFilteredFault == 0x04);
    assert(!rtdSampleValid && manualPaused && pins[PIN_EN] == HIGH);
  } else if (test == "feed_open_sensor_aborts") {
    updateHeaterOutput(0);
    manualMode = MANUAL_LEASED; manualDeadline = 5000; manualRate = 1.0;
    stepping = true; stepsLeft = -1; pins[PIN_EN] = LOW;
    rtd.nextTemperature = 900;  // open PT1000 reads near RREF, far above 450 C
    nowMs = 250; loop();
    assert(rtd.manualRuns == 0 && aborted);
    assert(std::string(abortMsg) == "sensor out of range");
    assert(target == 0 && heatPwm == 0 && pins[PIN_HEATER] == LOW && pins[PIN_EN] == HIGH);
    assert(manualMode == MANUAL_INACTIVE && lastFeedStop == STOP_INVALID_TEMPERATURE);
  } else if (test == "jog_skips_wiring_diagnostic") {
    updateHeaterOutput(0);
    stepping = true; stepsLeft = 500; pins[PIN_EN] = LOW;
    rtd.useFinalFault = true; rtd.finalFault = 0x08;
    nowMs = 250; loop();
    assert(rtd.manualRuns == 0 && rtdSampleValid && rtdFilteredCount == 0);
  } else if (test == "enabled_driver_skips_wiring_diagnostic") {
    updateHeaterOutput(0);
    pins[PIN_EN] = LOW;  // driver energised but not stepping still chops current
    rtd.useFinalFault = true; rtd.finalFault = 0x10;
    nowMs = 250; loop();
    assert(rtd.manualRuns == 0 && rtdSampleValid && rtdFilteredCount == 0);
  } else if (test == "idle_runs_wiring_diagnostic") {
    updateHeaterOutput(0);
    nowMs = 250; loop();
    assert(rtd.manualRuns == 1 && rtd.manualFinishes == 1 && rtdSampleValid);
  } else { assert(false); }
}
'''


class ExtruderThermalTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("g++") or shutil.which("c++")
        if not compiler:
            raise unittest.SkipTest("A host C++ compiler is required")
        source = SKETCH.read_text()
        constants = "\n".join(re.findall(r"^const (?:uint\d+_t|float|bool)\s+[^\n]+;[^\n]*", source, re.MULTILINE))
        state = source.split("// ---------------- state ----------------", 1)[1].split("char    inBuf[32]", 1)[0]
        functions = ("setDir", "actuatorsIdle", "stepTimerStop", "stopManualFeedLocked", "stopManualFeed",
                     "manualTimeStopReason", "handleRtdFault", "resumeManualAfterRtdSample",
                     "stepTimerStart", "TIMER5_COMPA_vect", "setHeaterOutput", "updateHeaterOutput",
                     "heaterQuietForRtd", "readSettledRtdFaults", "doAbort", "recordRtdFault", "checkHeaterRunaway", "reply",
                     "feedStopReasonCode", "statusLine", "parseManualRate", "parseJogDuration",
                     "parseLeaseToken", "manualTemperatureStopReason", "startManualFeed",
                     "keepManualFeed", "handleCommand", "loop")
        program = FAKE_HARDWARE + "\n" + constants + "\n" + state + "\n"
        program += "\n\n".join(function(source, name) for name in functions) + CASES
        cls.temporary = tempfile.TemporaryDirectory(prefix="extruder_thermal_")
        directory = Path(cls.temporary.name)
        harness = directory / "thermal.cpp"
        harness.write_text(program)
        cls.binary = directory / "thermal"
        result = subprocess.run([compiler, "-std=c++11", "-Wall", "-Wextra", str(harness), "-o", str(cls.binary)],
                                capture_output=True, text=True)
        if result.returncode:
            raise AssertionError(result.stderr)

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()

    def test_actual_sketch_thermal_behaviors(self):
        for case in ("single_noise", "settled_diagnostic_sequence", "conversion_fault_short_circuit",
                     "diagnostic_fault_bits_preserved",
                     "manual_diagnostic_fault", "diagnostic_timestamp", "consecutive_faults", "rolling_faults", "window_expires",
                     "freshness", "valid_recovery", "reset_latch", "runaway",
                     "runaway_rise_and_reset", "heater_window", "quiet_no_deadlock", "clock_wrap", "loop_guard",
                     "feed_skips_wiring_diagnostic", "feed_conversion_fault_still_pauses",
                     "feed_open_sensor_aborts", "jog_skips_wiring_diagnostic",
                     "enabled_driver_skips_wiring_diagnostic", "idle_runs_wiring_diagnostic"):
            with self.subTest(case=case):
                result = subprocess.run([str(self.binary), case], capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
