#pragma once

#include <Arduino.h>

namespace KukaThermal {

class HeaterLease {
 public:
  explicit HeaterLease(uint32_t durationMs = 8000)
      : duration_(durationMs), renewedAt_(0), active_(false) {}
  void renew() { renewedAt_ = millis(); active_ = true; }
  bool expire() {
    if (!active_ || static_cast<uint32_t>(millis() - renewedAt_) < duration_)
      return false;
    active_ = false;
    return true;
  }
  bool active() const { return active_; }
  void cancel() { active_ = false; }

 private:
  uint32_t duration_;
  uint32_t renewedAt_;
  bool active_;
};

}  // namespace KukaThermal
