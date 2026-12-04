#pragma once
#include "Print.h"

class IPAddress : public Printable {
 public:
  IPAddress() : bytes_{0, 0, 0, 0} {}
  IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : bytes_{a, b, c, d} {}
  explicit IPAddress(const uint8_t *bytes) { memcpy(bytes_, bytes, sizeof(bytes_)); }
  uint8_t operator[](int index) const { return bytes_[index]; }
  bool operator==(const IPAddress &other) const { return !memcmp(bytes_, other.bytes_, 4); }
  size_t printTo(Print &out) const override {
    size_t length = 0;
    for (int index = 0; index < 4; ++index) {
      if (index) length += out.print('.');
      length += out.print(bytes_[index]);
    }
    return length;
  }
 private:
  uint8_t bytes_[4];
};
