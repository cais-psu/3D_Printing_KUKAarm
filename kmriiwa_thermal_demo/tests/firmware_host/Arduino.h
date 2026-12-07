#pragma once
#include "Print.h"
#include "IPAddress.h"
#include <stdint.h>
#include <math.h>
#include <string>
#include <deque>

typedef uint8_t byte;
#define F(text) text
#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define A0 54
#define HEX 16

extern uint32_t fakeMillis;
extern int fakePins[70];
extern int fakeAdc;
inline uint32_t millis() { return fakeMillis; }
inline uint32_t micros() { return fakeMillis * 1000; }
inline void delay(unsigned long duration) { fakeMillis += duration; }
inline void delayMicroseconds(unsigned int) {}
inline void digitalWrite(uint8_t pin, uint8_t value) { fakePins[pin] = value; }
inline int digitalRead(uint8_t pin) { return fakePins[pin]; }
inline void pinMode(uint8_t, uint8_t) {}
inline int analogRead(uint8_t) { return fakeAdc; }

class HostSerial : public Print {
 public:
  std::string output;
  std::deque<uint8_t> input;
  void begin(unsigned long) {}
  size_t write(uint8_t value) override { output.push_back(value); return 1; }
  int available() { return input.size(); }
  int read() {
    if (input.empty()) return -1;
    int value = input.front(); input.pop_front(); return value;
  }
  void append(const std::string &text) {
    for (uint8_t value : text) input.push_back(value);
  }
};
extern HostSerial Serial;
