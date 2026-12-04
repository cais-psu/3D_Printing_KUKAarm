#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <sstream>
#include <iomanip>

class Print;
class Printable {
 public:
  virtual ~Printable() {}
  virtual size_t printTo(Print &out) const = 0;
};

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t value) = 0;
  size_t write(const uint8_t *data, size_t length) {
    size_t written = 0;
    for (size_t index = 0; index < length; ++index) written += write(data[index]);
    return written;
  }
  size_t print(const char *value) {
    return write(reinterpret_cast<const uint8_t *>(value), strlen(value));
  }
  size_t print(char value) { return write(value); }
  size_t print(const Printable &value) { return value.printTo(*this); }
  size_t print(unsigned char value, int base = 10) { return number(value, base); }
  size_t print(int value, int base = 10) { return signedNumber(value, base); }
  size_t print(unsigned int value, int base = 10) { return number(value, base); }
  size_t print(long value, int base = 10) { return signedNumber(value, base); }
  size_t print(unsigned long value, int base = 10) { return number(value, base); }
  size_t print(double value, int digits = 2) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(digits) << value;
    return print(stream.str().c_str());
  }
  size_t println() { return print("\r\n"); }
  template <typename T> size_t println(const T &value) {
    return print(value) + println();
  }
 private:
  size_t number(unsigned long value, int base) {
    std::ostringstream stream;
    if (base == 16) stream << std::hex << std::uppercase;
    stream << value;
    return print(stream.str().c_str());
  }
  size_t signedNumber(long value, int base) {
    if (value < 0 && base == 10) return print('-') + number(-value, base);
    return number(value, base);
  }
};
