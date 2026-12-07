#include "CooperativeEthernet.h"

#if defined(__AVR__)
#include <SPI.h>
#include <avr/io.h>
#endif

namespace KukaThermal {
namespace {
class W5100IO : public RegisterIO {
 public:
  void begin() override {
    const uint8_t chipSelects[] = {4, 9, 10, 53};
    for (uint8_t pin : chipSelects) {
      digitalWrite(pin, HIGH);
      pinMode(pin, OUTPUT);
    }
    // Let the shield's reset supervisor finish before the first SPI access.
    delay(500);
#if defined(__AVR__)
    SPI.begin();
#endif
  }

  bool read(uint16_t address, uint8_t *data, uint16_t length) override {
    return transfer(false, address, data, nullptr, length);
  }

  bool write(uint16_t address, const uint8_t *data, uint16_t length) override {
    return transfer(true, address, nullptr, data, length);
  }

 private:
#if defined(__AVR__)
  bool transferByte(uint8_t output, uint8_t &input) {
    SPDR = output;
    const uint32_t started = micros();
    while (!(SPSR & _BV(SPIF))) {
      if (static_cast<uint32_t>(micros() - started) >= 64) return false;
    }
    input = SPDR;
    return true;
  }
#endif

  bool transfer(bool writing, uint16_t address, uint8_t *input,
                const uint8_t *output, uint16_t length) {
#if defined(__AVR__)
    // SPI.transfer() itself waits forever for SPIF. The AVR byte primitive
    // above is bounded as well as the higher-level W5100 socket commands.
    // 4 MHz rather than 8 MHz: the shared bus has long jumper wires to the
    // MAX31865 on the nozzle board, and 8 MHz produced occasional bit errors.
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE0));
    bool success = true;
    for (uint16_t index = 0; index < length; ++index) {
      digitalWrite(10, LOW);
      uint8_t received;
      success = transferByte(writing ? 0xf0 : 0x0f, received) &&
                transferByte(static_cast<uint8_t>(address >> 8), received) &&
                transferByte(static_cast<uint8_t>(address), received) &&
                transferByte(writing ? output[index] : 0, received);
      digitalWrite(10, HIGH);
      if (!success) break;
      if (!writing) input[index] = received;
      ++address;
    }
    SPI.endTransaction();
    return success;
#else
    (void)writing; (void)address; (void)input; (void)output; (void)length;
    return false;
#endif
  }
};
W5100IO instance;
}  // namespace

RegisterIO &hardwareW5100() { return instance; }

}  // namespace KukaThermal
