#pragma once
#include <KukaThermal.h>
#include <assert.h>
#include <array>
#include <string>
#include <vector>

class FakeW5100 : public KukaThermal::RegisterIO {
 public:
  std::array<uint8_t, 32768> memory{};
  std::array<uint16_t, 4> acknowledgedRx{};
  std::array<uint16_t, 4> receivedWrite{};
  std::array<uint16_t, 4> sentRead{};
  std::array<std::string, 4> replies;
  bool busyCommand = false;
  bool stallSend = false;
  bool stallDisconnect = false;
  bool failReads = false;
  bool chipPresent = true;
  bool fastHandshake = false;
  bool fastOpen = false;
  unsigned operations = 0;
  unsigned resetCount = 0;
  static uint16_t base(uint8_t socket) { return 0x0400 + socket * 0x100; }
  void begin() override { fakeMillis += 500; }
  uint16_t word(uint16_t address) const {
    return (static_cast<uint16_t>(memory[address]) << 8) | memory[address + 1];
  }
  void word(uint16_t address, uint16_t value) {
    memory[address] = value >> 8; memory[address + 1] = value;
  }
  bool read(uint16_t address, uint8_t *data, uint16_t length) override {
    ++operations;
    assert(address + length <= memory.size());
    if (failReads) return false;
    if (!chipPresent) { memset(data, 0xff, length); return true; }
    memcpy(data, memory.data() + address, length);
    return true;
  }
  bool write(uint16_t address, const uint8_t *data, uint16_t length) override {
    ++operations;
    assert(address + length <= memory.size());
    if (!chipPresent) return true;
    if (address == 0 && length == 1 && data[0] == 0x80) {
      ++resetCount;
      memory.fill(0);
      for (uint8_t socket = 0; socket < 4; ++socket) {
        word(base(socket) + 0x20, 2048);
        acknowledgedRx[socket] = receivedWrite[socket] = sentRead[socket] = 0;
      }
      return true;
    }
    if (address >= 0x0400 && address < 0x0800 && length == 1) {
      const uint8_t socket = (address - 0x0400) / 0x0100;
      const uint8_t offset = address & 0xff;
      if (offset == 2) { memory[address] &= ~data[0]; return true; }
      if (offset == 1) {
        memory[address] = data[0];
        if (busyCommand) return true;
        memory[address] = 0;
        switch (data[0]) {
          case 0x01:
            memory[base(socket) + 3] = fastOpen ? 0x17 : 0x13;
            if (fastOpen) append(socket, "STATUS\n");
            break;
          case 0x02:
            memory[base(socket) + 3] = fastHandshake ? 0x17 : 0x14;
            if (fastHandshake) append(socket, "STATUS\n");
            break;
          case 0x10:
            memory[base(socket) + 3] = 0;
            word(base(socket) + 0x26, 0);
            break;
          case 0x40: {
            const uint16_t pointer = word(base(socket) + 0x28);
            const uint16_t consumed = pointer - acknowledgedRx[socket];
            const uint16_t available = word(base(socket) + 0x26);
            assert(consumed <= available);
            word(base(socket) + 0x26, available - consumed);
            acknowledgedRx[socket] = pointer;
            break;
          }
          case 0x20:
            if (!stallSend) {
              const uint16_t end = word(base(socket) + 0x24);
              for (uint16_t pointer = sentRead[socket]; pointer != end; ++pointer)
                replies[socket].push_back(memory[0x4000 + socket * 0x0800 + (pointer & 0x07ff)]);
              sentRead[socket] = end;
              memory[base(socket) + 2] |= 0x10;
            }
            break;
          case 0x08: memory[base(socket) + 3] = stallDisconnect ? 0x18 : 0; break;
        }
        return true;
      }
    }
    memcpy(memory.data() + address, data, length);
    return true;
  }
  void append(uint8_t socket, const std::string &payload) {
    for (uint8_t value : payload) {
      memory[0x6000 + socket * 0x0800 + (receivedWrite[socket] & 0x07ff)] = value;
      ++receivedWrite[socket];
    }
    word(base(socket) + 0x26, word(base(socket) + 0x26) + payload.size());
  }
  void connect(uint8_t socket, const std::string &payload) {
    assert(memory[base(socket) + 3] == 0x14);
    memory[base(socket) + 3] = 0x17;
    append(socket, payload);
  }
};
