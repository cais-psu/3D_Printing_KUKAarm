#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include <Print.h>

namespace KukaThermal {

// All bus operations return. A failed transaction never spins indefinitely.
class RegisterIO {
 public:
  virtual ~RegisterIO() {}
  virtual void begin() = 0;
  virtual bool read(uint16_t address, uint8_t *data, uint16_t length) = 0;
  virtual bool write(uint16_t address, const uint8_t *data, uint16_t length) = 0;
};

RegisterIO &hardwareW5100();

class CooperativeEthernet {
 public:
  typedef bool (*CommandHandler)(char *command, Print &reply);
  CooperativeEthernet();
  explicit CooperativeEthernet(RegisterIO &io);
  bool begin(const uint8_t mac[6], const IPAddress &ip, uint16_t port = 8888);
  void poll(CommandHandler handler);
  bool retryIfIdle(bool idle);
  bool ready() const { return ready_; }
  void status(Print &out);

 private:
  enum Phase : uint8_t {
    CLOSED, OPEN_WAIT, LISTEN_WAIT, LISTENING, RECEIVING,
    RECV_WAIT, REPLY_WAIT_SPACE, SEND_WAIT, SEND_COMPLETE,
    DISCONNECT_WAIT, CLOSE_WAIT
  };
  struct Socket {
    Phase phase;
    uint32_t phaseStarted;
    uint32_t connectedAt;
    uint16_t receivePointer;
    uint16_t replyLength;
    uint8_t commandLength;
    bool overflow;
    bool commandIssued;
    char command[32];
    uint8_t reply[256];
  };
  RegisterIO &io_;
  uint8_t mac_[6];
  IPAddress ip_;
  uint16_t port_;
  bool configured_;
  bool chipDetected_;
  bool ready_;
  uint32_t lastAttempt_;
  uint32_t lastHealthCheck_;
  uint16_t idleRetries_;
  uint8_t badHealthChecks_;
  Socket sockets_[4];

  bool initialize();
  void printAttempt(uint8_t attempt);
  bool configurationMatches();
  bool read8(uint16_t address, uint8_t &value);
  bool write8(uint16_t address, uint8_t value);
  bool read16(uint16_t address, uint16_t &value);
  bool readCounter(uint16_t address, uint16_t &value);
  bool write16(uint16_t address, uint16_t value);
  bool readReceive(uint8_t socket, uint16_t pointer, uint8_t *data, uint16_t length);
  bool writeTransmit(uint8_t socket, uint16_t pointer, const uint8_t *data, uint16_t length);
  bool command(uint8_t socket, uint8_t value, Phase waiting);
  void close(uint8_t socket);
  void closeAt(uint8_t socket, uint8_t site, uint8_t state);
  uint16_t closes_[10] = {};
  uint8_t lastCloseSite_ = 0;
  uint8_t lastCloseState_ = 0;
  uint8_t lastClosePhase_ = 0;
  uint32_t lastCloseMs_ = 0;
  void fail();
  void pollSocket(uint8_t index, CommandHandler handler);
};

}  // namespace KukaThermal
