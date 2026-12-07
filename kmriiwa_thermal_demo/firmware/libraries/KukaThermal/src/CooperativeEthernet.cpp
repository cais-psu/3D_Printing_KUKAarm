#include "CooperativeEthernet.h"

#include <string.h>

namespace KukaThermal {
namespace {
const uint16_t kMode = 0x0000;
const uint16_t kGateway = 0x0001;
const uint16_t kSubnet = 0x0005;
const uint16_t kMac = 0x0009;
const uint16_t kIp = 0x000f;
const uint16_t kRetryTime = 0x0017;
const uint16_t kRetryCount = 0x0019;
const uint16_t kRxMemory = 0x001a;
const uint16_t kTxMemory = 0x001b;
const uint16_t kSocketMode = 0x0000;
const uint16_t kCommand = 0x0001;
const uint16_t kInterrupt = 0x0002;
const uint16_t kStatus = 0x0003;
const uint16_t kPort = 0x0004;
const uint16_t kTxFree = 0x0020;
const uint16_t kTxWrite = 0x0024;
const uint16_t kRxAvailable = 0x0026;
const uint16_t kRxRead = 0x0028;
const uint8_t kOpen = 0x01;
const uint8_t kListen = 0x02;
const uint8_t kDisconnect = 0x08;
const uint8_t kClose = 0x10;
const uint8_t kSend = 0x20;
const uint8_t kReceive = 0x40;
const uint8_t kClosed = 0x00;
const uint8_t kInit = 0x13;
const uint8_t kListening = 0x14;
const uint8_t kSynReceived = 0x16;
// Sn_SR 0x11 (SOCK_ARP): the W5100 is resolving the peer's MAC while it
// accepts or answers a connection. It is transient, like SYN_RECV. Closing
// on it sent a TCP reset to about 2-4 % of new connections (ECONNRESET at
// the client, measured 2026-12-07 with per-site close counters).
const uint8_t kArp = 0x11;
const uint8_t kEstablished = 0x17;
const uint8_t kPeerClosed = 0x1c;
const uint8_t kSendOk = 0x10;
const uint8_t kSendTimeout = 0x08;
const uint32_t kCommandWaitMs = 20;
const uint32_t kPeerDeadlineMs = 500;

uint16_t socketBase(uint8_t index) { return 0x0400 + index * 0x0100; }

class ReplyBuffer : public Print {
 public:
  ReplyBuffer(uint8_t *data, uint16_t capacity)
      : data_(data), capacity_(capacity), length_(0), overflow_(false) {}
  size_t write(uint8_t value) override {
    if (length_ >= capacity_) {
      overflow_ = true;
      return 0;
    }
    data_[length_++] = value;
    return 1;
  }
  uint16_t length() const { return length_; }
  bool overflow() const { return overflow_; }
 private:
  uint8_t *data_;
  uint16_t capacity_;
  uint16_t length_;
  bool overflow_;
};
}  // namespace

CooperativeEthernet::CooperativeEthernet() : CooperativeEthernet(hardwareW5100()) {}

CooperativeEthernet::CooperativeEthernet(RegisterIO &io)
    : io_(io), port_(8888), configured_(false), chipDetected_(false), ready_(false),
      lastAttempt_(0), lastHealthCheck_(0), idleRetries_(0), badHealthChecks_(0) {
  memset(mac_, 0, sizeof(mac_));
  memset(sockets_, 0, sizeof(sockets_));
}

bool CooperativeEthernet::read8(uint16_t address, uint8_t &value) {
  return io_.read(address, &value, 1);
}

bool CooperativeEthernet::write8(uint16_t address, uint8_t value) {
  return io_.write(address, &value, 1);
}

bool CooperativeEthernet::read16(uint16_t address, uint16_t &value) {
  uint8_t bytes[2];
  if (!io_.read(address, bytes, sizeof(bytes))) return false;
  value = (static_cast<uint16_t>(bytes[0]) << 8) | bytes[1];
  return true;
}

bool CooperativeEthernet::readCounter(uint16_t address, uint16_t &value) {
  // Receive/free-space counters can change between their two byte reads.
  // Defer work on a busy counter rather than waiting indefinitely for it.
  uint16_t previous;
  if (!read16(address, previous)) return false;
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    uint16_t current;
    if (!read16(address, current)) return false;
    if (current == previous) {
      value = current;
      return true;
    }
    previous = current;
  }
  value = 0;
  return true;
}

bool CooperativeEthernet::write16(uint16_t address, uint16_t value) {
  const uint8_t bytes[] = {static_cast<uint8_t>(value >> 8),
                           static_cast<uint8_t>(value)};
  return io_.write(address, bytes, sizeof(bytes));
}

bool CooperativeEthernet::begin(const uint8_t mac[6], const IPAddress &ip,
                                uint16_t port) {
  memcpy(mac_, mac, sizeof(mac_));
  ip_ = ip;
  port_ = port;
  configured_ = true;
  io_.begin();
  Serial.print(F("* SPI SS53=")); Serial.print(digitalRead(53));
  Serial.print(F(" ETH10=")); Serial.print(digitalRead(10));
  Serial.print(F(" SD4=")); Serial.print(digitalRead(4));
  Serial.print(F(" RTD9=")); Serial.println(digitalRead(9));
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    const bool initialized = initialize();
    printAttempt(attempt + 1);
    if (initialized) return true;
    if (attempt < 2) delay(100);
  }
  Serial.println(F("* Ethernet unavailable. Check shield ICSP/SPI and CS=10."));
  return false;
}

bool CooperativeEthernet::initialize() {
  lastAttempt_ = millis();
  ready_ = false;
  chipDetected_ = false;
  memset(sockets_, 0, sizeof(sockets_));
  // W5100 register protocol only. Other chips fail this bounded readback test.
  if (!write8(kMode, 0x80)) return false;
  bool resetComplete = false;
  for (uint8_t attempt = 0; attempt < 20; ++attempt) {
    uint8_t mode;
    if (!read8(kMode, mode)) return false;
    if (mode == 0) { resetComplete = true; break; }
    delay(1);
  }
  if (!resetComplete) return false;
  const uint8_t modes[] = {0x10, 0x12, 0x00};
  for (uint8_t mode : modes) {
    uint8_t actual;
    if (!write8(kMode, mode) || !read8(kMode, actual) || actual != mode)
      return false;
  }
  chipDetected_ = true;
  const uint8_t gateway[] = {ip_[0], ip_[1], ip_[2], 1};
  const uint8_t subnet[] = {255, 255, 255, 0};
  const uint8_t address[] = {ip_[0], ip_[1], ip_[2], ip_[3]};
  if (!io_.write(kGateway, gateway, sizeof(gateway)) ||
      !io_.write(kSubnet, subnet, sizeof(subnet)) ||
      !io_.write(kMac, mac_, sizeof(mac_)) ||
      !io_.write(kIp, address, sizeof(address)) ||
      !write8(kRxMemory, 0x55) || !write8(kTxMemory, 0x55) ||
      !write16(kRetryTime, 2000) || !write8(kRetryCount, 1) ||
      !configurationMatches()) return false;
  badHealthChecks_ = 0;
  lastHealthCheck_ = millis();
  ready_ = true;
  return true;
}

bool CooperativeEthernet::configurationMatches() {
  uint8_t address[4], actualMac[6];
  if (!io_.read(kIp, address, sizeof(address)) ||
      !io_.read(kMac, actualMac, sizeof(actualMac))) return false;
  for (uint8_t index = 0; index < sizeof(address); ++index)
    if (address[index] != ip_[index]) return false;
  return memcmp(actualMac, mac_, sizeof(mac_)) == 0;
}

bool CooperativeEthernet::retryIfIdle(bool idle) {
  if (!configured_ || ready_ || !idle ||
      static_cast<uint32_t>(millis() - lastAttempt_) < 10000UL) return false;
  if (idleRetries_ < 65535) ++idleRetries_;
  Serial.println(F("* Ethernet idle startup retry"));
  initialize();
  printAttempt(1);
  return true;
}

void CooperativeEthernet::printAttempt(uint8_t attempt) {
  Serial.print(F("* Ethernet attempt=")); Serial.print(attempt);
  Serial.print(F(" CS=10 CHIP="));
  Serial.print(chipDetected_ ? F("W5100") : F("not_detected"));
  Serial.print(F(" IP="));
  uint8_t address[4];
  if (io_.read(kIp, address, sizeof(address))) Serial.print(IPAddress(address));
  else Serial.print(F("unavailable"));
  Serial.print(F(" EXPECTED=")); Serial.print(ip_);
  Serial.println(F(" LINK=unknown"));
  if (ready_) {
    Serial.print(F("listening on ")); Serial.print(ip_);
    Serial.println(F(":8888"));
  }
}

void CooperativeEthernet::status(Print &out) {
  out.print(F("* NET UPTIME_MS=")); out.print(millis());
  out.print(F(" READY=")); out.print(ready_ ? 1 : 0);
  out.print(F(" IDLE_RETRIES=")); out.print(idleRetries_);
  out.print(F(" CACHED_CHIP="));
  out.print(chipDetected_ ? F("W5100") : F("not_detected"));
  out.print(F(" IP="));
  uint8_t address[4], actualMac[6];
  if (chipDetected_ && io_.read(kIp, address, sizeof(address)) &&
      io_.read(kMac, actualMac, sizeof(actualMac))) {
    out.print(IPAddress(address));
    out.print(F(" MAC="));
    for (uint8_t index = 0; index < sizeof(actualMac); ++index) {
      if (index) out.print(':');
      if (actualMac[index] < 16) out.print('0');
      out.print(actualMac[index], HEX);
    }
  } else out.print(F("unavailable MAC=unavailable"));
  out.print(F(" EXPECTED=")); out.print(ip_);
  out.print(F(" CLOSES="));
  for (uint8_t site = 1; site < sizeof(closes_) / sizeof(closes_[0]); ++site) {
    if (site > 1) out.print(',');
    out.print(closes_[site]);
  }
  out.print(F(" LAST_CLOSE=")); out.print(lastCloseSite_);
  out.print(F("/0x")); out.print(lastCloseState_, HEX);
  out.print(F("/")); out.print(lastClosePhase_);
  out.print(F("@")); out.println(lastCloseMs_);
}

bool CooperativeEthernet::command(uint8_t index, uint8_t value, Phase waiting) {
  if (!write8(socketBase(index) + kCommand, value)) { fail(); return false; }
  sockets_[index].phase = waiting;
  sockets_[index].phaseStarted = millis();
  return true;
}

void CooperativeEthernet::close(uint8_t index) {
  command(index, kClose, CLOSE_WAIT);
}

void CooperativeEthernet::closeAt(uint8_t index, uint8_t site, uint8_t state) {
  if (site < sizeof(closes_) / sizeof(closes_[0]) && closes_[site] < 65535) ++closes_[site];
  lastCloseSite_ = site;
  lastCloseState_ = state;
  lastClosePhase_ = static_cast<uint8_t>(sockets_[index].phase);
  lastCloseMs_ = millis();
  close(index);
}

void CooperativeEthernet::fail() {
  ready_ = false;
  lastAttempt_ = millis();
  memset(sockets_, 0, sizeof(sockets_));
}

bool CooperativeEthernet::readReceive(uint8_t index, uint16_t pointer,
                                     uint8_t *data, uint16_t length) {
  const uint16_t offset = pointer & 0x07ff;
  const uint16_t first = length < 2048 - offset ? length : 2048 - offset;
  const uint16_t base = 0x6000 + index * 0x0800;
  return io_.read(base + offset, data, first) &&
         (first == length || io_.read(base, data + first, length - first));
}

bool CooperativeEthernet::writeTransmit(uint8_t index, uint16_t pointer,
                                       const uint8_t *data, uint16_t length) {
  const uint16_t offset = pointer & 0x07ff;
  const uint16_t first = length < 2048 - offset ? length : 2048 - offset;
  const uint16_t base = 0x4000 + index * 0x0800;
  return io_.write(base + offset, data, first) &&
         (first == length || io_.write(base, data + first, length - first));
}

void CooperativeEthernet::poll(CommandHandler handler) {
  if (!ready_) return;
  if (static_cast<uint32_t>(millis() - lastHealthCheck_) >= 2000UL) {
    lastHealthCheck_ = millis();
    if (configurationMatches()) badHealthChecks_ = 0;
    else if (++badHealthChecks_ >= 3) { fail(); return; }
  }
  for (uint8_t index = 0; index < 4 && ready_; ++index)
    pollSocket(index, handler);
}

void CooperativeEthernet::pollSocket(uint8_t index, CommandHandler handler) {
  Socket &socket = sockets_[index];
  const uint16_t base = socketBase(index);
  const uint32_t now = millis();
  uint8_t state, pending;
  if (!read8(base + kStatus, state)) { fail(); return; }

  switch (socket.phase) {
    case CLOSED:
      if (state != kClosed) { closeAt(index, 1, state); return; }
      if (!write8(base + kSocketMode, 0x01) || !write16(base + kPort, port_) ||
          !write8(base + kInterrupt, 0xff)) { fail(); return; }
      command(index, kOpen, OPEN_WAIT);
      return;
    case OPEN_WAIT:
    case LISTEN_WAIT:
    case RECV_WAIT:
    case SEND_WAIT:
    case CLOSE_WAIT:
      if (!read8(base + kCommand, pending)) { fail(); return; }
      if (pending) {
        if (static_cast<uint32_t>(now - socket.phaseStarted) >= kCommandWaitMs)
          fail();
        return;
      }
      // Sn_CR clearing acknowledges the command, not its completion. The
      // socket may have advanced while reading Sn_CR, so never make a close
      // decision using the earlier Sn_SR snapshot.
      if (!read8(base + kStatus, state)) { fail(); return; }
      if (socket.phase == OPEN_WAIT) {
        if (state == kInit) command(index, kListen, LISTEN_WAIT);
        else if (state == kListening || state == kSynReceived || state == kArp ||
                 state == kEstablished || state == kPeerClosed) {
          socket.phase = LISTENING;
          socket.connectedAt = 0;
        } else if (static_cast<uint32_t>(now - socket.phaseStarted) >= kCommandWaitMs)
          closeAt(index, 2, state);
      } else if (socket.phase == LISTEN_WAIT) {
        if (state == kListening || state == kSynReceived || state == kArp ||
            state == kEstablished || state == kPeerClosed) {
          socket.phase = LISTENING;
          socket.connectedAt = 0;
        } else if (static_cast<uint32_t>(now - socket.phaseStarted) >= kCommandWaitMs)
          closeAt(index, 3, state);
      } else if (socket.phase == RECV_WAIT) {
        socket.phase = socket.commandIssued ? REPLY_WAIT_SPACE : RECEIVING;
        socket.phaseStarted = now;
      } else if (socket.phase == SEND_WAIT) {
        socket.phase = SEND_COMPLETE;
        socket.phaseStarted = now;
      } else {
        if (state == kClosed) socket.phase = CLOSED;
        else if (static_cast<uint32_t>(now - socket.phaseStarted) >= kCommandWaitMs)
          fail();
      }
      return;
    case LISTENING:
      if (state == kListening) { socket.connectedAt = 0; return; }
      if (state == kClosed) { socket.phase = CLOSED; return; }
      if (state != kEstablished && state != kPeerClosed) {
        if (!socket.connectedAt) socket.connectedAt = now;
        // Wait out any other state until the peer deadline instead of closing
        // at once. On the nozzle board (MAX31865 sharing the SPI bus) Sn_SR of
        // a LISTEN socket occasionally reads back with a flipped bit (0x10,
        // 0x15), and closing on that sends a reset to a healthy connection.
        if (static_cast<uint32_t>(now - socket.connectedAt) >= kPeerDeadlineMs)
          closeAt(index, 4, state);
        return;
      }
      socket.connectedAt = now;
      socket.commandLength = 0;
      socket.overflow = false;
      socket.commandIssued = false;
      socket.replyLength = 0;
      if (!read16(base + kRxRead, socket.receivePointer)) { fail(); return; }
      socket.phase = RECEIVING;
      return;
    case RECEIVING: {
      if (static_cast<uint32_t>(now - socket.connectedAt) >= kPeerDeadlineMs) {
        closeAt(index, 5, state); return;
      }
      uint16_t available;
      if (!readCounter(base + kRxAvailable, available)) { fail(); return; }
      if (!available) {
        if (state != kEstablished && state != kArp) closeAt(index, 6, state);
        return;
      }
      const uint16_t count = available < 16 ? available : 16;
      uint8_t bytes[16];
      if (!readReceive(index, socket.receivePointer, bytes, count)) { fail(); return; }
      uint16_t consumed = 0;
      for (; consumed < count; ++consumed) {
        const uint8_t value = bytes[consumed];
        if (value == '\n' || value == '\r') {
          socket.command[socket.commandLength] = '\0';
          ReplyBuffer reply(socket.reply, sizeof(socket.reply));
          if (socket.overflow || !socket.commandLength)
            reply.println(F("ERR invalid or overlong command"));
          else handler(socket.command, reply);
          socket.replyLength = reply.length();
          if (reply.overflow() || socket.replyLength == 0) {
            const char error[] = "ERR reply unavailable\r\n";
            memcpy(socket.reply, error, sizeof(error) - 1);
            socket.replyLength = sizeof(error) - 1;
          }
          socket.commandIssued = true;
          ++consumed;
          break;
        }
        if (value < 32 || value > 126 ||
            socket.commandLength >= sizeof(socket.command) - 1) socket.overflow = true;
        else if (!socket.overflow) socket.command[socket.commandLength++] = value;
      }
      socket.receivePointer += consumed;
      if (!write16(base + kRxRead, socket.receivePointer)) { fail(); return; }
      command(index, kReceive, RECV_WAIT);
      return;
    }
    case REPLY_WAIT_SPACE: {
      if (static_cast<uint32_t>(now - socket.phaseStarted) >= kPeerDeadlineMs) {
        closeAt(index, 7, state); return;
      }
      uint16_t free, pointer;
      if (!readCounter(base + kTxFree, free)) { fail(); return; }
      if (free < socket.replyLength) return;
      if (!read16(base + kTxWrite, pointer) ||
          !writeTransmit(index, pointer, socket.reply, socket.replyLength) ||
          !write16(base + kTxWrite, pointer + socket.replyLength) ||
          !write8(base + kInterrupt, kSendOk | kSendTimeout)) { fail(); return; }
      command(index, kSend, SEND_WAIT);
      return;
    }
    case SEND_COMPLETE: {
      uint8_t interrupts;
      if (!read8(base + kInterrupt, interrupts)) { fail(); return; }
      if (interrupts & kSendOk) {
        if (!write8(base + kInterrupt, kSendOk)) { fail(); return; }
        command(index, kDisconnect, DISCONNECT_WAIT);
      } else if ((interrupts & kSendTimeout) ||
                 static_cast<uint32_t>(now - socket.phaseStarted) >= kPeerDeadlineMs)
        closeAt(index, 8, state);
      return;
    }
    case DISCONNECT_WAIT:
      if (!read8(base + kCommand, pending)) { fail(); return; }
      if (!pending && state == kClosed) socket.phase = CLOSED;
      else if (static_cast<uint32_t>(now - socket.phaseStarted) >= 100)
        closeAt(index, 9, state);
      return;
  }
}

}  // namespace KukaThermal
