#include "Arduino.h"
#include "FakeW5100.h"
#include <iostream>
#include <stdexcept>

uint32_t fakeMillis = 0;
int fakePins[70] = {};
int fakeAdc = 978;
HostSerial Serial;

#include "../../firmware/bed_node/bed_node.ino"

namespace {
unsigned callbacks = 0;
std::string lastCommand;
bool longReply = false;
unsigned checks = 0;

void expect(bool condition, const char *description) {
  ++checks;
  if (!condition) throw std::runtime_error(description);
}

bool commandReply(char *command, Print &reply) {
  ++callbacks;
  lastCommand = command;
  if (longReply) {
    for (int index = 0; index < 60; ++index) reply.print('R');
    reply.println();
  } else reply.println(F("OK"));
  return true;
}

void drive(KukaThermal::CooperativeEthernet &network, FakeW5100 &device,
           unsigned iterations, unsigned interval = 1) {
  for (unsigned index = 0; index < iterations; ++index) {
    const unsigned before = device.operations;
    network.poll(commandReply);
    expect(device.operations - before < 160, "A network poll must have a finite register budget");
    fakeMillis += interval;
  }
}

void start(KukaThermal::CooperativeEthernet &network, FakeW5100 &device) {
  callbacks = 0;
  lastCommand.clear();
  longReply = false;
  expect(network.begin(MAC, IP, 8888), "Known W5100 must initialize");
  drive(network, device, 5);
}

void networkRegressions() {
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    for (uint8_t socket = 0; socket < 4; ++socket) device.connect(socket, "");
    drive(network, device, 2);
    fakeMillis += 501;
    drive(network, device, 12);
    expect(callbacks == 0, "Silent peers must never dispatch a command");
    for (uint8_t socket = 0; socket < 4; ++socket)
      expect(device.memory[FakeW5100::base(socket) + 3] == 0x14,
             "All four silent sockets must return to LISTEN");
    device.connect(0, "STATUS\n");
    drive(network, device, 15);
    expect(callbacks == 1 && device.replies[0] == "OK\r\n",
           "A reclaimed socket must serve a new command");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.connect(0, "SET 40");
    drive(network, device, 8);
    fakeMillis += 501;
    drive(network, device, 12);
    expect(callbacks == 0, "An unterminated command must expire without dispatch");
    expect(device.memory[FakeW5100::base(0) + 3] == 0x14,
           "An unterminated peer must release its socket");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.connect(0, std::string(80, 'X') + "\n");
    drive(network, device, 30);
    expect(callbacks == 0, "An overflow frame must not renew any command lease");
    expect(device.replies[0].find("ERR invalid or overlong command") == 0,
           "Overflow must return a bounded error reply");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.connect(0, "S");
    drive(network, device, 4);
    for (uint8_t fragment = 0; fragment < 4; ++fragment) {
      fakeMillis += 100;
      device.append(0, "X");
      drive(network, device, 4);
    }
    fakeMillis += 101;
    drive(network, device, 12);
    expect(callbacks == 0 && device.memory[FakeW5100::base(0) + 3] == 0x14,
           "Dribbling bytes must not extend the absolute command deadline");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.connect(0, std::string("STATUS\0\n", 8));
    drive(network, device, 20);
    expect(callbacks == 0, "A NUL frame must not reach the command handler");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.connect(0, "STATUS\nSET 80\n");
    drive(network, device, 25);
    expect(callbacks == 1 && lastCommand == "STATUS",
           "One connection must execute exactly its first complete command");
    expect(device.replies[0] == "OK\r\n", "The complete reply must be sent before close");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.stallSend = true;
    device.connect(0, "STATUS\n");
    drive(network, device, 12);
    fakeMillis += 501;
    drive(network, device, 12);
    expect(callbacks == 1 && network.ready(), "A send timeout must leave the loop and listener usable");
    expect(device.memory[FakeW5100::base(0) + 3] == 0x14,
           "A stalled SEND must reclaim the socket");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.word(FakeW5100::base(0) + 0x20, 0);
    device.connect(0, "STATUS\n");
    drive(network, device, 8);
    fakeMillis += 501;
    drive(network, device, 12);
    expect(callbacks == 1 && network.ready(), "A peer with no TX space must time out cooperatively");
    expect(device.memory[FakeW5100::base(0) + 3] == 0x14,
           "TX-space starvation must reclaim the socket");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    expect(network.begin(MAC, IP), "Command-busy fixture must initialize");
    device.busyCommand = true;
    drive(network, device, 1);
    fakeMillis += 21;
    drive(network, device, 1);
    expect(!network.ready(), "A stuck SnCR must return control instead of spinning");
    const unsigned resets = device.resetCount;
    fakeMillis += 10001;
    expect(!network.retryIfIdle(false) && device.resetCount == resets,
           "Network recovery must not reset an active controller");
    device.busyCommand = false;
    expect(network.retryIfIdle(true) && network.ready(), "Idle recovery must reprobe and restore configuration");
  }
  {
    FakeW5100 device;
    device.fastHandshake = true;
    KukaThermal::CooperativeEthernet network(device);
    callbacks = 0;
    expect(network.begin(MAC, IP), "Fast-peer fixture must initialize");
    drive(network, device, 12);
    expect(callbacks == 4, "Peers established before LISTEN_WAIT polling must still execute");
  }
  {
    FakeW5100 device;
    device.fastOpen = true;
    KukaThermal::CooperativeEthernet network(device);
    callbacks = 0;
    expect(network.begin(MAC, IP), "Fast OPEN fixture must initialize");
    drive(network, device, 12);
    expect(callbacks == 4, "OPEN_WAIT must tolerate an already advanced socket state");
    HostSerial status;
    network.status(status);
    expect(status.output.find(" CACHED_CHIP=W5100 IP=192.168.1.11 MAC=DE:AD:BE:EF:BE:11 EXPECTED=192.168.1.11") != std::string::npos,
           "NETSTATUS must preserve its existing field names and ordering");
  }
  {
    FakeW5100 device;
    KukaThermal::CooperativeEthernet network(device);
    start(network, device);
    device.word(FakeW5100::base(0) + 0x28, 2044);
    device.acknowledgedRx[0] = device.receivedWrite[0] = 2044;
    device.word(FakeW5100::base(0) + 0x24, 2040);
    device.sentRead[0] = 2040;
    longReply = true;
    device.connect(0, "STATUS\n");
    drive(network, device, 20);
    expect(callbacks == 1 && lastCommand == "STATUS", "RX ring wrap must preserve the command");
    expect(device.replies[0] == std::string(60, 'R') + "\r\n",
           "TX ring wrap must preserve the entire reply");
  }
  {
    FakeW5100 device;
    device.chipPresent = false;
    KukaThermal::CooperativeEthernet network(device);
    expect(!network.begin(MAC, IP), "A non-W5100 or absent chip must be refused");
    fakeMillis += 10001;
    expect(!network.retryIfIdle(false), "A failed startup must not retry while active");
    device.chipPresent = true;
    expect(network.retryIfIdle(true) && network.ready(),
           "A later idle retry must perform a fresh chip and IP/MAC check");
  }
}

bool bedCommand(const std::string &text, std::string *response = nullptr) {
  std::vector<char> line(text.begin(), text.end());
  line.push_back(0);
  HostSerial capture;
  const bool accepted = handleCommand(line.data(), capture);
  if (response) *response = capture.output;
  return accepted;
}

void advanceBed(unsigned duration) {
  for (unsigned elapsed = 0; elapsed < duration; ++elapsed) {
    ++fakeMillis;
    KukaThermal::testLoopGuardTick();
    if (elapsed % 100 == 99) loop();
  }
}

void bedRegressions() {
  {
    fakeMillis = 0xfffffff0UL;
    KukaThermal::HeaterLease lease(8000);
    lease.renew();
    fakeMillis += 8001;
    expect(lease.expire() && !lease.active(), "The heater lease must expire across millis wrap");
  }
  fakeMillis = 0;
  fakeAdc = 978;
  setup();
  expect(bedCommand("SET 60"), "A valid bed SET must be accepted");
  advanceBed(7900);
  expect(target == 60 && !aborted, "An active lease must retain its target before eight seconds");
  advanceBed(200);
  expect(target == 0 && duty == 0 && fakePins[PIN_SSR] == LOW &&
         std::string(stopReason) == "lease", "Eight seconds without a valid command must switch heat off");
  std::string response;
  expect(bedCommand("STATUS", &response), "STATUS must renew communication");
  expect(target == 0 && response.find("LEASE=1 STOP_REASON=lease") != std::string::npos,
         "A late STATUS must preserve the lease stop reason and zero target");
  expect(bedCommand("SET 60") && std::string(stopReason) == "none",
         "An explicit new SET must permit heating after lease expiry");
  advanceBed(4000);
  for (const char *invalid : {"SET NAN", "SET INF", "SET 60junk", "SET", "OFFjunk", "RESETjunk"})
    expect(!bedCommand(invalid), "Malformed commands must not renew the lease");
  advanceBed(4100);
  expect(target == 0 && std::string(stopReason) == "lease",
         "Rejected commands must not extend the heater lease");

  expect(bedCommand("SET 60"), "Serial-framing lease fixture must start");
  Serial.append("SET 90");
  readSerialCommands();
  advanceBed(600);
  Serial.append("\n");
  readSerialCommands();
  expect(target == 60, "A serial partial frame older than 500 ms must be discarded");
  Serial.append(std::string(80, 'X') + "\n");
  for (int index = 0; index < 4; ++index) readSerialCommands();
  advanceBed(7500);
  expect(target == 0, "Serial partial and overflow frames must not renew heating");

  fakeAdc = 0;
  advanceBed(300);
  expect(aborted && std::string(stopReason) == "sensor_fault" && fakePins[PIN_SSR] == LOW,
         "The original bed sensor-fault protection must remain active");
  expect(!bedCommand("RESET"), "RESET must reject an invalid live temperature sample");
  fakeAdc = 978;
  expect(bedCommand("RESET") && !aborted, "Explicit RESET with a valid sample must release the fault");

  expect(bedCommand("SET 60"), "Runaway fixture must start");
  for (unsigned second = 0; second < 47 && !aborted; ++second) {
    bedCommand("STATUS");
    advanceBed(1000);
  }
  expect(aborted && std::string(stopReason) == "heater_runaway" && target == 0,
         "Continuous heartbeats must not disable the original no-rise protection");
  expect(bedCommand("RESET"), "Loop-stall fixture must clear the previous abort");
  expect(bedCommand("SET 60"), "Loop-stall fixture must start");
  fakePins[PIN_SSR] = HIGH;
  for (unsigned tick = 0; tick < 1000; ++tick) {
    ++fakeMillis;
    KukaThermal::testLoopGuardTick();
  }
  expect(KukaThermal::loopGuardTripped() && fakePins[PIN_SSR] == LOW,
         "The independent timer must cut heat while the foreground is stopped");
  expect(!bedCommand("SET 60") && target == 0 && std::string(stopReason) == "loop_stall",
         "A resumed foreground must keep the stall latched and refuse SET");
  expect(bedCommand("STATUS", &response) && response.find("STOP_REASON=loop_stall") != std::string::npos,
         "STATUS must retain the latched loop-stall reason");
  fakeAdc = 0;
  expect(!bedCommand("RESET") && KukaThermal::loopGuardTripped(),
         "A failed RESET must not clear the independent stall latch");
  fakeAdc = 978;
  expect(bedCommand("RESET") && !KukaThermal::loopGuardTripped() && target == 0,
         "A valid explicit RESET must clear the latch with heat still off");
}
}  // namespace

int main() {
  try {
    networkRegressions();
    bedRegressions();
    std::cout << "PASS " << checks << " firmware transport/lease/guard checks\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "FAIL " << error.what() << '\n';
    return 1;
  }
}
