# Heated bed and nozzle control

The nozzle now runs approved revision `8774efefebb827bc72b6c854ee2ec572e6c58946` from the `firmware-fixes` branch; the bed remains at `117fef51761607cdc6549ce0304adc2e8ed67e03`. Both installed images were verified by avrdude. Read the [review and acceptance guide](docs/FIRMWARE_REVIEW_20261204.md) for the original backups, version history and acceptance status. The matching console and firmware source have been synchronized to `/home/yfl/CAIS_WS/src/kmriiwa_thermal_demo` and SHA256-verified. Desktop command publication is tracked separately.

This revision starts from the last verified deployed nozzle source containing `* Ethernet attempt=...` and `NETSTATUS`, rather than the older November 13 sketch. Baseline hashes and verification limits are recorded in the guide.

**Installed nozzle threshold:** the fifth faulty conversion within a rolling three-second window confirms an RTD fault. The approved image was uploaded and readback-verified. Post-boot STATUS reported STATE=ok with heating/feed outputs zero. Read [the threshold change and upload record](docs/RTD_5_IN_3S_20261204.md). No heating or feed test was started during this upload.

**Installed RTD diagnostic-timing update:** the nozzle now uses an explicitly settled manual MAX31865 wiring diagnostic instead of the library's implicit fast automatic diagnostic after bias-off. The 26,334-byte application passed avrdude readback verification; post-boot STATE=ok and all heating/feed outputs were zero. All fault bits and existing shutdown guards remain active. No hot/motor validation was started during upload. See [diagnostic timing, upload evidence and validation limits](docs/RTD_DIAGNOSTIC_TIMING_20261207.md).

## Firmware and build

Canonical sketches: [extruder_node](firmware/extruder_node/extruder_node.ino) and [bed_node](firmware/bed_node/bed_node.ino). Both use the bundled [KukaThermal library](firmware/libraries/KukaThermal). The nozzle also uses Adafruit MAX31865 1.6.2 and Adafruit BusIO 1.17.4. The transport supports **W5100 on Arduino Mega 2560**; it is not a W5500 driver.

From the repository root:

```bash
arduino-cli compile --fqbn arduino:avr:mega:cpu=atmega2560 \
  --libraries kmriiwa_thermal_demo/firmware/libraries \
  kmriiwa_thermal_demo/firmware/bed_node
arduino-cli compile --fqbn arduino:avr:mega:cpu=atmega2560 \
  --libraries kmriiwa_thermal_demo/firmware/libraries \
  kmriiwa_thermal_demo/firmware/extruder_node
```

The [build utility](../tools/compile_firmware.py) records logs, source hashes and HEX hashes without opening a port or uploading firmware.

## Source firmware behavior

| Change | Result |
| --- | --- |
| RTD filter | Clear/discard faulted conversions. Five faults within a rolling three-second window latch `STATE=rtd_fault`, zero target/output and set `STOP_REASON=rtd`. |
| RTD counters | `RTDERR` counts confirmed episodes. Appended `RTDFILT` counts unconfirmed filtered samples. Totals survive RESET until power cycling. |
| Heater switching | One-second nonblocking D11 window; PWM still means 0–255 PID demand. RTD conversion begins at least 30 ms after a heater edge. Fan D12 PWM remains independent. |
| Nozzle runaway | Demand above 80% for 20 seconds with less than 2°C rise latches heat off with `STOP_REASON=runaway`. Existing range/jump/overtemperature checks remain. |
| Bed lease | Eight seconds without an accepted complete command turns heat off. A late STATUS cannot restore the target or clear `STOP_REASON=lease`. |
| TCP | Four cooperative W5100 socket state machines; one command/reply per connection. Silent/partial peers expire in 500 ms. Chip-command, transmit-space, send and close waits have deadlines. |
| Foreground stall | Independent Timer2 forces heater off and disables nozzle drive after approximately one second without loop progress. The trip is latched until a valid explicit RESET. |
| Startup | Outputs off, shared SPI devices deselected, 500 ms before SPI, three bounded chip/IP/MAC checks. Later reinitialization requires inactive actuators. |

The bed command-silence test passed on this revision: after nine seconds without a command, target and duty were zero with `STOP_REASON=lease`, and later STATUS did not restore heating. The revision-2 communication run failed at 6.0853 seconds after a nozzle transaction reset (`ConnectionResetError 104`); the bed replied in the same cycle. Both outputs were confirmed zero after cleanup. The 215°C nozzle test was not started. Electrical noise rejection, repeated physical cold starts, ten-minute communication stability and a 215±3°C hold remain unverified hardware acceptance items.

## Console

The console needs no ROS Master. This branch's parser accepts both previous replies and the added diagnostic fields. The old parser treated everything after STATE as state text; the matching parser is now installed and hash-verified in the active Ubuntu package. Do not use an older Python parser with these boards. Do not open a second console while a hardware acceptance phase is running. Read-only launch from the repository root:

```bash
python3 kmriiwa_thermal_demo/scripts/thermal_demo.py --read-only
```

Current matching Ubuntu console:

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
python3 scripts/thermal_demo.py --read-only
```

Omit `--read-only` for the default Ethernet control session. `--config PATH` and `--usb` remain read-only unless `--control` is explicit. Opening USB can reset the Arduino; connect only with equipment stopped.

| Command | Purpose |
| --- | --- |
| `status all` | Read temperatures, targets, demands and diagnostics. |
| `watch all` | Read every second; Ctrl+C returns to the prompt. |
| `temp bed 40` | Set a 40°C bed target. Continue watch/other valid commands within eight seconds. |
| `temp nozzle 215` | Set nozzle temperature within the configured 230°C limit. |
| `fan nozzle 35` | Command 35% fan PWM; this is not measured fan RPM. |
| `feed nozzle 1.5` | Continuous feed while the console renews the 1.5-second manual lease. |
| `feed nozzle 1.5 2` | Two-second timed feed. |
| `feed nozzle 0` | Stop manual feed. |
| `off all` | Stop heat and nozzle manual feed; retain fan setting. |
| `quit` | Stop manual feed/heaters started in this session and exit. |

Configured limits remain bed 60°C/nozzle 230°C. Manual feed needs measured and target temperature at least 170°C, fresh valid sensing and an inactive external gate. A filtered RTD sample still pauses leased feed immediately; resume needs a new valid sample within the existing 500 ms window and a live lease. Timed feed stops on its first invalid sample; external analog feed remains inhibited on invalid samples. Confirmed RTD faults now stop/latch earlier than the former five-/ten-fault thresholds.

Nozzle LEASE indicates support for its manual-feed lease. Bed LEASE indicates a recent valid command window, not heater-on state. STATUS renews the bed window but never restores an expired target. Do not poll during the eight-second silence test.

## Addresses and protocol

Endpoints remain nozzle `192.168.1.10:8888` / `de:ad:be:ef:be:10`, bed `192.168.1.11:8888` / `de:ad:be:ef:be:11`. Existing Ubuntu uses `192.168.1.2/24`; this firmware update does not alter network configuration.

Existing valid commands/replies remain compatible. New fields follow the original STATE value. The Python parser also preserves old multiword error states.

```text
T=23.2 SET=0.0 PWM=0 GATE=0 FEED=0.00 FAN=0 RTDERR=0 JOG=1 LEASE=1 ACTIVE=0.000 STOP_REASON=none PAUSE=none STATE=ok RTDFILT=2/0x10
T=14.4 SET=0.0 DUTY=0 STATE=ok LEASE=1 STOP_REASON=lease
```

NETSTATUS retains its `* NET` prefix, uptime, readiness, retry count, cached chip classification, fresh IP/MAC and expected IP fields. Original W5100 LINK can legitimately report unknown; use a fresh application reply to check connectivity.

For the explicitly requested onsite bed-only diagnostic, use [bed reset and supervised 40 C commands](docs/BED_40C_CHECK_EN.md). This leaves all firmware protections enabled and does not change the nozzle firmware.
