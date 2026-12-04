# Firmware review and acceptance — 2026-12-04

**Review candidate only. No board was reset, backed up, uploaded, heated or fed for this update. Matteo reviews the code/diff before an upload.**

## Baseline

The branch has a separate baseline commit followed by the fix commit. It starts from the nozzle source containing `* Ethernet attempt=...` and `NETSTATUS`.

| Source | Baseline SHA-256 |
| --- | --- |
| Nozzle, last verified deployed source | `f0b5b87ef5a52d156364ae495ea55f2ac75733c470e0f782b288120442a87002` |
| Bed, locally retained source | `244251352b99f4aa81c8e24727d8807578bd05d78cb7f8bf1622932d7a79c012` |

The nozzle baseline matches current Mac and Ubuntu source files. Its previously verified uploaded application HEX hash was `2925c92edad4b90da4ee5b0972fe6ded1bca063869cea42322242b739362e45e`. This is a recorded upload, not a new readback of today's flash. The bed source has no newly obtained flash-to-source proof. Preserve the existing `C:\Thesis\firmware_backup`; that Windows location was not accessed from this Mac. Make fresh flash/EEPROM backups before an approved upload.

Canonical sketches live under `kmriiwa_thermal_demo/firmware/{extruder_node,bed_node}`. Top-level `.ino` files are matching copies. `python3 tools/sync_firmware_copies.py` checks equality; `--write` refreshes those copies from canonical source.

## Changes for review

### RTD faults

Faulted conversions are cleared and discarded. Stored temperature and valid-sample timestamp do not advance. Before confirmation, PID demand holds, integration freezes, and the first valid recovery sample avoids a derivative kick. An old temperature is never stamped as fresh.

Three consecutive faulty samples, or the fourth faulty sample within five seconds, latch `STATE=rtd_fault`, zero target/output and set `STOP_REASON=rtd`. A valid sample clears the consecutive run but not the rolling fault history. Each confirmed episode increments `RTDERR` once. Prior unconfirmed samples increment `RTDFILT`; the confirming sample belongs to RTDERR. Both keep cumulative totals and their last relevant fault code until power cycling. RESET clears the latch/history, not the totals.

Continuous feed still pauses on the first invalid sample. Resuming needs a fresh valid reading within 500 ms, measured and target temperature at least 170°C, inactive external gate and an unexpired manual-feed lease. A terminal stop requires a new feed command. Timed feed stops on its first invalid sample; external analog feed remains inhibited on invalid samples. Range, temperature-jump and overtemperature protection remain.

### Heater scheduling

D11 uses a one-second nonblocking time-proportion window; PWM remains the 0–255 PID demand. D12 fan PWM remains independent. RTD conversion starts at least 30 ms after a heater edge; the foreground holds heater output steady through conversion. Independent safety-off actions take precedence.

Nozzle demand strictly above 204/255 for 20 seconds with less than 2°C rise latches heat off with `STOP_REASON=runaway`. The bed retains its existing range/jump/overtemperature and 45-second no-rise checks. No claim of ±3°C hardware performance follows from compiling these changes.

### Network and bed lease

The old bed receive loop extended its wait whenever another byte arrived. The stock Ethernet calls also contained lower-level waits without an application deadline. A wrapper timeout or a final `client.stop()` alone would not bound those waits.

The included W5100 transport progresses four socket state machines once per foreground loop. It accepts a maximum 31-character command only after a complete terminator, buffers the reply, waits for send completion and closes the connection. A connection executes at most one command. Silent/partial peers expire after 500 ms; chip-command waits are 20 ms; transmit-space, send-completion and closure waits are bounded. Ring operations, counter stabilization and SPI-byte completion also have bounds. This driver supports original W5100 hardware, not W5500.

Every accepted complete bed command, including STATUS and NETSTATUS, renews an eight-second communication window. Invalid/rejected SET, NaN, oversized or unterminated frames do not renew it. Expiry zeroes target/duty with `STOP_REASON=lease`. Expiry is checked before handling a new command, so a late STATUS cannot rescue old heating. STATUS renews communication permission but leaves target zero and preserves the reason. Thus its reply may show `LEASE=1 STOP_REASON=lease`: LEASE is communication validity, not heat-on state. Only explicit accepted SET>0 restarts heating. Unsolicited serial status does not renew.

Timer2 independently monitors approximately one second of foreground progress. A missed heartbeat forces heater LOW and disables nozzle drive; the trip stays latched when the loop recovers. Explicit RESET requires valid fresh sensing and inactive outputs, and does not replay a target/feed request. Timer5 remains the step timer and Timer1 supports fan PWM. Timer2 compare outputs are disconnected so D9/D10 remain chip-select GPIO. This timer guard assumes interrupts continue to run; it is not a replacement for the existing independent physical thermal cutoff.

### Cold startup

Outputs are inactive first. Shared SPI selects are deselected, followed by 500 ms before first SPI access. Three bounded initialization attempts verify W5100 register behavior and fresh IP/MAC readback. Startup diagnostics and NETSTATUS fields are retained. Ten-second later retries require inactive actuators. A physical power/SPI problem can still prevent initialization; repeated enclosure cold starts remain a hardware acceptance item.

## Build and offline validation

Validated environment: Arduino CLI 1.6.0, AVR core 1.8.6, Linux AVR-GCC 7.3.0, Adafruit MAX31865 1.6.2 and BusIO 1.17.4. The transport does not call the stock Ethernet socket functions. The existing Linux compiler was used because the downloaded macOS AVR compiler is Intel-only; no Rosetta installation was performed.

From the repository root, with Arduino CLI installed:

```bash
arduino-cli core install arduino:avr@1.8.6
arduino-cli lib install --no-deps 'Adafruit BusIO@1.17.4' 'Adafruit MAX31865 library@1.6.2'
python3 tools/compile_firmware.py
python3 tools/sync_firmware_copies.py
python3 -m unittest discover -s tests -p test_status_compatibility.py -v
python3 -m unittest discover -s tests/thermal -p test_extruder_thermal.py -v
python3 -m unittest discover -s kmriiwa_thermal_demo/tests -p test_firmware_transport.py -v
```

Both real Mega 2560 builds passed:

| Controller | Flash | Static RAM |
| --- | ---: | ---: |
| Bed | 16,864 B | 2,031 B |
| Nozzle | 26,214 B | 2,883 B |

Each build has four unused-parameter warnings from AVR core `new.cpp`; none originate in the sketches or KukaThermal. Host tests exercise actual production code with fake peripherals: RTD thresholds/history, held-sample PID behavior, freshness/feed recovery, heater window, runaway, socket deadlines/reclamation/ring wrap, bed lease and the independent latched guard. Parser tests cover legacy replies, new suffix fields and malformed fields. These do not establish physical SPI timing, electrical noise immunity or printed-part quality.

## After approval: backup and acceptance

Run this section only after code review approval and the operator confirms equipment is stopped. Source review, compile and desktop publication do not replace the active Ubuntu package or upload anything.

Install/use the matching candidate Python parser together with candidate firmware. The old active parser treats trailing fields as STATE text. The candidate parser accepts old and new replies, so it can be prepared before uploading. During review the matching candidate console resides under the isolated review workspace; the live package is deliberately unchanged.

Use stable board identifiers, not ttyACM numbering. Recorded serials: nozzle `14531303534351115142`, bed `03536373332351909341`. Confirm these still identify the intended boards. Reading flash also resets the Mega. Preserve flash/EEPROM backups and hashes outside Git. Example nozzle backup with the existing Ubuntu toolchain:

```bash
backup_root=/home/yfl/CAIS_WS/maintenance/firmware_backups
mkdir -p "$backup_root"
backup_dir=$(mktemp -d "$backup_root/before_review_upload_XXXXXX")
avr_tools=/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_demo/ethernet_repair_20261118/tooling/arduino-1.8.19/hardware/tools/avr
nozzle_port=/dev/serial/by-id/usb-Arduino__www.arduino.cc__0042_14531303534351115142-if00
"$avr_tools/bin/avrdude" -C "$avr_tools/etc/avrdude.conf" -p atmega2560 \
  -c wiring -P "$nozzle_port" -b 115200 -D \
  -U "flash:r:$backup_dir/nozzle.flash.hex:i" \
  -U "eeprom:r:$backup_dir/nozzle.eeprom.hex:i"
sha256sum "$backup_dir/nozzle.flash.hex" "$backup_dir/nozzle.eeprom.hex"
```

Repeat with the confirmed bed identifier and bed filenames. Stop if a backup fails. Actual upload commands belong to the post-approval handoff after identities and backups are verified.

Acceptance follows Matteo's requested order:

1. **Cold start:** enclosure power off for 30 seconds, power on without pressing reset. Both boards must ping and reply STATUS within ten seconds. Repeat three times and record elapsed time, startup diagnostics and IP/MAC.
2. **Bed timeout:** send SET 40 once, then no command for nine seconds. All consoles and STATUS pollers must remain silent. The next STATUS must show SET/DUTY zero and STOP_REASON=lease. A later STATUS must not reheat. Its own renewal can make LEASE read 1.
3. **Network:** query STATUS every 0.5 seconds on each board for ten minutes; require zero communication errors. The script below sends STATUS only and records monotonic elapsed time. It renews the bed lease and must not run during the silence test.
4. **Nozzle heat:** the operator sets 215°C and monitors a three-minute hold. Record raw temperature, RTDERR and RTDFILT. Require no confirmed fault stop and 215±3°C during the hold. If that criterion fails, inspect the physical response before tuning; do not suppress persistent faults to obtain a pass.
5. Continue the existing clog clearing, feed and E-step checks after those results are accepted.

```bash
python3 tools/network_status_probe.py --duration 600 --interval 0.5 --output network_status.csv
```

The observed correlation is consistent with switching interference, while a cold/heat-off fault shows the cause is not proven to be PWM alone. Shield grounding, the proposed sensor capacitor/heater return changes and bed-thermistor relocation are operator-side changes, not hardware work validated by this PR. Record which were applied when interpreting acceptance.

Account creation and smartPAD IP work are deferred at the user's request and are outside this PR.
