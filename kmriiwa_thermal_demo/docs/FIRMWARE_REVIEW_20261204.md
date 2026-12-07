# Firmware review and acceptance — 2026-12-04

**The nozzle now runs approved revision `8774efefebb827bc72b6c854ee2ec572e6c58946`; the bed remains at `117fef51761607cdc6549ce0304adc2e8ed67e03`. Both installed images passed avrdude verification. Hardware acceptance remains incomplete: the earlier bed lease passed, but the revision-2 communication run failed. No heating, feed or robot commands were sent during the later nozzle upload.**

**Later nozzle update installed:** five faulty conversions within a rolling three-second window confirm an RTD fault, with no separate three-consecutive trip. The 26,268-byte nozzle application passed avrdude readback verification; post-boot STATUS was healthy with all heating/feed outputs zero. Earlier physical acceptance results below predate this threshold update. See [RTD threshold change and upload record](RTD_5_IN_3S_20261204.md).

**Latest nozzle diagnostic timing update installed:** revision `8774efefebb827bc72b6c854ee2ec572e6c58946` uses the settled manual MAX31865 diagnostic while retaining all existing fault/temperature/feed guards. Avrdude wrote and readback-verified 26,334 application bytes. Post-boot STATE=ok and heating/feed outputs were zero; this is not hot/motor or network-stability validation. See [diagnostic timing and latest upload evidence](RTD_DIAGNOSTIC_TIMING_20261207.md).

## Deployment and hardware results

| Item | Recorded result (latest nozzle upload: 2026-12-07) |
| --- | --- |
| Pre-upload backup | Original flash and EEPROM read and verified for both boards; SHA-verified copies retained on Ubuntu and Mac. The existing Windows backup was not accessed or replaced. |
| Revision 1 (`4f17d79`) | Both uploads verified. Bed lease test passed. Communication test failed at 9.651 seconds; the observed bed transaction reset at 9.613456 seconds. |
| Revision 2 (`117fef5`) | Both uploads verified; both boards replied to STATUS and NETSTATUS with expected IP/MAC. |
| Later nozzle threshold (`f182319`) | Nozzle-only upload/readback verified, 26,268 bytes. Fresh pre-upload nozzle flash/EEPROM backups verified and copied to Mac. Post-boot STATE=ok and all heating/feed outputs zero; no hot/feed test started. |
| Latest nozzle diagnostic timing (`8774efe`) | Nozzle-only upload/readback verified, 26,334 bytes. Fresh current Flash/EEPROM backups verified and SHA256-copied to Mac. Post-boot STATE=ok; no heating/feed test started. Bed remains `117fef5`. |
| Revision-2 bed lease | Passed: no command for 9.017 seconds, then SET/DUTY zero and `STOP_REASON=lease`. A later STATUS did not restart heating. This observes the state after silence, not the exact transition instant. |
| Revision-2 communication | Failed at 6.0853 seconds. The nozzle reset was recorded at elapsed 6.051787 seconds, with request latency 0.000869 seconds (`ConnectionResetError 104`); the bed replied in the same cycle. Nozzle OFF/STATUS and bed OFF/STATUS immediately confirmed zero outputs. No ten-minute pass is claimed. |
| 215°C nozzle hold | Not started after the communication failure. |
| Three physical enclosure cold starts | Pending. USB/bootloader resets are not cold-start evidence. |
| Feed, E-steps and robot motion | Not performed during this acceptance. |

Revision 2 changes only the socket-state handling: it reads socket state again after command completion and allows a bounded wait for asynchronous LISTEN completion. It does not change temperature thresholds or feed behavior. Software regression evidence for this race does not establish the cause of the remaining physical resets; no useful packet capture was obtained.

The matching Python parser and source package have been synchronized to `/home/yfl/CAIS_WS/src/kmriiwa_thermal_demo`; all 32 managed files were SHA256/mode-verified. Desktop commands are published separately after synchronization.

Original flash/EEPROM backup directories:

- Ubuntu: `/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_review_20261204/before_upload_backup_1718658345733825583`
- Mac: `/Users/yifeili/Documents/ChatGPT/KUKA/work/firmware_fixes_20261204/hardware_backups/before_upload_backup_1718658345733825583`

Known verified revision-1 HEX files are also retained. No new full flash/EEPROM dump of revision 1 was made before revision 2; the original full backups remain the recovery baseline.

## Baseline

The branch preserves baseline commit `bf24fbc`, followed by the first fixes in `4f17d79` and the socket-state follow-up in `117fef5`. It starts from the nozzle source containing `* Ethernet attempt=...` and `NETSTATUS`.

| Source | Baseline SHA-256 |
| --- | --- |
| Nozzle, last verified deployed source | `f0b5b87ef5a52d156364ae495ea55f2ac75733c470e0f782b288120442a87002` |
| Bed, locally retained source | `244251352b99f4aa81c8e24727d8807578bd05d78cb7f8bf1622932d7a79c012` |

The nozzle baseline matched the pre-update Mac and Ubuntu source files. Its previously recorded application HEX hash was `2925c92edad4b90da4ee5b0972fe6ded1bca063869cea42322242b739362e45e`; that historical upload record is distinct from the fresh full-memory backups made before these uploads. The bed baseline source has no newly established flash-to-source proof. Preserve the existing `C:\Thesis\firmware_backup`; that Windows location was not accessed from this Mac.

Canonical sketches live under `kmriiwa_thermal_demo/firmware/{extruder_node,bed_node}`. Top-level `.ino` files are matching copies. `python3 tools/sync_firmware_copies.py` checks equality; `--write` refreshes those copies from canonical source.

## Changes for review

### RTD faults

Faulted conversions are cleared and discarded. Stored temperature and valid-sample timestamp do not advance. Before confirmation, PID demand holds, integration freezes, and the first valid recovery sample avoids a derivative kick. An old temperature is never stamped as fresh.

The installed nozzle now latches `STATE=rtd_fault`, zeroes target/output and sets `STOP_REASON=rtd` on the fifth faulty conversion within a rolling three-second window. The former independent three-consecutive trip has been removed. A valid sample clears PID recovery tracking but not the rolling fault history. Each confirmed episode increments `RTDERR` once. Prior unconfirmed samples increment `RTDFILT`; the confirming sample belongs to RTDERR. Both keep cumulative totals and their last relevant fault code until power cycling. RESET clears the latch/history, not the totals.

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

## Completed build and offline validation

Validated environment: Arduino CLI 1.6.0, AVR core 1.8.6, Linux AVR-GCC 7.3.0, Adafruit MAX31865 1.6.2 and BusIO 1.17.4. The transport does not call the stock Ethernet socket functions. The existing Linux compiler was used because the downloaded macOS AVR compiler is Intel-only; no Rosetta installation was performed.

These steps were completed before the approved uploads. They are reproducibility commands, not instructions to repeat software testing before the current hardware acceptance. No further offline test or compile run is requested by the operator.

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
| Bed, revision 2 | 16,838 B | 2,031 B |
| Nozzle, revision 2 | 26,192 B | 2,883 B |

Verified revision-2 application HEX SHA-256 values:

- Bed: `3ebb7779b985ebdcabf86cbe3f468de2928ba0a99f54ddb28baddf4c35de76d9`
- Nozzle: `36837e10b1f974f1fbb84d57ac98b1259ad5964ef8f0d4099acaf029907b57a4`

Each build has four unused-parameter warnings from AVR core `new.cpp`; none originate in the sketches or KukaThermal. Host tests exercise actual production code with fake peripherals: RTD thresholds/history, held-sample PID behavior, freshness/feed recovery, heater window, runaway, socket deadlines/reclamation/ring wrap, bed lease and the independent latched guard. Parser tests cover legacy replies, new suffix fields and malformed fields. These do not establish physical SPI timing, electrical noise immunity or printed-part quality.

## Backup procedure for future uploads

The original backups and current uploads are complete. The following procedure is retained for a future approved firmware change; do not run it during a hardware test. Reading flash resets the board. Source synchronization or desktop publication alone does not upload firmware.

Install/use the matching Python parser together with this firmware. The former parser treated trailing fields as STATE text. The new parser accepts old and new replies and is now installed in the active Ubuntu package.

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

Repeat with the confirmed bed identifier and bed filenames. Stop if a backup fails. Any future upload needs its own approved revision and verified board identity.

## Remaining hardware acceptance

The failed revision-2 communication run is the current blocker. Preserve its logs and confirm both outputs are zero. Do not treat source synchronization, software checks or the prior bed lease pass as clearance for the unperformed 215°C test.

The complete requested acceptance criteria remain:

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
