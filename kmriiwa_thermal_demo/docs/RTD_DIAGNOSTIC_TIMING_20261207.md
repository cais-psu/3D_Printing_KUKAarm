# RTD diagnostic timing source change — December 7, 2026

The approved update `8774efefebb827bc72b6c854ee2ec572e6c58946` is now installed on the nozzle and passed avrdude application readback verification. It addresses a verified difference between reading MAX31865 fault status and starting a new diagnostic cycle; it does not disable RTD faults or change the configured shutdown thresholds. The bed remains at `117fef51761607cdc6549ce0304adc2e8ed67e03`. The earlier one-time Mega2560 compile passed; no additional compilation or software tests were run during upload. Hot/motor validation remains pending.

## Finding in the installed library

The deployed Adafruit MAX31865 library is version 1.6.2. Its `temperature()` calls `readRTD()`, which performs a one-shot conversion and disables bias afterward. The default argument of `readFault()` is `MAX31865_FAULT_AUTO`: calling it without an argument starts another diagnostic cycle and enables bias, rather than only reading existing fault status. The previous nozzle loop made that call immediately after `temperature()`.

These behaviors are present in the retained 1.6.2 source and are also visible in the [Adafruit library implementation](https://github.com/adafruit/Adafruit_MAX31865/blob/1.6.2/Adafruit_MAX31865.cpp) and [API reference](https://adafruit.github.io/Adafruit_MAX31865/html/class_adafruit___m_a_x31865.html). The local version, not an unpinned future library release, was inspected for this change.

The [MAX31865 datasheet, pages 13–16](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX31865.pdf), specifies manual diagnostic timing when the input-filter time constant exceeds 100 microseconds. Its manual procedure requires settled bias before the first phase and additional settling with the internal FORCE− switch open. Faults `0x10` and `0x08` relate to voltage checks performed during that open-switch phase. Thus a quick automatic diagnostic can be inappropriate for a larger input filter, even when a displayed temperature appears plausible.

This is a firmware compatibility concern and a plausible contributor to the observed faults. The actual input capacitance, settling waveform and physical cause have not been measured; this note does not claim the root cause has been proven.

## Changed sampling sequence

The canonical sketch now uses `readSettledRtdFaults()` after each temperature conversion:

```text
Read existing conversion faults using FAULT_NONE
If conversion faults are already nonzero, return them immediately
Enable bias
Wait 11 ms
Start MANUAL_RUN
Wait 11 ms
Start MANUAL_FINISH
Wait 1 ms
Read fault status using FAULT_NONE and OR it with the saved conversion status
Disable bias
```

A conversion fault already visible in the passive register read is returned immediately, so an already known invalid sample is not delayed by further diagnostic settling. Otherwise, the full manual wiring diagnostic runs. `MANUAL_RUN` and `MANUAL_FINISH` return zero immediately in this library; those return values are not interpreted as a clean diagnostic. No fault clear is inserted between the conversion and the final diagnostic read, and no fault bits are masked out. Both conversion and wiring-diagnostic faults remain grounds for rejecting the sample.

The existing one-shot conversion remains in use. The ADC completion timestamp, `convertedAt`, is captured **before** diagnostic settling. A successful diagnostic does not stamp the older conversion with a newer time; `lastGoodRtd` receives that earlier timestamp only after all validation passes. Faulted reads retain the old temperature without refreshing valid-sample age.

The new diagnostic waits add 23 ms to a fault-free conversion path, approximately 98 ms including the existing nominal 75 ms library conversion path, before SPI and computation overhead. Timer-driven motor watchdogs and the independent loop guard continue operating; foreground Ethernet processing waits until this short sampling path returns. Communication and sampling behavior therefore still require onsite validation. No network-stability improvement is claimed by this change.

## RC qualification

The two 11 ms diagnostic settling intervals provide margin over five time constants for an input RC time constant of at most 2 ms, including the chip's short internal check before FORCE− opens. This qualification applies to the manual diagnostic phases only. It is a design assumption, not a measurement of this installation.

The ADC conversion has a separate settling requirement: after enabling bias, its one-shot conversion must wait at least 10.5 input time constants plus 1 ms, as described on page 13 of the datasheet. The existing Adafruit `readRTD()` still uses its own 10 ms bias wait. Therefore, this change does **not** establish that the entire measurement path supports an RC time constant of 2 ms: the unchanged ADC wait must also satisfy its stricter requirement. Confirm the actual input network before increasing capacitance or claiming that settling is adequate.

The user previously proposed a 0.1 microfarad capacitor across the RTD inputs; whether it was fitted is unknown. [Analog Devices' capacitor FAQ](https://ez.analog.com/data_converters/a/documents/c/max31865aap-faq/DO12529/capacitor-value-for-max31865) permits 100 nF with PT1000 but notes the changed time constant. The correction therefore accommodates settling rather than declaring that capacitor inherently wrong or removing it without verification.

## Protections retained

- Every faulty conversion/diagnostic is discarded and counted; all reported fault bits remain active.
- Five faults within a rolling three-second window confirm an RTD shutdown, zero heating and end feed. Filtered samples and confirmed episodes retain their existing counters and reply format.
- Continuous feed still pauses immediately on an invalid sample. Recovery still needs a fresh valid reading within the existing 500 ms window, a sufficiently hot nozzle and target, an inactive external gate and an active console lease. Sensor staleness can end feed before the five-fault threshold.
- Temperature range, jump and overtemperature checks, no-rise/runaway protection, feed leases, gate handling and the independent loop-stall guard are unchanged.
- RESET remains a deliberate operator action. No automatic RESET, automatic feed restart or fault-ignore path is added.

## Deployment and remaining evidence

The operator approved the reviewed update and confirmed the thermal console was closed. Fresh preflight found no active controller, recorder or upload process and confirmed zero nozzle outputs before backup/upload. Whether the proposed capacitor was fitted remains uncertain. Matching source and post-upload English instructions are synchronized and published separately; their receipts distinguish file publication from the verified firmware installation.

No application RESET, heating, feed or robot command was executed while preparing or uploading this change. No hot hardware validation or proof of continuous extrusion is claimed. The intermittent TCP connection resets are a separate unresolved problem; this RTD correction does not remove the need to diagnose them. Review the code/diff before any further firmware upload.

## Build and verified upload

Arduino CLI Mega2560 compile passed: 26,334 bytes flash and 2,887 bytes static RAM. The HEX and compile log were copied to the Mac and SHA256-verified. Uploaded application HEX SHA256: `debd43fb1f86c2d70a45d49b44a9bb66fc0491006e8dcd84b3bb817d678c4cfe`.

Ubuntu uploaded image: `/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_review_20261204/toolchain/artifacts_rtd_manual_settle/extruder/extruder_node.ino.hex`. Existing fixture definitions were updated for the manual sequence, preserved faults and sampling timestamp, but those fixtures were not executed. Independent source review found no blocking issue. Hot/motor validation remains pending.


## Latest nozzle installation evidence

Before writing, the current nozzle Flash (261,406 decoded bytes) and EEPROM (4,096 bytes) were freshly read and readback-verified. Copies were transferred to the Mac and SHA256-verified. Earlier original/threshold backups remain retained.

- Ubuntu fresh backup: `/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_review_20261204/nozzle_before_8774efe_1718659489587024997`.
- Mac fresh backup: `/Users/yifeili/Documents/ChatGPT/KUKA/work/rtd_sampling_fix_20261207/fresh_nozzle_backup`.
- Ubuntu upload record: `/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_review_20261204/approved_nozzle_8774efe_1718659587081555526`.
- Stable nozzle USB serial: `14531303534351115142`; it mapped to `/dev/ttyACM0` for this upload. The bed mapped to `/dev/ttyACM1` and was not flashed.

Avrdude wrote and readback-verified the 26,334-byte application with HEX SHA256 `debd43fb1f86c2d70a45d49b44a9bb66fc0491006e8dcd84b3bb817d678c4cfe`. This writes the nozzle application only; no bed or EEPROM write was performed.

The first application reply was confirmed 1.275 seconds after avrdude returned, including one query timeout during boot. Post-boot STATUS reported `T=23.1 SET=0.0 PWM=0 GATE=0 FEED=0.00 ACTIVE=0.000 RTDERR=0 RTDFILT=0 STATE=ok` (field summary). NETSTATUS reported `READY=1 IDLE_RETRIES=0 IP=192.168.1.10`.

The completed `nozzle_upload.log` and `upload_result.json` were copied to the Mac and SHA256-verified against Ubuntu.

These results confirm upload/readback and healthy zero-output startup. They do not establish ten-minute network stability, physical power-off cold starts, hot temperature stability or continuous feed. The earlier TCP-reset and bed-no-heat reports remain unresolved. No heating/feed/robot command, new compile or software test was run during this upload.
