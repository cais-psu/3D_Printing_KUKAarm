# RTD diagnostic timing source change — December 7, 2026

This source candidate addresses a verified difference between reading MAX31865 fault status and starting a new diagnostic cycle. It does not disable RTD faults or change the configured shutdown thresholds. The last verified nozzle installation remains `f18231961aa268eea1ab5719c651f16051aa7425`; this candidate has **not been flashed**. The nozzle candidate compiled successfully once for Mega2560; no offline test suite was run.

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

The operator confirmed the thermal console was closed; activity and recorder checks must still precede source deployment. Whether the proposed capacitor was fitted remains uncertain. Matching sources and English instructions will be synchronized to Ubuntu and hash-verified. Compilation and synchronization receipts must distinguish this source candidate from the firmware actually installed on the board.

No reset, heating, feed or robot command was executed while preparing this change. No hot hardware validation or proof of continuous extrusion is claimed. The intermittent TCP connection resets are a separate unresolved problem; this RTD correction does not remove the need to diagnose them. Review the code/diff before any further firmware upload.

## Candidate build

Arduino CLI Mega2560 compile passed: 26,334 bytes flash and 2,887 bytes static RAM. The HEX and compile log were copied to the Mac and SHA256-verified. Candidate application HEX SHA256: `debd43fb1f86c2d70a45d49b44a9bb66fc0491006e8dcd84b3bb817d678c4cfe`.

Ubuntu candidate image: `/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_review_20261204/toolchain/artifacts_rtd_manual_settle/extruder/extruder_node.ino.hex`. Existing fixture definitions were updated for the manual sequence, preserved faults and sampling timestamp, but those fixtures were not executed. Independent source review found no blocking issue. Hot/motor validation remains pending.
