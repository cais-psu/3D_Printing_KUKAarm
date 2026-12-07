# Hardware results — December 4, 2026

This report records the earlier physical acceptance phase for revision `117fef51761607cdc6549ce0304adc2e8ed67e03`, when both boards contained that revision. No further offline tests or compilation were run during that acceptance phase. The nozzle was later updated to `f18231961aa268eea1ab5719c651f16051aa7425`; the bed remains at `117fef51761607cdc6549ce0304adc2e8ed67e03`. The threshold upload is recorded separately in [the RTD threshold and upload note](RTD_5_IN_3S_20261204.md). The subsequent installed nozzle revision `8774efefebb827bc72b6c854ee2ec572e6c58946` is documented in [the diagnostic-timing upload record](RTD_DIAGNOSTIC_TIMING_20261207.md). Neither later upload changes the earlier results below.

**Communication acceptance failed. The 215°C test was not started.**

## Installation and backup

- Both Mega2560 uploads passed avrdude application readback verification.
- Bed application: 16,838 bytes; SHA256 of uploaded HEX `3ebb7779b985ebdcabf86cbe3f468de2928ba0a99f54ddb28baddf4c35de76d9`.
- Nozzle application: 26,192 bytes; SHA256 of uploaded HEX `36837e10b1f974f1fbb84d57ac98b1259ad5964ef8f0d4099acaf029907b57a4`.
- Fresh original flash and EEPROM backups were read and verified before the first upload. Copies are retained on Ubuntu and the Mac. The verified first-revision application images are also retained.
- Ubuntu maintenance directory: `/home/yfl/CAIS_WS/maintenance/kmriiwa_thermal_review_20261204`.
- Original backup directory: `before_upload_backup_1718658345733825583` inside that maintenance directory.
- Revised upload logs: `approved_upload_1718659457894877049` inside that maintenance directory.

## Physical observations

| Item | Result | Evidence and limits |
| --- | --- | --- |
| Revised firmware installation | Passed | Both application images verified; both boards replied with their expected IP addresses. This was not a complete power-off cold start. |
| Bed lease shutdown | Passed | After `SET 40`, no bed commands were sent for 9.017 seconds. The next `STATUS` reported `SET=0.0 DUTY=0 STOP_REASON=lease`. A later `STATUS` did not restore heat. The exact shutdown transition was not directly timed during the silence. |
| Revised firmware 30-second communication check | Failed | With one `STATUS` per board every 0.5 seconds, the nozzle request at elapsed 6.051787 seconds raised `ConnectionResetError: [Errno 104] Connection reset by peer` after 0.000869 seconds. The bed request succeeded in the same cycle. |
| Shutdown after communication failure | Confirmed | Nozzle `OFF` and `STATUS` succeeded immediately afterward: `SET=0.0 PWM=0 GATE=0 FEED=0.00 ACTIVE=0.000`. Bed `OFF` and `STATUS` confirmed `SET=0.0 DUTY=0`. |
| 10-minute communication acceptance | Not passed | The short check failed, so the longer trial was not run. Do not silently retry failed requests and count them as successful samples. |
| Nozzle 215°C / 3-minute hold within ±3°C | Not started | Paused after the communication failure. RTD filtering, slow heater switching and temperature stability still require hot hardware validation. |
| Three complete 30-second power-off cold starts | Not performed | Requires the operator to remove all power sources, including USB, and restore power without pressing reset. |
| Clog clearing, feed and E-steps | Not started | No feed, jog, external gate activation or robot motion was commanded in this acceptance session. |

The earlier first-revision trial also observed a bed TCP reset. Revision `117fef5` corrects an independently reproduced asynchronous socket-state issue, but the new physical result shows that correction did not resolve all observed communication failures. The Python exception alone does not establish the TCP-reset sender or the exact firmware/hardware cause. No valid packet capture is available.

## Recorded files

Under the Ubuntu maintenance directory:

- `hardware_tests/bed_lease_1718659578001782995/{events.jsonl,result.json}`
- `hardware_tests/network_1718659714060166557/{events.jsonl,result.json}`
- `approved_upload_1718659457894877049/{bed_upload.log,extruder_upload.log,upload_result.json}`

All seven files were copied to the Mac and SHA256-verified against Ubuntu. Ubuntu's calendar clock is incorrect; folder suffixes use that clock and are identifiers, not evidence of the actual test date. Test intervals use monotonic time.

## Next step

Keep heating and feed off while investigating the intermittent connection reset. A short, cold capture can record whether a failure occurs during connection, send or receive, followed immediately by `NETSTATUS` uptime and retry counters. Do not open USB serial during this capture because doing so can reset the Mega. Packet capture, if later available, can identify the reset sender; sudo was unavailable during this session.

Reattempt hot acceptance only after the communication defect is addressed and the onsite operator is ready. Preserve the original RTD, temperature, runaway, lease and motor protections. Creating the Matteo account and reading smartPAD process-data IP values remain deferred at the user's request.
