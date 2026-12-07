# 3D Printing with a KUKA Robotic Arm

This repository contains the heater and filament feed controls for a robotic additive manufacturing cell, plus a separate circle-path demo for the KUKA KMR iiwa. The operator has confirmed that the nozzle motor can feed continuously from the Ubuntu console. The arm path and extrusion currently run independently. Synchronized deposition and printed-part quality are the next milestones.

| Component | Purpose |
| --- | --- |
| [Heated bed firmware](bed_node.ino) | Arduino Mega 2560 temperature sensing and heater control for the bed. |
| [Updated nozzle firmware](kmriiwa_thermal_demo/firmware/extruder_node/extruder_node.ino) | Hotend and fan control, timed and continuous filament feed, and RTD fault handling. Use this sketch with the Python console. |
| [Thermal console](kmriiwa_thermal_demo/README.md) | Ubuntu commands for temperatures, heater output, fan PWM, and filament feed. The console runs directly with Python 3. |
| [KMR iiwa circle demo](kmriiwa_circle_demo/README.md) | Offline path generation and ROS Noetic/MoveIt planning for a three-layer arm dry run. |

On the `firmware-fixes` branch, both top-level sketches are convenience copies of the canonical files under `kmriiwa_thermal_demo/firmware`. See the [firmware review and acceptance guide](kmriiwa_thermal_demo/docs/FIRMWARE_REVIEW_20261204.md) for the preserved baseline, RTD filtering, slow heater control, bed lease and bounded W5100 transport. The nozzle now runs approved revision `8774efefebb827bc72b6c854ee2ec572e6c58946`; the bed remains at `117fef51761607cdc6549ce0304adc2e8ed67e03`. Both installed images passed avrdude verification. Hardware acceptance is incomplete.

## Start here

For the heaters and extruder, follow the [thermal setup and flashing guide](kmriiwa_thermal_demo/README.md). With the boards connected over Ethernet, launch the console in read-only mode from the repository root:

```bash
python3 kmriiwa_thermal_demo/scripts/thermal_demo.py --read-only
```

At the prompt, use `status all` to check the two boards and `status nozzle` to see the feed state, RTD fault count, and last manual feed stop reason. For arm path work, start with the [offline circle preview](kmriiwa_circle_demo/README.md#offline-preview).

## What has been verified

- **On the equipment:** Both revision-2 uploads verified, and both boards replied to STATUS and NETSTATUS. The bed switched its target and duty to zero after a nine-second command silence and reported `STOP_REASON=lease`; a later STATUS did not restart heating. Both outputs were confirmed zero after that test. The operator's earlier sustained-feed result is separate from these firmware acceptance tests.
- **Completed before upload:** Both controllers compiled with Arduino CLI for the Mega 2560. Existing checks exercised actual thermal/transport code and legacy/new STATUS parsing. See the review guide for the toolchain and results. No additional offline tests are required before the current authorized hardware acceptance.
- **Hardware blocker:** The revision-2 communication run stopped at 6.0853 seconds after a nozzle transaction reset (`ConnectionResetError 104`). Both boards were confirmed at zero output after cleanup. The 215°C nozzle test was not started. The revision does not yet satisfy the communication acceptance criterion.
- **Still to verify:** Three enclosure cold starts, ten-minute communication stability and a 215±3°C nozzle hold for three minutes. Measured filament feed and synchronized arm/extrusion remain separate milestones. Current acceptance sends no feed or robot commands.

The added packages include their own BSD 3-Clause notices. The nozzle update builds on the repository’s [original Arduino implementation](https://github.com/cais-psu/3D_Printing_KUKAarm/commit/0933da52dc42983a0212b5a4731fdb199820c6cf).

The later [RTD threshold source update](kmriiwa_thermal_demo/docs/RTD_5_IN_3S_20261204.md) changes confirmation to five faults in a rolling three-second window. The approved nozzle update has been uploaded and readback-verified. No heating, feed or robot motion was started during that upload.

The [MAX31865 diagnostic-timing update](kmriiwa_thermal_demo/docs/RTD_DIAGNOSTIC_TIMING_20261207.md) is installed on the nozzle and passed avrdude readback verification. It retains wiring checks while allowing input-filter settling. Post-boot STATUS was healthy with all heating/feed outputs zero; hot/motor validation remains pending.
