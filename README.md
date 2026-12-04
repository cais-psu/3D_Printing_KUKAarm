# 3D Printing with a KUKA Robotic Arm

This repository contains the heater and filament feed controls for a robotic additive manufacturing cell, plus a separate circle-path demo for the KUKA KMR iiwa. The operator has confirmed that the nozzle motor can feed continuously from the Ubuntu console. The arm path and extrusion currently run independently. Synchronized deposition and printed-part quality are the next milestones.

| Component | Purpose |
| --- | --- |
| [Heated bed firmware](bed_node.ino) | Arduino Mega 2560 temperature sensing and heater control for the bed. |
| [Updated nozzle firmware](kmriiwa_thermal_demo/firmware/extruder_node/extruder_node.ino) | Hotend and fan control, timed and continuous filament feed, and RTD fault handling. Use this sketch with the Python console. |
| [Thermal console](kmriiwa_thermal_demo/README.md) | Ubuntu commands for temperatures, heater output, fan PWM, and filament feed. The console runs directly with Python 3. |
| [KMR iiwa circle demo](kmriiwa_circle_demo/README.md) | Offline path generation and ROS Noetic/MoveIt planning for a three-layer arm dry run. |

On the `firmware-fixes` branch, both top-level sketches are convenience copies of the canonical files under `kmriiwa_thermal_demo/firmware`. See the [firmware review and acceptance guide](kmriiwa_thermal_demo/docs/FIRMWARE_REVIEW_20261204.md) for the deployed-source baseline, RTD filtering, slow heater control, bed lease and bounded W5100 transport. This candidate has been compiled and tested in software; it has not been uploaded to the equipment.

## Start here

For the heaters and extruder, follow the [thermal setup and flashing guide](kmriiwa_thermal_demo/README.md). With the boards connected over Ethernet, launch the console in read-only mode from the repository root:

```bash
python3 kmriiwa_thermal_demo/scripts/thermal_demo.py --read-only
```

At the prompt, use `status all` to check the two boards and `status nozzle` to see the feed state, RTD fault count, and last manual feed stop reason. For arm path work, start with the [offline circle preview](kmriiwa_circle_demo/README.md#offline-preview).

## What has been verified

- **On the equipment:** Ubuntu received status from both Arduino boards. The operator confirmed sustained motor feed from the console.
- **In software:** Both candidate controllers compiled with Arduino CLI for the Mega 2560. Tests exercise the actual thermal/transport code and legacy/new STATUS parsing. See the review guide for the toolchain and results. The circle demo has offline geometry and ROS adapter tests.
- **Still to verify:** Repeated enclosure cold starts, the eight-second bed lease on hardware, the ten-minute network run and the 215°C nozzle hold. Measured filament feed and synchronized arm/extrusion remain separate milestones. No heating, feed or robot test was started by this update.

The added packages include their own BSD 3-Clause notices. The nozzle update builds on the repository’s [original Arduino implementation](https://github.com/cais-psu/3D_Printing_KUKAarm/commit/0933da52dc42983a0212b5a4731fdb199820c6cf).
