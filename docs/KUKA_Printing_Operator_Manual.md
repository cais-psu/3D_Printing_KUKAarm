# KUKA Arm 3D Printing Operator Manual

As of 2026-12-09

## Scope and current status

This manual covers three things on the KMR iiwa printing cell: the heated bed, the nozzle (hotend heater, fan, filament feed), and the arm path for a stacked-circle print. Arm motion and filament feed are **not synchronized**: the operator starts each one by hand.

| Item | Status as of this manual |
| --- | --- |
| Bed heating and 8 s command lease | Lease test passed on hardware |
| Nozzle 215 ±3 °C hold for 3 min | Not yet tested |
| Nozzle network stability (10 min) | Failed once at 6.1 s (`ConnectionResetError 104`) |
| RTD faults while feeding | Still occur; cause not yet identified |
| Filament E-steps | Uncalibrated (firmware default 282 steps/mm) |
| Arm air run (three circles) | Planned and run on site |
| Calibrated nozzle TCP and bed Base | Not done; CAD estimates only |
| Physical TCP speed | Not measured; not controlled by the software |

Safety rules for every session:

- Someone stays at the cell with the smartPAD stop within reach whenever heat, feed or motion is active.
- Use one thermal console at a time.
- If a command cannot be delivered or a stop cannot be confirmed, cut heater and drive power locally. Do not wait for a console reply.
- Never send `RESET` in a loop. A fault that returns after one reset means stop and investigate.

## System overview

```mermaid
flowchart TB
    mac["Operator Mac<br/>192.168.123.222<br/>direct Ethernet"]
    ubuntu["Ubuntu PC, ROS Noetic<br/>192.168.123.1 · SSH from Mac<br/>172.31.1.77 · ROS Master :30001<br/>192.168.1.2 · thermal network<br/>MoveIt, circle demo, console"]
    robot["KMR iiwa arm<br/>Sunrise ROS application<br/>smartPAD: stop, override<br/>robot IP unconfirmed"]
    nozzle["Nozzle board<br/>192.168.1.10:8888<br/>Heater, RTD, fan, feed"]
    bed["Bed board<br/>192.168.1.11:8888<br/>Heater, 8 s lease"]
    mac -- SSH --> ubuntu
    ubuntu -- ROS --> robot
    ubuntu -- "TCP, one command per connection" --> nozzle
    ubuntu -- "TCP, one command per connection" --> bed
```

All commands run on the Ubuntu PC. The thermal console needs no ROS; arm planning and execution need the ROS Master and MoveIt.

| Component | Location or version |
| --- | --- |
| Thermal console package | `/home/yfl/CAIS_WS/src/kmriiwa_thermal_demo` |
| Circle path package | `/home/yfl/CAIS_WS/src/kmriiwa_circle_demo` |
| Nozzle firmware | `8774efefebb827bc72b6c854ee2ec572e6c58946` (Arduino Mega 2560 + W5100) |
| Bed firmware | `117fef51761607cdc6549ce0304adc2e8ed67e03` |
| MoveIt group, frames | `kmriiwa_manipulator`, `kmriiwa_link_0` → `kmriiwa_link_ee` |
| Source code | [GitHub `fix-all` branch](https://github.com/cais-psu/3D_Printing_KUKAarm/tree/fix-all) |

## Pre-start checklist

Complete every item before heating or moving the arm.

- [ ] Bed, nozzle and arm area clear of tools, cables and people.
- [ ] External feed gate is OFF.
- [ ] Ubuntu thermal interface is up: `ip -br addr` shows `192.168.1.2`.
- [ ] Both boards answer in read-only mode (below): `STATE=ok`, all outputs zero.
- [ ] No other thermal console is open.
- [ ] For arm work: ROS Master, KMR bringup and the Sunrise ROS application are running.
- [ ] smartPAD in reach; program override set to the station-approved value.

Read-only status check (no ROS needed):

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
python3 scripts/thermal_demo.py --read-only
```

At the `thermal>` prompt, run `status all`, confirm both boards, then `quit`.

Note: the Ubuntu system clock is currently wrong (it reads June 2024). File dates and ROS log timestamps on that machine are unreliable until it is fixed.

## Heated bed control

The bed turns itself off after **8 seconds** without an accepted command, so keep a `watch` running while it heats. The configured maximum target is 60 °C.

Open the control console:

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
python3 scripts/thermal_demo.py --config config/devices.ethernet.json --control
```

Paste both lines together so monitoring starts within the lease window:

```text
temp bed 40
watch bed
```

Expect `STATE=ok`, `SET=40.0` and a rising temperature. Ctrl+C leaves `watch` but **does not** turn the bed off. To stop heating:

```text
off bed
status bed
```

Confirm `SET=0.0` and `DUTY=0`.

Behaviour to know:

- A `STATUS` renews the lease but never restores an expired target. After `STOP_REASON=lease`, send `temp bed` again.
- More than 80% output for 45 s with less than 2 °C rise latches `heater_runaway` and turns the bed off.
- Range, jump, over-temperature and loop-stall guards are always active.

One-time reset after a latched bed fault (heater off, no target set). Stop if it does not print `RESET: OK` and `STATE=ok`:

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
PYTHONPATH="$PWD/src" python3 - <<'PYRESET'
from kmriiwa_thermal_demo.protocol import Board, load_devices
with Board(load_devices("config/devices.ethernet.json")["bed"]) as bed:
    bed.off()
    bed._request("RESET")
    print("RESET: OK")
    s = bed.status()
    print(s.raw)
    if s.state != "ok" or s.target_c != 0 or s.heater_pct != 0:
        raise SystemExit("Bed not ready. Do not start heating.")
PYRESET
```

## Nozzle control

Filament feed starts only when the nozzle is hot (≥170 °C measured **and** target), the RTD reading is valid, and the external feed gate is off. The configured maximum nozzle target is 230 °C.

### Heating and fan

In the same control console used for the bed:

```text
temp nozzle 200
fan nozzle 35
watch nozzle
```

Use 200 °C for PLA unless the material sheet says otherwise. `fan nozzle 35` sets 35% PWM, not a measured speed. Wait until the temperature is steady and `STATE=ok` before feeding.

### Filament feed

Feed speed is **filament length per second** (mm/s), allowed range 0.4–10 mm/s.

| Command | Effect |
| --- | --- |
| `feed nozzle 1.0 3` | Timed feed: 1 mm/s for 3 s (1–5 s allowed). Use this to check extrusion first. |
| `feed nozzle 1.0` | Continuous feed while this console renews a 1.5 s lease |
| `feed nozzle 0` | Stop feed |

Continuous feed stops by itself if the console stops renewing (closed, frozen, network lost) within 1.5 s. A single bad RTD sample pauses feed; if no valid sample arrives within 500 ms the feed ends with `sensor_stale`.

### Faults

- Five RTD faults inside a rolling 3 s window latch `STATE=rtd_fault`, zero heat and feed, and set `STOP_REASON=rtd`.
- More than 80% demand for 20 s with less than 2 °C rise latches `STOP_REASON=runaway`.
- `RTDERR` counts confirmed fault episodes; `RTDFILT` counts discarded single samples. Both stay non-zero after a reset until power cycling.

One-time nozzle reset (gate must be off; sets no target and no feed). Do not repeat if `rtd_fault` comes back:

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
PYTHONPATH="$PWD/src" python3 - <<'PYRESET'
import time
from kmriiwa_thermal_demo.protocol import Board, load_devices
with Board(load_devices("config/devices.ethernet.json")["nozzle"]) as nozzle:
    if nozzle.status().gate is not False:
        raise SystemExit("Turn the external feed gate OFF before resetting.")
    nozzle.off()
    nozzle._request("RESET")
    print("RESET: OK")
    time.sleep(0.5)
    s = nozzle.status()
    print(s.raw)
    if (s.state != "ok" or s.target_c != 0 or s.heater_pct != 0 or
            s.jog_rate != 0 or s.feed_request != 0 or s.gate is not False):
        raise SystemExit("Nozzle not ready. Keep heating and feed stopped.")
PYRESET
```

Expected: `RESET: OK`, `STATE=ok`, `SET=0.0`, `PWM=0`, `ACTIVE=0.000`, `GATE=0`.

## Arm path

The arm draws stacked circles starting from its **current pose**: the start point is the point of maximum X on the first circle, orientation is kept, and each layer rises by `layer_step` along +Z of `kmriiwa_link_0`. Always preview before executing.

### Terminal A: MoveIt (only if the planner is not already running)

```bash
source ~/CAIS_WS/devel/setup.bash
export ROS_IP=172.31.1.77
export ROS_MASTER_URI=http://172.31.1.77:30001
source ~/CAIS_WS/maintenance/kmriiwa_moveit_controller/noetic_1.1.16/enable.bash
roslaunch kmriiwa_moveit move_group.launch
```

Wait for `Added FollowJointTrajectory controller for /kmriiwa/arm/manipulator_controller`.

### Terminal B: check the arm

```bash
source ~/CAIS_WS/devel/setup.bash
export ROS_IP=172.31.1.77
export ROS_MASTER_URI=http://172.31.1.77:30001
rosservice type /kmriiwa/compute_cartesian_path
rostopic echo -n 1 /kmriiwa/arm/state/RobotStatus
```

Required: `motion_enabled: True`, `axes_mastered: True`, `safety_state_enabled: False`.

### Preview

```bash
rosrun kmriiwa_circle_demo follow_circle_node.py \
  _radius:=0.02 _layers:=5 _layer_step:=0.0002 _execute:=false
```

Wait for `Complete plan`. In RViz set fixed frame `kmriiwa_link_0` and add the Path `/kmriiwa_circle_demo/tcp_path`. Check clearance for nozzle, bracket and cables, then Ctrl+C.

### Execute

1. On the smartPAD, select the Sunrise ROS application and set program override to the station-approved value (for example 10% or 5%). Check the **Effective** override.
2. Confirm heaters and feed are in the state the procedure requires, and the arm is still at the previewed start pose.
3. Run:

```bash
rosrun kmriiwa_circle_demo follow_circle_node.py \
  _radius:=0.02 _layers:=5 _layer_step:=0.0002 \
  _execute:=true _keep_alive:=false
```

The node replans from the current pose and sends one trajectory. Use the smartPAD stop for a physical stop; Ctrl+C is not a verified stop.

Notes:

- Add `--allow-unreferenced-axes` only with explicit station-maintainer approval for that run. It accepts `False` GMS and position-referencing readings; all other checks still apply.
- The trajectory limit is 500 joint points. Five layers at 60 samples is 304 targets.
- `bed_circle_preview.launch` (measured bed position) is preview only and refuses execution until the TCP and bed Base are calibrated.
- `follow_circle_node.py` exists only in the Ubuntu workspace, not yet in the GitHub `fix-all` branch.
- Each run writes `report.json` and path files under `~/.ros/kmriiwa_circle_demo/`.

## Five-layer circle print at 1 mm/s feed

This is a first deposition test with feed and arm started by hand. Expect timing error at start and end; the goal is to see whether material flows and layers bond.

### Match feed to arm speed

Filament feed sets the volume flow; the arm sets the path speed. They match when:

```math
v_{path} = \frac{\pi (d_f/2)^2 \, v_{feed}}{w \cdot h}
```

With 1.75 mm filament (d_f), 1 mm/s feed, 0.4 mm line width (w) and 0.2 mm layer height (h), the arm must move at about **30 mm/s**. The path speed is not set by the software: measure it.

| Quantity | Value |
| --- | --- |
| Circle radius | 20 mm (125.7 mm per layer) |
| Layers × layer height | 5 × 0.2 mm |
| Total path | about 629 mm |
| Print time at 30 mm/s | about 21 s |
| Filament used at 1 mm/s | about 21 mm |

### Procedure

1. **Dry run, cold.** Heaters off, gate off. Run the Arm path preview and execute with `_layers:=5 _layer_step:=0.0002`. Time the motion with a stopwatch (T seconds). Path speed = 629 / T mm/s.
2. **Adjust.** If the measured speed is far from 30 mm/s, change the smartPAD override, or change the feed rate (0.4–10 mm/s) to match the formula. Record the chosen values.
3. **Position the start.** Using the smartPAD, put the nozzle at the circle start point, a first-layer gap above the bed (use a 0.2–0.3 mm feeler gauge). Record the gauge thickness.
4. **Heat.** In the control console: `temp bed 40`, `temp nozzle 200`, `watch all`. Wait for steady temperatures and `STATE=ok` on both boards.
5. **Test extrusion.** Lift the nozzle clear, run `feed nozzle 1.0 3`, confirm a clean strand, remove it, return to the start point.
6. **Print.** In the console: `feed nozzle 1.0`. Immediately in Terminal B: the Execute command with `_layers:=5 _layer_step:=0.0002`.
7. **Stop feed.** When the arm stops, enter `feed nozzle 0` at once.
8. **Shut down.** Follow the Shutdown section.

If feed stops early (RTD pause, `sensor_stale`, lease timeout), let the arm finish or stop it with the smartPAD. Do not restart feed mid-path.

## Shutdown and emergency stop

**Emergency:** press the smartPAD stop for the arm. For heat and feed, if the console does not confirm within a few seconds, cut heater and drive power locally.

Normal shutdown, at the `thermal>` prompt:

```text
feed nozzle 0
off all
status all
quit
```

Confirm nozzle `SET=0.0 PWM=0 ACTIVE=0.000` and bed `SET=0.0 DUTY=0`. `off all` keeps the fan setting; leave the fan on until the nozzle has cooled, then `fan nozzle 0`.

`quit` also stops feed and heaters started in that console. `off` does not make an active external feed gate safe: keep the gate off at all times.

## Troubleshooting

| Symptom | Likely meaning | Action |
| --- | --- | --- |
| `STOP_REASON=lease` on bed | No command for 8 s | Send `temp bed` again and keep `watch bed` running |
| `STATE=rtd_fault`, `STOP_REASON=rtd` | Five RTD faults in 3 s | Stop. Check RTD wiring. One nozzle reset only |
| Feed shows `PAUSE=rtd_fault` | One bad RTD sample during feed | Resumes if a valid sample arrives within 500 ms |
| Feed stopped, `sensor_stale` | No valid RTD sample within 500 ms | Stop feed; check status before restarting |
| Feed stopped, `lease_timeout` | Console stopped renewing | Check network and that only one console is open |
| Feed refused, `temperature_low` / `target_low` | Nozzle below 170 °C | Wait for the nozzle to heat |
| `STOP_REASON=runaway` / `heater_runaway` | Heater on, no temperature rise | Stop. Check heater power and sensor placement |
| `ConnectionResetError 104` | Nozzle TCP reset (known issue) | Run `status all`; if outputs are not confirmed zero, cut power locally |
| No reply from 192.168.1.10/.11 | Thermal network down | Check `ip -br addr` shows 192.168.1.2; check cables |
| Plan rejected: too many points | Over 500 joint points | Reduce layers or `samples_per_circle` |
| Plan rejected: start drift | Arm moved after planning | Replan from the current pose |
| Execution refused: not ready | `RobotStatus` check failed | Check motion enabled, mastering, safety state on the smartPAD |

Useful diagnostics in the console: `status nozzle` shows `STOP_REASON`, `PAUSE`, `RTDERR` and `RTDFILT`.

## Quick reference

### Thermal console commands

| Command | Purpose |
| --- | --- |
| `status all` | Temperatures, targets, outputs, diagnostics |
| `watch all` / `watch bed` / `watch nozzle` | Read every second; Ctrl+C returns to the prompt (heat stays on) |
| `temp bed 40` | Bed target 40 °C (max 60) |
| `temp nozzle 200` | Nozzle target 200 °C (max 230) |
| `fan nozzle 35` | Fan 35% PWM |
| `feed nozzle 1.0 3` | Timed feed, 1 mm/s for 3 s |
| `feed nozzle 1.0` | Continuous feed, 1 mm/s |
| `feed nozzle 0` | Stop feed |
| `off bed` / `off nozzle` / `off all` | Heat and feed off (fan kept) |
| `quit` | Stop what this console started and exit |

### Arm path parameters

| Parameter | Default | Print value |
| --- | --- | --- |
| `radius` | 0.02 m | 0.02 m |
| `layers` | 3 | 5 |
| `layer_step` | 0.005 m (preview only) | 0.0002 m |
| `samples_per_circle` | 60 | 60 |
| `plane` | `xy` | `xy` |
| `tcp_offset_xyz` | `[0, 0, 0]` | Calibrated TCP still needed (CAD estimate `[-0.060, 0, 0.1557]` m) |
| `execute` | `false` | `true` only after preview |

### Limits and timeouts

| Item | Value |
| --- | --- |
| Bed max target | 60 °C |
| Nozzle max target | 230 °C |
| Feed minimum temperature | 170 °C (measured and target) |
| Feed speed range | 0.4–10 mm/s |
| Timed feed duration | 1–5 s |
| Bed command lease | 8 s |
| Nozzle feed lease | 1.5 s |
| RTD fault latch | 5 faults in 3 s |
| Arm trajectory limit | 500 joint points |
| Max start drift | 0.02 rad per joint |
