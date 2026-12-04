# Heated bed and nozzle control

Start the controller from the Ubuntu terminal at the equipment.

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
python3 scripts/thermal_demo.py
```

The default session controls the Ethernet boards in `config/devices.ethernet.json`. Startup reads board status. Enter a command at the prompt to change a heater target or the fan.

| Command | Use |
| --- | --- |
| `devices` | Show configured devices, addresses, and temperature limits. |
| `status all` | Read measured temperatures, targets, and heater output. Use `status bed` or `status nozzle` to select one board. |
| `temp bed 40` | Set the heated bed target to 40 °C. |
| `temp nozzle 130` | Set the nozzle target to 130 °C for a heating check. |
| `fan nozzle 35` | Set the nozzle fan to 35% PWM. Enter an integer from 0 to 100. |
| `feed nozzle 1.5` | With the updated nozzle firmware, start continuous feed at 1.5 mm/s. |
| `feed nozzle 1.5 2` | Run a two-second jog at 1.5 mm/s. |
| `feed nozzle 0` | Stop manual feed and check the reported rate. |
| `watch all` | Refresh the status display. Press Ctrl+C to return to the prompt. |
| `off all` | Turn off the heaters. The fan keeps its current setting. |
| `quit` | Stop manual jogs and turn off heaters set in this session, then exit. |
| `help` | Show the available commands. |

The default Ethernet configuration limits targets to 60 °C for the bed and 230 °C for the nozzle. Before heating the nozzle, check the RTD wiring and temperature feedback, disable the external filament feed gate, and confirm that `status nozzle` reports the gate as `0`. After an adjustment, check `status` before retrying any command that timed out. When finished, enter `off all`, use `status all` to verify zero targets and heater output, then enter `quit`. If shutdown cannot be confirmed, check the heater at the equipment.

For printing temperatures, use the filament manufacturer's recommendation and verify the installed hotend's temperature rating. [Prusa filament material guide](https://help.prusa3d.com/filament-material-guide)

## Manual filament feed

The original nozzle firmware uses its external gate and analog input for continuous feed. To use the terminal `feed` command, upload [the updated nozzle sketch](firmware/extruder_node/extruder_node.ino) to the nozzle's Arduino Mega 2560 over USB. Select the nozzle board's port in Arduino IDE and close its serial monitor before starting the thermal console. The sketch uses the Ethernet and Adafruit MAX31865 libraries. Verify zero heater targets and outputs and close the thermal console before uploading.

Restart the console over Ethernet and run `status nozzle`. Look for `Continuous feed supported`. The controller accepts 0.4–10 mm/s. Omit the duration for continuous feed or enter 1–5 seconds for a timed jog. Both modes require an inactive external gate, valid temperature feedback, and a measured nozzle temperature and target of at least 170 °C. The displayed manual feed rate comes from the board. Observe the filament at the equipment to verify travel.

Use `feed nozzle 0` to stop manual feed or `off nozzle` to stop it and turn off heat. The board also stops continuous feed if it goes 1.5 seconds without a keepalive. The first RTD fault pauses continuous feed and sets heater output to zero. The motor resumes only on a fresh, valid reading of at least 170 °C within 500 ms of the first fault, with a target of at least 170 °C, an inactive external gate, and a live console lease. After that window, the motor stays stopped. Five consecutive RTD faults end the feed session with `rtd_fault`. A valid reading that arrives after the window ends the paused session with `sensor_stale`. Timed jogs stop on the first RTD fault.

Heater control resumes only on a valid temperature sample. Ten consecutive RTD faults clear the target and latch the heater off until reset. The external analog feed also stops during invalid RTD readings. It follows the external gate again once a valid sample passes the temperature checks. The RTD fault sample count in `status nozzle` is cumulative. Confirm the hotend rating before heating for a feed test. [Original nozzle firmware](https://github.com/cais-psu/3D_Printing_KUKAarm/blob/0933da52dc42983a0212b5a4731fdb199820c6cf/extruder_node.ino)

Run `status nozzle` to see whether feed is paused. If the session ends unexpectedly, check `Last manual feed stop` before starting another feed.

## Ethernet setup

Connect Ubuntu and the Arduino boards to the same Ethernet switch. The default endpoints are `192.168.1.11:8888` for `bed` and `192.168.1.10:8888` for `nozzle`. Update `endpoint` in the configuration if the boards use other addresses.

For an Ubuntu connection on `enp111s0`, use `ip -br -4 addr show dev enp111s0` to check the interface. If `192.168.1.2/24` is missing, add it alongside the existing Mac synchronization address. The added address may disappear after a restart or reconnect.

```bash
sudo ip addr add 192.168.1.2/24 dev enp111s0
```

The nozzle sketch sets shared-SPI chip selects idle before initializing
Ethernet, then starts the MAX31865. Startup diagnostics print the Mega SS,
Ethernet, SD and RTD CS levels, detected WIZnet chip, expected IP and actual
IP readback. The firmware makes up to three startup attempts and starts the
server after detecting hardware and reading back `192.168.1.10`. The original
W5100 can legitimately report `LINK=unknown`. Verify connectivity with a
fresh Ethernet `STATUS` request.

After a failed startup, the nozzle retries once at 10-second intervals while
the heater target/output and feed are zero, the driver is disabled, and the
external gate is inactive. The next RTD/PID sample is forced due after a
retry. Thermal aborts, RTD counters and feed stop reasons retain their state.

The read-only firmware command `NETSTATUS` reports MCU uptime, initialization
readiness, idle retry count, cached chip classification and fresh IP/MAC
register reads. Its output uses the serial-reader-compatible `* ` prefix.
See [COMMANDS.txt](COMMANDS.txt) for a raw Ethernet query. This is a firmware
command, with its own shell example. The regular thermal prompt continues
to use `status nozzle` for temperature and actuator state.

If startup reports `CHIP=not_detected` and `IP=0.0.0.0`, check the shield
model, its connection to the Mega's central six-pin ICSP/SPI header, and
Ethernet CS on D10. The compiled maintenance bundle uses Ethernet 2.0.2,
Adafruit MAX31865 1.6.2 and Adafruit BusIO 1.17.4. Firmware upload commands
are in [COMMANDS.txt](COMMANDS.txt). Read-only USB status remains available
with `python3 scripts/thermal_demo.py --usb` when the board is idle.

## Other connection modes

Add `--read-only` to view the default Ethernet boards. `--config PATH` selects a different device configuration and is read-only unless you add `--control`. `--usb` discovers Arduino Mega 2560 boards and is read-only unless you add `--control`. USB uses `python3-serial` at 115200 baud. Opening a serial port can reset an Arduino, so check that the board is idle before connecting.
