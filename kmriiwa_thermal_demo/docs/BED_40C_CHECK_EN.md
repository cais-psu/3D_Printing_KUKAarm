# Bed fault reset and supervised 40 C check

Run these commands on Ubuntu. No ROS Master or firmware upload is needed. This procedure sends no nozzle, fan, filament-feed or robot commands. Keep someone at the bed; run one check, not a repeating RESET loop. It does not repair a failed heating power path.

## 1. End the previous thermal-console session

If a console is watching, press Ctrl+C to leave watch. Finish any other thermal work before closing that console. The quit command can also stop nozzle heating/feed started in the same console, so do not close an ongoing experiment merely to perform this check. Use only one thermal console during this check.

## 2. Turn the bed off, reset once, and verify its state

Run this in Ubuntu Terminal. RESET is a firmware command; the interactive console has no reset command. The existing protocol client sends one command per TCP connection and retains its connection-close spacing. No heating target is set by this block.

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
PYTHONPATH="$PWD/src" python3 - <<'PYRESET'
from kmriiwa_thermal_demo.protocol import Board, load_devices

with Board(load_devices("config/devices.ethernet.json")["bed"]) as bed:
    bed.off()
    bed._request("RESET")
    print("RESET: OK")
    status = bed.status()
    print(status.raw)
    if status.state != "ok" or status.target_c != 0 or status.heater_pct != 0:
        raise SystemExit("Bed not ready. Do not start heating.")
PYRESET
```

Continue only if it prints RESET: OK and STATE=ok with SET=0.0 and DUTY=0. If any command is rejected, times out or loses its reply, stop here. Do not automatically resend RESET or proceed to heating.

## 3. Open the Ethernet control console

```bash
cd /home/yfl/CAIS_WS/src/kmriiwa_thermal_demo
python3 scripts/thermal_demo.py --config config/devices.ethernet.json --control
```

At the thermal> prompt, paste both lines together so monitoring starts immediately:

```text
temp bed 40
watch bed
```

Watch the reported temperature and the actual bed warming. STATE should remain ok; target should be 40.0 C. If heating is refused, communications fail, the temperature behaves unexpectedly, or the bed still does not warm, end this check rather than repeatedly resetting.

## 4. Stop heating

Press Ctrl+C once to leave watch. This does not turn heating off. At thermal>, enter:

```text
off bed
status bed
quit
```

Verify target 0.0 C and heater output 0%. If OFF cannot be delivered or shutdown cannot be confirmed, use the bed's physical power disconnect locally.

## Protections remain enabled

- No-rise protection: more than 80% commanded output for over 45 seconds with less than 2 C rise latches heater_runaway and turns the bed off.
- Communication timeout: eight seconds without an accepted complete command turns heat off. The one-second STATUS polling in watch bed renews that lease; it does not disable it. A later STATUS does not restore an expired target. Waiting over eight seconds between temp bed 40 and watch bed can therefore turn the target back to zero.
- Temperature range/jump/overtemperature and the independent foreground-stall guard remain active. No firmware settings or thresholds are changed by these commands.

No heating/reset commands were run remotely while preparing this guide. The earlier no-rise event and intermittent TCP resets remain recorded; this is an operator-run diagnostic, not a claim that those faults are repaired.
