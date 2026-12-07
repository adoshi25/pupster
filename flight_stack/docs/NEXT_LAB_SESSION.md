# Next lab session: from switch map to a checked golden.parm

Written 2026-11-30 for the student and whoever helps (a person or an agent). Everything here is
bench work: **props off the whole session**. Each hardware command is read-only unless it says
otherwise, and the student OKs each one before it runs. Claude never writes parameters to the
board; the student loads them in QGroundControl.

Port: `/dev/cu.usbmodem101` on the laptop, or the `/dev/serial/by-id/usb-ArduPilot_RadiolinkF405_...`
path on the Pi. Only one program on the port at a time: close QGroundControl before running these.
Commands run from `flight_stack/` with its `.venv`.

## 0. Before you start (5 min)
- Props off. Battery in only for the steps that say so (the receiver is powered from it).
- Transmitter charged and on.
- Bring: the receiver's model name (label), a pen.

## 1. Switch map and receiver failsafe (battery IN, props off, about 15 min)
What it sends: RC_CHANNELS read requests only, nothing else (`flight/hw/rc_listen.py`).
```sh
.venv/bin/python -m flight.hw.rc_listen --port /dev/cu.usbmodem101 --props-off-battery-in --seconds 60
```
During the 60 s, in this order:
1. Flip the **mode switch** through every position, slowly, twice.
2. Flip the switch you want as the **kill** switch, twice.
3. Flip the switch you want as the **authority** switch, twice.
4. Leave the sticks alone for 10 s.
5. For the last 15 s, **switch the transmitter off**.

What to read in the summary:
- "switches in the order they first moved": the mode, kill and authority channels, with a suggested
  `python -m flight.params.channels --set mode=.. kill=.. authority=..` line. Check it against what you flipped.
- Each switch's kind: the mode switch should be 3-position (about 1000 / 1500 / 2000).
- "ArduPilot declared a radio failsafe during this run" after the transmitter went off: **good**, the
  receiver stops or flags its frames (D-radio-2). If that line is missing, the receiver holds its last values
  or sends set positions: set its failsafe on the transmitter (D-radio-3: authority OFF, throttle low,
  mode to the LAND position), then repeat this step until it appears.
- "longest stretch with every channel exactly frozen": with the transmitter on this should be short (the sticks
  jitter by a microsecond or two). A long frozen stretch only after the switch-off means the receiver holds
  its values. Write both numbers down; they decide whether the Pi could ever spot a holding receiver.
- "protocol: ..." if ArduPilot printed it (plug the battery in during a run to catch it), else the receiver label.

Hints from lab 1 (not proof): the board has `FLTMODE_CH` 6 and an arm/disarm switch (`RC5_OPTION` 153)
on ch5, and at rest ch5 and ch6 read 1025 while ch7 and ch8 read 1515. A previous owner probably had the
mode switch on ch6 and an arm switch on ch5. Decide with the team whether to keep an arm/disarm switch:
the supervisor doesn't watch it, and it can disarm in the air.

## 2. Apply the map in the repo (laptop, no hardware, 5 min)
```sh
.venv/bin/python -m flight.params.channels --set mode=6 kill=8 authority=7          # your numbers; dry run
.venv/bin/python -m flight.params.channels --set mode=6 kill=8 authority=7 --write
.venv/bin/python -m flight.params.propose params/live_lab1.parm params/proposed.parm
.venv/bin/python -m flight.params.channels params/live_lab1.parm   # "after proposed.parm: no channel problems"
.venv/bin/python -m pytest -q flight/tests                          # all pass
```
Remove the "CHANNEL LAYOUT NOT SETTLED" notes in `safety_params.yaml` once the map is confirmed. Commit.
SITL can be re-run later (`PYTHONPATH=. .venv/bin/python -m flight.sitl.scenarios`, about 15 min).

## 3. Load the parameters (student, QGroundControl, battery unplugged, 15 min)
- Open `params/proposed.parm` and read every line with its comment. The ones that matter most:
  `FS_OPTIONS` 0 (the GCS failsafe lands), `FENCE_MARGIN` 1 (AltHold can climb at all), `RC_FS_TIMEOUT` 0.2
  (D-radio-1), the channel lines, and `RC<mode>_OPTION` 0 (the mode channel can't carry an aux function).
- Load it, reboot the FC (unplug USB), then in QGC check there is no "Mode channel and RCn_OPTION conflict"
  pre-arm message.
- Export the full parameter list as `flight/params/golden.parm`.

## 4. Check what the board really has (battery unplugged, 5 min)
What it sends: PARAM_REQUEST_LIST and single parameter reads only (`flight/hw/param_dump.py`).
```sh
.venv/bin/python -m flight.hw.param_dump --port /dev/cu.usbmodem101 --props-off-battery-unplugged --out params/live_lab2.parm
.venv/bin/python -m flight.params.check flight/params/golden.parm params/live_lab2.parm   # 0 safety-critical differences
.venv/bin/python -m flight.params.channels params/live_lab2.parm                        # no channel problems
```

## 5. Failsafe checks on the bench (battery in, props OFF, student, 15 min)
Each one, watching QGC's messages:
- Transmitter off: "Radio Failsafe" within about a second.
- Kill switch: "MotorEStop HIGH" / LOW.
- Authority switch: RC Override Enable on and off (QGC RC page, or `rc_listen`).
- Mode switch: STABILIZE / ALT_HOLD / LAND in its three positions.
- Transmitter on for 3 minutes: no "Radio Failsafe" at all (no dropouts of 0.2 s or more).

## 6. The service on the bench (battery unplugged, props off, 10 min)
What it sends: heartbeats, stream requests and parameter reads. It would only arm if someone asked for a hop
and the pilot switched authority on, and with the battery out its preflight refuses anyway (battery checks).
Don't ask for a hop in this step.
```sh
.venv/bin/python -m flight.service --serial /dev/cu.usbmodem101 --props-off-battery-unplugged
```
In another shell, `FlightClient().status()` (or Gemini's `flight_status`): it should connect, read every
parameter, and list only the battery checks as failing. Look at `recent_events` for any loop overrun.

## What to bring back to the repo
- The switch map, the receiver model and protocol, and its failsafe result (step 1).
- `params/live_lab2.parm` and `flight/params/golden.parm`.
- Any surprise, written into `STATUS.md` with the time.

After this session the open items are the outdoor GPS check, calibrations and the props-off motor test
(HANDOFF section 7), then the tethered hover (`TEST_CARD_hover.md`).
