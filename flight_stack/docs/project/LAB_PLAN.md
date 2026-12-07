# Lab session 1: hardware connected, props OFF

You are Claude Code on the student's laptop, in manual permission mode. The student is here with
you. For the first time there is real hardware:
- Pupper's Raspberry Pi is reachable over SSH;
- the drone's flight controller (Radiolink F405) will be plugged into one of Pupper's USB ports.

Go one step at a time. At every checkpoint, stop, summarize what happened in plain words, and wait
for the student.

"ROOT" is the folder this kit was copied into. Before step 1, read:
- `ROOT/MORNING_REPORT.md`, and `MORNING_REPORT_2.md` if it exists;
- `flying_pupper_overnight/context/CONTEXT.md` and `DESIGN.md` §6–§10;
- `flight_stack/README.md`.

## Rules for a hardware session
1. **Props stay off for the whole session.** Ask the student to confirm "props off" before step 3,
   and again before anything that powers the ESCs (drone battery plugged in).
2. **You may run read-only commands, after the student approves each one:** listing devices,
   reading logs, the inventory tool, reading telemetry.
3. **The student does anything that can change the flight controller.** That means flashing, loading
   or writing parameters, calibrating, entering a CLI, arming, and motor tests. You may run one of
   these only after the student says yes to that exact command in this conversation.
4. **One program on the flight controller's port at a time.** Close it before starting another.
5. **On the Pi, work only in `~/flight_stack`,** with a virtual environment there. Don't change the
   robot's software, start or stop the robot stack, or move Pupper's legs unless the student asks;
   the course's AGENTS.md rules apply.
6. **If something needs sudo, the student runs it.** Examples: python3-venv, the dialout group,
   removing ModemManager. Tell them the exact command and why.
7. **SSH: non-interactive commands only** (`ssh <host> '<command>'`). Nothing may be left running in
   the background at the end.
8. **Record every result** in `flight_stack/STATUS.md` (create it if it's missing: where things
   stand, verified facts, open questions, a log) and commit at each checkpoint.
9. **Never weaken a check or limit** to get past a step.

## Steps

### 1. Safe setup (checkpoint)
Ask the student to confirm all of these:
- props removed and stored;
- drone battery unplugged;
- Pupper lying down, with the robot stack stopped unless they need it;
- the transmitter charged and nearby.

Ask for the SSH target (`user@host`), then run
`ssh -o BatchMode=yes <host> 'hostname; uname -m; python3 --version; df -h ~'`. If key login fails,
give the student `ssh-copy-id <host>` to run once.

### 2. Code onto the Pi (checkpoint)
- Copy `flight_stack/` to `~/flight_stack` on the Pi, without `.venv`, caches or logs.
- On the Pi, create `~/flight_stack/.venv` and install the requirements plus pyserial. If creating
  the venv fails (Ubuntu needs python3-venv), stop and give the student the command.
- Run the flight-stack tests on the Pi. They use fakes only, so the count should match the laptop's.

### 3. Plug in and find the flight controller (checkpoint)
The student plugs the flight controller's USB-C into Pupper, using a cable that carries data. Confirm
props off and battery unplugged. Then on the Pi run `ls -l /dev/serial/by-id/` and `groups`, plus
`dmesg | tail -n 30` if it works without sudo. Use the `/dev/serial/by-id/...` path from then on.

If something's wrong:
- No device: try another cable (charge-only cables are common), then another port.
- Permission denied: the user isn't in the dialout group. The student runs
  `sudo usermod -aG dialout $USER`, then logs out and back in.
- Port busy, or it drops out: check `systemctl is-active ModemManager` and tell the student.

### 4. Inventory, read-only (checkpoint)
Run the inventory tool on the Pi against the by-id path, with its required confirmation flag. Paste
the full report into STATUS.md: firmware, version, board, sensors, receiver status. Explain anything
surprising in plain words. If the transmitter is on and bound, the receiver status should show it.

### 5. Betaflight backup, only if it's Betaflight (checkpoint)
The configurator runs on the laptop, so the student moves the USB-C cable from Pupper to the laptop.
Walk them through Betaflight Configurator (desktop app, or the web app in Chrome or Edge):
1. Connect.
2. Open the CLI tab.
3. Run `diff all` and save the output.

Check the file, copy it to `flight_stack/params/betaflight_backup.txt`, and commit. Also note which
flight modes are set up (is Angle mode there?) and the receiver protocol. Change nothing.

### 6. Optional: flash ArduPilot (only if the student chooses; checkpoint)
Explain the choice:
- Flashing now lets props-off setup and bench tests continue while flight approvals are pending.
- It's reversible, because the step 5 backup restores Betaflight.
- The downside: the first lift check would then be on an untuned ArduPilot instead of the
  known-good Betaflight setup.

If they choose to flash:
1. Check ArduPilot's current docs for the first DFU flash of a board that has a Betaflight
   bootloader.
2. Get the latest stable ArduCopter `RadiolinkF405` `*_with_bl.hex` from firmware.ardupilot.org.
3. Give the student step-by-step instructions for a DFU tool on their OS. Prefer one that's already
   installed or web-based, and ask before installing anything.

Afterwards the cable goes back to Pupper; re-run the inventory tool to confirm ArduPilot is running.

### 7. Optional: first ArduPilot setup, props off (checkpoint after each item)
**The ground station** runs on the laptop: QGroundControl on macOS or Linux, Mission Planner on
Windows. Connect it either straight to the flight controller by USB, or through the Pi with MAVProxy
forwarding to the laptop on UDP 14550. Use MAVProxy only with the student's OK, and stop it
afterwards.

**Sources:** DESIGN.md §10 and `flight_stack/flight/params/safety_params.yaml`, using the renamed
4.7 parameter names where the reports found them.

**Order:**
1. Frame type.
2. RC calibration.
3. Flight modes on the mode switch: Stabilize, AltHold, Land.
4. Kill switch: RCx_OPTION 31 or 165.
5. Authority switch: RCx_OPTION 46.
6. Battery monitor: 5200 mAh, with the cell count (6S expected) confirmed on the label.
7. Failsafes.
8. Accelerometer calibration. The six-position version is easiest with the drone off Pupper;
   otherwise check ArduPilot's option for vehicles too big to turn over. Then level calibration with
   the whole assembly sitting level.
9. ESC protocol.
10. Motor order and direction test: drone battery in, props OFF, and the student's hand on the
    kill switch.

**Parameter file workflow:**
1. You write the proposed values, with reasons, to `flight_stack/params/proposed.parm`.
2. The student loads them in the ground station.
3. The student exports `golden.parm`.
4. Run the checker against it.

### 8. Later: supervisor bench tests
Not today, unless step 7 is completely done and the student asks. That's PLAN.md step 16, and it
needs night 2's serial transport.

### 9. Never in the lab: anything with props on
The lift check, hovers and hops happen outdoors, with approvals, the tether and the test cards.

## End of session
- Update STATUS.md: what was done, the device path, the inventory report, the backup, which firmware
  is on the board now, and open questions.
- Commit.
- Check that nothing is still running on the Pi.
- Tell the student what the next session needs.
