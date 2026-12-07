# Status (Flying Pupper flight software)

Updated 2026-11-28 during the night-2 run. Details: `PROGRESS.md` (milestones), `DECISIONS.md`, `ASSUMPTIONS.md`.

## Drone battery
5200 mAh 100C 6S (22.2 V), confirmed by the student. It replaced the 2200 mAh guess everywhere:
- `flight_stack/flight/config.py`;
- the fake vehicle's pack;
- `flight/params/safety_params.yaml`;
- the three test cards in `flight_stack/docs/`.

Supervisor rules (proposals):
- arm at 4.0 V/cell or more, resting;
- land at 70% used (3640 mAh), or under 3.5 V/cell under load for more than 1 s, or at 3.3 V/cell;
- at most 180 s armed per pack;
- a hop needs 200 mAh and 30 s of pack time left.

ArduPilot backup: LOW_MAH 1300, CRT_MAH 780, ARM_MAH 1700, sag-compensated voltage failsafes.

Estimate: 4.9 to 5.5 min of hover to the land mark. A 3 s hop is about 90 mAh and 8 s armed.

## Tests (all passing)
- flight_stack: 347 tests. 26/26 end-to-end scenario runs, plus all 26 again with 1 Hz heartbeats.
- gemini_pupper_work: `lab/test.py robot` 36/36, `robot/test_flight_tools.py` 42/42.

## Done tonight
- N1 baseline.
- N2 battery (now for the 5200 pack).
- N3 link liveness.
- N4 serial transport.
- N5 part 1: Pupper battery check in `hop`.
- N6 flight pose research.
- N7 test cards.
- SITL Copter-4.7.3 built (not yet used).

## Not done yet
- N5 part 2: `stop.sh` lands first or refuses; regenerate the integration patches.
- N8 Gemini safety points.
- N9 SITL runs and the assumption review.
- MORNING_REPORT_2.

## Before connecting hardware
Only with the student present and OK. Name the port; nothing scans for one.
1. Check the pack label matches (5200 mAh, 6S).
2. Props off, drone battery unplugged, flight controller on USB:
   `cd flight_stack && .venv/bin/python -m flight.hw.inventory --port <port> --props-off-battery-unplugged`
   (pyserial is installed now). It sends only whitelisted read requests.

## Lab session 1 (2026-11-28, student present; LAB_PLAN.md)
Setup as reported by the student:
- props are ON;
- the drone battery is unplugged, so the ESCs are unpowered and nothing can spin;
- Pupper is on its stand, legs off the ground;
- the handheld transmitter is not here.

The student decided the read-only steps can go ahead with props on, because the battery is unplugged. Props come off before anything that powers the ESCs, writes to the flight controller, or tests motors.

### Verified facts
- Pupper's Pi: `pi@10.5.6.36` (also `pupper7.local`).
  - hostname pupper7, aarch64, Python 3.11.2, 86 GB free on /;
  - Python venv available (no sudo needed);
  - SSH works with the laptop's ed25519 key, installed this session; the password is not stored anywhere.
- `~/flight_stack` on the Pi:
  - copied from the laptop without .venv, caches or .git;
  - `.venv` holds pymavlink, pyserial 3.5, PyYAML and pytest (pip went through some network retries but finished);
  - tests on the Pi: 347 passed, same as the laptop.

### Log
- Step 1, safe setup: done (see above).
- Step 2, code onto the Pi: done; 347 tests pass on the Pi.
- Step 3, find the flight controller: done (read-only):
  - device: `/dev/serial/by-id/usb-ArduPilot_RadiolinkF405_360034001151353235333332-if00` -> /dev/ttyACM0 (root:dialout, rw for the group);
  - `pi` is in `dialout`, so no sudo is needed for the port;
  - SURPRISE: the board already runs ArduPilot, not Betaflight. USB says manufacturer "ArduPilot", product "RadiolinkF405" (it came up first as "RadiolinkF405-BL", the ArduPilot bootloader, then as the app; USB id 1209:5741). CONTEXT.md said Betaflight. Step 4 will read the version;
  - ModemManager is active. It can probe /dev/ttyACM* and get in the way of the port. Asked the student about disabling it;
  - nothing has the port open (fuser empty).
- Step 4, inventory: done (read-only, 4 whitelisted requests, run on the Pi; ModemManager was still active and didn't get in the way). Full report:
  ```
  firmware:  ArduPilot 4.7.3
  board:     board id 1417 (ArduPilot APJ id; RadiolinkF405 expected)
  sensors:   found gyro, accelerometer, barometer; not found compass, gps, rc receiver
  GPS:       not detected (fix type 0, NO_GPS)
  receiver:  no RC channels (receiver not bound / not connected?)
  ```
  What it means:
  - 1417 = AP_HW_RadiolinkF405 (Tools/AP_Bootloader/board_types.txt), so the right board and build;
  - 4.7.3 is the latest stable and the same release as the SITL built tonight;
  - no compass is expected (hwdef: no built-in compass, ALLOW_ARM_NO_COMPASS);
  - GPS and receiver "not found" are INCONCLUSIVE: with the battery unplugged, a GPS or receiver fed from the BEC may simply be unpowered, and the handheld transmitter isn't here.
  - Code change: `expected_firmware_prefix` (4, 6) -> (4, 7) to match the board (the fake and tests too); 347 tests pass.
- Step 5, Betaflight backup: not applicable, the board already runs ArduPilot.
- Step 6, flash: not needed (already the latest stable ArduCopter).

### Open questions
- Is there a GPS at all? Re-run the inventory with the battery in, props OFF.
- Receiver: which protocol and port? Check with the transmitter here and the battery in, props OFF.
- ModemManager is still active on the Pi; the student decides whether to disable it.
- Read-only parameter dump (student OK): `python -m flight.hw.param_dump`, a new tool. It sends only PARAM_REQUEST_LIST/READ (guarded writer), as sysid 254, with no heartbeat. Got 1100 of 1100 parameters from one request; saved to `params/live_lab1.parm`; nothing left running, port free.
  Someone has already set this board up partly:
  - battery: BATT_CAPACITY 5200, LOW/CRT_VOLT 21.0/20.4, both actions Land, BATT_MONITOR 4 (analog V+I);
  - GCS sysid: MAV_GCS_SYSID 255;
  - logs: STAT_FLTTIME 41 s total, 21 boots.
  Findings that matter:
  - Mode switch on channel 6 (FLTMODE_CH 6), not 5. FLTMODE1 Stabilize, FLTMODE6 AltHold, no Land position yet. The supervisor's config assumes mode ch5 / kill ch6 / authority ch7, so channel use has to be settled with the transmitter in hand before any of it is set.
  - FRAME_TYPE 18 = BetaFlightX motor order (we proposed 1 = X). 18 is probably right for a converted Betaflight quad with a 4-in-1 ESC. Keep it and confirm with the props-off motor test; don't switch to 1 blindly.
  - MOT_PWM_TYPE 5 = DShot300 (we proposed 6 = DShot600). Either works; leave it unless there's a reason.
  - Logging is OFF (LOG_BACKEND_TYPE 0), and ARMING_SKIPCHK 1028 skips the compass (bit 2) and logging-available (bit 10) checks. Propose LOG_BACKEND_TYPE 2 (onboard flash) and ARMING_SKIPCHK 4 (compass only).
  - Serial ports: SERIAL2 = RC input (23); SERIAL5 = GPS (5) with GPS1_TYPE 1 (auto); SERIAL3 = ESC telemetry (16); SERIAL1 = DisplayPort (42). So a GPS is probably fitted, and was unpowered with the battery out.
  - Not set up yet, as expected: no authority (RC_OPTION 46) or kill (31) switch, RC_OVERRIDE_TIME 3 (default), GCS failsafe off, radio failsafe = 1 (RTL/land default; we propose 3 = always Land), fence off, battery mAh failsafes 0, BATT_FS_VOLTSRC 0, BATT_ARM_* 0.
  - 4.7 renames and units, to fix in safety_params.yaml before writing proposed.parm:
    - ANGLE_MAX is now ATC_ANGLE_MAX in degrees (live 30; proposal 15-20);
    - PILOT_SPD_UP is in m/s (live 2.5 = our 250 cm/s, so equal);
    - LAND_SPD_MS is in m/s (live 0.5; we propose 0.35);
    - ARMING_CHECK is now ARMING_SKIPCHK (inverted);
    - AFS_ENABLE doesn't exist in this build (Advanced Failsafe not compiled in), so MAV flight termination isn't available (A19).
- Option 1, proposed parameters (laptop only, nothing sent to the board):
  - `safety_params.yaml` fixed for 4.7.3 and for what's on the board:
    - ATC_ANGLE_MAX 20 deg (renamed from ANGLE_MAX, now in degrees);
    - FRAME_TYPE 18 and MOT_PWM_TYPE 5, kept as on the board (confirm with the motor test);
    - AFS_ENABLE optional (not in this build);
    - new LOG_BACKEND_TYPE 2;
    - new FLTMODE4 = AltHold, because a 3-position switch's middle (~1500 us) falls in slot 4;
    - the RC6/RC7/FLTMODE_CH entries are marked CHANNEL LAYOUT NOT SETTLED.
  - New `python -m flight.params.propose <live.parm> <out.parm>`. It writes the safety-list values that differ from the live dump, in the firmware's own names and units, with the live value and the reason above each line.
  - `params/proposed.parm`: 23 changes against `live_lab1.parm`. The three channel lines (RC6_OPTION, RC7_OPTION, FLTMODE_CH) wait for the transmitter's switch layout.
  - Fake vehicle: FRAME_TYPE 18, MOT_PWM_TYPE 5, LOG_BACKEND_TYPE 2, FLTMODE4 2. 354 tests pass.
  - Note for loading: ARMING_SKIPCHK 0 turns every arming check on. With no compass fitted and COMPASS_ENABLE 0 the compass check should pass; if arming then complains about the compass, use 4 (skip compass only) and record it.
- Inventory again, props OFF and battery IN (new `--props-off-battery-in` bench mode with its own checklist; read-only; nothing left running):
  ```
  sensors:   found gyro, accelerometer, barometer, rc receiver; not found compass, gps
  GPS:       not detected (fix type 0, NO_GPS)
  receiver:  16 channels, rssi 255: [1519, 1511, 1031, 1512, 1025, 1025, 1515, 1515]
  ```
  What it means:
  - The receiver is powered from the battery, and works (SERIAL2 = RC input). ch3 throttle low at 1031, the other sticks centred, ch5 and ch6 low (ch6 = FLTMODE_CH, slot 1 = Stabilize).
  - RSSI 255 means "unknown", so it isn't clear whether the transmitter was linked or the receiver was sending held values. Asked the student.
  - GPS still not detected with the battery in, although SERIAL5 is set to GPS. Either none is fitted or it isn't wired to that port. Asked the student.

### GPS check (FC on the laptop's USB, battery unplugged, props off)
- Port /dev/cu.usbmodem101, nothing else had it open. Ran `python -m flight.hw.inventory --props-off-battery-unplugged` with the student's OK.
- ArduPilot 4.7.3, board 1417. Sensors found: gyro, accel, compass, baro, gps. RC receiver not found (it is fed from the battery, so expected with USB only).
- GPS detected on the GPS socket (UART5 / SERIAL5): fix type 1 (no fix), 0 satellites. Indoors, so no fix is expected. Needs a sky view to confirm it gets a 3D fix.
- 4 whitelisted read requests sent, nothing written. Port closed afterwards.

### Drone battery position and specs (2026-11-29, from the student)
- The pack now lies flat under Pupper's belly, held by 3M VHB tape. It runs from where the head starts to where the back curves. When Pupper sits, the pack touches the table. XT90 at the rear, near the ground.
- Ovonic 6S 5200 mAh, 100C (150C burst), 140 × 55 × 43 mm, 732 g, XT90/AS150.
- Open items (see HANDOFF.md section 7, step 1): a standing flight pose with more than 43 mm under the belly; leg relax would crush the pack; total flying weight still needed.

## 2026-11-30, overnight (no hardware, no lab)
Software and SITL only; nothing touched the board. Summary and next steps in the top-level HANDOFF.md;
the reasoning in DECISIONS (D-baro-1, D-land-1, D-motor-1, D-hold-1, D-sticks-1, D-climb-1, D-arm-1).
For the next bench session: `docs/NEXT_LAB_SESSION.md`. Found from the lab-1 dump: `RC5_OPTION` 153
(an arm/disarm switch on ch5), which the old proposal would have put under the mode switch.

## 2026-11-30 evening: goal "hey Pupper, hover" (in progress)

Goal: "Pupper, hover" -> safety checks -> flight pose -> pilot has LOITER selected -> arm -> slow, gentle climb
to a low hover -> brief hold -> land -> disarm. Outdoors with GPS (the team flew LOITER by hand with Pupper on).

Board facts from the user (`flight/params/golden.parm` = `flying_pupper_nov30.params`, what's on the drone):
- Don't load `proposed.parm`: it would undo AHRS_ORIENTATION 8 (Roll180), COMPASS_ORIENT 12 (Pitch180, calibrated),
  GPS on SERIAL5, GPS_AUTO_CONFIG 0, GPS_HDOP_GOOD 200, ARMING_MAGTHRESH 200.
- Switches: ch5 VrA arm/disarm (153, kept), ch6 VrB modes (Stab 1-2 / AltHold 3-4 / Loiter 5-6, no LAND slot),
  ch7 SwA kill (31, tested), ch8 SwB authority (46). `channels --set mode=6 kill=7 authority=8 --write` done.
- Differs from the safety list: PILOT_SPD_UP 1.0, FS_GCS_TIMEOUT 3, BATT_ARM_VOLT 23.5, BATT_*_MAH 0,
  ARMING_SKIPCHK 1024, LOG_BACKEND_TYPE 0 (no logs).
- With the GPS plugged in it only arms with USB connected (GPS wiring pulls 5 V down); the Pi's USB covers it.
- First connect: props off, battery in then USB, QGC closed, read-only inventory only.

Done this session: D-mode-1 (supervisor accepts LOITER with a healthy GPS; fake 33/33, unit 429/429; SITL LOITER
hover in 4 m/s wind held within 0.24 m; GPS lost in LOITER landed), channel map applied, golden.parm saved.

Still to do, in order:
1. SITL with the board's own values (PILOT_SPD_UP 1.0, FS_GCS_TIMEOUT 3, ch5 153, Loiter on slots 5-6), full suite.
2. Gentle climb: try a throttle ramp at liftoff vs the step (D-climb-1), with PILOT_SPD_UP 1.0.
3. One "hover" request in Part 7: Gemini's words ("hover", "fly"), and hop gets into the flight pose itself.
4. Decision record D-mode-1, ASSUMPTIONS, test card for the LOITER hover, HANDOFF, push.
5. On the user's OK with the drone on the Pi's USB: read-only inventory (props off, battery in then USB, QGC closed).
