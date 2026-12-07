# Test card: first tethered manual hover (ArduPilot)

Goal: a stable manual hover in ALT_HOLD on the tether; learn hover throttle, current and sag. The Pi may log
(`flight.service --serial ... --supervised-flight-test`) but the supervisor never gets authority today:
the authority switch stays OFF the whole time.
Pack: 5200 mAh 100C 6S. Expect ~45 A at hover (~9C), ~0.2 V/cell of sag.

## Roles
- Safety pilot: transmitter (sticks, mode, kill, authority OFF). Calls aborts.
- Operator: laptop, watches voltage, current, mAh used, vibration; calls out battery numbers every 30 s.
- Spotter: area and tether.

## Before arming
- [ ] Props-off setup done (motor order, direction, calibration, failsafes) and `golden.parm` checked with `flight.params.check` (no differences).
- [ ] Failsafes tested this session, props off: radio off leads to LAND; GCS heartbeat loss leads to LAND; kill switch stops motors.
- [ ] Receiver failsafe is set to no pulses (or a flagged failsafe, e.g. SBUS or CRSF), never hold last values (D-radio-2). Transmitter off, battery in, props off: QGC shows "Radio Failsafe" within about a second. With `RC_FS_TIMEOUT` at 0.2, QGC's messages show no "Radio Failsafe" over a few minutes with the transmitter on (no dropouts of 0.2 s or more).
- [ ] Tether caps height at the 1.5 m test ceiling and can't reach the props. Area clear.
- [ ] Pupper in its flight pose (or relaxed and strapped if no flight pose controller yet), ears not driven, safety line on.
- [ ] Pack resting at or above 4.1 V/cell (24.6 V). BATT_CAPACITY 5200 and the battery failsafes match safety_params.yaml.
- [ ] Mode STABILIZE or ALT_HOLD, kill switch RUN, authority switch OFF, throttle minimum.
- [ ] The mode switch has a STABILIZE slot and the pilot knows where it is (the way out of a climb the altitude estimate can't see, D-baro-1).
- [ ] Logging on (LOG_BACKEND_TYPE from proposed.parm), so there is a .bin to read afterwards.
- [ ] Clearance under the pack measured in the flight pose, and the pack inspected (no dents, no puffing, tape intact).

## Battery limits for this test
- Each hover: at most 60 s, then land, disarm, 2 min cooldown.
- Per pack today: at most 3 min armed in total, or 3640 mAh used (70%), or 3.6 V/cell under load, whichever comes first.
- ArduPilot's own failsafe (1300 mAh left, or 3.5 V/cell sag-compensated) is the backup: if it fires, land and end the session.

## Procedure
1. Arm in STABILIZE, lift to ~0.3 m, switch to ALT_HOLD, centre throttle. Hover 20 s. Pilot holds position with roll and pitch.
2. Land (pilot, or switch to LAND). Disarm. Read MOT_THST_HOVER, current at hover, loaded V/cell, mAh used.
3. If steady, repeat with up to 60 s hovers.

## Abort calls
- "LAND": pilot flips to LAND (or lands manually).
- "KILL": kill switch. Only at very low height or a flyaway, decided before the flight.
- "TETHER" / "STOP": land at once.
- "CLIMBING": it climbs and won't stop with the throttle centred in ALT_HOLD, or in LAND. The altitude estimate is wrong (a stuck barometer, D-baro-1), and ALT_HOLD and LAND both trust it. Mode switch to STABILIZE and fly it down by hand; kill only near the tether limit.
- Remember that a kill in the air drops it: in SITL a kill at 0.9 m hit the ground at 3.9 m/s (A24), with the pack under Pupper.

## Go / no-go for supervised hops
- Go: steady ALT_HOLD hover holding height within about ±0.2 m, hover throttle under 65%, vibration levels acceptable in the log, no failsafe surprises.
- No-go: oscillation (tune or run AutoTune first), height wandering more than ±0.3 m, hot motors, sag under 3.6 V/cell at hover on a fresh pack.

## Record
MOT_THST_HOVER, hover current (A), loaded and resting V/cell, mAh per minute of hover, vibration (VIBE) levels,
height hold quality, wind, any failsafe messages. Send the .bin log to the team.
These numbers replace the guesses in config.py (hop reserve, sag threshold) and in DECISIONS D-bat-8.

Run the log report on each hover log (offline, laptop): `.venv/bin/python -m flight.tools.flight_log <log>.BIN --md hover1.md`.
It prints hover throttle and current, minutes to the 70% land mark, the lowest loaded V/cell, vibration, wobble and the
altitude-vs-climb gap (the D-baro-1 check lands at 0.25 m; a healthy SITL hop was 0.01 m in its log). Any WARNING line is a
no-go for supervised hops until it is understood. After every landing, inspect the pack and Pupper's underside.
