# Morning report: Flying Pupper flight software (overnight, no hardware)

## Summary

All twelve milestones are done, M12 (the stretch) included. Everything was tested against a fake drone
on this laptop. Nothing touched a flight controller, a Pi, a serial port or any network address other
than 127.0.0.1.

What exists now: a supervisor that turns "hop 0.5 m, hold 3 s" into ALT_HOLD climb, hold and LAND over
MAVLink. It only ever touches the throttle channel and the switch to LAND. It goes quiet the moment the
safety pilot switches authority off or changes mode. Around it are a local token-protected API, two demos,
a read-only inventory tool for the first hardware session, a safety parameter list with a golden-file
checker, and Gemini tools (`flight_status`, `hop`, `land`) delivered as patches to the course repo.

Test status: 252 flight-stack tests pass in about 9 s. The 13 end-to-end failure scenarios pass with GPS
off and with GPS on (26 of 26). The course's own `lab/test.py robot` still passes 36 of 36 with both
patches applied, and the new flight desk tests pass 35 of 35.

The big caveat: the fake drone copies what I *think* ArduPilot does, from its docs and source. If one of
those beliefs is wrong, the fake is wrong in the same way and the tests still pass. `ASSUMPTIONS.md` lists
28 of them. Four need SITL to settle because the docs and the source disagree or are silent:
- whether LAND needs throttle at minimum to disarm;
- whether the altitude fence works without GPS;
- whether radio failsafe still fires while overrides are active;
- whether ArduPilot honours a 4 Hz heartbeat request.

Things to look at first:
1. The decisions marked "please review" in `DECISIONS.md` (D-sup-1 to D-sup-3, D-gem-2).
2. One bug I found and fixed late: `hop` reported Pupper's readiness only once. The supervisor needs a
   report under 2 s old when the pilot flips the switch, so every real hop would have been cancelled. The
   scenarios missed it because their harness reports continuously.
3. `flight_pose_controller` doesn't exist yet. Until the TAs pick one, `hop` refuses on the real robot,
   as it should.

Your first hardware step is to run the inventory tool with the flight controller on USB, props off and
the battery unplugged (commands below).

---

## What works and what doesn't

Works (against the fake drone):
- Full hop: WAIT_AUTHORITY, ARMING (minimum throttle, then arm), CLIMB (1660 µs), HOLD (1500 µs), LANDING
  (LAND, 1000 µs), LANDED, then READY after a 120 s cooldown.
- Every abort path ends in LAND or PASSIVE. PASSIVE sends one "release all channels" message and nothing
  else for the rest of the flight. Heartbeats keep going so ArduPilot's GCS failsafe doesn't fight the pilot.
- GPS is optional throughout. The drift check runs only when a GPS reports a 3D fix, 8+ satellites, HDOP
  ≤ 2 and data under 1 s old.
- The link refuses an override on any channel but 3 (4 only with a config flag) and has no
  parameter-write function. Forced arming is never sent, and flight termination needs an explicit keyword
  that nothing passes.
- The inventory tool's single write function decodes every frame and refuses anything that isn't a
  whitelisted read request before a byte goes out.

Doesn't exist or isn't verified:
- Nothing has run against ArduPilot SITL (START_HERE said not to build it tonight) or real hardware.
- No serial transport for the real flight controller yet. `python -m flight.service --udp PORT` exists for
  SITL; a serial transport goes in `flight/hw/` with the student's OK.
- `robot/stop.sh` landing first, ear control and a Pupper battery check (DESIGN §8) aren't done; the repo
  has no API for the ears or the battery.
- `prompt.md` isn't touched. It's your TODO, and its Safety section should mention flying before Gemini
  gets these tools.

## Commands

From `flying_pupper/flight_stack/`:
```sh
.venv/bin/python -m pytest -q flight/tests      # all 252 tests, ~9 s
.venv/bin/python -m flight.scenarios            # end-to-end scenarios, rewrites RESULTS.md
.venv/bin/python demo.py                        # normal hop over the local API
.venv/bin/python demo.py --authority-off        # pilot switches authority off mid-hold
.venv/bin/python demo.py --gps                  # same, with a healthy fake GPS
.venv/bin/python -m flight.service --fake       # supervisor + fake drone, API on 127.0.0.1
```
From `flying_pupper/gemini_pupper_work/` (both patches already applied here):
```sh
../flight_stack/.venv/bin/python lab/test.py robot            # course checks: 36/36
../flight_stack/.venv/bin/python robot/test_flight_tools.py   # flight tool + interlock checks: 35/35
```
Applying the patches to the real course repo, in order:
```sh
git apply flight_stack/integration/gemini_pupper.patch        # part7_flight.py, LAB_MODULES line, desk tests
git apply flight_stack/integration/robot_api_interlock.patch  # robot_api.py interlocks, FOR TA REVIEW
```

## Test counts

| File | Tests |
|---|---|
| test_envelope.py | 76 |
| test_supervisor.py | 37 |
| test_fake_vehicle.py | 31 |
| test_link.py | 30 |
| test_end_to_end.py (26 scenario runs + 3 UDP smoke tests) | 29 |
| test_inventory.py | 22 |
| test_service.py | 11 |
| test_config.py | 8 |
| test_params.py | 8 |
| flight_stack total | 252, all pass |
| gemini_pupper_work: robot/test_flight_tools.py | 35 checks, all pass |
| gemini_pupper_work: lab/test.py robot (course) | 36 checks, all pass (same as before any change) |
| gemini_pupper_work: lab/test.py (everything) | 141 pass; the 4 unwritten TODOs were already there in the reference copy |

## End-to-end results (fake drone, simulated time)

Full table with details: `flight_stack/RESULTS.md`. Every run also checked that it never overrode a
channel other than 3, never wrote a parameter, never forced arming, ended disarmed on the ground and stayed
under the 1.5 m test ceiling.

| Scenario (DESIGN §9) | GPS off | GPS on | What happened |
|---|---|---|---|
| Full hop 0.5 m, hold 3 s | PASS | PASS | peak 0.67 m, held 3.0 s, LAND disarmed it |
| Supervisor killed mid-hold | PASS | PASS | throttle back to the pilot after 1.04 s; GCS failsafe LAND after 1.84 s |
| Telemetry freeze | PASS | PASS | LANDING within 0.3 s, on the 0.3 s limit |
| Authority switched off | PASS | PASS | PASSIVE; only heartbeats afterwards; the pilot landed it |
| Mode changed by the pilot | PASS | PASS | PASSIVE |
| Low battery | PASS | PASS | LANDING at 3.43 V/cell (limit 3.5) |
| Climb timeout | PASS | PASS | LANDING after 10 s |
| Altitude above target + 0.5 m | PASS | PASS | LANDING at 1.00 m; peak 1.38 m from the gust |
| Radio lost | PASS | PASS | supervisor and ArduPilot radio failsafe both land |
| Barometer / EKF bad | PASS | PASS | LANDING on EKF health |
| Robot server / Gemini gone | PASS | PASS | hop finished normally |
| Wind, the pilot corrects | PASS | PASS | stayed within 0.02 m |
| Wind, the pilot doesn't correct | PASS (no check possible) | PASS | no GPS: drifted 17 m, nothing in software can see it. GPS: LANDING at 3.1 m |

## ArduPilot behaviours to check in SITL, then on the bench

All 28 are in `ASSUMPTIONS.md` with sources. The ones that matter most:
- A12: does LAND disarm on touchdown only with throttle at minimum (docs), or regardless (source)? The
  supervisor holds minimum throttle and sends a backup disarm after 2 s, so both should end disarmed.
- A28: does ArduPilot honour a 4 Hz HEARTBEAT request? If not, the 0.6 s in-flight heartbeat limit makes
  every hop land early. That's the safe direction, but it needs a decision.
- A25: does radio failsafe fire while MAVLink overrides are active? The supervisor lands on a stale RC link
  either way.
- A20: does the altitude fence work without GPS?
- A26: does RC_CHANNELS show the pilot's stick or the overridden value? The supervisor never reads
  channel 3, so this is informational.
- A8, A9: parameter renames in 4.7 (SYSID_MYGCS → MAV_GCS_SYSID, PILOT_SPEED_UP → PILOT_SPD_UP in m/s,
  LAND_SPEED → LAND_SPD_MS, ARMING_CHECK → ARMING_SKIPCHK with inverted meaning).
- A19: flight termination only works with Advanced Failsafe compiled in. The safety list proposes
  AFS_ENABLE 0.
- A3, A5, A27: overrides are accepted only from the GCS sysid and only while the authority switch is
  high, and switching it low drops them at once.

## Decisions to review

Every number in `flight_stack/flight/config.py` is marked PROPOSAL. The reasoning is in `DECISIONS.md`.
The ones I'd look at first:
- D-sup-1: PASSIVE sends one release message (faster hand-back) instead of nothing at all.
- D-sup-3: ArduPilot's own failsafe LAND counts as "someone else changed the mode", so the supervisor goes
  PASSIVE instead of helping it land.
- D-sup-4: after every hop ArduPilot is left in LAND, so the pilot has to flick the mode switch back to
  ALT_HOLD before the next hop.
- D-cfg-2/3/4: climb step 1660 µs (~0.37 m/s), ceiling 1.5 m, battery 3.9 V/cell to arm and 3.5 V/cell
  to land, 70% of a placeholder 4000 mAh pack.
- D-gem-2: the Pupper readiness rules and the placeholder `flight_pose_controller` name.
- D-int-1/2: leg motion is blocked from the moment a hop is accepted, and a service that is running but
  not answering counts as flying.
- Tool wording: the `hop` and `land` descriptions in `lab/part7_flight.py` (explicit request only, say
  what's about to happen, a safety pilot confirms and steers, check flight_status, never retry a refusal).

## Skipped, failed, or changed along the way

- Nothing failed at the end. Problems I hit and fixed, with no limit loosened:
  - One altitude scenario first used a 1 m/s updraft. That's faster than LAND descends, so it went over the
    ceiling. I changed the scenario to a 0.6 m/s gust and wrote the limit down (D-e2e-3).
  - Battery and EKF streams at 5 Hz left too little margin under the 0.3 s freshness limit, so I raised
    them to the 10 Hz DESIGN asks for.
  - The backup disarm fired at touchdown, before LAND's own disarm had a chance. It now waits 2 s.
  - The Pupper-report bug in `hop`, described in the summary.
- Deliberately not done, per START_HERE: ArduPilot SITL, a serial transport, running anything against
  hardware, installing pyserial.
- The home folder is itself a git repository. I committed only inside `flight_stack/` and
  `gemini_pupper_work/` and touched nothing else.

## Next steps (from PLAN.md, in order)

1. Step 2: run the inventory tool. Flight controller on USB, props off, drone battery unplugged, and only
   when you're ready: `.venv/bin/pip install pyserial`, then
   `.venv/bin/python -m flight.hw.inventory --port <your port> --props-off-battery-unplugged`. It reports
   firmware, version, board, sensors (GPS and compass included) and receiver status.
2. Step 3: back up Betaflight (`diff all`) and do the tethered lift check. Stop if it needs more than ~65%
   throttle.
3. Step 4: flash ArduCopter (RadiolinkF405, DFU, `*_with_bl.hex`), then re-run the inventory.
4. Step 5: setup with props off, using `flight/params/safety_params.yaml` as the checklist.
5. Step 6: export `golden.parm` and run `python -m flight.params.check golden.parm live.parm`.
6. Step 7: first tethered manual hover.
7. Step 8 and 13: get SITL running, then repeat every row of the results table against it and settle
   the open assumptions above.
8. Steps 15 to 17: TA review of `robot_api_interlock.patch` and a flight pose controller, bench tests on
   the Pi, then the first supervised 0.5 m hop.
