# Overnight progress

Read this first after a context reset.

| Milestone | Status | Tests |
|---|---|---|
| Setup | done: Python 3.9.6, venv with pymavlink 2.4.50 / pytest 8.4.2 / PyYAML 6.0.3; course `lab/test.py robot` 36/36 pass before changes | n/a |
| M1 config | done | 8 pass |


| M2 envelope | done | 73 pass |
| M3 link | done (pymavlink installs fine; in-process + UDP-loopback transports) | 30 pass |
| M4 fake vehicle | done (behavioural stand-in, labelled not-SITL; every behaviour linked to docs + ASSUMPTIONS) | 31 pass |
| M5 supervisor | done | 37 pass (182 total) |
| M6 end-to-end | done: 13 scenarios x GPS off/on = 26 runs pass + 3 UDP-loopback smoke tests; RESULTS.md written; whole suite ~4 s | 29 pass (211 total) |
| M7 service | done: HTTP JSON on 127.0.0.1 + bearer token in a 0600 file; client class; stdlib only | 11 pass |
| M8 demos | done: `demo.py` (normal hop) and `demo.py --authority-off`, documented in README | n/a |
| M9 inventory | done: read-only, whitelist enforced inside the single write function, never run against hardware | 22 pass |
| M10 parameters | done: safety_params.yaml (31 entries, 4.7 renames noted), check.py (golden compare, MP/QGC parsing, CLI) | 8 pass (252 total) |
| M11 Gemini tools | done: `lab/part7_flight.py`, one-line LAB_MODULES change, `robot/test_flight_tools.py` (19 checks); course `lab/test.py robot` still 36/36; live check against a running fake service OK; patch at `flight_stack/integration/gemini_pupper.patch` (applies cleanly to the reference) | 19 pass |
| M11 fix | `hop` now keeps reporting Pupper's readiness every 0.5 s during a hop: the supervisor needs a report < 2 s old at authority-on, and a single report at request time would always go stale | 21 flight checks |
| M12 interlocks (stretch) | done: `robot_api.py` +33 lines (nothing removed); FlightInterlock in part7; 14 more desk checks (35 total); course tests unchanged (36/36 robot, 141 + 4 pre-existing TODOs overall); `flight_stack/integration/robot_api_interlock.patch`, applies after gemini_pupper.patch, marked for TA review | 35 flight checks |
| Morning report | done: `MORNING_REPORT.md` | final: 252 flight-stack tests, 26/26 scenarios, 35/35 flight desk checks, 36/36 course robot checks |

All milestones complete. Nothing left running (the test service was stopped and its token file removed).

# Night 2 progress

Instructions: `START_HERE_night2.md` (renamed on copy so last night's `START_HERE.md` stays untouched).
Last night's kit was copied straight into ROOT, so its `START_HERE.md`, `context/` and `reference/` are here, not in `flying_pupper_overnight/`.

| Milestone | Status | Tests |
|---|---|---|
| N1 baseline | done, before any change | 252 flight-stack pass; `lab/test.py robot` 36/36; `robot/test_flight_tools.py` 35/35 |
| N2 battery | done: 2200 mAh/6S (confirm on label); land on 65% used, 3.4 V/cell held > 1 s, 3.2 V/cell floor, 90 s per pack; arm at ≥ 4.0 V/cell resting; per-pack counting + `POST /new_pack`; fake LiPo pack with sag; 11 BATT_* entries in safety_params.yaml (names checked in 4.7.3 source) | 286 flight-stack; 36/36; 35/35 |
| (side) | SITL Copter-4.7.3 cloned and built early in the background (`ardupilot/build/sitl/bin/arducopter`); N6 research done by a helper (`flight_stack/docs/flight_pose_options.md`) | n/a |
| N3 link liveness | done: ATTITUDE ≤ 0.3 s = alive; heartbeat 2.5 s in flight / 1.5 s preflight; PASSIVE on mode switch movement (RC ch5); all 13 scenarios x GPS also pass at 1 Hz heartbeats | 331 flight-stack; 36/36; 35/35 |
| N4 serial transport | done: pyserial 3.5 in the venv; `flight/hw/serial_transport.py` (bench / supervised-flight-test modes, checklist, exclusive, no scanning); inventory and `flight.service --serial` use it; README updated; tests on loop:// and fakes only | 347 flight-stack |
| Battery change | student: pack is 5200 mAh 100C 6S. config, fake pack, safety_params.yaml re-derived (70% / 3640 mAh, 3.5 V/cell >1 s, 3.3 floor, 180 s/pack, 200 mAh hop reserve); DECISIONS D-bat-6..9; STATUS.md created | 347; 36/36; 42/42 |
| N7 test cards | done for the 5200 pack: docs/TEST_CARD_lift.md, _hover.md, _hop.md | n/a |
