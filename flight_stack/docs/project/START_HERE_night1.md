# Overnight job: Flying Pupper flight software (no hardware)

You are Claude Code, running unattended overnight. The student is asleep. Don't ask questions or
wait for replies: make sensible decisions, write each one down in `DECISIONS.md`, and keep going.

"This folder" means the folder that contains this file. Everything you create goes inside it.

## What this project is
Read `context/CONTEXT.md` and `context/DESIGN.md` before anything else. Short version: a Stanford
CS 123 robot dog (Pupper) hangs under a 10-inch quadcopter. Gemini, through the `@tool` system in
`reference/gemini_pupper`, should be able to ask for a few bounded flight actions. A deterministic
supervisor carries them out over MAVLink on an ArduPilot flight controller, and a human safety pilot
can always take over. Tonight you build and test that software against a stand-in vehicle. Nothing
touches real hardware.

Nobody knows whether the drone has a GPS. Build everything to work with no GPS, and to use one only
as an extra check when telemetry reports it healthy. Never require it, and test both cases.

Where this file and the context docs disagree, this file wins tonight.

## Hard rules
1. **No hardware.** Don't open, list or scan serial ports or USB devices. Don't connect to any flight
   controller, robot, Raspberry Pi, or any network address other than localhost. Code meant for
   hardware is written and tested against fakes only.
2. **Stay in this folder.** Don't read, change or delete anything outside it, except to find and run
   Python and to install packages into a virtual environment inside this folder.
3. **Nothing system-wide.** No sudo or admin rights, no brew/apt/choco/winget, no global pip
   installs, no downloads over about 200 MB. Don't build ArduPilot or its simulator tonight.
4. **Network:** only pip from PyPI (pymavlink, pytest, pyyaml), and reading documentation on
   ardupilot.org, mavlink.io and github.com/ArduPilot to check names and behaviors. Nothing else.
5. **Git:** local commits for checkpoints are fine and encouraged. No remotes, no pushing.
6. **Never weaken a safety check, limit, timeout or test to make something pass.** If you're stuck on
   one item for about 45 minutes, write it down in `PROGRESS.md` and move to the next milestone.
7. **Keep `PROGRESS.md` current** after every milestone: what's done, test status, what's next. If
   your context resets, read `PROGRESS.md` first and carry on from there.
8. `reference/gemini_pupper` contains the course's own `AGENTS.md`. Its safety rules apply. The
   student has asked for the integration in milestones 11–12, which touch two course files: keep
   those diffs minimal and deliver them as patch files for TA review.
9. Never delete or rewrite `reference/`.

## Setup
1. Find Python 3.9 or newer (`python3 --version`, `python --version` or `py -3 --version`). If none
   works, write that in `MORNING_REPORT.md` and stop.
2. Create `flight_stack/` with a virtual environment at `flight_stack/.venv`, and install
   pymavlink, pytest and pyyaml into it. If pymavlink won't install, keep the MAVLink code behind an
   interface, test everything else with fakes, and report the problem.
3. Copy `reference/gemini_pupper` to `gemini_pupper_work/` and never edit the reference copy. In the
   work copy, run `python lab/test.py robot` (using the venv's Python) before changing anything, and
   record the result. It should report that all checks passed.
4. Run `git init` in `flight_stack/` and in `gemini_pupper_work/` (add a `.gitignore` for `.venv`,
   caches and logs). Commit after every milestone.

## Milestones (in order; each ends with all tests passing and a commit)

**M1. Skeleton and config.** `flight_stack/` with `requirements.txt`, a `flight/` package, a
`README.md`, and `flight/config.py`: one dataclass holding every limit, timing and threshold from
DESIGN.md §5–§6, each with a comment saying it's a proposal for the student to confirm.

**M2. `flight/envelope.py`.** Pure functions for every preflight and in-flight check in DESIGN.md §6.
Each returns None or a short reason that names the limit and its number. GPS checks run only when
telemetry says a GPS is healthy (3D fix, enough satellites). Tests at, inside and outside every
limit, including that reasons contain the numbers.

**M3. `flight/link.py`.** A MAVLink wrapper on pymavlink:
- heartbeat as a GCS at a fixed rate, with the system ID from config;
- a telemetry cache with receive timestamps and ages: heartbeat (mode, armed), attitude, altitude,
  battery, RC channels, EKF status, GPS, landed state, status text;
- an altitude-source abstraction: work out from ArduPilot docs which messages carry height above
  the takeoff point without GPS, prefer the best, and record what you found in `ASSUMPTIONS.md`;
- a throttle-only RC override sender for channel 3, with every other channel released or ignored
  as the MAVLink spec defines (check mavlink.io and record the values used);
- set mode, arm, disarm, and flight termination. Flight termination is never called by default.
- read-only parameter fetch.

The link itself must refuse overrides on any channel other than 3 (and 4 only if a config flag
enables yaw), and must have no parameter-write function at all. Tests against a fake peer.

**M4. `flight/fake_vehicle.py`.** A behavioral stand-in for ArduCopter, for tests only. Label it
clearly as not a physics simulator and not a substitute for ArduPilot SITL. It speaks MAVLink
through the same transport interface as the real link, and models:
- modes STABILIZE, ALT_HOLD and LAND, using ArduCopter's mode numbers;
- arming over MAVLink, refused unless throttle is low;
- AltHold climb rate from the throttle input, with a deadzone around center and climb/descent
  limits;
- barometer noise and slow drift;
- an optional GPS (on/off) and wind drift;
- battery voltage sag and mAh used;
- a scripted pilot: sticks, mode switch, kill switch, and an authority switch with RC Override
  Enable semantics, so overrides are ignored when it's off;
- RC override with an RC_OVERRIDE_TIME timeout;
- GCS failsafe: heartbeat loss leads to LAND;
- radio failsafe;
- LAND that lets the pilot steer and disarms on touchdown when throttle is at minimum;
- landed detection, an altitude fence, and telemetry streams.

Every modeled behavior gets a comment linking the ArduPilot doc page it comes from, and a line in
`ASSUMPTIONS.md` saying it must be verified in SITL and on the bench. Give the fake vehicle tests of
its own.

**M5. `flight/supervisor.py`.** The supervised hop in DESIGN.md §5, built from config, link and
envelope:
- bounded maneuvers;
- every path ends in LAND or PASSIVE;
- the pilot-takeover latch (authority off or a mode change by anyone else means PASSIVE, and then
  never send another command that flight);
- FAULT, and a cooldown before the next flight.

Use an injectable clock. Unit tests with a fake link and no network cover every transition, timeout
and abort.

**M6. End-to-end tests.** Supervisor + link + fake vehicle, with GPS on and with GPS off. Prefer an
in-process transport with a simulated clock, plus two or three real UDP-loopback smoke tests. Keep
the whole suite under about 5 minutes. Cover:
- a full hop: 0.5 m, hold 3 s, land, disarm;
- every row of DESIGN.md §9 that can be simulated: the supervisor killed mid-hold (overrides time
  out back to the pilot's stick, and the GCS failsafe lands); telemetry freeze; authority switched
  off; mode changed by the pilot; low battery; climb timeout; altitude ceiling; radio loss; wind
  drift with no GPS (the scripted pilot corrects), and drift past the radius with GPS on.

Write the results as a table in `flight_stack/RESULTS.md`.

**M7. `flight/service.py`.** A local JSON API on 127.0.0.1 only, protected by a random token stored
in a file next to it, with status, hop(height, hold_seconds) and land, plus a client class. It must
work on macOS, Linux and Windows. Include tests.

**M8. `demo.py`.** Starts the fake vehicle, the supervisor and the service, then uses the client to
run a hop and print a readable timeline (mode, altitude, throttle override, decisions). Add a second
demo where the authority switch goes off mid-hold. Document both in the README with exact commands.

**M9. `flight/hw/inventory.py`.** A read-only tool for later: it reports firmware (Betaflight over
MSP, or ArduPilot over MAVLink), version, board, sensors (including whether a GPS or compass is
present) and receiver status. A whitelist is enforced inside the single write function, so anything
not whitelisted is refused before a byte is written. Tests use a fake serial object. Don't run it
against anything real.

**M10. Parameters.** `flight/params/safety_params.yaml` from DESIGN.md §10: name, proposed value,
reason, doc link, and "verify the name for the installed version". Also `flight/params/check.py`,
which compares a live parameter dictionary against a golden file and the safety list, and parses
Mission Planner/QGroundControl parameter files. Include tests.

**M11. Gemini tools in `gemini_pupper_work/`.** Read `lab/basics.py`, `lab/part2_walk.py`,
`robot/tool_registry.py`, `robot/robot_api.py` and `robot/test_tools.py` first. Then:
- write `lab/part7_flight.py` with tools `flight_status`, `hop` and `land` (DESIGN.md §7) in the
  repo's behavior-then-tool pattern, talking to the service through the client;
- with no service running, the tools refuse with a clear reason;
- add the module to `LAB_MODULES` in `robot/tool_registry.py` (a one-line change);
- add desk tests in a new file using the repo's fake-robot approach and a fake flight client,
  without changing the existing tests;
- confirm `python lab/test.py robot` still passes;
- save the diff against the reference copy to `flight_stack/integration/gemini_pupper.patch`.

**M12. Stretch: robot interlocks.** The `robot/robot_api.py` changes in DESIGN.md §8: while the
supervisor reports armed, `switch_to` refuses everything except a flight-pose controller, and the
stop paths ask the supervisor to land. Keep it minimal, test it with the fake robot, and save it as
a separate patch, `flight_stack/integration/robot_api_interlock.patch`, marked for TA review.

## Last: `MORNING_REPORT.md` in this folder
Write it even if things failed. Put a plain-language summary on top, no longer than one screen, and
details below:
- what works and what doesn't;
- exact commands to run the tests and the demos;
- test counts, and the end-to-end results table (GPS on and off);
- ArduPilot behaviors the fake vehicle assumes, which must be checked in SITL and on the bench (from
  `ASSUMPTIONS.md`);
- decisions the student should review, such as thresholds, timings and tool wording (from
  `DECISIONS.md`);
- anything skipped or failed, and why;
- the next steps for the student, short and in order, taken from `context/PLAN.md`. The first
  hardware step is running the inventory tool with the flight controller on USB, props off.

## Quality bar
- Python 3.9+, type hints, docstrings, small modules.
- Deterministic tests: injectable clocks, no flaky sleeps.
- Every refusal and abort reason is human-readable and names the limit.
- When unsure how ArduPilot behaves, check its docs, write down what you found, and design so a
  wrong assumption fails safe: LAND, or hand control back to the pilot.
