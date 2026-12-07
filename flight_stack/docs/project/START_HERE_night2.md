# Night 2: Flying Pupper, everything that doesn't need hardware

You are Claude Code, running unattended overnight. The student is asleep. Don't ask questions or
wait for replies: make sensible decisions, write each one in `DECISIONS.md`, and keep going.

You're continuing last night's work in the same parent folder (the one this kit was copied into;
call it ROOT). Last night's results are already there:
- `ROOT/flight_stack/`: the flight package, its `.venv`, and `PROGRESS.md`, `DECISIONS.md`,
  `ASSUMPTIONS.md`, `RESULTS.md`, `README.md`;
- `ROOT/gemini_pupper_work/`: the course repo copy with both patches applied;
- `ROOT/MORNING_REPORT.md`;
- `ROOT/flying_pupper_overnight/`: last night's kit, including `START_HERE.md` and `context/`.

If any of these files sit one folder deeper than described, use where they actually are.

Read those, in this order, before anything else:
1. `MORNING_REPORT.md`
2. last night's `START_HERE.md` (its hard rules still apply, except where this file changes them)
3. `context/CONTEXT.md` and `context/DESIGN.md`
4. `PROGRESS.md`, `DECISIONS.md`, `ASSUMPTIONS.md`

Whether the drone has a GPS is still unknown: keep everything working with and without one.

## What changed since last night
- The student is "pretty sure" the drone battery is **2200 mAh**. Assume 6S (6 cells) and mark both
  as "confirm on the battery label". It's a small pack for this weight: about 35–40 A in hover,
  roughly 2–2.5 minutes to a sensible landing point, and noticeable voltage sag under load.
- Decisions for tonight (proposals the student can still overrule): judge link liveness from a fast
  stream rather than the heartbeat (A28), keep D-sup-1/3/4, and treat the tether as the real ceiling.

## Hard rules (last night's rules, with these changes)
1. **No hardware.** Never open a real serial port or USB device, and never list or scan them. No
   connections to flight controllers, robots or Pis. Network only to localhost, plus the downloads
   in rule 4.
2. **Stay inside ROOT.** Don't commit to any git repository outside `flight_stack/` and
   `gemini_pupper_work/`. The home folder is itself a git repo; leave it alone.
3. **Nothing system-wide.** No sudo or admin rights, no brew/apt/choco/winget, no installers, and
   nothing that pops up a system dialog (such as installing Xcode tools). Use only compilers that are
   already installed.
4. **Network allowed:**
   - PyPI, for pyserial and the ArduPilot build's Python dependencies, into virtual environments
     inside ROOT;
   - github.com, to clone ArduPilot and to read the Pupper v3 software repos;
   - ardupilot.org and mavlink.io documentation.

   ArduPilot may use up to about 3 GB of disk in `ROOT/ardupilot/`.
5. **Parameters:** parameter writes are allowed only to a SITL process you started yourself, through
   code in `flight/sitl/` that checks it is talking to that process. The production link keeps
   having no parameter-write function.
6. **Never weaken a safety check, limit, timeout or test** to make something pass. Time-box anything
   stuck to about 45 minutes, and the whole simulator milestone (N9) to about 3 hours.
7. **Keep `PROGRESS.md` current** after every milestone. If your context resets, read it first.
8. **Commit after every milestone** in `flight_stack/` and `gemini_pupper_work/`. Don't touch
   `reference/` or last night's kit.
9. **All existing tests must still pass** at the end of every milestone: the 252 flight-stack tests,
   the course's `lab/test.py robot`, and `robot/test_flight_tools.py`.

## Milestones (the sure things first; the simulator last)

**N1. Baseline.** Run all three test suites and record the counts in `PROGRESS.md`. If anything
fails before you've changed a line, stop changing code, investigate, and report.

**N2. Battery.**
- Set capacity to 2200 mAh and 6 cells in `config.py`, marked "confirm on the label".
- Propose battery rules that won't cause nuisance landings on a fresh pack but always land with
  margin:
  - land primarily on mAh used (propose a percentage);
  - add a sag-aware voltage check, either loaded voltage held under a threshold for over a second,
    or an estimated resting voltage using current × internal resistance;
  - add a hard floor;
  - add a maximum time per pack for early tests;
  - set the arm threshold for a resting pack.
- Find out in ArduPilot's docs whether its battery failsafe can use sag-compensated voltage and what
  the mAh thresholds are called, and add them to `safety_params.yaml`.
- Give the fake vehicle a 2200 mAh pack with realistic sag (internal resistance as a parameter).
- Tests: a full 3 s hop on a fresh pack doesn't trigger a landing; crossing the mAh threshold lands;
  deep sag lands; arming is refused on a tired pack.
- Write the new flight-time estimate in `DECISIONS.md`.

**N3. Link liveness (A28).**
- Decide "link alive" from fast streams (attitude at 10 Hz or more) with a short staleness limit.
- Give the heartbeat its own longer limit (propose 2–3 s), still used for mode and armed state.
- Config, rationale in `DECISIONS.md`, tests; re-run all scenarios with the heartbeat at only 1 Hz.

**N4. Serial transport.**
- Install pyserial into the venv and write `flight/hw/serial_transport.py` behind the existing
  transport interface.
- It refuses to open a port unless the caller passes an explicit hardware flag, and prints the
  props-off / battery-out checklist when it does.
- Tests use pyserial's `loop://` URL or fakes, never a real port.
- Wire it into the inventory tool and into `flight.service` (`--serial PORT` plus the flag). Update
  the README.

**N5. Robot-side gaps, as patches for TA review** (tested with the repo's fake robot):
- `robot/stop.sh` asks the supervisor to land first, or refuses while the drone is armed.
- A Pupper battery check in the `hop` preflight, reading the battery the same way
  `robot/server.py`'s status endpoint does (find and document where that comes from).

Add these to the existing patch files or new ones, and keep each diff minimal.

**N6. Research for the TA conversation (read-only).** Find the Pupper v3 software that the course
installs (the robot launch files mention `pupper_gait_deploy`), and work out:
- which ros2_control controllers exist that could hold a fixed leg pose in flight;
- how the ear servos are driven, and how they could be switched off while armed.

Write `flight_stack/docs/flight_pose_options.md` with two or three options and their pros and cons.
Don't change robot code for this beyond what N5 already does.

**N7. Test cards** in `flight_stack/docs/`, sized for the 2200 mAh pack:
- `TEST_CARD_lift.md`: Betaflight, tethered lift check in Angle mode.
- `TEST_CARD_hover.md`: ArduPilot, first tethered manual hover.
- `TEST_CARD_hop.md`: first supervised hop.

Each card has roles, a checklist, abort calls, go/no-go criteria, battery limits per test and what to
record. Keep each to one or two pages.

**N8. Gemini safety points.** Don't edit `prompt.md`: it's the student's TODO. Write
`flight_stack/docs/prompt_flight_safety_points.md`, a short list of what its Safety section must
cover before Gemini gets the flight tools. Points only, not finished prose.

**N9. ArduPilot SITL, then re-check everything against it** (the riskiest part; time-box it).
1. Check for an existing C/C++ compiler (`clang --version` or `gcc --version`) and git. If there's
   no compiler, skip N9 and report it.
2. Clone the latest stable ArduCopter release tag, shallow with shallow submodules, into
   `ROOT/ardupilot/`, and record the tag.
3. Put the build's Python dependencies in a separate venv inside ROOT; work out which ones from
   ArduPilot's build docs and errors.
4. Build the copter SITL binary with waf. Run it directly; MAVProxy isn't needed.
5. Drive the scripted pilot through SITL's simulated receiver input, not MAVLink overrides, which
   belong to the supervisor. Find how SITL takes RC input in its source and docs.
6. Apply the safety parameters with the SITL-only helper (rule 5). Use SIM_ parameters for GPS
   on/off, wind, RC failure, battery and barometer faults.
7. Re-run the 13 scenarios against SITL with GPS on and off, and write
   `flight_stack/RESULTS_SITL.md` with the same table layout as `RESULTS.md`.
8. Mark each of the 28 assumptions in `ASSUMPTIONS.md` as confirmed, refuted or still unknown, with
   evidence such as a test name or a log excerpt. Settle A12, A20, A25, A26, A28, and the 4.7
   parameter renames, for the release you built.
9. If something is refuted, fix the supervisor or the fake vehicle so it matches real ArduPilot,
   never by loosening a limit. Then re-run every suite.

## Last: `ROOT/MORNING_REPORT_2.md`
Write it even if things failed. Put a plain-language summary on top, no longer than one screen, then:
- what changed tonight;
- test counts before and after;
- the new battery numbers and flight-time estimate;
- SITL: built or not, the release tag, and the results table against real ArduPilot;
- assumptions confirmed, refuted and still unknown;
- decisions to review;
- anything skipped and why;
- the next steps.

The next steps that need hardware or people, in order:
1. read the battery label (6S? 2200 mAh?);
2. run the inventory tool (flight controller on USB, props off, battery unplugged);
3. Betaflight backup and the lift check;
4. flash ArduPilot and do the props-off setup;
5. first tethered hover;
6. TA review of the patches and the flight pose choice;
7. bench tests on the Pi;
8. the first supervised hop.
