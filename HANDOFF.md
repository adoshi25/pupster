# Flying Pupper handoff

Last updated 2026-11-30, late evening (with the user: Pupper on ethernet; the drone not yet on the Pi). Earlier: the overnight session, no hardware. This file is everything a new agent (or person) needs to pick the work up with no other context. Read it top to bottom once. Then `flight_stack/docs/NEXT_LAB_SESSION.md` is the runbook for the next bench session, `flight_stack/STATUS.md` the hardware lab log, `DECISIONS.md` the reasoning behind every number, and `ASSUMPTIONS.md` what we believe about ArduPilot and how sure we are.

**Where things stand.** Nothing has flown, and nothing has been written to the flight controller. The supervisor, its tests, and 39 end-to-end runs against real ArduPilot code (SITL) all pass. Tonight's SITL work found and handled six more ways a hop could go wrong (a frozen or dead barometer, LAND that won't disarm in wind, a weak motor, off-centre sticks at arming, a lost message while arming), found a parameter conflict that would have stopped the board arming, and left one open for the team: the liftoff sometimes trips the climb-rate check (D-climb-1, a safe-direction LAND). The two things blocking progress are a TA or team decision about the LiPo taped under Pupper (section 7 step 1) and one bench session with the transmitter (step 2, scripted in `NEXT_LAB_SESSION.md`).

**Evening 2026-11-30 (Pupper connected, drone not).** The regular Lab 6 is complete on the branch: the student's own TODO 9-11 and the trained sit_stay_shake and spider_walk tricks were copied off the Pupper (`lab/test.py` 166/166). The flight pose controller now exists (`flight_stack/ros/flight_pose_controller`, option B, for TA review): built on the Pupper in `~/flight_stack/ros_ws` and checked on mock hardware (17 checks), never loaded on the robot's own controller manager. A `flight_pose` tool now gets Pupper into that pose before `hop` (`integration/flight_pose.patch`, the sixth patch; all six apply cleanly to the Pupper's own repo). Nothing on the robot moved and the Pupper's `~/gemini_pupper` was not changed. Also new: `flight_stack/docs/hop_walk_cycle.md` (hop, land, walk, repeat: what each body brings, and the hardware test ladder).

**Late evening 2026-11-30: the goal is "Pupper, hover".** Outdoors with GPS: Pupper gets into its flight pose, the pilot has LOITER selected, it arms, climbs gently to 0.5 m, holds briefly, lands and disarms. The team has flown the drone by hand in LOITER with Pupper on. Done tonight:
- The supervisor accepts LOITER (with a healthy GPS) as well as ALT_HOLD (D-mode-1). SITL: held within 0.24 m in 4 m/s wind.
- `flight/params/golden.parm` is the board's real parameter file (the user's export). **Never load `proposed.parm`**: it would undo the orientation, compass and GPS fixes. SITL now flies with the board's own behaviour settings.
- The board's switches are in the repo: ch5 arm/disarm knob (153, kept), ch6 mode knob (Stab / AltHold / Loiter, no LAND), ch7 kill (31), ch8 authority (46).
- "Pupper, hover" is one Gemini request (`integration/hover.patch`, the seventh patch). The runbook is `flight_stack/docs/TEST_CARD_loiter_hover.md`.
- Open for the team: FS_GCS_TIMEOUT 3 on the board (proposal 2), logging off on the board, and the GPS wiring that only lets it arm on USB power (being fixed).
- Next with hardware: the drone on the Pi's USB (props off, battery in then USB, QGC closed), then the read-only inventory only, on the user's OK.

## 1. What the project is

Pupper is a small quadruped robot (Stanford CS 123, Raspberry Pi, Gemini Live voice agent). It is attached under a quad drone. Gemini can ask for one short hop: arm, climb to 0.5 m, hold up to 5 s, land, disarm.

A **supervisor** program on Pupper's Pi turns that request into MAVLink commands for the drone's ArduPilot flight controller (FC). It only ever:
- overrides the throttle channel (ch3);
- switches the FC to LAND;
- arms on the ground, and sends a backup disarm after landing.

A **human safety pilot** with a transmitter is always in charge:
- an **authority switch** (RC option 46, RC Override Enable) must be flipped on before the supervisor can do anything, and flipping it off takes control back at once;
- a **kill switch** (RC option 31, Motor Emergency Stop);
- the **mode switch**: if anyone moves it, the supervisor goes PASSIVE and sends nothing but heartbeats for the rest of the flight.

## 2. Where everything is

Local laptop (macOS, user `tamuraloaner`): `~/flying_pupper/` (call it ROOT). The home folder itself is a git repo: don't commit there.

| Path | What |
|---|---|
| `ROOT/flight_stack/` | Drone-side code, its own git repo (branch main) |
| `ROOT/gemini_pupper_work/` | Copy of the course repo with our Pupper-side changes, its own git repo |
| `ROOT/reference/gemini_pupper/` | Pristine course repo. Don't touch |
| `ROOT/ardupilot/` | ArduPilot Copter-4.7.3 shallow clone, SITL built at `build/sitl/bin/arducopter` (1.4 GB, not in git). Build venv: `ROOT/.venv-ardupilot` |
| `ROOT/DECISIONS.md`, `ASSUMPTIONS.md`, `PROGRESS.md`, `LAB_PLAN.md`, `context/` (CONTEXT, DESIGN, PLAN), `START_HERE*.md`, `MORNING_REPORT.md` | Planning and records (copied into the GitHub branch under `flight_stack/docs/project/`) |
| `ROOT/TRAIN_*`, `payload*.py`, `train_drone.py`, `runs_v2/`, `policies/`, `.wandb_key` | Someone else's training work. Not part of this project. Never commit or push `.wandb_key` |

GitHub: https://github.com/adoshi25/gemini_pupper, branch **`flying-pupper`** (not main). It is the course repo's main plus our commits, plus `flight_stack/` (merged with history), plus the docs. Push updates there. Opening a PR to main is the user's call.

Inside `flight_stack/`:

| Path | What |
|---|---|
| `flight/supervisor.py` | State machine: DISCONNECTED → CONNECTED → READY → WAIT_AUTHORITY → ARMING → CLIMB → HOLD → LANDING → LANDED, plus PASSIVE and FAULT |
| `flight/envelope.py` | Every preflight and in-flight check (pure functions) |
| `flight/link.py` | MAVLink link. Override whitelist is ch3 only; no parameter-write function at all |
| `flight/config.py` | Every limit (all marked PROPOSAL or "fixed:") |
| `flight/fake_vehicle.py`, `sim.py`, `scenarios.py` | Fake ArduPilot and 13 scenarios on simulated time (fast tests) |
| `flight/service.py` | Local HTTP API (127.0.0.1, bearer token in `run/service.json`) |
| `flight/hw/` | Hardware tools, all opt-in with a mode flag: `serial_transport.py`, `inventory.py` (read-only), `param_dump.py` (read-only), `rc_listen.py` (read-only; switch order, jitter, frozen stretch, ArduPilot messages) |
| `flight/tools/flight_log.py` | Offline report from a dataflash .bin: hover throttle and current, minutes to the land mark, sag, altitude-vs-climb gap, vibration, wobble (new) |
| `flight/sitl/` | SITL harness (new): `process.py` (starts/stops our own SITL), `params.py` (the ONLY parameter-write code, refuses anything but our SITL), `harness.py`, `scenarios.py`, `flying_pupper_6s.json` (6S, 5.0 kg frame model), `sitl_defaults_4.7.3.parm`, `probes.py` (single ArduPilot behaviours, writes `PROBES_SITL.md`) |
| `flight/params/` | `safety_params.yaml` (the checklist, 44 entries), `check.py` (golden-file check), `propose.py`, `safety.py`, `channels.py` (switch layout check and `--set` remap, new) |
| `params/live_lab1.parm` | All 1100 parameters read from the real board in lab 1 |
| `params/proposed.parm` | 27 proposed changes for the real board, with a channel-layout check at the end. NOT loaded yet |
| `docs/` | Test cards (lift, hover, hop), `NEXT_LAB_SESSION.md` (runbook, new), `pack_under_pupper.md` (for the TA, new), `flight_pose_options.md`, `prompt_flight_safety_points.md` (N8) |
| `integration/` | Patches against the course repo, with the apply order in `integration/README.md` |
| `RESULTS.md` / `RESULTS_SITL.md` / `PROBES_SITL.md` | Scenario results: fake vehicle / real ArduPilot SITL / SITL behaviour probes |
| `STATUS.md` | Lab-session-1 log |

In `gemini_pupper_work/`:
- `lab/part7_flight.py`: Gemini tools `flight_status`, `hop`, `land`, plus the Pupper battery check;
- `robot/robot_api.py`: interlocks, FOR TA REVIEW;
- `robot/flight_guard.py` and `robot/stop.sh`: stop lands the drone first, or refuses while it's armed (checked against SITL);
- `lab/part7_flight.py` reads out the supervisor's `pilot_action` first (new);
- tests: `robot/test_flight_tools.py`, `robot/test_flight_guard.py`.

## 3. Safety rules (never weaken these)

From CONTEXT.md, LAB_PLAN.md and the night-2 rules:
1. **Hardware state:** props off for all bench work. Confirm "props off" again before anything that powers the ESCs. Nothing with props on in the lab.
2. **Read-only commands** run on hardware only after the student OKs each one, and you say what it sends first. Examples: listing devices, inventory, param dump, RC listener.
3. **Board-changing actions are the student's.** Flashing, loading or writing parameters, calibrating, CLI, arming, motor tests: the student does them, or OKs that exact command. Claude never writes parameters to hardware.
4. **Parameter writes in code** go only to a SITL process our code started, through `flight/sitl/params.py`, which checks that.
5. **One program on the FC port at a time.** It's opened exclusively, never scanned for, and network URLs are refused.
6. **Hardware tools need an explicit mode flag:** `--props-off-battery-unplugged`, `--props-off-battery-in`, or `--supervised-flight-test` (only during a real supervised flight test).
7. **The supervisor only touches the throttle.** The pilot's switches always win. Never send forced arm (21196/2989). Flight termination needs an explicit keyword that nothing passes.
8. **Pupper's Pi:** work only in `~/flight_stack`, with a venv there. Don't start or stop the robot stack, move the legs, or change robot software unless asked. No sudo (the student runs it). SSH commands non-interactive only. Nothing left running.
9. **Secrets:** no secrets in files or commits. The Pi password was given once in chat; it is not stored anywhere and must never be written down. SSH uses the laptop's key.
10. **Limits:** never loosen a check or limit to make a test pass. If something real disagrees with the fake, fix the fake or the supervisor to match reality.
11. **Git:** commit only in `flight_stack/` and `gemini_pupper_work/`. Record lab work in `flight_stack/STATUS.md` and commit at each checkpoint.
12. **Replies:** the user wants plain, human replies. No em dashes, no bold-label bullet lists, no "let me know" closers.

## 4. Hardware facts (verified)

**Flight controller.**
- Radiolink F405 running ArduCopter **4.7.3** (board id 1417). It was already ArduPilot, not Betaflight, so the flash steps were skipped.
- USB on the Pi: `/dev/serial/by-id/usb-ArduPilot_RadiolinkF405_360034001151353235333332-if00` (ttyACM0).
- USB on the laptop: `/dev/cu.usbmodem101`.

**Drone battery.** 5200 mAh, 100C, 6S (22.2 V nominal, 25.2 V full). The board already had `BATT_CAPACITY` 5200 and `BATT_MONITOR` 4.

**Sensors.**
- Gyro, accelerometer and barometer: always present.
- GPS: on the GPS socket (UART5 = SERIAL5, `GPS1_TYPE` auto). Detected 2026-11-29 (light on, USB power), with no fix indoors.
- Compass: reported present in that run, but the live dump says `COMPASS_ENABLE` 0. It's probably inside the GPS module. Check in QGC.
- Receiver: FlySky (user, 2026-11-30), two antennas, wired to the FC on SERIAL2 (RC input), powered only with the battery in. Protocol not known: 16 channels suggests SBUS rather than iBUS (14), unconfirmed. Its link-loss behaviour decides whether D-radio-1 is enough (DECISIONS D-radio-3). One reading: 16 channels `[1519, 1511, 1031, 1512, 1025, 1025, 1515, 1515]`, rssi 255 (unknown). Not known whether the transmitter was linked.

**Board settings as found.**
- Mode switch on **ch6** (`FLTMODE_CH` 6). Our code still assumes mode ch5, kill ch6, authority ch7: not settled.
- **`RC5_OPTION` 153 = an Arm/Disarm switch on ch5** (found 2026-11-30 by `flight.params.channels`). The proposal moved the mode switch onto ch5, which ArduPilot would refuse to arm with ("Mode channel and RC5_OPTION conflict"); the safety list now sets the mode channel's option to 0. At rest ch5 and ch6 read 1025 and ch7 and ch8 read 1515, so a previous owner probably had mode on ch6 and an arm switch on ch5. Not proof: map it (`docs/NEXT_LAB_SESSION.md` step 1).
- `FLTMODE1..3` 0 and `4..6` 2 on the board: no LAND slot yet; the proposal sets slot 1 STABILIZE, 3 and 4 ALT_HOLD, 6 LAND.
- `FRAME_TYPE` 18 (BetaFlightX reversed), keep it. DShot300.
- Logging off. `ARMING_SKIPCHK` 1028.
- `FS_OPTIONS` 16 and `FENCE_MARGIN` 2. Both are dangerous with our setup (section 6).

**Pupper's Pi.**
- `pi@10.5.6.251` on 2026-11-30 evening (hostname pupper7; earlier `10.5.6.36`), Python 3.11, key-based SSH from the laptop. `pupper7.local` did not resolve.
- ROS 2 Jazzy. Installed: `forward_command_controller`, `controller_interface`, `mock_components`, colcon. `~/pupperv3-monorepo` at 0e50afb, `~/pupper_gait_deploy` at d0487df. The NeuralController claims every command interface (position, velocity, effort, kp, kd on 12 joints).
- `~/gemini_pupper` is the student's repo (origin `adoshi25/gemini_pupper`) with uncommitted work in `lab/part3_follow.py` and `lab/prompt.md`; it has none of the flight patches. Don't edit it: the student applies the patches.
- `~/flight_stack` is synced with rsync, excluding `.venv`, caches, logs, `run`, `*.token` and `.git`. It has a `.venv`.
- Late in the session the Pi stopped answering at that IP. Ask the user for the current address. Don't scan the network.
- ModemManager is active on the Pi; the student can disable it.

**Pupper battery.** Read by the monorepo's `check_batt_voltage.py`. Its percentage assumes 5 cells, so the code uses the voltage instead (minimum 17.5 V).

**New physical change (user, end of session): the drone battery is now under Pupper.**

The user's description, plus photos IMG_2904/2905/2906 (HEIC in the user's ~/Downloads):
- The 5200 mAh 6S pack (Ovonic 5200mAh 6S 100C, XT90) lies flat under Pupper's belly. It runs lengthwise from where the head starts to where the back starts to curve.
- It's held by two wraps of red 3M VHB tape around Pupper's body. No tray or case.
- The drone frame sits on four carbon standoffs on a 3D-printed plate, straight over the middle of Pupper. Props are well above Pupper.
- The XT90 lead and the balance lead come out at the rear, at ground level under Pupper's back. The lead runs up the left side to the drone, taped. The XT90 looks reachable from behind, low down.

What the photos show that matters:
- With Pupper sitting (legs folded), the bottom of the pack is at table level. In the back view it sits on the table. So when sitting, **the LiPo carries load and is the lowest point**, roughly level with the feet.
- So anything that lowers Pupper's body puts its weight, and the drone's, on the pack:
  - relaxing the legs;
  - `stop.sh`, the e-stop or the tilt e-stop;
  - a motor fault or a robot stack crash;
  - landing in a folded pose.

Pack specs (from the Ovonic product page, screenshot sent by the user):
- 6S 5200 mAh LiPo, 22.2 V nominal;
- 100C continuous, 150C burst;
- XT90 and AS150 plug;
- 140 × 55 × 43 mm (length ±5, width ±2, height ±2);
- **732 g** (±20 g).

What that means here:
- The pack hangs **43 mm** below Pupper's belly. In the standing flight pose, Pupper's feet need clearly more than 43 mm of room under the belly, plus leg flex on landing.
- Total flying weight from the user's model (2026-11-30): **5.00 kg** = Pupper 3.17 (course model) + drone frame 1.00 (estimate) + mount 0.10 (estimate) + pack 0.73 (weighed). Only the pack was weighed; weigh the assembled robot. 5.0 kg is inside CONTEXT's 4.5 to 5.2 kg, and momentum theory with 10-inch props gives about 0.5 kW ideal, about 1 kW real, about 45 A at hover, so the 4.9 to 5.5 min estimate stands. The SITL model is now 5.0 kg.
- Clearance under the pack, default standing pose (user's model, not measured): **5.8 cm**, with the pack 3.3 cm from the nearest leg (hip line 14.1 cm, belly 3.2 cm below it, 1 mm tape, pack 5.0 cm rounded up; the real pack is 4.3 cm, so maybe about 6.5 cm). Measure it, and how far the body drops when the legs take the landing load.

Software implications (see step 1 in section 7, and `flight_stack/docs/pack_under_pupper.md`, which lists every code path that lowers the body and the options):
- **Flight pose:** it must be a standing pose with the feet clearly below the pack, so the feet touch first and the legs can flex on landing without the pack hitting the ground.
- **Preflight altitude zero:** take off from the same pose the drone lands in. Otherwise the supervisor's altitude offset (preflight zero) is wrong by the difference.
- **Leg relax:** while a pack is fitted, any leg relax crushes the LiPo. Needs a TA or team decision, e.g. a rigid tray or skid that takes the weight, or stop and e-stop holding a standing pose instead of relaxing.
- **Mass and centre of gravity:** the low, spread mass changes hover throttle, the flight-time estimate, the SITL model mass (now 5.0 kg, from the user's model) and possibly attitude tuning. The tethered hover should check for oscillation.
- **Test cards:** now have a clearance measurement and a pack inspection after every landing (no dents, no puffing, tape intact).

## 5. What has been done

**Before 2026-11-30** (details in `PROGRESS.md` and DECISIONS).
- Night 1, no hardware: supervisor, link, envelope, fake vehicle, local service, read-only inventory, safety parameter list and checker, Gemini tools, robot interlocks, 13 failure scenarios.
- Night 2: battery logic (D-bat-6..9), link liveness, serial transport, Pupper battery check, the `stop.sh` guard, flight pose research, test cards, Gemini prompt safety points, and the SITL harness (N9).
- Lab session 1 (student present): code on the Pi, FC identified (Radiolink F405, ArduCopter 4.7.3), inventory, full read-only parameter dump, `proposed.parm`. Nothing written to the board, ever.

**Battery numbers** (all proposals): arm at 4.0 V/cell resting; land at 70% used (3640 mAh), under 3.5 V/cell for over 1 s, or at 3.3 V/cell; 180 s armed per pack; a hop needs 200 mAh and 30 s left; ArduPilot backup `BATT_LOW_MAH` 1300, `BATT_CRT_MAH` 780, `BATT_ARM_MAH` 1700, `BATT_ARM_VOLT` 24.0. About 5 min of hover to the land mark. SITL's 5 kg model hovers at 43.7 A and 0.45 throttle, which agrees.

**2026-11-30, daytime with the user.** Radio-loss masking fixed in SITL (D-radio-1: overrides spaced 0.35 s, `RC_FS_TIMEOUT` 0.2). FlySky receiver noted (D-radio-3). SITL model moved to 5.0 kg from the user's weights.

**2026-11-30, overnight, alone, no hardware.** The user asked for as much as possible without hardware, then a push and this handoff. In order:
1. Barometer faults (D-baro-1). SITL showed a frozen barometer keeps ArduPilot's altitude at 0 while the drone climbs past 7 m, still "healthy", and LAND doesn't stop it; a dead one is flagged unhealthy in 0.1 s but the EKF keeps its flags for 5 s. New in-flight checks: LAND on the SYS_STATUS barometer bit, and LAND when the altitude stops following the vertical speed (0.25 m over 1 s). SITL now catches the frozen case at a true 0.36 m (GPS off) or 0.82 m (GPS on).
2. Wind (SITL setup bug): `SIM_WIND_T` 0 scales the wind by sqrt(height / 60 m), so the "4 m/s" wind was 0.37 m/s at hop height. Fixed with `SIM_WIND_T` 1. The drift check now has something to catch, and does.
3. LAND that never disarms (D-land-1). With GPS and 4 m/s wind, LAND leaned into the wind on the ground, its land detector never fired, and ArduPilot refuses a GCS disarm until it does. The supervisor now asks for the kill switch (`pilot_action` in `flight_status`, read out by Gemini) after 4 s down.
4. Weak motor (D-motor-1). One motor at 60% sat at full output with no ArduPilot message, and the landing hit at 1.8 m/s. The supervisor now streams SERVO_OUTPUT_RAW and lands after 0.5 s at full output.
5. Hold lead (D-hold-1). The spacing fix had raised the peak to 0.78 m. CLIMB now ends early by climb rate x 0.35 s, capped at 0.15 m; peak back to 0.71 m, hold beginning at 0.48 m.
6. Assumption probes (`flight/sitl/probes.py`, `PROBES_SITL.md`): A3, A12, A20, A23, A24 settled (section 6).
7. Channel layout in one place (`flight/params/channels.py`): checks a parameter file against `config.py` and ArduPilot's own rule, and `--set mode=N kill=N authority=N --write` moves all three in the YAML and config together. The fake, the scripted pilot and SITL now follow `config.py`'s channels. It found the `RC5_OPTION` 153 conflict (section 4).
8. `rc_listen` additions for the bench session: the switch channels in the order they first moved with a suggested `--set` line, jitter per channel, and the longest stretch with every channel frozen.
9. `flight/tools/flight_log.py`: an offline report from a dataflash log, so the tethered hover gives the numbers the limits were guessed from.
10. New SITL rows: GPS glitch, GPS lost, weak motor, Pi loop stall, 10% link loss, a full hop through `flight.service` over HTTP, Gemini's own `hop` and `flight_status` tools (part7, on the course desk-test robot) through the service, `stop.sh`'s flight guard mid-hop, and a slow 5-hop session (opt-in).
11. Fake vehicle brought in line with SITL: barometer faults, updraft in the climb rate, motor outputs, LAND disarming with the stick centred (A12).
12. Docs: `docs/NEXT_LAB_SESSION.md` (runbook for the next bench session), `docs/pack_under_pupper.md` (every path that lowers Pupper's body, and the options, for the TA), test card lines (STABILIZE slot, "CLIMBING" call, kill-drop warning, pack inspection, log report, no wind without GPS), prompt safety points (`pilot_action`).
14. Second and later hops (the 5-hop session in SITL): a hop was refused to arm because the pilot's pitch stick was off centre ("Arm: Pitch (RC2) is not neutral") and the supervisor went to FAULT. Now it reads the stick trims and deadzones and refuses the hop up front (D-sticks-1). Also: the mode switch has to be moved away and back to ALT_HOLD after each hop. Both are on the hop card.
15. Open finding D-climb-1: the AltHold liftoff overshoots to 0.85-0.93 m/s, and single samples just past 1.0 m/s abort about 2 hops in 5 on "climbing much faster than commanded". A safe-direction LAND, so the limit is unchanged; the team should choose a fix (DECISIONS).
16. Arming over a lossy link (D-arm-1): with 10% of link traffic dropped, a lost arm command or a lost minimum-throttle override ended the hop in FAULT. The supervisor now arms only once ArduPilot shows its minimum throttle on ch3, and re-sends an unanswered arm (never forced). New SITL row `lossy_link` passes.
17. D-climb-1 investigated: the liftoff overshoot is physical (true vertical speed 0.87-0.92 m/s), so filtering the check would only hide real speed. A gentler climb step (130) completed 5 of 5 holds against 2 of 5 at 160. Default left for the team.
18. `flight_stack/README.md` brought up to date.
13. `gemini_pupper_work`: `flight_status` reads out `pilot_action`; `integration/pilot_action.patch`. All five patches apply in order to the pristine course repo and reproduce `gemini_pupper_work` (apart from its two `.gitignore` lines).

**Tests now.**
- flight_stack: **418 pass** (`cd flight_stack && .venv/bin/python -m pytest -q flight/tests`, about 16 s).
- `gemini_pupper_work`: `python3 lab/test.py robot` 36/36, `python3 robot/test_flight_tools.py` 43/43, `python3 robot/test_flight_guard.py` 13/13.
- Fake scenarios: 30 of 30 (`RESULTS.md`).
- SITL: **39 of 39 runs pass** (`RESULTS_SITL.md`), plus the opt-in 5-hop session: PASS (5 hops, every one landed and disarmed; 3 completed the hold, 2 aborted in the climb on D-climb-1).

## 6. SITL: what real ArduPilot code taught us

How to run: `cd flight_stack && PYTHONPATH=. .venv/bin/python -m flight.sitl.scenarios`. Four SITL instances in parallel, about 15 min, rewrites `RESULTS_SITL.md`. Name scenarios to run a subset (`... scenarios full_hop radio_loss`). `session_five_hops` is slow (about 12 min) and only runs when named. Probes: `PYTHONPATH=. .venv/bin/python -m flight.sitl.probes` (about 3 min, rewrites `PROBES_SITL.md`).

How the harness works: SITL runs from a temp dir with `--wipe` (`SITL_KEEP_DIR=1` keeps it, with its dataflash log); parameters come from defaults files (`copter.parm`, the safety list in SITL's names, `SITL_OVERRIDES`); SERIAL0 goes to the supervisor over UDP, SERIAL1 to the observer and parameter helper; the pilot's transmitter is SITL's RC input on UDP 5501+10·instance; ground truth is SIM_STATE.

Findings, each one something that would have hit the real board:

| # | Finding | What changed |
|---|---|---|
| 1 | 4.7 answers only new parameter names | `request_names()` asks for old and new |
| 2 | One burst of parameter reads loses replies | bounded re-requests |
| 3 | Arming right after boot fails ("Accels inconsistent") | preflight waits for ArduPilot's pre-arm bit |
| 4 | Fence avoidance stops climbs at `FENCE_ALT_MAX - FENCE_MARGIN`; 2 m and 2 m = no climb | `FENCE_MARGIN` 1 |
| 5 | `FS_OPTIONS` 16 means a dead supervisor doesn't land | `FS_OPTIONS` 0 |
| 6 | Thrust scales with battery / model voltage | 6S model JSON |
| 7 | Steady overrides hide a lost radio (A25) | D-radio-1 spacing, `RC_FS_TIMEOUT` 0.2 |
| 8 | A frozen barometer: altitude stuck at 0, drone past 7 m, LAND doesn't help | D-baro-1 altitude-vs-climb check |
| 9 | A dead barometer: EKF flags stay 5 s | D-baro-1 SYS_STATUS check in flight |
| 10 | LAND with GPS in wind leans on the ground and never disarms; GCS disarm refused | D-land-1 `pilot_action` asks for the kill |
| 11 | A weak motor pins at full output with no message | D-motor-1 saturation check |
| 12 | The override spacing adds 0.07 m to the peak | D-hold-1 hold lead |
| 13 | `SIM_WIND_T` 0 makes low-level wind tiny | `SIM_WIND_T` 1 in the wind rows |
| 14 | ArduPilot won't arm with roll, pitch or yaw off centre; the supervisor then went to FAULT | D-sticks-1 preflight check |
| 15 | ArduPilot changes mode only when the switch moves: after LAND the pilot must flip it away and back | hop card |
| 16 | AltHold liftoff overshoots the commanded climb, and trips the 1 m/s check now and then | open: D-climb-1 |
| 17 | One lost message (arm command, or the min-throttle override before it) ended a hop in FAULT | D-arm-1: arm on confirmed min throttle, re-send unanswered arms |

Settled assumptions (full table at the end of `ASSUMPTIONS.md`):
- Confirmed: A1, A2, A3 (overrides from sysid 200 ignored, 255 honoured), A4, A5/A27, A6, A8/A9, A10 (with the fence catch), A11, A13, A23 (plain disarm in flight refused silently), A24 (kill at 0.9 m: motors stop in 0.5 s, ground at 3.9 m/s, disarmed 4.7 s later), A26, A28.
- A12 settled: LAND disarms with the stick centred, 0.4 s after touchdown.
- A20: the altitude fence works without GPS, but it only starts a LAND; a fast STABILIZE climb overshot to 6 m. The tether is the ceiling.
- Refuted: A7, A25, A31-A36 (the new rows above).
- Not tested: A14-A19, A21, A22, A29, A30 (partly).

What SITL can't tell us: the low, heavy pack's effect on stability, real vibration, prop wash on the barometer, the real receiver, the Pi's timing under the robot stack, and Pupper's legs.

## 7. Next steps, in order

1. **TA or team decision: the pack under Pupper** (`flight_stack/docs/pack_under_pupper.md`). Anything that lowers the body puts about 5 kg on the LiPo, disarmed or not. Options: a skid or tray (recommended), move the pack, never relax with a pack fitted (software, changes the e-stop), or procedure only. Then measure the real clearance and the landing sag, and weigh the assembled robot.
2. **Next bench session: follow `flight_stack/docs/NEXT_LAB_SESSION.md`.** Props off throughout. In order: `rc_listen` switch map and receiver failsafe test (transmitter off at the end), `channels --set ... --write`, regenerate `proposed.parm`, the student loads it in QGC and exports `golden.parm`, `param_dump` plus `check` plus `channels`, bench failsafe checks, then the service on the bench. Decide whether to keep the ch5 arm/disarm switch.
   - If the receiver doesn't produce "Radio Failsafe" with the transmitter off: set its failsafe positions (D-radio-3) and repeat.
   - Re-run SITL after the remap.
3. **GPS outdoors** (3D fix, 8+ satellites) and the **compass** question (probably in the GPS module).
4. **Student setup, props off:** radio and accelerometer calibration, a props-off motor test for frame 18's order and directions.
5. **Tethered manual hover** (`TEST_CARD_hover.md`, after `TEST_CARD_lift.md`). Then run `python -m flight.tools.flight_log <log>.BIN` on its log: hover throttle and current replace the guesses; the altitude-vs-climb gap must be well under 0.25 m; any WARNING is a no-go until understood. Put the real hover throttle into `flying_pupper_6s.json` (`hoverThrOut`) and re-run SITL.
6. **Before the first hop:** TA review of the patches (`integration/`, six now) and of `flight_pose_controller` (pose, gains, and that it has no e-stop on purpose). Then, props off, student at the robot: apply the patches in `~/gemini_pupper`, restart the stack, and on a stand run `flight_pose` and hold 5+ min, switching back to walking ten times (`hop_walk_cycle.md` step 5); step 1 resolved; the service bench test on the Pi (watch for loop overruns with the robot stack running); then `TEST_CARD_hop.md`.
7. **Decide D-climb-1** (DECISIONS): the liftoff overshoot is real (about 0.9 m/s true), and the 1 m/s check aborts some hops. First thing to try: `climb_step_pwm` 130 (5 of 5 holds in SITL against 2 of 5 at 160), after looking at the hover log's climb rate (`flight_log`). Filtering the check would only hide real speed.
8. **Software still open** (no hardware needed):
   - A slowly drifting barometer is invisible to every check (D-baro-1); only the pilot and tether cover it.
   - The motor check skips silently if the FC never streams SERVO_OUTPUT_RAW. Confirm the stream on the bench (the service's telemetry), then consider making it required.
   - Whether the Pi could spot a receiver that holds values depends on the jitter numbers from step 2.
   - `MORNING_REPORT_2.md` was never written as a separate file; this handoff covers it.

## 8. Errors hit and how they were fixed

**Earlier sessions.**

Kit assumptions that were wrong:
- **Betaflight:** the board was already ArduPilot, so flashing was skipped.
- **Battery size:** a 2200 mAh guess; the real pack is 5200 mAh, so everything was re-derived.
- **Mode channel:** the board uses ch6, not ch5. Channel lines are on hold until the switches are mapped.

4.7 renames and units, handled in `safety_params.yaml` with alt names:
- `ANGLE_MAX` → `ATC_ANGLE_MAX` (deg);
- `LAND_SPEED` → `LAND_SPD_MS` (m/s);
- `PILOT_SPEED_UP` → `PILOT_SPD_UP` (m/s);
- `ARMING_CHECK` → `ARMING_SKIPCHK` (inverted);
- `SYSID_MYGCS` → `MAV_GCS_SYSID`;
- `AFS_ENABLE` isn't in this build.

Floats in the battery checks:
- 19.8/6 came out just above 3.3, so pack volts are compared with an epsilon;
- 5200 × 0.7 came out as 3639.999…, so the land mark is rounded.

Tests:
- Tests were updated to the new numbers when limits changed by instruction, never loosened.
- Failsafe-only fake tests turn off the battery arming threshold for themselves only.
- The loop:// MAVLink test injects a heartbeat from sysid 1, because the link ignores its own sysid.
- A sed edit wrongly changed a decode test's firmware version; it was reverted.
- The fake lacked `LOG_BACKEND_TYPE`, so preflight refused; it was added.
- A YAML colon in a reason broke parsing; reworded.
- `propose.py` missed the last YAML entry; fixed.

SSH and the Pi:
- `ssh-copy-id` was run on the Pi itself, so the laptop key never got there. Fixed with a one-time askpass script, deleted at once.
- `pgrep` matched itself. Use `ps` or `fuser` to check the port.
- The Pi became unreachable: unresolved, ask for the IP.

GPS: not seen with the battery in at first. Seen once it was properly in the GPS socket with its light on.

SITL:
- Needed `robust_parsing` on the MAVLink parsers.
- The JSON frame model must be given relative to SITL's working directory; the absolute path panicked.
- `LOG_BACKEND_TYPE` 2 fails pre-arm in SITL (no flash chip), so SITL uses 1.
- Plus the six findings in section 6.


**Overnight 2026-11-30: what failed, and what it taught.**
- **A fault scenario that injected nothing, and passed.** `SIM_ENGINE_FAIL` is a bitmask (motor 1 = 1), not an index; setting 0 did nothing, the motors stayed equal, and "no height excursion" passed. Lesson: a fault test must check its fault took effect. Every fault row added since checks it (motor spread, GPS seen unhealthy, the glitch seen as a 20 m jump).
- **Scenarios that couldn't fail the way they meant to.** `baro_bad` and `wind_drift_uncorrected` "failed" for months for a wrong reason: the supervisor had no in-flight barometer check (a real gap, now fixed), and SITL's wind profile made the wind tiny (a setup bug). Lesson: when SITL disagrees with expectations, read the ArduPilot source before changing either side. Both answers were in a few lines of C++.
- **The fake hid a bug in itself.** Its updraft moved the drone without changing the reported climb rate. The new altitude-vs-climb check caught it as a "stuck barometer" in the fake's own updraft scenario. Fixed in the fake, not the check (rule 10).
- **The fake's A12 reading was stricter than reality.** It needed the stick at minimum to disarm in LAND; SITL disarms with it centred. Fixed to match SITL, with the old reading kept as an option.
- **Scenario bookkeeping.** The first `service_hop` started watching states after the hop request and stopped before the last status, so it reported a working hop as failed. A test harness bug, fixed; the service was fine.
- **Small slips.** A Python edit inserted functions between `@dataclass` and its class (import error, caught by the tests at once); a self-check `assert` in an edit script was wrong and stopped it halfway (re-run on the rest); `channels.py`'s first version also rewrote "on ch5" in a comment about the board, which would have made it say something false (removed).
- **The session and lossy-link rows failed, each time on something real.** First the pilot never moved the mode switch out of LAND (ArduPilot changes mode only on switch movement); then a hop failed to arm on an off-centre pitch stick and the supervisor went to FAULT (fixed with a preflight check); then takeoff transients tripped the climb-rate check (left as a finding, D-climb-1, because changing the check to make the row pass would break rule 10). The row now checks what it is for: cooldown, pack accounting, and every hop ending disarmed. The lossy-link row then showed one lost message could FAULT a hop before takeoff, twice over (D-arm-1).
- **My hold lead had a bug that only a full run showed.** It used the instantaneous climb rate, so a liftoff spike gave a 0.35 m lead and a hold at 0.27 m; in the weak-motor row the drone then dropped to the ground. Unit tests and three targeted SITL runs had passed. Lesson: one new number that depends on a noisy signal needs a cap, and a full run after every change to the climb. Capped at 0.15 m; the full hop now checks where the hold begins.
- **Time.** SITL runs in real time: the full suite is about 15 minutes, so changes were batched and subsets run while writing docs.

## 9. Open questions for the user or team

- **Pack under Pupper:** which option in `docs/pack_under_pupper.md`? Real clearance, landing sag, assembled weight.
- **Transmitter:** which switches are mode, kill and authority (2- or 3-position)? Receiver model and protocol? Its failsafe setting (D-radio-2/3)? Keep the ch5 arm/disarm switch, move it, or drop it?
- **Kill switch option:** 31 (Motor Emergency Stop) or 165 (Arm/Emergency Stop)?
- **Compass:** present? Turn its arming check back on?
- **The Pi:** current IP? Disable ModemManager?
- **Reviews:** every PROPOSAL in `config.py` (new tonight: `alt_consistency_*`, `stuck_ground_*`, `motor_saturation_*`, `hold_lead_s`, `hold_lead_max_m`, `arm_retry_s`), the DECISIONS entries, and the TA review of the robot patches.
- **Outdoor flying without GPS:** SITL drifted 11.8 m in one hop in 4 m/s of wind. Indoors only without GPS?

## 10. Commands

From `flight_stack/` (hardware commands only with the student's OK and props off):
```sh
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt   # pymavlink, pyserial, PyYAML, pytest
.venv/bin/python -m pytest -q flight/tests                           # 418 tests
.venv/bin/python -m flight.scenarios                                 # fake-vehicle scenarios -> RESULTS.md
PYTHONPATH=. .venv/bin/python -m flight.sitl.scenarios               # SITL scenarios -> RESULTS_SITL.md (~15 min)
PYTHONPATH=. .venv/bin/python -m flight.sitl.scenarios session_five_hops   # slow, opt-in (~12 min)
PYTHONPATH=. .venv/bin/python -m flight.sitl.probes                  # ArduPilot behaviour probes -> PROBES_SITL.md
.venv/bin/python -m flight.hw.inventory --port <port> --props-off-battery-unplugged    # or --props-off-battery-in
.venv/bin/python -m flight.hw.param_dump --port <port> --props-off-battery-unplugged --out live.parm
.venv/bin/python -m flight.hw.rc_listen --port <port> --props-off-battery-in --seconds 60
.venv/bin/python -m flight.params.channels params/live_lab1.parm     # channel layout problems, now and after the proposal
.venv/bin/python -m flight.params.channels --set mode=N kill=N authority=N [--write]
.venv/bin/python -m flight.params.propose params/live_lab1.parm params/proposed.parm
.venv/bin/python -m flight.params.check golden.parm live.parm
.venv/bin/python -m flight.tools.flight_log <log>.BIN [--md report.md]   # offline, after a flight
```
From `gemini_pupper_work/`:
```sh
python3 lab/test.py robot && python3 robot/test_flight_tools.py && python3 robot/test_flight_guard.py
```
Rebuild SITL elsewhere:
```sh
git clone --depth 1 --branch Copter-4.7.3 --recurse-submodules --shallow-submodules https://github.com/ArduPilot/ardupilot
./waf configure --board sitl && ./waf copter
```
Or set `$ARDUPILOT_SITL` to the binary. On the GitHub branch the stop-path SITL row finds `robot/flight_guard.py` next to `flight_stack/`.

Updating the GitHub branch from a scratch clone of `adoshi25/gemini_pupper` on branch `flying-pupper`:
1. Replay new `gemini_pupper_work` commits with `git format-patch` / `git am`.
2. Bring in `flight_stack` with `git fetch <ROOT/flight_stack> main && git merge -X subtree=flight_stack FETCH_HEAD`.
3. Copy `HANDOFF.md` and the planning docs into `flight_stack/docs/project/`.
4. Scan for secrets (`.wandb_key`, the Pi password, tokens).
5. Push to `flying-pupper` only.
