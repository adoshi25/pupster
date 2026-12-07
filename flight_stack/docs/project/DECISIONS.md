# Decisions made overnight (for the student to review)

Every one of these is a proposal. Numbers live in `flight_stack/flight/config.py`.

## Setup
- D-setup-1: Python 3.9.6 (macOS system `/usr/bin/python3`) is the only Python found. Everything targets 3.9
  (`from __future__ import annotations`, no `match`, no `X | Y` at runtime).
- D-setup-2: The home folder is itself a git repository. I ran `git init` only inside `flight_stack/` and
  `gemini_pupper_work/`, as START_HERE says, and committed nothing to the home repo.
- D-setup-3: `gemini_pupper_work/.gitignore` got three extra lines (`.venv/`, `.pytest_cache/`). The patch
  files only cover `lab/` and `robot/`, so this doesn't show up in them.

## Config (M1)
- D-cfg-1: Channel map proposal: 1-4 sticks (AETR, ArduPilot default RCMAP), 5 flight mode, 6 kill switch
  (RC6_OPTION 31), 7 authority switch (RC7_OPTION 46). Change in config if the transmitter differs.
- D-cfg-2: Climb step = centre + 160 PWM: 60 PWM past the default 100 PWM deadzone, which is about
  60/400 × PILOT_SPEED_UP. At the 250 cm/s default that's ~0.37 m/s, so 0.5 m takes ~1.5 s.
- D-cfg-3: Test ceiling 1.5 m, altitude margin 0.5 m (target + 0.5 m → LAND). The config refuses any
  allowed height whose height + margin is above the ceiling.
- D-cfg-4: Battery: 6S, arm only at ≥ 3.9 V/cell at rest, LAND at 3.5 V/cell under load or 70% of a
  4000 mAh pack used. Capacity is a placeholder until the pack is known.
- D-cfg-5: GPS counts as healthy only with a 3D fix, ≥ 8 satellites, HDOP ≤ 2.0 and data < 1 s old. Drift
  radius 3 m.
- D-cfg-6: Cooldown between hops 120 s.
- D-cfg-7: Supervisor loop 20 Hz; a gap over 0.15 s counts as an overrun and lands.

## Link (M3)
- D-link-1: Override message = ch3 value, ch1/2/4-8 = 0 (release), ch9-18 = 0 (ignore). So every message
  also hands back any channel that might ever have been held by mistake.
- D-link-2: Height source order: GLOBAL_POSITION_INT.relative_alt first (baro-backed without GPS), then a
  barometric height from SCALED_PRESSURE relative to the ground pressure the link averages while disarmed
  (frozen at arming). The second source cross-checks the first: more than 1 m apart → LAND.
- D-link-3: VFR_HUD.alt isn't used (it's AMSL on Copter); VFR_HUD.climb is the climb rate.
- D-link-4: The link ignores every message whose sysid isn't the configured flight controller, and
  heartbeats from other components.
- D-link-5: An override with a PWM outside throttle_min..throttle_max is refused, not clamped.
- D-link-6: `flight_termination()` needs the keyword `i_understand_the_drone_will_fall=True`; nothing calls it.

## Fake vehicle (M4)
- D-fake-1: In LAND the fake disarms on touchdown only with throttle at minimum (docs/START_HERE). ArduPilot
  source doesn't check the stick (A12). The supervisor holds minimum throttle in LAND either way. Pass
  `land_disarm_needs_min_throttle=False` to model the source reading.
- D-fake-2: RC_CHANNELS reports the pilot's sticks, not overridden values (open question A26). The supervisor
  never reads channel 3, so either answer works.
- D-fake-3: Heartbeats default to 1 Hz like ArduPilot. The fake honours SET_MESSAGE_INTERVAL; real ArduPilot
  may not for HEARTBEAT (A28).
- D-fake-4: Stand-in numbers: hover 40 A, pack resistance 0.05 Ω, baro noise 3 cm (1σ), drift 2 mm/s,
  vertical-speed lag 0.3 s, LAND 0.35 m/s.

## Supervisor (M5): please review these
- D-sup-1 **PASSIVE sends exactly one "release all channels" override, then nothing.** START_HERE says "never
  send another command that flight". A release isn't a flight command: it gives throttle back to the pilot
  straight away instead of after RC_OVERRIDE_TIME. If you want the strict reading, delete the
  `release_overrides()` call in `_to_passive`; the test then needs changing too.
- D-sup-2 **Heartbeats continue in PASSIVE and FAULT.** Stopping them would set off ArduPilot's GCS failsafe
  (LAND) while the pilot is flying.
- D-sup-3 **ArduPilot's own failsafes switching to LAND (battery, fence, GCS, radio) count as "mode changed
  by someone else" → PASSIVE.** That's the literal rule. The other option is to adopt ArduPilot's LAND as
  supervisor LANDING and keep throttle at minimum so it disarms by itself. Under the docs reading of A12, the
  pilot then has to lower the throttle at touchdown. Brief the pilot on this.
- D-sup-4 After every hop ArduPilot is left in LAND. The pilot's mode switch already sits at ALT_HOLD, so they
  have to flick it to get ALT_HOLD back before the next hop. Preflight refuses until they do.
- D-sup-5 `land()` while PASSIVE returns ok=false ("the safety pilot has control"). The latch outranks
  "always accepted". In FAULT it also returns ok=false.
- D-sup-6 Cancelling during ARMING goes to LANDING (LAND mode, minimum throttle, disarm), not straight to READY.
  That way an arm command already on its way can't leave an armed drone that nobody is supervising.
- D-sup-7 Landing timeout (40 s from LAND to disarmed): release throttle to the pilot and FAULT.
- D-sup-8 Arm timeout: send disarm and release, then FAULT, quoting ArduPilot's last "Arm:" status text.
- D-sup-9 In flight, a stale or missing Pupper report doesn't land (the robot server may restart, §9); an
  explicit fault report does. To arm, a fresh "ready" report (< 2 s) is required.
- D-sup-10 The supervisor also lands when the RC link is in doubt (RC_CHANNELS > 0.5 s old or receiver
  unhealthy). DESIGN §6 doesn't list it, but it covers open question A25.
- D-sup-11 An exception inside the loop: airborne → LANDING; on the ground → FAULT.
- D-sup-12 If a disarm happens in flight that the supervisor didn't send (kill switch, crash), it goes straight
  to LANDED and sends nothing more.

## End-to-end (M6)
- D-e2e-1: Stream requests raised to 10 Hz for SYS_STATUS, BATTERY_STATUS and EKF_STATUS_REPORT (DESIGN §10).
  At 5 Hz the 0.3 s freshness limit left only 0.1 s of margin for serial jitter.
- D-e2e-2: The scenarios use the fake's own parameters as the golden file. On hardware the golden file is the
  student's exported `golden.parm`.
- D-e2e-3: Known limit: an updraft stronger than the LAND descent speed (0.35 m/s proposed) keeps lifting the
  drone while it lands. Software can't beat that; the tether length is the real ceiling.
- D-e2e-4: With no GPS, nothing in software notices drift: 17 m in the fake in a 2.5 m/s wind with no pilot
  correction. The pilot and the tether are the only protection, as the design says.

## Service (M7)
- D-svc-1: HTTP on 127.0.0.1 instead of DESIGN's Unix socket, because START_HERE needs Windows too. A random
  32-byte token is written to `flight_stack/run/service.json` (mode 0600) with the port; the service picks
  a free port each start.
- D-svc-2: Every link call (supervisor ticks and HTTP-triggered commands) is serialised under the supervisor's
  lock, because pymavlink's encoder isn't thread-safe.
- D-svc-3: `/reset_fault` exists for a person at the drone. No Gemini tool calls it.
- D-svc-4: `python -m flight.service --udp PORT` exists for SITL later. Real hardware needs a serial transport
  in `flight/hw/`, which deliberately doesn't exist yet.

## Inventory (M9)
- D-inv-1: For ArduPilot it first listens without writing anything, then sends only REQUEST_MESSAGE for
  AUTOPILOT_VERSION / SYS_STATUS / GPS_RAW_INT / RC_CHANNELS, from sysid 254 (not the GCS id 255) and
  **without a heartbeat**, so ArduPilot's GCS failsafe never starts watching it.
- D-inv-2: For Betaflight, only empty MSP v1 read requests (API version, variant, version, board info,
  build info, status, RC, RX config, status ex). It never enters the CLI.
- D-inv-3: The CLI needs an explicit `--port` (no port listing or scanning) and the flag
  `--props-off-battery-unplugged`. It needs pyserial, which isn't installed tonight (no hardware).

## Gemini tools (M11): wording and checks for you to review
- D-gem-1: `hop` doesn't go through `robot.queue`. The supervisor is the flight queue: it owns the timing and
  keeps going if the robot server restarts. It also refuses unless Pupper's queue is empty.
- D-gem-2: Pupper readiness = queue empty and nothing running, not following, not fallen, `upright()` true,
  and **`flight_pose_controller` active**. That controller doesn't exist yet: the name is a placeholder until
  the TAs pick one (DESIGN §8), so `hop` refuses on the real robot today. Ears and Pupper's battery aren't
  checked (no API for them in this repo).
- D-gem-3: `hop` reports Pupper's readiness to the supervisor right before asking. The supervisor refuses
  without a "ready" report under 2 s old.
- D-gem-4: `height` is a string enum (`["0.5"]`) so Gemini can only pick listed heights; `hold_seconds` is a
  number, 0–5 s, checked both in the tool and in the supervisor.
- D-gem-5: With no flight service, or no flight code installed, every tool refuses and says why. `land` adds
  "if the drone is flying, the safety pilot must land it".
- D-gem-6: The client is found through `FLIGHT_STACK_DIR`, the repo root (`flight/` at the root, the target
  layout) or `../flight_stack` (tonight's layout). The service file can be overridden with `FLIGHT_SERVICE_FILE`.
- D-gem-7: `prompt.md` is untouched (it's the student's TODO 1/6/11). Its Safety section should mention flying
  before Gemini is given these tools. That's your call.

## Robot interlocks (M12, TA review)
- D-int-1: "A hop is under way" = the supervisor reports armed, or state WAIT_AUTHORITY / ARMING / CLIMB /
  HOLD / LANDING / PASSIVE. Leg motion is blocked from the moment a hop is accepted, not only once armed,
  so Pupper can't start walking while the pilot reaches for the switch.
- D-int-2: Service file present but not answering → treated as flying (no leg motion). No service file →
  not flying (normal lab use is unaffected).
- D-int-3: While flying: `switch_to` refuses everything except `flight_pose_controller` (relaxing the legs
  included); `queue()` refuses all motion up front; `immediate_stop` (the stop tool) and the gamepad
  e-stop ask the supervisor to land; the gamepad e-stop does **not** relax the legs; the tilt e-stop
  reaction is ignored (airborne tilt is the supervisor's job). The controller's own internal tilt latch
  (inside the ROS controller, not robot_api) still exists: a TA question for the flight pose controller.
- D-int-4: `flight_pose_controller` is added to LEG_CONTROLLERS so switching to it deactivates the walking
  policies. It doesn't exist yet.
- D-int-5: Not done: `robot/stop.sh` landing first (it's a shell script that kills the server; DESIGN §8).
  Ears aren't handled (the ear node is unknown in this repo).
- D-int-6: Each interlock check is a blocking local HTTP call (2 s timeout) inside the async server. That's
  fine while the service is healthy. A hung service stalls motion requests for up to 2 s each, which is
  also the fail-safe direction.

# Night 2 decisions

- D-n2-0: The night 2 kit's `START_HERE.md` would overwrite last night's (which START_HERE says not to touch), so it is saved as `START_HERE_night2.md`. Its `README.txt` is identical to the existing one and was not copied. PROGRESS/DECISIONS/ASSUMPTIONS live in ROOT, not `flight_stack/`; night 2 keeps them there.

## N2 battery (2200 mAh 6S): SUPERSEDED by D-bat-6..9 below (the pack is 5200 mAh 100C)
- D-bat-1, the rules. The old ones (instant land at 3.5 V/cell loaded, 70% of 4000 mAh) don't fit a small pack at ~17C: a fresh pack can sag to ~3.8 V/cell at climb current and a tired one well under 3.5, so the instant voltage rule would cause nuisance landings and the mAh rule pointed at the wrong pack. The new ones (all PROPOSAL, `config.py`):
  - primary: LAND once 65% of capacity (1430 mAh) is used from this pack;
  - sag-aware voltage: LAND if the loaded voltage stays under 3.4 V/cell for more than 1 s (a climb's dip doesn't count). I chose a sustained loaded threshold over a V + I·R resting estimate because it doesn't depend on a guessed internal resistance or an uncalibrated current sensor; ArduPilot's own failsafe uses its R estimate (BATT_FS_VOLTSRC 1) as the second opinion;
  - hard floor: LAND at once on any reading at or under 3.2 V/cell;
  - pack time: at most 90 s armed per pack for early tests; a hop needs 30 s left;
  - before a hop: resting at 4.0 V/cell or more (up from 3.9), and this pack's used mAh + a 160 mAh hop reserve must fit under the 1430 mAh mark.
  - `config.validate()` refuses floor ≥ sag ≥ arm orderings and a land mark above 80%.
- D-bat-2, ArduPilot backup (safety_params.yaml): BATT_CAPACITY 2200, BATT_FS_VOLTSRC 1, LOW_VOLT 21.0 / CRT_VOLT 20.4 (3.5 / 3.4 V/cell resting estimate), LOW_TIMER 5, LOW_MAH 660 / CRT_MAH 440 (remaining), both actions Land, ARM_VOLT 24.0, ARM_MAH 880. Names are the same in Copter-4.7.3 (checked in its source). The capacity failsafe is immediate; voltage ones wait LOW_TIMER (A30).
- D-bat-3, per-pack counting. USB from the Pi may keep the FC powered across a swap, so its mAh counter can carry over (A29). The supervisor counts from a person's `POST /new_pack` (ground only) or from an FC reboot (its counter drops by > 50 mAh). Until someone says "new pack", it counts everything the FC counted, which errs towards landing early. Recommended routine: on every swap, unplug the FC's USB (reboot) and call new_pack.
- D-bat-4, flight-time estimate. 1430 usable mAh at 35–40 A hover is 2.1–2.5 min of hover to the land mark. One 0.5 m hop with a 3 s hold used 80 mAh and 8.2 s armed in the fake (arming, ~2 s climb, hold, ~2 s LAND), so a fresh pack has room for about 15 hops by mAh; the 90 s pack-time cap allows about 7 (each needs 30 s left, so it stops after ~60 s armed). Expect 5–7 hops per pack in early tests, with the 2 min cooldown between them. The fake's current model is a guess, so measure real mAh per hop on the first hops. Sag is the unknown: measure loaded V/cell at hover on the first tethered hover (TEST_CARD_hover) and revisit 3.4 V/cell and 1 s then.
- D-bat-5, fake pack: LiPo resting curve (4.20 V full, 3.84 V at 50%, 3.68 V at 10%), internal resistance a parameter (0.06 Ω healthy, 0.12 Ω tired), current reported in SYS_STATUS/BATTERY_STATUS, ArduPilot's battery failsafe and arming checks as in 4.7.3. The "Low battery" scenario now uses a 0.12 Ω tired pack and lands on sustained sag (it used to rely on the instant 3.5 V rule).

## N3 link liveness (A28)
- D-link-1: "link alive" now means ATTITUDE (asked for at 20 Hz; DESIGN wants ≥ 10 Hz) is younger than 0.3 s; older lands, and arming aborts. The heartbeat keeps its job for mode and armed state, with its own limits: 2.5 s in flight (1 Hz default plus one lost message, with margin) and 1.5 s before a hop. The link still asks for 4 Hz heartbeats; nothing depends on getting them. `validate()` keeps the liveness limit ≤ 0.5 s and the heartbeat limit in (1, 3] s.
- D-link-2: with 1 Hz heartbeats, news of a mode change can take up to ~1 s. In STABILIZE the supervisor's 1660 µs climb throttle would mean ~66% raw throttle, so that second matters. The supervisor now also watches the pilot's mode switch (channel 5 in RC_CHANNELS, 10 Hz, never overridden) and goes PASSIVE as soon as it leaves the position it was in at authority-on. That's stricter than before, and `watch_mode_switch` turns it off if the student prefers. The pilot is still briefed that the authority switch is the takeover.
- D-link-3: all 13 scenarios also run with the fake at 1 Hz heartbeats (26 more runs, all pass).

## N4 serial transport
- D-ser-1: two explicit hardware modes, not one flag. `bench` (props off, battery unplugged) for the inventory and parameter reads; `supervised-flight-test` only when the student says one is under way (CONTEXT rule 2's exception). Each prints its own checklist before the port opens. `flight.service --serial` refuses without one of `--props-off-battery-unplugged` / `--supervised-flight-test`.
- D-ser-2: the port is always named by the caller; nothing lists or scans ports. Network-style pyserial URLs (socket://, rfc2217://, hwgrep:// …) are refused; `loop://` is allowed for tests. Real ports open with `exclusive=True` so a second process can't share the FC port (D4).

## Battery update: the pack is 5200 mAh 100C 6S (student, 2026-11-28)
The student confirmed the drone pack: 5200 mAh, 100C, 6S (22.2 V nominal). D-bat-1, 2 and 4 above were for a 2200 mAh guess; their structure stays (mAh first, then sustained sag, then a floor, plus a pack-time cap and per-pack counting, D-bat-3), and the numbers change as below. All still PROPOSALS except capacity and cell count, which are now marked fixed in `config.py`.
- D-bat-6, why the numbers move. A 5200 mAh pack weighs ~0.8 kg, so hover goes up to ~45 A (fake model; CONTEXT estimated 37–45 A). That's only ~9C on a 100C pack. Internal resistance is ~4 mΩ/cell (~0.025 Ω pack), so sag at hover is ~0.2 V/cell, against ~0.4–0.8 on the 2200. A fresh pack loads to ~4.0 V/cell at climb current (fake). Sag no longer causes nuisance landings, so the voltage rules can sit higher and still mean "nearly empty".
- D-bat-7, supervisor rules:
  - land at 70% used (3640 mAh), up from 65%; 70–80% is the usual LiPo limit, and 70% keeps margin;
  - sustained sag: under 3.5 V/cell loaded for more than 1 s (≈3.7 V resting with this little sag, ~10–15% left), up from 3.4; it backs up a wrong mAh count;
  - hard floor: 3.3 V/cell, up from 3.2;
  - hop reserve: 200 mAh (15 s at ~45 A ≈ 190 mAh), up from 160;
  - pack time: 180 s armed per pack for early tests, up from 90; still a cap well under the ~5 min available;
  - arm at 4.0 V/cell resting, unchanged.
  - Exact-threshold readings now compare in pack volts and a rounded mAh mark (19.80 V lands at the 3.3 V floor; 70% of 5200 is exactly 3640). This makes the limits act exactly as written; nothing got looser.
- D-bat-8, ArduPilot backup (safety_params.yaml, fake DEFAULT_PARAMS): BATT_CAPACITY 5200; LOW_MAH 1300 (25% left, i.e. 75% used); CRT_MAH 780 (15% left); ARM_MAH 1700 (the supervisor itself needs 1760 = 1560 left at the mark + 200 for a hop); FS_VOLTSRC 1, LOW_VOLT 21.0, CRT_VOLT 20.4, LOW_TIMER 5, ARM_VOLT 24.0 and both actions Land are unchanged.
- D-bat-9, flight-time estimate. 3640 usable mAh at 40–45 A hover is 4.9–5.5 min of hover to the land mark, matching CONTEXT's 4–6 min. One 0.5 m / 3 s hop used 89 mAh and 8.2 s armed in the fake, so by mAh a pack covers ~40 hops. The 180 s cap (each hop needs 30 s left, so it stops after ~150 s armed) allows ~18, and the 2 min cooldown makes that ~40 min of wall time. The test cards cap the first day at 5 hops per pack. The current model is a guess: measure hover current, mAh per minute and sag on the first tethered hover (TEST_CARD_hover) and revisit the reserve and the 3.5 V/cell threshold then.
- Fake vehicle: BATT_CAPACITY 5200, r_internal 0.025 Ω healthy (tests use 0.06–0.12 for tired or cold), hover 45 A. The "Low battery" scenario's 0.12 Ω pack now lands on the hard floor at climb current (it used to land on sustained sag). Either is a battery landing, and the scenario checks for that.
- Test cards (`flight_stack/docs/TEST_CARD_{lift,hover,hop}.md`) are written for this pack.

## Radio loss while the supervisor overrides (open safety item from N9, 2026-11-30)
- D-radio-1, the problem. SITL showed (A25) that with 20 Hz throttle overrides ArduPilot's radio failsafe never fires. In Copter-4.7.3, `RC_Channels::read_input()` returns "new input" when a receiver frame arrives *or* when any RC_CHANNELS_OVERRIDE arrived since the last call (`has_new_overrides`, set by `RC_Channel::set_override` for every channel in the message, releases included). `Copter::read_radio()` resets its `RC_FS_TIMEOUT` timer on every such call. So steady overrides keep the timer from ever running out, SYS_STATUS keeps the receiver healthy, and RC_CHANNELS keeps streaming the receiver's last values.
- D-radio-1, the fix (all PROPOSALS). Leave gaps. The link sends an override message at most once every `override_min_gap_s` = 0.35 s (it skips sends that come too soon; the supervisor still calls every loop, so the newest value goes out at the next free slot). `RC_FS_TIMEOUT` goes from 1 s to 0.2 s (range 0.1 to 10). With a live receiver nothing changes, since frames come every 5 to 20 ms. With a dead one, each 0.35 s gap is longer than 0.2 s, so ArduPilot's own radio failsafe fires and lands (FS_THR_ENABLE 3), 0.2 to 0.55 s after the loss. A release is never delayed.
  - `validate()` enforces gap >= RC_FS_TIMEOUT + 0.1 s (Pi loop and serial jitter), and 2 x (gap + one loop) <= RC_OVERRIDE_TIME (1 s), so one lost override message doesn't hand throttle back to the stick.
  - After the failsafe, the next override clears it again (`set_throttle_and_failsafe`, override throttle above FS_THR_VALUE 975), but the mode stays LAND. The supervisor sees LAND it didn't choose, recognises ArduPilot's "Radio Failsafe" text (or an unhealthy receiver), goes PASSIVE with that reason and releases the throttle. From then on no overrides arrive, so `has_valid_input()` stays false and LAND ignores the receiver's frozen sticks (no repositioning from stale roll/pitch).
  - Cost: a throttle change can reach the FC up to 0.35 s late. Climb to hold overshoots by up to ~0.1 m more at 0.3 m/s. The fence (1.0 m) and the altitude limit (target + 0.5 m) are unchanged. A supervisor that dies now hands the throttle back 0.65 to 1.0 s after its last message instead of exactly 1.0 s.
  - Cost: a real receiver dropout over 0.2 s now lands the drone. For a 0.5 m tethered hop that's the safe direction. Check on the bench (props off) that the real receiver never goes 0.2 s without a frame (no "Radio Failsafe" in QGC's messages over a few minutes, transmitter on).
- D-radio-2, what this needs from the receiver (student, on the bench). Failsafe set to **no pulses**, or a protocol that flags failsafe frames (SBUS failsafe bit, CRSF/ELRS link loss): `AP_RCProtocol_Backend::add_input` doesn't count a flagged frame as input. A receiver set to **hold last values** or to custom positions sends normal frames, and nothing on the FC side (ours or ArduPilot's) can tell. Don't fly with that setting. Check: with the battery in and props off, switch the transmitter off and confirm QGC shows "Radio Failsafe" within about a second.
- Fake vehicle now models `read_radio` as in 4.7.3 (receiver frames or accepted overrides are input; RC_CHANNELS keeps streaming with held values; SYS_STATUS health = not in radio failsafe; RC_CHANNELS reports the overridden value, A26). The `rc_failsafe_ignores_overrides` switch is gone. A test (`test_steady_overrides_hide_a_lost_radio`) pins down the masking with unspaced overrides.
- D-radio-1, SITL result (2026-11-30, all 26 runs). Radio lost: PASS both ways; ArduPilot's radio failsafe fired 0.20 s (GPS off) and 0.24 s (GPS on) after SIM_RC_FAIL, the supervisor went PASSIVE naming it, and ArduPilot landed and disarmed. 23 of 26 pass (was 21); the 3 left are the old baro and wind injections. Measured cost: hop peak 0.77 to 0.80 m (was about 0.71 m), still under the 1.0 m altitude limit and fence, with a 0.5 m target. Supervisor killed: throttle back 0.80 to 1.11 s after the last loop (was 1.03 to 1.06 s).
- D-radio-3, the FlySky receiver (user, 2026-11-30: FlySky transmitter, two-antenna receiver wired to the FC, protocol not known). Lab 1 saw 16 channels on SERIAL2 (RC_PROTOCOLS 1 = auto). ArduPilot's iBUS decoder reports 14 channels and its SBUS decoder 16, so it is probably SBUS, but that's a guess; the label on the receiver or ArduPilot's "RCInput: decoding ..." text settles it. FlySky receivers are often set to hold last values, or to set positions, on link loss. Either way ArduPilot keeps getting normal frames, so D-radio-1 can't see the loss. ArduPilot's usual fix for such receivers (failsafe throttle below FS_THR_VALUE) doesn't work while ch3 is overridden either, because radio_in on ch3 is the override value. Bench test first (`rc_listen` now prints ArduPilot's messages; switch the transmitter off during a run).
  - If "Radio Failsafe" appears: the receiver stops or flags its frames, and D-radio-1 covers it. Done.
  - If not: set the receiver's failsafe positions on the transmitter so that link loss sends the authority channel to OFF (ArduPilot then ignores overrides at once, and the supervisor goes PASSIVE), the throttle to low, and, if the mode switch has a slot for it, the mode channel to a LAND slot (the supervisor also goes PASSIVE on mode-switch movement). Then repeat the transmitter-off test and check in `rc_listen` that those channels move. No code change is needed for this; it's transmitter setup by the student.

## Barometer faults in flight (step 9 SITL follow-up, 2026-11-30)
- D-baro-1, what SITL showed (`flight_stack/flight/sitl/scenarios.py` baro_bad and baro_frozen, probe runs in this session).
  - Dead barometers (SIM_BARO_DISABLE and SIM_BAR2_DISABLE in the climb): ArduPilot cleared the SYS_STATUS barometer health bit within 0.1 s. EKF3 kept its vertical velocity and position flags for 5.0 s (flags 167 to 131). The supervisor only checked barometer health before takeoff, so it found out from the EKF flags 5 s later. By then the drone was climbing on a stuck estimate, and it went on to a true 1.41 m in LAND (ceiling 1.5).
  - Frozen barometers (SIM_BARO_FREEZE in the climb): SYS_STATUS still says healthy (SITL's frozen reading still changes with temperature, so AP_Baro's 2 s "no change" check doesn't fire; a real hung sensor that repeats one value would be marked unhealthy after 2 s). GLOBAL_POSITION_INT.relative_alt and SCALED_PRESSURE stayed at 0. The climb never "reached" 0.5 m, AltHold's height error kept growing, and the true height went past 7 m. The supervisor caught it only on "climbing at 1.01 m/s" at a true 5.5 m, and LAND did not bring it down (still rising at 7.7 m when the probe stopped). The barometer fallback altitude doesn't help: ArduPilot keeps sending the frozen pressure.
  - What kept telling the truth: VFR_HUD.climb (EKF vertical velocity, which follows the IMU) rose to 0.3 to 0.9 m/s while the altitude sat at 0.
- D-baro-1, the fix (PROPOSALS in config.py).
  - In flight, LAND at once when SYS_STATUS reports the barometer unhealthy (`check_baro_flight`).
  - In CLIMB and HOLD, LAND when the altitude stops following the vertical speed: over the last `alt_consistency_window_s` = 1 s, the integral of VFR_HUD.climb and the change in altitude may differ by at most `alt_consistency_max_m` = 0.25 m (`check_altitude_consistent`). Only fresh samples count; a stale one empties the history, so a gap is never integrated across. The reason tells the pilot to take over if it keeps climbing.
  - Healthy margin, measured: up to 0.10 m (GPS off) and 0.05 m (GPS on) over four SITL hops through the supervisor's MAVLink view; 0.01 m in the dataflash log of the same kind of hop. The first tethered hover log should be checked with `flight/tools/flight_log.py` before any supervised hop (it reports the same number). If a real log comes over half the limit, look at the barometer (prop wash, foam, airflow from Pupper's body) before thinking of raising the limit.
  - SITL result: dead barometers, LAND 0.09 to 0.11 s after the fault, landed and disarmed. Frozen barometers, LAND at a true 0.39 m (GPS off) and 0.82 m (GPS on, where the EKF partly follows GPS height so the altitude moves a little), peak 0.65 and 0.91 m, then landed and disarmed. Early LAND works: in LAND the EKF velocity still follows the real motion.
  - What still isn't covered: a barometer that drifts slowly. The EKF velocity follows the drift too, so nothing on the FC side can tell. The pilot and the tether stay the protection there.
  - Pilot briefing (test cards): if the drone climbs and keeps climbing with the supervisor in LAND, the altitude estimate is wrong, and LAND and AltHold both trust it. Switch authority off and the mode switch to STABILIZE (manual throttle) and fly it down, or kill near the tether limit. This needs a STABILIZE slot on the mode switch.
- Fake vehicle: `baro_ok = False` now means unhealthy at once with the EKF flags lost 5 s later; `baro_frozen` means a stuck estimate that still reads healthy. With either, AltHold climbs harder as the estimate falls behind. Without the new check the fake's frozen-baro hop reaches 2.6 m, and with it 0.3 m. The fake's VFR_HUD climb now includes updrafts (it didn't, which the new check caught as a fake bug).

## SITL wind profile (2026-11-30)
- SIM_WIND_T defaults to 0, "sqrt": below SIM_WIND_T_ALT (60 m) the wind is scaled by sqrt(height / 60 m). At 0.5 m that's about 0.09, so the "4 m/s" wind scenario was really about 0.37 m/s, which is why the 3 m GPS drift check had nothing to catch. Both wind scenarios now set SIM_WIND_T 1 (the same wind at every height). The altitude_ceiling updraft (SIM_WIND_DIR_Z 90, 12 m/s) still uses the default profile, so it is really about 1.1 m/s at 0.5 m; it passes, and stays as a moderate-updraft test.

## ArduPilot behaviour probes (2026-11-30, `flight_stack/flight/sitl/probes.py`, PROBES_SITL.md)
- A3: an override from sysid 200 was ignored (ch3 stayed at the pilot's 1000), one from 255 was honoured (1200). Confirmed.
- A12: LAND with the stick centred and no override disarmed 0.4 s after touchdown. The source wins over the docs. The fake now does the same by default (the stricter reading stays as an option). The supervisor still holds minimum throttle in LAND; that's harmless.
- A20: with GPS off and on, climbing in STABILIZE past FENCE_ALT_MAX 2 m triggered "Max Alt fence breached" and LAND at a true 2.40 m (off) and 2.17 m (on). But the climb carried on to 6.25 m and 5.93 m before LAND turned it around (throttle 1650 in STABILIZE, climbing fast). So the altitude fence starts a LAND; it is not a ceiling. In AltHold, avoidance stops climbs at 1.0 m (FENCE_MARGIN 1). The tether is the real ceiling. "Manual recovery started" is printed by ArduPilot on any mode change during a breach, including the fence's own LAND (mode.cpp), so it doesn't mean the pilot did anything.
- A23: three plain MAVLink disarms at 0.9 m were refused with no message; the drone kept flying. Confirmed.
- A24: kill switch at 0.9 m: motor outputs 1000 within 0.5 s, on the ground 0.66 s later at 3.9 m/s, disarmed 4.7 s after that. Confirmed, and worth knowing: a kill in the air drops 5 kg at nearly 4 m/s from under a metre, with the LiPo under Pupper's belly. The hop card's "KILL only for cases written down before the flight" stays, and the list should weigh that.

## LAND that never disarms in wind (2026-11-30)
- D-land-1, what SITL showed. Uncorrected 4 m/s wind with GPS (`wind_drift_uncorrected`, now with SIM_WIND_T 1): the drift check landed at 3.3 m (true 4.0 m), and the drone touched down at 0.56 m/s. Then ArduPilot stayed armed for the full 40 s land timeout and the supervisor went to FAULT. The dataflash land detector (LDET flags 368) showed a large angle request: LAND, holding position on GPS, kept leaning about 16 degrees into the wind while sitting on the ground, so the motors never reached their lower limit and `land_complete` never came. ArduPilot refuses a GCS disarm until `land_complete` (AP_Arming_Copter::disarm), so the supervisor's backup disarm can't help either. With GPS off the same wind just drifted it (no position hold) and LAND disarmed normally.
- D-land-1, the response (PROPOSALS). In LANDING, if the altitude is at or below 0.15 m and |climb| is under 0.15 m/s for 4 s while ArduPilot still says airborne, the supervisor records one event and sets `pilot_action` in `flight_status`: "on the ground ... refuses a disarm: pilot, KILL switch to stop the motors". It does nothing else (it can't). The SITL harness's briefed pilot uses the kill switch when asked; the motors stop and ArduPilot disarms about 5 s later (A24). Now PASS in both GPS settings.
- Briefing: a drone sitting on the ground in LAND with its motors still running, leaning, is this case. Kill it. The test cards say so.
- Also from this run: with no GPS, the same 4 m/s wind carried the drone 11.8 m during one hop. Nothing on the drone side stops that; it is the pilot's job (roll and pitch stay with the pilot) and the tether's. No supervised hops without GPS in any wind you can feel.

## Motor saturation, and more SITL faults (2026-11-30)
- D-motor-1, what SITL showed (`motor_weak`, SIM_ENGINE_FAIL 1 = motor 1, SIM_ENGINE_MUL 0.6 in the hold). Motor 1's output went to MOT_SPIN_MAX (1949 us) and stayed there while the others dropped to about 1540-1720. ArduPilot printed nothing about it, the supervisor didn't notice, the hop finished, and the landing hit the ground at 1.8 m/s (LAND descends at 0.35 m/s normally). A motor pinned at its maximum means no thrust margin: one more gust, a heavier payload or a hot battery and it can't hold attitude.
- D-motor-1, the fix (PROPOSALS). The link asks for SERVO_OUTPUT_RAW at 10 Hz. In CLIMB and HOLD, any motor at or above `motor_saturation_pwm` 1940 us for `motor_saturation_s` 0.5 s means LAND, with a reason naming the motor. Only fresh samples count, and with no stream at all the check is skipped rather than blocking flights (it is new, and the real board's stream rate isn't checked yet). Healthy SITL hops run all four motors at about 1630 us. SITL result: LAND 0.5 s after the fault, both GPS settings. The real hover's motor outputs come from the tethered hover log (RCOU); if the hover is near 1800 us the 5 kg drone has little margin anyway (hover throttle over 0.6 is already a WARNING in `flight_log`).
- A lesson from getting this wrong first: SIM_ENGINE_FAIL is a bitmask (motor 1 = 1), not a motor index. The first version set 0, injected nothing, and the scenario passed. Every fault scenario added today now also checks that its fault took effect (motor spread over 50 us, GPS seen unhealthy, glitch seen as a 20 m jump, and so on).
- GPS glitch (`gps_glitch`, 20 m north in GPS_RAW_INT, GPS on only). AltHold doesn't steer by GPS, so the drone moved 0.04 m. The supervisor's drift check reads the raw GPS and landed on "drifted 20.0 m". A false alarm, in the safe direction. Leave it.
- GPS lost (`gps_lost`, SIM_GPS1_ENABLE 0 in the hold, GPS on only). The supervisor saw the GPS go unhealthy, the drift check stopped, and the hop finished normally. No EKF failsafe in AltHold. Fine as designed.
- Pi stall (`loop_stall`, supervisor not run for 0.6 s in the hold). ArduPilot held the last override (under RC_OVERRIDE_TIME 1 s), and when the supervisor came back it landed 0.02 s later on "loop overran: 0.65 s". Fine as designed.
- The service as it runs on the Pi (`service_hop`): `flight.service`'s own loop thread drove the supervisor, the hop and Pupper's readiness went over HTTP with FlightClient (what Gemini's tools use), and it went READY, WAIT_AUTHORITY, ARMING, CLIMB, HOLD, LANDING, LANDED against real-time SITL. Worst loop gap 0.059 s on the laptop (limit 0.15 s). The Pi is slower: the bench test there should look at the same number (`recent_events` shows a loop overrun if it happens).

## Hold lead, and the stop path against SITL (2026-11-30)
- D-hold-1. Spacing the overrides (D-radio-1) raised the hop peak from about 0.71 to 0.78 m, because the centre-throttle message that ends the climb can reach the FC up to 0.35 s late. CLIMB now switches to HOLD when altitude + climb rate x `hold_lead_s` (0.35 s, PROPOSAL) reaches the target. SITL: peak 0.71 m in both GPS settings, hold still about 0.5 m. That puts 0.29 m back between the peak and the 1.0 m altitude limit and fence stop. validate() refuses a lead longer than the override gap + 0.1 s.
- stop.sh in the middle of a hop (`stop_during_hop`): robot/flight_guard.py, run against the real service on SITL, asked the supervisor to land, waited, and said OK only once ArduPilot reported disarmed (4.2 s). So the legs would only have relaxed with the drone down and disarmed. (With the pack under Pupper that relax is still the open hazard in docs/pack_under_pupper.md.)

## Second and later hops in one session (2026-11-30, `session_five_hops`)
- Mode switch. After a hop ArduPilot stays in LAND, and it only changes mode when the switch moves. The pilot must move the switch away and back to ALT_HOLD; otherwise the next hop is refused ("flight mode is LAND"). Hop card step 4 says so now.
- D-sticks-1. On a second hop SITL refused to arm with "Arm: Pitch (RC2) is not neutral": the pilot's pitch stick was still off centre after correcting drift, and the supervisor went to FAULT (a person must reset it). ArduPilot requires roll, pitch and yaw inside RCn_DZ of RCn_TRIM to arm (AP_Arming rc_arm_checks; the board has trims 1519/1513/1512, deadzone 20). The supervisor now reads those trims and deadzones (read-only) and refuses the hop up front, naming the stick. The fake refuses to arm the same way. Briefing: centre the sticks before every hop.
- D-climb-1, open, for the team. In 2 of 5 session hops (and 2 of 4 in a probe), the climb aborted on "climbing at 1.01 m/s, much faster than commanded (limit 1 m/s)" around 0.3 m. The ordinary liftoff peaks at 0.85-0.93 m/s against a commanded ~0.37 m/s (the AltHold takeoff from the ground overshoots), and single samples go just past 1.0. The outcome is a LAND, the safe direction, so the limit stays as it is (rule 10). Options, none done: (a) require it for 0.3 s instead of one sample; (b) set MOT_THST_HOVER from the tethered hover (SITL with the true 0.45 instead of 0.39 lowered later liftoff peaks to 0.5-0.66 m/s, but one hop still tripped on a single sample); (c) a gentler climb step. Look at the tethered hover log first (`flight_log` reports CTUN.CRt).
- Session numbers (5 hops, one pack, 2 min cooldown): about 80 mAh and 11.5 s armed per completed hop, 42 mAh and 8.5 s per aborted one; a hop asked for during the cooldown was refused with the time left.
- D-hold-1, correction (same night). The lead first used the instantaneous climb rate. In one full SITL run a 1.0 m/s liftoff spike (D-climb-1) gave a 0.35 m lead, the hold began at 0.27 m, and in the weak-motor row the drone then dropped to the ground at 1.6 m/s before the saturation check could act. The lead is now capped at `hold_lead_max_m` 0.15 m (the commanded ~0.37 m/s over the 0.35 s delay), and the SITL full hop checks that the hold begins within 0.15 m of the target (0.48 m measured).
- D-climb-1, evidence (diagnosis probe with the climb check turned off for the probe only). The liftoff overshoot is physical, not an estimate blip: SITL's true vertical speed (from SIM_STATE over 0.25 s) rose to 0.87-0.92 m/s between 0.25 and 0.45 m, and VFR_HUD.climb followed it (0.92-0.98). Motor 1 sat at about 1725 us until liftoff, then dropped to about 1520: AltHold builds thrust while it still thinks it is on the ground, and overshoots once free. So option (a), filtering the check over 0.3 s, would only hide real speed; if the team wants fewer aborts, (b) or (c) attack the cause. The tethered hover log (CTUN.CRt and RCOU) will show whether the real drone does the same.
- D-climb-1, option (c) tried (5 hops each, 5 s cooldown for the probe): `climb_step_pwm` 130 completed 5 of 5 holds with liftoff peaks 0.90-0.96 m/s, rising a little every hop; 160 (the default) completed 2 of 5 (peaks 0.86-0.99, three aborts just past 1.0). A gentler step helps, but the margin under 1.0 m/s stays thin and the creep over hops is unexplained (MOT_THST_HOVER stayed 0.39). Default left at 160 until the team has the hover log; 130 is the first thing to try.

## Arming over a lossy link (2026-11-30, `lossy_link`: 10% of the supervisor's reads and writes dropped)
- D-arm-1, what SITL showed. Two ways one lost message ended a hop in FAULT before takeoff: (1) the single arm command was lost and nothing re-sent it; (2) the minimum-throttle override that must precede the arm was lost, the arm arrived while ArduPilot still had the pilot's centred stick, and ArduPilot refused ("Arm: Throttle (RC3) is not neutral").
- D-arm-1, the fix (PROPOSALS). The supervisor sends the arm only once RC_CHANNELS shows its own minimum throttle on ch3 (ArduPilot reports the overridden value, A26); if that never shows within `arm_timeout_s`, it releases and FAULTs saying so. An arm with no answer at all is re-sent every `arm_retry_s` 1 s within the timeout, never forced, and never after ArduPilot has answered with an "Arm:"/"PreArm:" refusal. SITL: both GPS settings now complete the hop with 10% loss. Real USB serial should be far cleaner; this is margin.
- Gemini's own tools against SITL (`gemini_hop`): part7_flight's `hop` (its Pupper preflight, its reply, and its background reporter task) and `flight_status`, on the course's desk-test robot (fake ROS), through flight.service over HTTP. The hop was accepted, part7's reporter alone kept the supervisor's Pupper report fresh through authority-on and the hold, and `flight_status` read "landed and disarmed (hold of 3 s done)". In the desk rig the reporter's 0.5 s sleep is virtual (instant), so it reported about 28 times a second; on the robot it is every 0.5 s, and the supervisor needs one younger than 2 s.

## Hover in LOITER, with the board's own settings (2026-11-30 evening)
- D-mode-1. The team flew the drone by hand in LOITER, outdoors, with Pupper on, and it held position on GPS. The supervisor had only accepted ALT_HOLD, which holds height but not position (SITL: 4 m/s wind drifted an ALT_HOLD hop past 3 m). Now the hop flies in the pilot's mode at authority-on: ALT_HOLD, or LOITER only with a healthy GPS (3D fix, 8+ satellites, HDOP <= 2), and the mode must not change after that. Both modes treat the throttle stick the same way (centre holds height, above the deadzone climbs), so the supervisor's throttle-only override means the same thing in either. The supervisor still never selects a mode itself, except LAND: the pilot picks LOITER on the knob. `flight_modes` (PROPOSAL) refuses anything but these two. SITL with the board's settings: LOITER held within 0.24 m of takeoff in 4 m/s of wind nobody corrected; without GPS the hop is refused before anything moves; GPS lost in the hold ended in a landing.
- SITL now flies with the board's behaviour settings from `flight/params/golden.parm` (the user's export, what's on the drone): PILOT_SPD_UP 1.0, FS_GCS_TIMEOUT 3, LOITER on knob slots 5-6, the ch5 arm/disarm knob (153) held low, the board's trims and deadzones, fence, battery and LOITER settings. Hardware-only settings are left out. `SITL_BOARD=0` goes back to the proposal list. Don't load `proposed.parm` on the board: it would undo the orientation, compass and GPS fixes.
- Gentler climb from the board's own PILOT_SPD_UP 1.0 (the proposal was 2.5): the same climb step now asks for about 0.15 m/s, and the SITL hop peaked at 0.60-0.62 m for 0.5 m (0.71 m before). That is what the team asked for ("safely and slowly increase throttle") without a new mechanism; a throttle ramp is not needed for now.
- Open, for the team: FS_GCS_TIMEOUT 3 on the board (proposal 2). If the Pi or the service dies mid-hover, ArduPilot lands 3.05 s later in SITL. The SITL row checks for 2 s and fails; the check stays (rule 10). Set it to 2, or accept 3 s of hover in LOITER (which holds position meanwhile).
- "Pupper, hover" is one request: `hop` refuses while Pupper is busy, asks the flight service before any leg moves, gets into the flight pose (about 2 s), then does its usual checks. Its words cover hover, fly and take off (`integration/hover.patch`).
- D-motor-1, with the board's MOT_SPIN_MAX 0.9 (found by SITL flying the board's settings). Its motors top out at 1900 us, so the fixed 1940 us threshold could never be reached: a 60% motor hit the ground at 1.5 m/s with no warning. "Full output" is now the board's own top output (MOT_PWM_MIN + MOT_SPIN_MAX x range, read-only) minus `motor_saturation_margin_pwm` 60 (PROPOSAL), never above 1940. With 30 the weak motor still slipped through: ArduPilot pinned it at 1900 for 0.25 s, dropped it to 1248 while rebalancing, then held it at 1833-1873, never 0.5 s above 1870. At 1840 it is caught in both GPS settings; normal hops (motors about 1500-1730) still finish. The landing with a weak motor still hits at about 1.6 m/s: the check lands it early, it doesn't make the motor stronger.
- D-baro-1, with PILOT_SPD_UP 1.0. GPS off: still caught (true 0.38 m). GPS on: not caught. The EKF takes vertical velocity from GPS (EK3_SRC1_VELZ 3), so with the barometer frozen the estimate still rises, the altitude-vs-climb gap stays under 0.25 m, and the hop finished normally at a true peak of 0.78 m (0.28 m above the estimate). That's a benign outcome, but the check didn't do its job, so the row stays failing (rule 10). With the slower climb the frozen-baro check has less signal to work with; the tether and the 1.0 m fence stop remain.
- D-mag-1, team decision 2026-11-30 (indoors, temporary). ArduPilot refused to arm: "PreArm: Check mag field: 162, max 875, min 185" (the compass reads a weak field indoors, with Pupper's motors under the drone; calibrated before mounting). AltHold doesn't need the compass, so for indoor props-off tests the student sets ARMING_SKIPCHK 1028 (logging + compass skipped, as in lab 1) and golden.parm follows. Before any LOITER/GPS flight: recalibrate the compass outdoors with the drone on Pupper, set ARMING_SKIPCHK back to 1024, and put golden.parm back.
- D-fence-2, team decision 2026-11-30 (indoors, temporary). ArduPilot refused to arm: "PreArm: Vehicle breaching Max Alt fence": the room's pressure pulses (about 1.2 m, every ~18 s) pushed the on-ground height estimate past FENCE_ALT_MAX 2 m. For indoor props-off tests the student set FENCE_ENABLE 0 and golden.parm follows. Turn it back on (1) and put golden.parm back before any flight; the supervisor's own 1.5 m ceiling and the tether remain.
- D-cross-1, 2026-11-30 (the user's demo goal, written without hardware). "Walk, fly over the fountain, walk": an autonomous forward flight. Choice: in the pilot's LOITER, the supervisor adds a forward pitch-stick override (trim +/- `cross_pitch_step_pwm` 100, sign from RC2_REVERSED) during a new CRUISE state, and releases it 0.6 m before the distance measured on GPS along the heading at authority-on; LOITER brakes and holds, HOLD settles 2 s, LAND. Not GUIDED: GUIDED commands aren't gated by the authority switch (RC option 46 only gates RC overrides), and it would mean the supervisor selecting a mode. This keeps every human gate as it was (authority, kill, mode-switch takeover, RC failsafe spacing) and only widens the override whitelist to pitch, opt-in (`cross_enabled`, `flight.service --cross`); hops are unchanged and still never touch pitch. In-flight, the 3 m drift radius is replaced by a line check (2 m off the line, 2 m past the end or behind the start, or GPS unhealthy -> LAND). Preflight refuses unless LOITER, a healthy GPS, a heading, RC2 trim/reversal read, and FENCE_ALT_MAX - FENCE_MARGIN >= height + 0.3 m (the board's 2 / 1 stops climbs at 1.0 m: raise FENCE_ALT_MAX to 2.5). Fake vehicle: 9 m at 1.0 m lands 8.5 m along, on the line; heading east flies east; authority off mid-cruise stops; compass 30 deg off lands after 4 m on the line check; GPS lost lands. Not yet run: the SITL rows (`cross_fountain`, `cross_authority_off`). Open: the real LOITER braking distance (tune `cross_brake_lead_m`), the speed the 100 us step gives with Pupper on (tune `cross_pitch_step_pwm`), and whether 1.0 m clears what's being crossed.
- D-height-1, 2026-12-01 (student's call after the first outdoor Gemini hop, which "barely went up" at 0.5 m). Hop heights are now 0.5 or 1.0 m (`allowed_heights_m`, the hop tool's enum). 1.0 m + the 0.5 m margin = the 1.5 m test ceiling (config.validate still refuses anything higher), the same height the cross already uses; the board's fence (FENCE_ALT_MAX 2.5, MARGIN 1) stops climbs at 1.5 m.
- D-baro-2, 2026-12-01 (first outdoor Gemini hops). The supervisor landed a real 1.0 m hop seconds after liftoff: "the climb rate says +0.34 m over 1 s, the altitude moved +0.06 m (limit 0.25 m)". At liftoff the props' downwash raises the pressure at the barometer (ground effect), so it reads low while the climb rate is right; it also explains the 0.5 m hop that hovered an inch up. Now: for the first `alt_consistency_liftoff_s` (2 s) of CLIMB the two may differ by `alt_consistency_liftoff_max_m` (0.6 m), then back to 0.25 m. A barometer frozen at liftoff still lands (0.8 m apart in the window, or 0.25 m after it; tests). Hardware fix alongside: open-cell foam over the barometer. Not yet re-run: the SITL baro_frozen rows.
- D-baro-3, 2026-12-01 (student's call). Hovering at 1 m with Pupper underneath, the barometer and the climb rate disagreed by 0.26 m after the liftoff window (downwash off Pupper and the ground) and the supervisor landed. `alt_consistency_max_m` 0.25 -> 0.4 m. A frozen barometer during a 0.5 m/s climb still lands within about 1 s; ArduPilot's barometer health bit, the 1.5 m ceiling and the fence are unchanged. Proper fix later: a downward rangefinder.
- D-baro-4, 2026-12-01. Outdoors the barometer zero wandered 0.6-2 m within minutes (sun on the board, warm-up), so hops were refused "relative altitude reads X m on the ground" and the student re-zeroed by hand (MAV_CMD_PREFLIGHT_CALIBRATION, ground pressure) before every flight. Now the supervisor does it: READY, disarmed, landed_state on the ground (or unknown), the ground window steady, reading more than `auto_rezero_above_m` (0.2 m), at most every `auto_rezero_every_s` (10 s); the steady window restarts from the new zero. Never in any other state; ArduPilot refuses calibration armed anyway. `auto_rezero` False turns it off. It is a command, not a parameter write. Fake vehicle models it; SITL not yet run.
