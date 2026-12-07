# Flying Pupper: steps

Work through these in order, one step per session, in Claude Code on the student's computer. Each
step ends by updating `docs/flight/STATUS.md`, then stops. "You" is the student; "Claude" is
Claude Code.

The overnight job (START_HERE.md) writes the code for steps 2, 6, 9–12 and 14–15 and tests it
against a stand-in vehicle. Steps that need hardware or real ArduPilot SITL (3–5, 7, 8, 13, 16, 17)
are still to do.

Before any flight (steps 3, 7 and 17): approvals done (DESIGN.md §12), tether rig, safety line, LiPo
bag, eye protection, and three people: safety pilot, operator, spotter.

1. **Setup check (Claude).** Summarize the flight docs back to the student. Commit the new files on
   a branch called `flight`. Create a Python virtual environment with pymavlink and pytest. Confirm
   `python3 lab/test.py` still runs. No flight code yet.

2. **Inventory tool (Claude, then you plug in).** Write `flight/hw/inventory.py`, a read-only report
   of: firmware (Betaflight via MSP or ArduPilot via MAVLink), version, board, sensors detected
   (gyro, accelerometer, barometer, compass, GPS) and receiver status. It may only send whitelisted
   read requests. Tests with a fake serial port prove anything else is refused before it's written.
   Run it only after the student replies "FC on USB, props off, battery unplugged". Put the results
   in STATUS.md, including which sensors it found.

3. **Backup and lift check on Betaflight (you, guided).** Save `diff all` from the Betaflight CLI to
   `flight/params/betaflight_backup.txt`. Claude explains; it doesn't run the CLI; commit the file.
   Then Claude writes `docs/flight/TEST_CARD_lift.md` for a tethered lift check: Pupper attached,
   self-leveling Angle mode, throttle raised until the tether goes slack. Record the throttle
   percentage. If it needs more than about 65% to lift, stop and don't reflash; tell Claude.

4. **Flash ArduCopter (you, guided).** RadiolinkF405 target by DFU with the `*_with_bl.hex` file.
   Claude checks ArduPilot's current docs first and gives one instruction at a time. Afterwards
   Claude re-runs the inventory tool to confirm ArduPilot is running.

5. **Setup with props off (you, guided).** Follow DESIGN.md §10:
   - frame, motor order and direction, ESC protocol, RC calibration;
   - flight modes, and the kill, authority and mode switches;
   - battery monitor;
   - accelerometer and level calibration with the whole assembly sitting level;
   - failsafes, altitude fence, stream rates.

   Claude writes the chosen values to `flight/params/proposed.parm` with a one-line reason for each
   safety setting. You load the file in the ground station after reading it.

6. **Golden parameters (Claude).** After the student exports the parameters to
   `flight/params/golden.parm`, write `flight/params/check.py`. It's a pure function taking live
   params, the golden file and the list of safety-critical names, and returning the differences.
   Include tests.

7. **First tethered manual hover (you fly; Claude prepares and analyzes).**
   - Claude writes `docs/flight/TEST_CARD_hover.md`: checklist, roles, tether, abort calls, what to log.
   - The pilot flies Stabilize, then AltHold, for up to 30 s.
   - The student gives Claude the log path. Claude reports hover throttle, current, vibration and
     oscillation, and proposes tuning (AutoTune once it hovers steadily).
   - Logs stay out of git; the summary goes in STATUS.md.

8. **Simulator (Claude).** Get ArduCopter SITL running on this computer: a script and README in
   `flight/sitl/`, plus a pytest fixture that starts it. If the operating system makes this hard,
   explain the options before installing anything large.

9. **`flight/link.py` (Claude).** The MAVLink link:
   - connection (serial or UDP);
   - heartbeat as the GCS at a fixed rate;
   - a timestamped telemetry cache (mode, armed, attitude, altitude, battery, RC channels, EKF
     status) with message ages;
   - a throttle-only override sender.

   Tests against a fake peer.

10. **`flight/envelope.py` (Claude).** Pure functions for every check in DESIGN.md §6. Each returns
    None or a reason that names the limit and its number. Tests at, inside and outside every limit.

11. **`flight/supervisor.py` (Claude).** The supervised hop in DESIGN.md §5, built on steps 9 and
    10. Unit tests with a fake link cover every transition, timeout and abort.

12. **`flight/service.py` (Claude).** A local JSON API over a Unix socket (status, hop, land), with
    tests.

13. **Simulated hop and failure tests (Claude).** In SITL, run a full hop: 1 m, hold 5 s, land,
    disarm. Then one test per row of DESIGN.md §9:
    - kill the supervisor mid-hold;
    - freeze telemetry;
    - switch authority off;
    - change the mode externally;
    - trigger the battery failsafe;
    - time out the climb;
    - hit the altitude ceiling.

    Settle the open questions in DESIGN.md §5. Put the results table in STATUS.md.

14. **Gemini tools (Claude).** `lab/part7_flight.py` with `flight_status`, `hop` and `land`
    (DESIGN.md §7), in the repo's behavior-then-tool pattern. Include:
    - a small client for the service, and a fake client for tests;
    - the module added to `LAB_MODULES`;
    - tests in the style of `lab/test.py`;
    - a text session with `python3 lab/chat.py` on the fake robot and fake drone.

15. **Robot interlocks (Claude).** The `robot/robot_api.py` changes in DESIGN.md §8. These are course
    files: show the planned diff first, keep it minimal, and list it in STATUS.md for the TA.

16. **Bench tests on the Pi, props off (you + Claude).** The flight controller is on the Pi's USB.
    Claude gives the exact commands to run on the Pi and what to expect; the student pastes back
    the output. Checks:
    - the service connects and telemetry flows;
    - the parameter check passes;
    - the authority switch reads correctly;
    - arming is refused while any check fails;
    - with the drone battery in and props off, pulling the USB cable makes ArduPilot fail safe;
    - the kill switch works;
    - the link survives motors spinning slowly while Pupper moves its legs.

17. **First supervised hop (you fly; Claude prepares).** Claude writes
    `docs/flight/TEST_CARD_hop.md`. Outdoors and tethered, do a 0.5 m, 3 s hop:
    - first through the supervisor's command line;
    - then through `python3 lab/chat.py --robot`;
    - then by voice.

    Raise height and time one step at a time, only after reviewing the last log.
