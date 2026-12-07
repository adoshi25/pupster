# Flying Pupper: context for coding agents

> Overnight run: follow START_HERE.md for paths and order. There is no STATUS.md tonight; use
> PROGRESS.md. Code goes in flight_stack/ rather than the repo's flight/ folder.

Start every session by reading `docs/flight/STATUS.md` and end it by updating it.
Steps, in order: `docs/flight/PLAN.md`. Details: `docs/flight/DESIGN.md`.

## What this is
CS 123 final project. Pupper v3 hangs under a 10-inch quadcopter on four carbon tubes. Nobody knows
whether the drone has a GPS, so the design assumes none: this is pilot-supervised flight. A human
safety pilot keeps the drone over its spot with the roll and pitch sticks, and software handles
arming, climbing to a height, holding it, and landing. A GPS, if one turns out to be present and
healthy, only adds an extra safety check.
Gemini (the `@tool` system in this repo) asks for those bounded actions. A deterministic flight
supervisor on Pupper's Raspberry Pi 5 carries them out over MAVLink (USB-C) on the flight
controller, and ArduPilot does all real-time control. Flights are outdoors and tethered.

This is the final project, not Lab 6. AGENTS.md's guidance about the lab's TODOs applies to those
TODOs; its safety rules apply to everything and are extended below.

## Safety rules (they override everything; if a request conflicts, stop and ask)
1. Never run, and never write code that by default runs, anything that can arm the drone, spin a
   motor, or change flight-controller parameters on real hardware. Automated tests use ArduPilot
   SITL or fakes only.
2. Code that talks to a real flight controller lives in `flight/hw/` and runs as
   `python3 -m flight.hw.<tool>`. Run it only with the student's explicit OK right then, with props
   OFF and the drone battery unplugged, unless the student says a supervised flight test is underway.
3. Never weaken a failsafe, limit, timeout or check to make something work or a test pass. If a
   limit is in the way, stop and explain.
4. Every flight action is bounded in height and time and ends in LAND. No open-ended commands.
5. The LLM is never in the control loop. Gemini picks an intent; the supervisor decides whether and
   when; ArduPilot flies.
6. The supervisor may override only the throttle channel (later, possibly yaw). Never roll, pitch,
   the flight-mode channel or any switch channel: the pilot always has roll and pitch.
7. The safety pilot's transmitter has a kill switch (Motor Emergency Stop) and an authority switch
   set to ArduPilot's RC Override Enable, so ArduPilot ignores the Pi unless the pilot allows it.
   Nothing in software may get around either.
8. Changes to real flight-controller parameters go through `flight/params/` (a golden file plus a
   diff the student reviews). The student loads them; Claude doesn't write parameters to hardware.
9. Don't run coding agents on Pupper's Pi while the drone battery is connected.
10. No secrets in the repo.

## Hardware (✔ verified, ? to confirm; update as things are confirmed)
- ✔ Frame: Mark4 V2 10-inch, 425 mm wheelbase. 10-inch props. 900 KV motors (stator size ?).
- ✔ Stack: Radiolink F405 flight controller + Flycolor 55A 4-in-1 ESC. F405: STM32F405 (1 MB
  flash), onboard barometer (SPL06), 128 MB log memory, no onboard compass. ArduPilot target
  `RadiolinkF405`; first flash by DFU (bootloader button held) with the `*_with_bl.hex` file.
- ? Current firmware: Betaflight. It has only been flown manually so far.
- ? GPS: unknown. Everything must work without one; if telemetry reports a healthy GPS, use it only
  for an extra drift check. The flight-kit CAD has a GPS mast.
- ? Battery: 6S assumed (900 KV on 4S can't lift this); capacity ?. It sits between Pupper and the
  frame, replacing Pupper's handle.
- ? RC transmitter and receiver ? They need at least 7 channels: 4 sticks, mode, kill, authority.
- ✔ Mounts: printed frame adapter plate (under the Mark4 frame, on the 30.5 mm stack holes), front
  brackets L/R, rear clamp plate; 10×8 mm carbon tubes, front 2 × 77.9 mm, rear 2 × 94.3 mm (v3
  plate) or 95.5 mm (original plate), epoxied. Keep a slack safety line from the frame to Pupper's
  body (the handle it used to tie to is gone).
- ✔ Prop guards are designed (276 mm ring, about 76 g each) but don't fit the X1C; assume none.
- ✔ Pupper v3: 3.0–3.2 kg (docs 3 kg; sim model 3.17 kg). GIM4305 actuators (about 3.5 N·m peak,
  1 N·m continuous). Its E-STOP cuts Pupper's power only, not the drone's. Its servo ears sit
  5–9 mm from the front brackets and tubes, so the ears must not move in flight.
- Estimates, unverified: all-up 4.5–5.2 kg; on 6S about 3.9–4.1 kgf per motor, so thrust-to-weight
  about 2.7–3.5; hover about 0.8–1 kW (37–45 A), about 4–6 min per pack. Each cm of CoM offset makes
  one motor pair work about 14% harder.

## Decisions
- D1 Firmware: ArduCopter on the existing F405 (free; official target). Why: DESIGN.md §2. Back up
  the Betaflight config and do a tethered lift check before reflashing.
- D2 Outdoors at an approved site, always tethered, light wind only, people well back.
- D3 Assume no GPS: no hands-off flight. Modes: AltHold (self-level plus barometer) with the pilot
  on roll and pitch, and LAND, where the pilot can still steer. The supervisor's only flight inputs
  are the throttle channel and a mode change to LAND (DESIGN.md §5). A healthy GPS, if present, adds
  a drift-from-takeoff check and nothing else.
- D4 The supervisor is its own service (not inside `robot/server.py`), is the only process that
  opens the flight-controller port, and heartbeats as the GCS, so ArduPilot lands the drone if the
  supervisor or the Pi dies.
- D5 While armed, Pupper's legs never run an RL policy (fixed flight pose) and the ears are off.

## Code layout (target)
- `flight/`: supervisor package, pure Python plus pymavlink.
  - `link.py`: MAVLink connection, heartbeat, timestamped telemetry cache, throttle-only override.
  - `envelope.py`: pure check functions returning None or a reason string.
  - `supervisor.py`: the supervised hop state machine, aborts, pilot-takeover latch.
  - `params/`: golden parameter file and the checker.
  - `service.py`: local JSON API for the robot server (Unix socket).
  - `hw/`: the only code that may touch real hardware (rule 2).
  - `sitl/`: scripts to run ArduPilot SITL. `tests/`: pytest, no hardware.
- `lab/part7_flight.py`: Gemini tools (`flight_status`, `hop`, `land`) in the repo's
  behavior-then-tool pattern. It has to be added to `LAB_MODULES` in `robot/tool_registry.py`.
- `robot/robot_api.py`: while the drone is armed, `switch_to` refuses everything except the flight
  pose controller, and `stop` means land.
- Files in `robot/` come from the course: keep diffs minimal and list them in STATUS.md for the TA.

## Conventions
- Python 3, type hints, pytest. `python3 -m pytest flight/tests` passes with no hardware, and
  `python3 lab/test.py` keeps passing.
- SI units inside (m, s, rad); degrees only at the Gemini boundary.
- Refusals name the limit and its number, the way `check_move` does.
- Work on the `flight` branch (or `flight/<step>`), small commits; never push to main without the
  student.
- Thresholds, tool wording and demo behavior are the student's decisions: propose them with reasons.
- Work one step of PLAN.md at a time and stop at the end of it.
