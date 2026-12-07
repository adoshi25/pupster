# Flying Pupper: design notes

Read on demand; CONTEXT.md holds what every session needs. Numbers are estimates until measured.
Anything marked (verify) must be checked in ArduPilot's docs or in SITL before code relies on it.

## 1. Numbers
| Item | Estimate | How to confirm |
|---|---|---|
| Pupper v3 | 3.0–3.2 kg | scale |
| Drone dry: frame, 4 motors (3110–3115 class, 84–109 g each), props, stack, RX/VTX/camera, wiring, printed mounts, tubes | 0.9–1.25 kg | scale |
| 6S LiPo | 0.60 kg (4000 mAh) to 0.75 kg (5000 mAh) | scale |
| All-up | 4.5–5.2 kg; +0.3 kg if the four printed guards are fitted | scale |
| Max thrust per motor, 900 KV, 10-inch, 6S | about 3.9–4.1 kgf (spec sheets) | tethered lift check |
| Thrust-to-weight | about 2.7–3.5 on 6S; about 1.3–1.5 on 4S, which isn't enough | hover throttle |
| Hover power | about 0.8–1.0 kW, 37–45 A | current log |
| Flight time | about 4–6 min per pack using 80% | log |
| CoM offset | each cm makes the near motor pair work about 14% harder (motors 150 mm from center) | two scales |
| Battery as trim weight | sliding it 3 cm moves the CoM about 0.4 cm | n/a |
| Motor cut | impact speed √(2gh): 1.4 m/s from 0.1 m, 3.1 m/s from 0.5 m, 4.4 m/s from 1 m | n/a |

Lift check / hover throttle: tie the frame (not Pupper) to a heavy anchor with a short rope over
grass. The safety pilot raises throttle in a self-leveling mode until the rope goes slack and notes
the percentage. If it needs more than about 65% to lift, stop: there isn't enough margin. After the
first AltHold hover on ArduPilot, the learned hover value (MOT_THST_HOVER) gives it directly.

CoM: with the drone mounted and the battery in place, stand the front feet on one scale and the back
feet on another (then left/right) and work out the CoM relative to the frame center. Target 5 mm or
less; trim with the battery.

## 2. Why ArduPilot instead of Betaflight
- Betaflight's companion path is RC-channel override over MSP. Its own guide says that on 4.5.x and
  2025.12.x a dead companion leaves the last command held indefinitely (2026.6 adds a 300 ms
  fallback). There is no ground-station failsafe and no land mode the Pi can call.
- ArduPilot gives this same F405: Stabilize (self-level), AltHold (barometer), LAND (the pilot can
  still steer without GPS), per-channel MAVLink RC override that falls back to the real transmitter
  after RC_OVERRIDE_TIME, an RC switch that enables or disables those overrides (aux function 46), a
  GCS failsafe that lands when heartbeats stop, battery and radio failsafes, an altitude fence,
  AutoTune, onboard logs, and SITL for simulation.
- Costs: a full re-setup and re-tune. The F405's 1 MB flash means the standard build leaves some
  features out; the Custom Firmware Build Server can add needed ones back.

## 3. What stabilizes what
- The gyro and accelerometer on the F405 hold attitude. In Stabilize, AltHold and LAND the
  accelerometer gives "down" and the drone self-levels with no code from us. Acro does not self-level.
- A CoM offset is absorbed by the attitude controller's integrator, which adds thrust on the heavy
  side. It costs headroom (about 14% per cm here), so keep it under about 1 cm; trim with the battery.
- The barometer (SPL06) holds altitude. Outdoors, gusts and prop wash move it by tens of
  centimeters, and it's weakest right at the ground, so hold at 0.5 m or more.
- Nothing is assumed to hold horizontal position (whether there's a GPS is unknown). A level drone
  drifts with the wind, so the pilot corrects with roll and pitch, and the tether is the backstop.
  The accelerometer can't stand in for GPS: integrating its noise twice drifts within seconds.
- No compass is needed for Stabilize, AltHold or LAND (verify ArduPilot arms with it disabled). If a
  GPS with a compass turns up, calibrate the compass with everything installed.
- Tuning: Pupper adds mass and inertia below the rotors, so stock gains may oscillate or feel
  sluggish. Fly tethered hovers, read the logs (vibration, PID outputs, I-term), then run AutoTune
  once it hovers steadily. AutoTune is flown by the pilot.
- Calibrate the accelerometer and level with the whole assembly sitting level, legs in flight pose.

## 4. Architecture
```
Gemini Live (browser) --HTTP--> robot/server.py --> lab/part7_flight.py (check, then ask)
                                                        | local JSON API (Unix socket)
                                                        v
                                     flight/service.py + supervisor.py   (own process, 20-50 Hz)
                                                        | MAVLink over USB: heartbeat as GCS,
                                                        | throttle-channel override, LAND
                                                        v
Safety pilot's transmitter --RC--> ArduPilot on the F405 --DShot--> 4-in-1 ESC --> motors
  (roll/pitch, authority,           (attitude, altitude, failsafes, fence)
   mode, kill)
```
- Gemini decides what: a few bounded intents. It's slow and untrusted.
- The supervisor decides whether and when. It's deterministic, owns the MAVLink link, and every
  maneuver it runs is bounded and ends in LAND.
- ArduPilot decides how: attitude, altitude and its own failsafes.
- The pilot keeps the drone over its spot and can always say no. Authority (ArduPilot ignores the Pi
  when it's off), mode and kill all go transmitter → receiver → flight controller, so they work even
  if the Pi is dead.

## 5. The supervised hop
The mode is AltHold throughout, then LAND. In AltHold the throttle stick commands climb rate:
centered (within THR_DZ) holds altitude, above climbs, below descends. The supervisor sets throttle
with RC_CHANNELS_OVERRIDE on channel 3 only and releases every other channel (verify ArduPilot's
release and ignore values for the unused fields).

`DISCONNECTED → CONNECTED → READY → WAIT_AUTHORITY → ARMING → CLIMB → HOLD → LANDING → LANDED → READY`
- WAIT_AUTHORITY: the authority switch must go off→on within 20 s of the request (a fresh action,
  not a switch left on), else cancel.
- ARMING: AltHold selected by the pilot; throttle override at minimum; arm over MAVLink; armed
  within 3 s, else disarm and go to FAULT.
- CLIMB: throttle override a fixed step above center (modest climb rate). Reach the target height
  (EKF relative altitude; verify which message carries it without GPS) within 10 s, else LAND.
- HOLD: throttle override centered for `hold_seconds`.
- LANDING: switch to LAND. Keep the throttle override at minimum, because LAND only disarms on
  touchdown with throttle at minimum; the pilot can still steer. Send disarm once ArduPilot reports
  landed, as a backup.
- Authority switch off at any time: ArduPilot hands throttle back to the pilot's stick at once;
  the supervisor goes PASSIVE and sends nothing more this flight.
- Mode changed by anyone else: PASSIVE.
- FAULT: refuses everything until a person resets it on the ground.
- READY again only after disarm plus a cooldown (motor and battery temperature).
- Pilot briefing: hold the throttle stick centered whenever the supervisor has authority, so
  switching authority off means "hold altitude", not "drop".
- Open questions to settle in SITL: whether RC_CHANNELS shows the pilot's real stick or the
  overridden value while overriding; exactly how the authority switch, override timeout and GCS
  failsafe interact.
All timings and steps are proposals; tune them in SITL.

## 6. Checks
Preflight, all must pass before arming:
- heartbeat younger than 1 s; vehicle type copter; firmware version as expected;
- safety-critical parameters equal the golden file;
- EKF attitude and altitude healthy; barometer healthy and steady on the ground;
- drone battery at rest at or above about 3.9 V per cell;
- RC link up; kill switch in RUN; authority switch freshly turned on; flight mode AltHold;
- Pupper: flight pose controller active, queue empty, follow mode off, ears off, Pupper battery
  fine, body upright and still (`robot.upright()`);
- supervisor loop timing healthy.

In flight, LAND on any of: telemetry older than about 0.3 s; altitude above target + 0.5 m or above
the test ceiling; drift from the takeoff point past a small radius (only when a healthy GPS is
reported); tilt above about 30° (the pilot's own corrections stay within ANGLE_MAX); climbing
much faster than commanded; battery at the land threshold; hold timer done; any Pupper fault; loop
overruns. Go PASSIVE if the authority switch goes off or anyone else changes the flight mode.

Abort ladder: LAND (default) → pilot switches authority off and flies → pilot changes mode → pilot's
kill switch → supervisor flight termination (MAV_CMD_DO_FLIGHTTERMINATION disarms instantly and the
drone falls). Termination is a team decision for a few named cases at very low altitude, written
down before the first flight.

## 7. Gemini tools
- `flight_status()`: read-only. State, armed, mode, altitude, battery, and which checks fail and why.
- `hop(height, hold_seconds)`: a pilot-supervised hop. Height from an enum (start with only "0.5"
  m); hold up to 5 s. One bounded job: checks, wait for the authority switch, arm, climb, hold,
  land, disarm. It replies at once with "accepted, waiting for the safety pilot (20 s)" or a refusal
  with its reason; the outcome comes from `flight_status`, like the rest of the queue.
- `land()`: always accepted, preempts everything, idempotent.
- Later, optional: `turn_in_air(degrees)`, overriding the yaw channel only, bounded in angle and time.
- The existing `stop` tool lands when airborne. The gamepad e-stop also lands and must not relax the
  legs in the air.
- Descriptions tell Gemini: fly only on an explicit request, say what's about to happen, a safety
  pilot has to confirm and steers, check `flight_status` rather than assume, and never retry a
  refusal unless asked.

## 8. Robot-side integration
- `robot_api.py`: add a flying state. While the supervisor reports armed, `switch_to` refuses every
  controller except the flight pose controller, and walk/turn/trick/follow tools refuse.
  `immediate_stop` and `emergency_stop` call the supervisor's land when airborne. The tilt e-stop's
  relax-the-legs reaction is off while armed; airborne tilt is the supervisor's job.
- Flight pose: a fixed joint pose held by a simple position controller, never an RL policy (they
  aren't trained for sustained flight). Check the Pupper monorepo for an existing pose controller
  first. Standing vs crouched "landing gear" pose is a TA conversation.
- Ears: find the node that drives them and disable it while armed.
- `robot/stop.sh` lands first, or refuses, while armed.
- Server: flight endpoints are localhost-only or need a token. ArduPilot also ignores overrides
  unless the authority switch is on.
- Pupper's E-STOP cuts the Pi's power: the supervisor dies, throttle returns to the pilot's stick,
  and the GCS failsafe lands. Brief everyone that it isn't a drone kill.

## 9. Failure handling (each row needs a passing SITL or bench test)
| If this fails mid-flight | What keeps it safe |
|---|---|
| Gemini, the browser or the hotspot | The supervisor finishes the bounded hop and lands |
| `robot/server.py` crashes or restarts | The supervisor is a separate service and keeps going |
| The supervisor hangs or crashes | Throttle returns to the pilot's stick after RC_OVERRIDE_TIME; the GCS failsafe lands |
| The Pi loses power (incl. Pupper's E-STOP) or USB unplugs | Same as above |
| The safety pilot's RC link | Radio failsafe lands |
| Barometer or EKF goes bad | EKF failsafe; the supervisor lands on implausible altitude |
| Drone battery sags | Supervisor lands at its threshold; ArduPilot's battery failsafe backs it up |
| Wind pushes it off the spot | The pilot corrects; the tether limits how far it can go; with a healthy GPS, the drift check lands |
| Someone POSTs to the robot server | Localhost/token, and ArduPilot ignores overrides unless authority is on |
| A motor or prop fails | Nothing in software saves a quad: tether, low height, people far back |

## 10. ArduPilot parameter checklist
Parameter names change between versions: check each one against the parameter list for the installed
version before setting it. Values are proposals for the student.
- Frame: quad, X (FRAME_CLASS, FRAME_TYPE). Motor order and direction checked with props off. ESC
  protocol DShot (MOT_PWM_TYPE).
- RC: kill switch with RCx_OPTION 31 (Motor Emergency Stop) or 165 (Arm/Emergency Stop); authority
  switch with RCx_OPTION 46 (RC Override Enable); mode switch with Stabilize, AltHold and Land. The
  companion never overrides the mode or switch channels.
- RC_OVERRIDE_TIME shortened from its 3 s default (e.g. 0.5–1 s) so a dead supervisor hands
  throttle back quickly. Note THR_DZ (throttle deadzone around center) for the hop logic.
- Failsafes: radio failsafe → land; GCS failsafe FS_GCS_ENABLE = 5 (always land) with FS_GCS_TIMEOUT
  shortened from its 5 s default; battery low and critical (voltage and mAh) → land; EKF failsafe → land.
- The supervisor's MAVLink system ID must match the GCS ID ArduPilot watches (SYSID_MYGCS in older
  releases; check the current name).
- Stream rates on the USB port (SR0_*): attitude, altitude, RC channels, battery and EKF status at
  10 Hz or more.
- Fence: altitude ceiling only (verify it works without GPS), low for tests, action land.
- Envelope: lower ANGLE_MAX (e.g. 15–20°); slow landing (LAND_SPD_MS in newer releases, e.g.
  0.3–0.4 m/s); modest pilot climb and descent speeds; LAND_REPOSITION on so the pilot can steer in LAND.
- Sensors: compass disabled unless a GPS with a compass turns up; accelerometer and level calibration with the assembly
  level; IMU position offsets (INS_POS1_*) relative to the combined CoM; harmonic notch once
  vibration logs exist.
- Logging on (the F405 has 128 MB of log memory).

## 11. If a GPS is present
The supervised hop doesn't change. A healthy GPS adds the drift-from-takeoff check, and the fence
can add a radius. Later, with a compass on the mast, Loiter and a GUIDED takeoff could make a truly
hands-off hop possible; compass calibration and CompassMot then become necessary.

## 12. Outdoor operations
- Rules: FAA registration (250 g or more), TRUST, Remote ID or an FAA-recognized identification area,
  airspace authorization near airports, visual line of sight. Stanford's UFV Committee approves
  coursework flights in advance (10+ business days); campus spots near hospitals, roads or airports
  are generally out. Ask course staff how a course project is classified.
- Site: open grass, light wind only (the pilot should hold position easily), nobody nearby.
- Roles: safety pilot (transmitter: roll/pitch, authority, mode, kill), operator (laptop/Gemini),
  spotter (keeps people out). Spectators well back.
- Tether: required for every flight. A rope from a heavy ground anchor to the frame, short enough to
  cap height at the test ceiling, routed so it can't reach the props.
- Network: Gemini Live needs internet (a phone hotspot). The flight must never depend on it.
- Batteries: charge LiPos in a fire-safe bag, never fly a puffed pack, land at the threshold.
- Before every flight: tubes and epoxy joints checked; props tight and undamaged; safety line on;
  battery strapped; CoM checked; ears off; Pupper in flight pose; failsafes tested this session;
  authority switch off and throttle centered at hand-off; area clear; tether set; roles assigned.

## 13. References
- ArduPilot RadiolinkF405 board notes: https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/RadiolinkF405/README.md
- Radiolink F405: https://www.radiolink.com.cn/en/f405
- Loading ArduPilot firmware: https://ardupilot.org/copter/docs/common-loading-firmware.html
- Land mode: https://ardupilot.org/copter/docs/land-mode.html
- MAVLink RC input and overrides: https://ardupilot.org/dev/docs/mavlink-rcinput.html
- RC override settings (RC_OVERRIDE_TIME, aux 46): https://ardupilot.org/copter/docs/common-joystick.html
- GCS failsafe: https://ardupilot.org/copter/docs/gcs-failsafe.html
- Auxiliary (RC switch) functions: https://ardupilot.org/copter/docs/common-auxiliary-functions.html
- Copter parameters: https://ardupilot.org/copter/docs/parameters.html
- Betaflight companion control over MSP: https://betaflight.com/docs/wiki/guides/current/MSP-Companion-Computer-Control
- FAA recreational flyers: https://www.faa.gov/uas/recreational_flyers
- Stanford UFV policy: https://doresearch.stanford.edu/policies/research-policy-handbook/environmental-health-and-safety/operation-unmanned-flying-vehicles
