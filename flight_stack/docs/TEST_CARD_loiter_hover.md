# Test card: "Pupper, hover" in LOITER, outdoors with GPS (0.5 m, hold 3 s)

Written 2026-11-30 for the team's goal: say "Pupper, hover", and Pupper briefly hovers low and lands.
Nothing here has flown under the supervisor yet. SITL with the board's own settings (`golden.parm`) held
position within 0.24 m in 4 m/s of wind and peaked at 0.60 m for the 0.5 m target. D-mode-1 in DECISIONS.

What happens, in order:
"Pupper, hover" -> Gemini calls `hop` -> hop asks the flight service (no leg moves if it's down) -> Pupper gets
into its flight pose (about 2 s) -> Pupper's checks (upright, still, queue empty, battery) -> the supervisor's
preflight (parameters vs golden.parm, battery, GPS healthy, LOITER selected, kill RUN, sticks centred, ...) ->
waits up to 20 s for the pilot's authority switch -> arms (minimum throttle, never forced) -> climbs gently
(ArduPilot's 1.0 m/s cap; the supervisor asks for well under it) -> holds 3 s at 0.5 m -> LAND -> disarm.

## Roles
- Safety pilot: transmitter in hand the whole time. Authority (ch8 SwB), kill (ch7 SwA), mode knob (ch6 VrB).
- Operator: talks to Pupper, reads `flight_status` out loud.
- Spotter: watches the area and the tether, calls "abort".

## Before the hover
- [ ] TEST_CARD_hover passed (manual tethered hover), and the TA has reviewed the robot patches
      (`integration/`, seven) and `flight_pose_controller`. The stand test of the flight pose passed (hop_walk_cycle.md step 5).
- [ ] Read-only checks on the Pi passed: inventory, `param_dump` + `check golden.parm` = 0 differences.
- [ ] Service running on the Pi: `flight.service --serial /dev/serial/by-id/usb-ArduPilot_* --supervised-flight-test`.
      `flight_status`: READY; the only failing checks are ones this card fixes below (authority, mode).
- [ ] USB from the Pi to the FC is plugged in (with the GPS plugged in, the board only arms on USB power).
- [ ] GPS: 3D fix, 8+ satellites, HDOP 2.0 or better (`flight_status` says GPS healthy). No GPS = no LOITER hover.
- [ ] Mode knob fully to the Loiter end stop (slot 6, above 1750 us), not near the AltHold band.
- [ ] Kill RUN, authority OFF, sticks centred, arm knob (ch5) left where it is. Pack at or above 4.0 V/cell; Pupper above 17.5 V.
- [ ] Tether set; area clear; wind you can feel is fine in LOITER, gusts that move trees are not.

## Procedure
1. Operator: "Pupper, hover." Gemini should say what's about to happen; the reply should be
   "Pupper got into its flight pose. accepted: waiting for the safety pilot ...".
2. Pilot switches authority ON within 20 s. Hands off the sticks unless correcting.
3. It arms, climbs slowly to about 0.5 m, holds 3 s in place, lands and disarms.
4. Operator: "how did that go?" (flight_status): "landed and disarmed (hold of 3 s done)".
5. Before another hover: authority OFF; turn the mode knob out of Loiter and back to the end stop (ArduPilot only
   changes mode when the switch moves; the supervisor leaves it in LAND); inspect the pack under Pupper.

## Abort calls (anyone can call abort)
- Authority OFF: the supervisor lets go at once; the pilot flies (LOITER holds position on its own).
- Kill switch: motors stop. From 0.9 m that hits the ground hard (SITL A24: 3.9 m/s); low only.
- "Land" to Pupper: Gemini calls `land`.
- If it lands but doesn't disarm (D-land-1: LAND leaning into wind), `flight_status` says
  "Safety pilot, act now: kill switch". Do it.
- The Pi or the service dies: ArduPilot's GCS failsafe lands 3 s later (the board's FS_GCS_TIMEOUT 3; the
  proposal was 2). In LOITER it holds position meanwhile.

## Go / no-go to repeat
Go only if: it held position without the pilot correcting, the peak stayed under about 0.8 m, it disarmed by itself,
the pack is undamaged, and nothing in `recent_events` is a surprise.

## Record
Time, wind, satellites/HDOP, peak, drift, outcome text, anything the pilot did. Logging is off on the board
(LOG_BACKEND_TYPE 0): turn it on (the student's change) if you want `flight_log` numbers from this flight.
