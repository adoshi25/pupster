# Test card: first supervised hop (0.5 m, hold 3 s)

Goal: one complete hop driven by the supervisor (Gemini optional; `FlightClient().hop(0.5, 3)` from a shell is fine).
The safety pilot confirms with the authority switch and can take over at any time.
Pack: 5200 mAh 100C 6S. A 3 s hop costs ~90 mAh and ~8 s armed (fake; measure the real one).

## Roles
- Safety pilot: transmitter. Authority switch is the takeover; roll and pitch stay with the pilot the whole time.
- Operator: runs the service and `flight_status`; reads out the supervisor state.
- Spotter: area, tether, people.

## Before the hop
- [ ] TEST_CARD_hover passed. TA review of the robot patches done; flight pose controller active.
- [ ] Bench tests on the Pi passed (service, interlocks, authority on/off, supervisor killed means throttle back to the pilot, transmitter off while the supervisor overrides means "Radio Failsafe" and LAND within 1 s).
- [ ] Service running: `flight.service --serial <port> --supervised-flight-test`. `flight_status` shows READY, no failing checks.
- [ ] Fresh pack fitted, FC rebooted (USB unplugged and back) and `FlightClient().new_pack()` called.
- [ ] Pack resting at or above 4.0 V/cell (the supervisor refuses below). Pupper's battery above 17.5 V (hop refuses below).
- [ ] Mode ALT_HOLD, kill RUN, authority OFF, throttle centred (pilot holds it centred whenever the supervisor has authority).
- [ ] Tether set for the 1.5 m ceiling; area clear.
- [ ] No wind you can feel unless GPS is healthy (SITL: 4 m/s without GPS drifted 11.8 m in one hop).

## Battery limits for this test
- Supervisor (automatic): lands at 3640 mAh used from this pack, 3.5 V/cell under load for more than 1 s, any reading at 3.3 V/cell, or 180 s armed on this pack; refuses a hop that wouldn't fit (200 mAh, 30 s).
- People: at most 5 hops per pack on the first day; 2 min cooldown between hops (enforced).

## Procedure
1. Operator asks for the hop. Reply should be "accepted: waiting for the safety pilot ...".
2. Pilot switches authority ON within 20 s. The supervisor arms, climbs to 0.5 m, holds 3 s, switches to LAND and disarms.
3. Operator reads `flight_status`: last outcome should be "landed and disarmed (hold of 3 s done)".
4. Pilot centres the roll, pitch and yaw sticks (ArduPilot won't arm otherwise), and flips the mode switch back to ALT_HOLD before the next hop (the supervisor leaves ArduPilot in LAND). ArduPilot
   only changes mode when the switch moves, so move it away (STABILIZE) and back to ALT_HOLD; `flight_status` must show
   mode ALT_HOLD, or the next hop is refused ("flight mode is LAND").

## Abort calls
- "AUTHORITY": pilot switches authority OFF and flies (supervisor goes PASSIVE, sends nothing more).
- "LAND": operator calls `land`, or pilot flips to LAND.
- "CLIMBING": it keeps climbing past the target, even in LAND. The supervisor lands on this itself (altitude vs vertical speed, D-baro-1), but LAND trusts the same bad estimate. Pilot: authority OFF, mode switch to STABILIZE, fly it down.
- "KILL": kill switch, only for the cases written down before the flight.
  One of those cases: down on the ground in LAND but the motors keep running (it may lean into the wind). ArduPilot hasn't
  detected the landing and refuses the supervisor's disarm; `flight_status` shows `pilot_action` asking for the kill (D-land-1).
  A kill in the air drops the robot: about 4 m/s at the ground from 0.9 m in SITL (A24), onto the LiPo under Pupper.

## Go / no-go to repeat
- Go: height within 0.5 ± 0.2 m, held, landed and disarmed by itself, no unexpected state changes, pack and Pupper's underside unmarked after landing.
- No-go: any FAULT, PASSIVE you didn't intend, overshoot past 1.0 m, drift the pilot couldn't hold. Stop, keep the logs.

## Record
Per hop: time, supervisor timeline (`recent_events` in `flight_status`), peak height, mAh and armed seconds used,
loaded V/cell at hold, outcome. Keep the ArduPilot .bin log and the service log.
Run `python -m flight.tools.flight_log <log>.BIN` on the .bin; any WARNING is a stop until it's understood.
