# Test card: "Pupper, fly over the fountain" (the cross, D-cross-1), outdoors with GPS

Written 2026-11-30 for the demo: Pupper walks up to the Gates fountain, flies over it, lands on the far side and
walks on. Nothing here has flown. Fake-vehicle scenarios pass (RESULTS.md, "Cross" rows); the SITL rows
`cross_fountain` and `cross_authority_off` are written but were not run before this card (run them first, below).

What happens, in order:
"fly over the fountain" -> Gemini calls `cross` (distance, height 1.0 m) -> Pupper gets into its flight pose ->
Pupper's checks -> the supervisor's preflight (as a hop) plus the cross's: LOITER selected, GPS healthy, a heading,
RC2_TRIM/RC2_REVERSED read, and the fence leaving room above 1.0 m -> waits for the pilot's authority switch ->
arms -> climbs to 1.0 m (LOITER) -> CRUISE: a small forward pitch-stick override (trim +/- 100 us, about 0.5 m/s),
the way Pupper faced at authority-on -> 0.6 m before the distance, stick released: LOITER brakes and holds ->
settles 2 s -> LAND -> disarm. Then Gemini calls stand_up before any walking.

The line check lands it if it is more than 2 m off the line, more than 2 m past the distance or behind the start,
or the GPS goes unhealthy. A compass 30 deg off trips the line check after about 4 m (fake vehicle).

## Board settings this needs (the student changes them, then re-exports golden.parm)
- [ ] FENCE_ENABLE 1 again (D-fence-2 was indoor-only) and FENCE_ALT_MAX 2.5 (with FENCE_MARGIN 1 the fence stops
      climbs at 1.5 m; at 2.0 it stops at 1.0 m and the cross is refused).
- [ ] ARMING_SKIPCHK back to 1024 and the compass recalibrated outdoors with the drone on Pupper (D-mag-1).
      The heading on the map must match where Pupper's head points: "forward" comes from it.
- [ ] Export the parameters to `flight/params/golden.parm` and commit it, or preflight refuses on the differences.

## Software
- [ ] On the workstation: `PYTHONPATH=. .venv/bin/python -m flight.sitl.scenarios cross_fountain cross_authority_off`
      both PASS.
- [ ] On the Pi: the service started with `--cross`, e.g.
      `flight.service --serial /dev/serial/by-id/usb-ArduPilot_* --supervised-flight-test --cross`.

## Before each cross
- [ ] Rehearse on open grass first: two cones the crossing distance apart, nothing to land in.
- [ ] GPS healthy in flight_status (3D fix, 8+ satellites, HDOP <= 2) at the actual spot (the building blocks sky).
- [ ] Pupper faces straight across, at the near edge. Landing area on the far side flat and clear, about 3 x 3 m.
- [ ] Mode knob at the Loiter end stop. Kill RUN, authority OFF, sticks centred. Pack >= 23.5 V resting.
- [ ] Nobody within 10 m; the road/roundabout closed or watched; permission to fly there.

## Procedure
1. Operator: "Pupper, fly over the fountain." Gemini says what is about to happen; reply "accepted: waiting ...".
2. Pilot: authority ON within 20 s. Hands off the sticks.
3. It climbs to about 1 m, flies across at walking pace, stops, settles, lands, disarms.
4. Operator: "how did that go?" -> "landed and disarmed (hold of 2 s done)".
5. "Keep walking" -> stand_up, then move. Before another flight: authority OFF, mode knob out of Loiter and back.

## Abort (anyone can call it)
- Authority OFF: the forward override stops at once, LOITER brakes and holds; the pilot flies it (fake: stops
  within 0.1 m; SITL row measures the real braking distance).
- Mode knob moved: same, the supervisor goes PASSIVE.
- "Land" to Pupper: Gemini calls `land` (LAND holds position on GPS while it descends).
- Kill switch: motors stop; from 1 m it falls. Last resort.
- Any failsafe mid-crossing lands where it is: cross the narrowest part, not over open water.
