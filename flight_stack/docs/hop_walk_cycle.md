# Hop, land, walk, repeat: what the legs and the props each bring

Written 2026-11-30. Status: analysis and plan, nothing built or flown. Numbers marked SITL come
from ArduCopter 4.7.3 SITL with our 5.0 kg model; numbers marked "training" come from
`TRAIN_REPORT_v2.md`; everything else is an estimate and says so.

## The goal

Pupper jumps or lifts off, hovers briefly, lands, walks a little, and does it again. The
interesting part is not either machine alone but what the pair can do that neither can.

## What each body is good at

| | Props (quadcopter) | Legs (quadruped) |
|---|---|---|
| Power | about 1 kW to hover (SITL: 43.7 A at about 24 V) | tens of watts walking (not measured) |
| Endurance | about 5 min of hover per pack to the 70% land mark (SITL) | the Pupper battery, much longer |
| Good at | leaving the ground, clearing obstacles, crossing gaps | cheap travel, standing still for free, uneven ground, gentle contact |
| Bad at | precise ground contact, drift without GPS (11.8 m in 4 m/s wind, SITL), noise, danger near people | anything taller than a step; with 5 kg aboard the knees work hard (static knee torque 0.54 N·m vs 0.34 bare, training) and run hot |

So the natural division is: legs for the distance, props for the vertical.

## One SITL hop, phase by phase (0.5 m, 3 s hold, GPS off)

| Phase | Time | Notes |
|---|---|---|
| arm to liftoff | 3.8 s | arming checks, then the throttle ramp |
| climb to peak | 1.3 s | peak 0.62 m EKF (0.71 m true); climb rate reached 0.99 m/s, just under the 1.0 m/s abort |
| hold | 3 s (configurable 0-5 s) | |
| LAND descent | about 2.4 s | sinks at up to 0.40 m/s |
| touchdown to disarm | about 2 s | ArduPilot's land detector |
| **armed in all** | **11.8 s, 81 mAh** | |

With no hold a hop is about 9 s armed. The pack allows 180 s armed (D-bat), so about 15 hops per
pack; charge (3640 mAh to the land mark) would allow about 40, so the armed-time rule is the
binding one.

A full cycle adds the leg handovers: after disarm, the walking policy needs `WALK_READY_S` 4.2 s
(2 s to the default pose, 2 s fade-in), then the walk, then stop and switch to the flight pose
before the next preflight. A hop plus a 1 m walk is roughly 25-30 s.

## Three levels of "unique movement"

### Level 1: take turns (hop, then walk, never both at once)

Almost all of this exists:
- the supervisor's hop (arm, climb, hold, LAND, disarm), with the pilot confirming each hop on the
  authority switch;
- Gemini's `hop`, `flight_status` and `move` tools, so "hop, then walk forward one meter, then hop" is
  three requests, with Gemini waiting for `flight_status` to say landed before the walk (the robot
  refuses motion during a hop anyway);
- the interlocks: the supervisor's preflight refuses unless Pupper's own queue is empty, and while
  a hop is under way the robot holds the flight pose and refuses motion (commit 1ed3dde, for TA review).

Missing pieces, all on the robot side:
1. **The flight pose controller** now exists (`ros/flight_pose_controller`, option B), checked on mock
   hardware only. It needs a TA review and the stand test (step 5) before anything flies.
2. **A walking policy that walks well with 5 kg aboard.** `wideCoM` (v2) walks in sim and on the
   robot, but shakily; v3 (steadier stance) is being trained now.
3. **The pack under the belly** (`pack_under_pupper.md`): landing loads it, sitting crushes it.
4. The handover order after landing has to be: disarmed confirmed, then flight pose to standing,
   then the walking policy. The props must never spin while the walking policy runs.

Level 1 already shows the main idea: Pupper can cross a floor on its legs and only fly over what
it can't step over, so the expensive part (about 1 kW) is used for seconds, not minutes.

### Level 2: legs help the props at takeoff and touchdown

- **Push-off.** The legs extend as the props spool up. Props take a while to lift 5 kg (in SITL, liftoff
  came 3.8 s after arming) and the drone sits in ground effect and its own prop wash,
  where the barometer is least trustworthy. A push gets the body out of that zone quickly.
- **Soft landing.** The legs act as active suspension: they meet the ground, bend, and keep the
  body level on uneven ground, instead of the pack taking the hit (a kill at 0.9 m hits at
  3.9 m/s in SITL, A24).
- **Why it's subtle:** with about 40% of the weight on the props, the legs see about 3 kg, about the
  bare Pupper they were designed for (5.0 kg x 0.6 = 3.0 kg vs 3.17 kg). That's the window
  where a leg push could work at all.

What it would take:
- A trained policy that knows about thrust: pupper-mjlab with a vertical force on the body during
  takeoff and landing. That is new training and has to be checked in sim first (AGENTS rule 2).
- Supervisor changes. A leg push is exactly what the current checks call a fault: the SITL hop
  already peaks at 0.99 m/s against a 1.0 m/s "climbing too fast" limit (D-climb-1), and
  AltHold would fight the push. The limits mustn't be loosened to make it fit (rule 10), so this needs
  its own decision record: an expected profile, and the checks written against it.
- Timing between two computers: ArduPilot spools the props while the Pi tells the legs when to
  push. Any lag lands the push on the wrong side of liftoff.

### Level 3: both at once (thrust-assisted walking or bounding)

The props carry part of the weight while the legs walk, giving longer strides, less knee heat,
stepping across gaps or onto a ledge. This is the most "unique" movement and the hardest:
- the props spin next to moving legs and near people for the whole walk;
- ArduPilot has no "carry 40% of the weight" mode, so it would mean the Pi setting throttle in a
  mode without altitude hold, a big change to the safety model (the pilot, the
  supervisor-only-touches-throttle rule, the failsafes);
- battery: even partial thrust costs hundreds of watts.

It belongs after Levels 1 and 2 work, and only with a TA's review. Published hybrids to read
first: Caltech's LEONARDO (a biped with thrusters) and M4 (wheels, legs and rotors), and
Berkeley's SALTO (a jumping robot that steers in the air with thrusters).

## Safety rules for any level

1. Legs hold the flight pose while armed; nothing walks while the props can spin.
2. Props are disarmed (confirmed) before the walking policy takes the legs.
3. The safety pilot confirms every hop on the authority switch, including each hop in a repeated
   cycle. "Repeat" never means "repeat without a person".
4. Gemini only asks; the supervisor decides; ArduPilot flies.
5. Tethered until a TA says otherwise.

## Hardware tests, in order

Each step needs the one before it. Props off unless it says props on.

| # | Test | Props | Passes when |
|---|---|---|---|
| 1 | Bench session (`NEXT_LAB_SESSION.md`): switch map, receiver failsafe, parameters loaded and checked, bench failsafes, service on the bench | off | "Radio Failsafe" with the transmitter off; 0 safety-critical parameter differences; the service lists only battery checks failing |
| 2 | Lab tricks: copy sit_stay_shake and spider_walk off the Pupper, `lab/test.py`, then the robot runs (TA OK for new policies) | n/a | 164+ checks pass; sit / shake / stand and the spider behave in the app |
| 3 | Measure: assembled weight, clearance under the pack standing and in the flight pose, landing sag (lower it by hand onto a pad) | off | numbers written into HANDOFF; pack decision made |
| 4 | Walking with the drone aboard (v2 `wideCoM`, or v3 when ready), battery strapped in place but unplugged, soft floor, short sessions | off | walks and stops without rocking; pack never scrapes; motor temperatures checked between runs |
| 5 | Flight pose controller on a stand: active 5+ min, then walk → flight pose → walk ten times | off | the legs never go limp, no snap at switch-over, motors stay cool |
| 6 | Interlocks: with the FC armed by the student on the bench (props off), ask Pupper to walk; with Pupper walking, ask for a hop | off | both refused, with the right message |
| 7 | Student setup: radio and accelerometer calibration, compass/GPS check, props-off motor order and direction test (frame 18) | off | QGC shows no pre-arm errors; each motor spins the right way in the right place |
| 8 | Tethered manual hover (`TEST_CARD_lift.md`, then `TEST_CARD_hover.md`), then `flight_log` on its log | **on** | hover throttle and current measured; no WARNING in the report; put the real hover throttle into the SITL model |
| 9 | Tethered supervised hop, 0.5 m (`TEST_CARD_hop.md`) | **on** | climbs, holds, lands, disarms; pack inspected after |
| 10 | One tethered cycle: hop, disarm, walk 0.5 m, flight pose, hop | **on** | handovers in the right order (disarmed before walking); then three cycles in a row |
| 11 | Level 2 only after sim work and a decision record: push-off and soft landing | **on** | defined after the sim study |

Steps 1-7 are all props off and can happen in one or two lab sessions. Steps 8-10 are the first
flights.

## What can be done without hardware next

- Prototype the Level 1 cycle in SITL: the supervisor hops while the fake robot walks in between,
  with the interlocks checked at every handover (no robot code changes).
- A thrust-aware sim study for Level 2 in pupper-mjlab: how much of a push the legs can give
  with 40-60% of the weight on the props, and the touchdown impact with and without leg
  compliance.
- Write the flight pose controller (option B) so the TA has code to review before step 5.
