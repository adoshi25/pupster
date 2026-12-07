# Test card: tethered lift check (Betaflight, Angle mode)

Goal: find the throttle needed to lift the full assembly before reflashing. Stop if it needs more than ~65%.
Pack: 5200 mAh 100C 6S (22.2 V nominal). No supervisor, no Pi in the loop.

## Roles
- Safety pilot: transmitter, arm switch, throttle. Calls every abort.
- Recorder: laptop with Betaflight Configurator (or notes), reads voltage and current.
- Spotter: keeps people at least 10 m back, watches the tether.

## Before arming
- [ ] Approved outdoor site, light wind, grass. Everyone briefed on the abort calls.
- [ ] Betaflight `diff all` saved to a file (backup done).
- [ ] Frame (not Pupper) tied to a heavy ground anchor; rope short enough to cap height at ~0.3 m and clear of the props.
- [ ] Slack safety line frame to Pupper's body. Pupper powered off or in a relaxed pose; ears not driven.
- [ ] Props tight and undamaged, correct direction. Tubes and epoxy joints checked.
- [ ] Pack resting at or above 4.15 V/cell (24.9 V), not puffed, strapped.
- [ ] Angle mode selected; arm switch off; throttle at minimum.

## Battery limits for this test
- Each lift attempt: at most 20 s of throttle above idle.
- Whole session on one pack: at most 90 s of motor time, or stop when the pack rests under 3.85 V/cell.
- Any loaded reading under 3.5 V/cell: throttle down and disarm.

## Procedure
1. Arm. Raise throttle slowly until the rope just goes slack. Hold 3 s. Note throttle %, voltage and current.
2. Throttle down, disarm. Wait 30 s. Repeat twice.

## Abort calls (anyone may call; pilot acts at once)
- "ABORT": throttle to minimum and disarm.
- "TETHER": rope fouling or anchor moving: abort.
- "STOP": person entering the area: abort.

## Go / no-go for reflashing to ArduPilot
- Go: lifts at 65% throttle or less on all three tries, no oscillation, motors not hot to the touch afterwards.
- No-go: more than 65%, visible oscillation, a motor or ESC hot, any structural creak. Stop and talk to the team.

## Record
Date, wind, all-up mass, pack resting V before and after, lift throttle % (x3), voltage and current at lift,
motor temperatures by touch, anything odd.
