# The drone pack under Pupper: what lowers the body, and the options

Status: for a TA or team decision. Nothing here is implemented. Written 2026-11-30 from the user's
photos and model numbers (HANDOFF section 4) and a read of `gemini_pupper_work/robot/`.

## The problem in one paragraph

The 6S 5200 mAh LiPo (140 x 55 x 43 mm, 732 g) is taped flat under Pupper's belly. Standing, the
model gives about 5.8 cm under the pack (maybe 6.5 cm with the real 4.3 cm pack, not measured).
Sitting or lying, the pack is the lowest point and carries Pupper's weight plus the drone's, about
5 kg in all. A crushed or punctured LiPo can catch fire, and a puffed one shouldn't be flown. So
anything that lowers Pupper's body with the pack fitted is a hazard, **even with the drone
disarmed and on the ground**.

## Everything that lowers the body today

From `robot/robot_api.py`, `robot/server.py`, `robot/stop.sh` and the course stack:

| Path | What happens to the legs | Who triggers it |
|---|---|---|
| `stop.sh` (`/walking/deactivate` → `behaviors.lie_down`) | lies down, then the stack stops (motors unpowered) | a person; `flight_guard.py` now lands the drone first or refuses while armed |
| the `stop` tool / `/stop/immediate` with `relax_playing_trick` | relaxes the motors if a trick policy is still playing | Gemini, a person |
| gamepad e-stop (right-stick press, `/emergency_stop`) | relaxes the course's controllers; `robot_api` relaxes walking and tricks too | a person |
| tilt e-stop (`max_body_angle` latch) | the controller only damps the joints: the body sags | the robot falling or being tipped |
| `MOTORS_IDLE` (no controller holds the legs) | Pupper lies down | switching modes, a controller crash |
| robot stack crash, Pi crash, Pupper's battery flat | motors unpowered: the body drops | faults |
| landing in a folded pose, or a hard landing | the legs fold under load | the flight itself (A24: a kill at 0.9 m hit the ground at 3.9 m/s in SITL) |

The flight interlocks (commit 1ed3dde, for TA review) already keep the flight pose controller
holding the legs while a hop is under way, and the tilt e-stop doesn't relax legs then. None of
that covers the drone sitting on the bench, disarmed, with the pack fitted.

## Options

1. **A rigid skid or tray under the pack (hardware, recommended).** A frame from Pupper's body that
   reaches lower than the pack, so the skid touches the ground first in any pose. It also protects the
   pack on a hard landing. Costs: mass (~50-100 g), and the skid height sets the new clearance.
   No software change. Strongest option, because it covers crashes and power loss too.
2. **Move the pack.** Up on the drone frame, beside the flight controller. Costs: higher centre of
   gravity (less stable on the ground, and different in flight), a new mount, re-weighing. Removes
   the hazard entirely.
3. **Never lower the body with a pack fitted (software).** A "pack fitted" flag (set by a person when
   taping the pack on, cleared when it comes off) that makes stop, the stop tool and the gamepad e-stop
   hold the standing pose instead of lying down or relaxing. Costs: stop no longer cuts motor power,
   which is what an e-stop is for, so it changes the course's safety model. It does nothing for a
   tilt e-stop, a crash or power loss. Needs a TA review like the other interlocks.
4. **Procedure only.** The pack goes on just before a flight session and comes off before anyone
   runs stop, and the robot is never left with the pack fitted. Costs: relies on people; a fault
   still drops the body.

Options 1 or 2 fix the cause. Option 3 or 4 alone leaves the crash and power-loss cases open.

## Whatever is chosen

- Measure the real clearance in the flight pose, and how far the body drops when the legs take the
  landing load (land it by hand onto a scale or a soft pad and watch).
- Inspect the pack after every landing: no dents, no puffing, tape intact (now on both test cards).
- Take off from the same pose the drone lands in, so the supervisor's preflight altitude zero is right.
- Keep the XT90 reachable from behind, so someone can pull it at once.
