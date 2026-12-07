# Bringing the trained tricks off the Pupper (Parts 5 and 6)

Written 2026-11-30. The sit_stay_shake and spider_walk policies were trained and fetched on the
Pupper, so they are in the Pupper's `~/gemini_pupper/tricks/`, not in this repo or on the GitHub
branch. They are not in the `aruntamura-stanford-university/mjlab` W&B project either (checked:
it holds only the gait and drone runs), so they can't be fetched again from this laptop.

TODOs 1-11 are written and `python3 lab/test.py` passes 164 of 164. The one check still skipped
is TODO 10's trick.yaml check, which runs once `tricks/sit_stay_shake/` is in the repo.

## 1. Copy both tricks to the laptop (nothing moves)

From the laptop, with the Pupper powered on (its robot stack doesn't need to be running):
```sh
cd ~/flying_pupper/gemini_pupper_work
scp -r pi@pupper<N>.local:gemini_pupper/tricks/sit_stay_shake tricks/
scp -r pi@pupper<N>.local:gemini_pupper/tricks/spider_walk tricks/
```
Each folder should have `trick.yaml` and `policy.json`. spider_walk also has `walk_policy.json`.
Check the size first: GitHub refuses a single file over 100 MB (the course tricks' `policy.json`
files are a few MB).

## 2. Check the trick.yaml words against the drafts below

If the Pupper's trick.yaml files still say TODO, fill them in. The action names must be the
clip names in your own policy (get_trick.py printed them when you fetched it, and the template
lists them), so change the names below if your clips are called something else. Every action
needs 10+ characters and the description 20+.

Draft for `tricks/sit_stay_shake/trick.yaml`:
```yaml
description: Sits down and stays sitting, ready to shake a paw. Use it when someone says sit, or before a shake.
type: policy
policy: policy.json
start_pose: standing
end_pose: sitting
max_body_angle_deg: 65
actions:
  shake_left: Shakes the left front paw, then keeps sitting.
  shake_right: Shakes the right front paw, then keeps sitting.
  stand_up: Stands back up from sitting and ends the trick.
exit_clip: stand_up
```

Draft for `tricks/spider_walk/trick.yaml` (keep the walk numbers get_trick.py wrote: each must be
at most what the walking policy was trained for, and rule 4 of AGENTS.md says never raise them):
```yaml
description: Lies down low like a spider and stays in that stance. While in it, it can creep around slowly.
type: policy
policy: policy.json
start_pose: standing
end_pose: lying
max_body_angle_deg: 60
actions:
  spider_up: Gets up from the spider stance to standing and ends the trick.
exit_clip: spider_up
walk:
  policy: walk_policy.json
  speed: <from your template>
  max_forward: <from your template>
  max_sideways: <from your template>
  turn: <from your template>
  run: false
  note: Creeps slowly and low. It cannot run in this stance.
```

## 3. Check, then commit

```sh
python3 lab/test.py todo10     # now also checks sit_stay_shake/trick.yaml
python3 lab/test.py            # all pass
python3 lab/test.py robot
git add tricks/sit_stay_shake tricks/spider_walk && git commit
```
Once both are in, `sit` and `stand_sit_shake_sit_stand` step aside (`replaced_by: sit_stay_shake`)
and so does `spider` (`replaced_by: spider_walk`). That is expected.

## 4. On the robot (student present, hand near the e-stop)

AGENTS.md rules 1-3 apply: a TA's OK before a new policy's first run, and the physics replay
(`play_motion.py --checkpoint`) first if it wasn't done during training. Then, in the app:
"sit", "shake your left paw", "stand up", "sit and shake" said in one breath (TODO 9's two
checks), "do the spider", "walk forward a little", "get up". Also try "shake" while standing:
Gemini should hear "only works while sit_stay_shake is running" and play the sit first.
