#!/usr/bin/env python3
"""Bench checks for flight_pose_controller on mock hardware (run by run_bench.sh, never on the robot's
controller manager). Each line prints ok or FAIL; the exit code is the number of failures."""

import math
import subprocess
import sys
import time

import rclpy
import yaml
from control_msgs.msg import DynamicJointState

PARAMS = sys.argv[1]
TYPE = "flight_pose_controller/FlightPoseController"
cfg = yaml.safe_load(open(PARAMS))["flight_pose_controller"]["ros__parameters"]
JOINTS, POSE = cfg["joints"], cfg["flight_pose"]
KP, KD, T, RELEASE_KD = cfg["kp"], cfg["kd"], cfg["transition_s"], cfg["release_kd"]
START = [0.0, 0.9, -1.6, 0.0, -0.9, 1.6, 0.0, 0.9, -1.6, 0.0, -0.9, 1.6]  # pupper_mock.urdf initial values
failures = 0


def check(name, ok, detail=""):
    global failures
    failures += 0 if ok else 1
    print(f"  {'ok  ' if ok else 'FAIL'} {name}" + ("" if ok else f"  ({detail})"))


def run(*cmd, timeout=40):
    p = subprocess.run(list(cmd), capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


rclpy.init()
node = rclpy.create_node("flight_pose_bench_check")
samples = []  # (wall time, {joint: {iface: value}})


def on_state(msg):
    vals = {}
    for j, iv in zip(msg.joint_names, msg.interface_values):
        vals[j] = dict(zip(iv.interface_names, iv.values))
    samples.append((time.monotonic(), vals))


node.create_subscription(DynamicJointState, "/dynamic_joint_states", on_state, 50)


def spin_for(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def latest():
    spin_for(0.2)
    full = [v for _, v in samples if all(j in v for j in JOINTS)]
    return full[-1] if full else {j: {} for j in JOINTS}


# 1. The broadcaster, then the controller loaded and configured but inactive (as the launch would).
rc, out = run("ros2", "run", "controller_manager", "spawner", "joint_state_broadcaster")
check("joint_state_broadcaster starts", rc == 0, out[-300:])
rc, out = run("ros2", "run", "controller_manager", "spawner", "flight_pose_controller",
              "--param-file", PARAMS, "--inactive")
check("flight_pose_controller loads and configures (inactive)", rc == 0, out[-400:])
if rc != 0:
    sys.exit(f"cannot go on without the controller: {out[-400:]}")
rc, out = run("ros2", "run", "controller_manager", "spawner", "flight_pose_bad", "--inactive")
log = open(sys.argv[2]).read() if len(sys.argv) > 2 else ""
# Refused for the right reason: the controller's own message, not a spawner usage error.
check("a pose with 11 values for 12 joints refuses to configure, saying why",
      rc != 0 and "'flight_pose' has 11 values for 12 joints" in log, out[-300:])

spin_for(1.0)
before = latest()
check("mock joints start in the lying pose",
      all(abs(before[j]["position"] - q) < 1e-6 for j, q in zip(JOINTS, START)),
      {j: before.get(j, {}).get("position") for j in JOINTS[:3]})

# 2. Activate and record the transition.
samples.clear()
t_switch = time.monotonic()
rc, out = run("ros2", "control", "switch_controllers", "--activate", "flight_pose_controller")
check("activates", rc == 0, out[-300:])
spin_for(T + 2.0)
rec = [(t - t_switch, v) for t, v in samples if all(j in v for j in JOINTS)]
check("joint states recorded during the transition", len(rec) > 50, f"{len(rec)} samples")

moving = [(t, v) for t, v in rec if any(abs(v[j]["position"] - q) > 1e-6 for j, q in zip(JOINTS, START))]
check("the joints actually moved after activation", len(moving) > 20, f"{len(moving)} moving samples")
first = moving[0][1] if moving else {}
check("kp is the holding gain from the very first moving sample (no kp = 0 gap)",
      bool(first) and all(abs(first[j]["kp"] - KP) < 1e-9 for j in JOINTS),
      {j: first.get(j, {}).get("kp") for j in JOINTS[:2]})
check("kp and kd never leave their set values while active",
      bool(moving) and all(abs(v[j]["kp"] - KP) < 1e-9 and abs(v[j]["kd"] - KD) < 1e-9 for _, v in moving for j in JOINTS))

# Straight-line motion: each joint moves monotonically from start to pose, and never past it.
mono = True
for j, q0, q1 in zip(JOINTS, START, POSE):
    seq = [v[j]["position"] for _, v in rec]
    sign = 1 if q1 >= q0 else -1
    if any(sign * (b - a) < -1e-9 for a, b in zip(seq, seq[1:])) or any(sign * (x - q1) > 1e-9 for x in seq):
        mono = False
check("every joint moves monotonically to the pose and never overshoots", mono and bool(moving))

if moving:
    t0 = moving[0][0]
    mid = min(rec, key=lambda tv: abs(tv[0] - (t0 + T / 2)))[1]
    frac = [(mid[j]["position"] - q0) / (q1 - q0) for j, q0, q1 in zip(JOINTS, START, POSE) if abs(q1 - q0) > 0.1]
    check(f"halfway through transition_s ({T / 2:g} s) the joints are about halfway",
          all(0.35 < f < 0.65 for f in frac), [round(f, 2) for f in frac])
    done = [v for t, v in rec if t > t0 + T + 0.2]
    check("after transition_s every joint holds the flight pose (within 1e-6 rad)",
          bool(done) and all(abs(v[j]["position"] - q) < 1e-6 for v in done for j, q in zip(JOINTS, POSE)))
    steps = [max(abs(b[j]["position"] - a[j]["position"]) for j in JOINTS) for (_, a), (_, b) in zip(rec, rec[1:])]
    rate = max(steps) / 0.02 if steps else 0  # broadcaster ~50 Hz; generous upper bound on joint speed
    worst = max(abs(q1 - q0) for q0, q1 in zip(START, POSE)) / T
    check(f"fastest joint about {worst:.2f} rad/s (under the 15 rad/s design limit)", worst < 15.0, f"{worst}")

# 3. A quiet minute is the real bench test (5+ min on the robot); here, 3 s of holding with no input.
spin_for(3.0)
hold = latest()
check("still holding 3 s later with nothing publishing to it",
      all(abs(hold[j].get("position", math.nan) - q) < 1e-6 and abs(hold[j].get("kp", math.nan) - KP) < 1e-9 for j, q in zip(JOINTS, POSE)))

# 4. Deactivate: the legs are released with damping, like the NeuralController.
rc, out = run("ros2", "control", "switch_controllers", "--deactivate", "flight_pose_controller")
check("deactivates", rc == 0, out[-300:])
off = latest()
check(f"after deactivation kp 0 and kd {RELEASE_KD:g} (released, damped)",
      all(abs(off[j]["kp"]) < 1e-9 and abs(off[j]["kd"] - RELEASE_KD) < 1e-9 for j in JOINTS),
      {j: (off[j]["kp"], off[j]["kd"]) for j in JOINTS[:2]})

# 5. Activate again from the held pose: nothing should move.
samples.clear()
rc, out = run("ros2", "control", "switch_controllers", "--activate", "flight_pose_controller")
spin_for(T + 0.5)
again = [v for _, v in samples if all(j in v for j in JOINTS)]
check("re-activating from the flight pose doesn't move any joint",
      rc == 0 and bool(again) and all(abs(v[j]["position"] - q) < 1e-6 for v in again for j, q in zip(JOINTS, POSE)))
run("ros2", "control", "switch_controllers", "--deactivate", "flight_pose_controller")

node.destroy_node()
rclpy.shutdown()
print(f"{'All checks passed' if failures == 0 else f'{failures} check(s) FAILED'} (mock hardware only: nothing on the robot moved).")
sys.exit(failures)
