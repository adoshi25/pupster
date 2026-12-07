#!/usr/bin/env bash
# Build flight_pose_controller in its own workspace and check it on MOCK hardware.
# Safe on the Pupper: it uses its own ROS domain and localhost-only discovery, refuses to run if
# the robot's own controller manager is up, and stops everything it started when it ends.
# Usage (from flight_stack/): ros/flight_pose_controller/test/mock_bench/run_bench.sh
HERE="$(cd "$(dirname "$0")" && pwd)"
PKG="$(cd "$HERE/../.." && pwd)"
WS="${FLIGHT_POSE_WS:-$(cd "$PKG/../.." && pwd)/ros_ws}"   # flight_stack/ros_ws

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1   # an unused domain, this machine only

# -x and the [x] trick: never match this script or the shell that started it
if pgrep -f "[r]os2_control_node|[g]emini_pupper.launch|[n]eural_controller" >/dev/null; then
  echo "The robot's own ROS stack is running; stop it first (robot/stop.sh). Not starting the bench."
  exit 2
fi

mkdir -p "$WS/src" && ln -sfn "$PKG" "$WS/src/flight_pose_controller"
(cd "$WS" && colcon build --packages-select flight_pose_controller --event-handlers console_cohesion- \
  --cmake-args -DCMAKE_BUILD_TYPE=Release) || { echo "BUILD FAILED"; exit 3; }
source "$WS/install/setup.bash"

export FLIGHT_POSE_PARAMS="$PKG/config/flight_pose_controller.yaml"
setsid ros2 launch "$HERE/bench.launch.py" > "$WS/bench_launch.log" 2>&1 &
LAUNCH_PID=$!
cleanup() { kill -INT -- -"$LAUNCH_PID" 2>/dev/null; sleep 2; kill -KILL -- -"$LAUNCH_PID" 2>/dev/null; ros2 daemon stop >/dev/null 2>&1; }
trap cleanup EXIT
for _ in $(seq 30); do ros2 service list 2>/dev/null | grep -q /controller_manager/list_controllers && break; sleep 0.5; done

python3 "$HERE/check_bench.py" "$FLIGHT_POSE_PARAMS" "$WS/bench_launch.log"
STATUS=$?
echo "(controller manager log: $WS/bench_launch.log)"
exit $STATUS
