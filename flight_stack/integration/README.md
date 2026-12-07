# Patches against the course repo (gemini_pupper), for TA review

Apply in this order from the course repo's root. Together they reproduce `gemini_pupper_work/` exactly (apart from its `.gitignore` lines for .venv and .pytest_cache).

```sh
git apply flight_stack/integration/gemini_pupper.patch        # lab/part7_flight.py, LAB_MODULES line, desk tests
git apply flight_stack/integration/robot_api_interlock.patch  # robot_api.py interlocks (FOR TA REVIEW)
git apply flight_stack/integration/pupper_battery.patch       # Pupper battery check in hop's preflight
git apply flight_stack/integration/stop_guard.patch           # stop.sh lands the drone first or refuses (robot/flight_guard.py)
git apply flight_stack/integration/pilot_action.patch         # flight_status reads out the supervisor's pilot_action (D-land-1)
git apply flight_stack/integration/flight_pose.patch          # flight_pose tool + FLIGHT_POSE state; launch loads flight_pose_controller (FOR TA REVIEW)
git apply flight_stack/integration/hover.patch                # "Pupper, hover": hop gets into the flight pose itself (FOR TA REVIEW)
git apply flight_stack/integration/arm_test.patch             # ARM_TEST counts as a flight under way (props-off arm test)
```

Checks after applying: `python3 lab/test.py robot` (36), `python3 robot/test_flight_tools.py` (55),
`python3 robot/test_flight_guard.py` (13).

`flight_pose.patch` needs the controller itself built first (it is not a patch: it lives in
`flight_stack/ros/flight_pose_controller/`). On the Pi, from `~/flight_stack`:
`ros/flight_pose_controller/test/mock_bench/run_bench.sh` builds it into `~/flight_stack/ros_ws` and runs
17 checks on mock hardware (nothing on the robot moves). `start.sh` sources that workspace if it exists;
without it the launch loads nothing new and every hop is refused, as before.
