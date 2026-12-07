# Flight pose, ears and battery: what the Pupper software gives us

While the drone is armed, Pupper's twelve leg joints have to hold one fixed pose and the ear servos must not move. `robot/robot_api.py` already reserves a controller name for this (`flight_pose_controller` in `LEG_CONTROLLERS`), but nothing on the robot defines it yet. This note records what the course software provides, gives options for the flight pose controller and the ears, and explains where the battery reading used by the hop preflight comes from.

Sources (read on 2026-11-28, pinned to these commits):

- Monorepo: https://github.com/Nate711/pupperv3-monorepo, branch `main`, commit `6f96c5e79faa05492992c19918f8cd90b9243281` (2026-07-25). The other guesses (`G-Levine/...`, `stanfordroboticsclub/...`) do not exist.
- Course deploy repo: https://github.com/cs123-stanford/pupper_gait_deploy, branch `main`, commit `70df56dd47e98195b7d51fe7ff7194a2581b0e0d` (2026-10-20).
- ros2_controllers `jazzy` branch, for the stock forward command controller.

Below, `M` stands for `https://github.com/Nate711/pupperv3-monorepo/blob/6f96c5e79faa05492992c19918f8cd90b9243281` and `G` for `https://github.com/cs123-stanford/pupper_gait_deploy/blob/70df56dd47e98195b7d51fe7ff7194a2581b0e0d`.

I have not checked any of this on our robot. The robot may run an older or locally edited copy of either repo, so before building on it, run `ros2 control list_controllers`, `ros2 pkg prefix forward_command_controller` and `git -C ~/pupperv3-monorepo log -1` on the Pi.

## Findings

### Controllers

The hardware is one ros2_control system plugin, `control_board_hardware_interface/ControlBoardHardwareInterface` (M/ros2_ws/src/pupper_v3_description/description/pupper_v3.ros2_control.xacro). It has exactly twelve joints, `leg_{front,back}_{r,l}_{1,2,3}`, plus the IMU, and nothing for the ears (M/ros2_ws/src/pupper_v3_description/description/components.xacro). Each joint exposes the command interfaces `position`, `velocity`, `effort`, `kp` and `kd` and the state interfaces `position` and `velocity`. The PD loop runs on the motor drivers. In `write()` the plugin clamps kp to [0, 10], kd to [0, 1], effort to 3.0 and position to the joint's `position_min`/`position_max` (M/ros2_ws/src/control_board_hardware_interface/src/control_board_hardware_interface.cpp, around lines 480-500). A command interface that no controller claims keeps the last value written to it. This matters below: when a NeuralController deactivates it writes 0 to every command interface and then `kd = estop_kd` (0.1), so the next controller starts from kp = 0, which means a limp leg.

What `pupper_gait_deploy/install.py` installs (it overwrites the monorepo's `neural_controller` package sources, `launch/config.yaml` and `launch/launch.py`; see G/install.py `file_mappings`):

- Five `neural_controller/NeuralController` instances: `neural_controller`, `neural_controller_three_legged`, `neural_controller_student`, `neural_controller_default`, `neural_controller_default_alt`. All are spawned inactive. Our launch file adds `gemini_walk` and one instance per policy trick on top.
- `joint_state_broadcaster` and `imu_sensor_broadcaster` (each publishing at 260 Hz). The controller manager runs at 520 Hz.
- No forward, position, "stand", "zero" or "hold" controller. The course config only declares the ones above (G/config.yaml).

The upstream monorepo config, before `install.py` replaces it, also defines `forward_position_controller`, `forward_kp_controller` and `forward_kd_controller`. These are three stock `forward_command_controller/ForwardCommandController`s over the twelve leg joints, using the `position`, `kp` and `kd` interfaces (M/ros2_ws/src/neural_controller/launch/config.yaml lines 14-21 and 187-236, spawned in M/ros2_ws/src/neural_controller/launch/launch.py around lines 148-187). They exist for `animation_controller_py` (M/ros2_ws/src/animation_controller_py/animation_controller_py/animation_controller.py). That node publishes `Float64MultiArray` to `/forward_{position,kp,kd}_controller/commands` from a 120 Hz timer, with kp 7.5 and kd 0.25 in its config. So the forward command controller plugin was at least built and used on Pupper images at some point. Whether `ros-jazzy-forward-command-controller` is installed on our robot is not verified.

How the NeuralController behaves (G/src/neural_controller.cpp and G/src/neural_controller_parameters.yaml):

- On activation it records the current joint angles. For `init_duration` (2 s) it interpolates linearly to `default_joint_pos` with `init_kps` 7.5 and `init_kds` 0.25 (lines 615-640). It then fades the policy in over `fade_in_duration` (2 s). `default_joint_pos`, kp and kd are overwritten by the policy JSON (lines 123-128).
- It subscribes to `/cmd_vel`. If the topic goes quiet, the last command is kept, not zeroed (around line 654). In our stack `cmd_vel_mux` handles timeouts upstream (500 ms).
- It has its own e-stop. A message on `/emergency_stop` (line 458), or a tilt where the projected gravity exceeds `max_body_angle` (line 880; 1.0 rad for `neural_controller_default`, 1.5 rad for the others), latches "all commands 0, kd = 0.1": the legs go limp and stay limp until the controller is reactivated (line 799). Neither check runs during the `init_duration` phase, because `update()` returns before reaching them.
- The gamepad e-stop (`joy_utils/estop_controller`, M/ros2_ws/src/joy_utils/src/estop_controller.cpp) publishes `/emergency_stop` and deactivates only the controllers named in its `controller_names` parameter (the four course neural controllers in G/config.yaml).

Which of these could hold a fixed pose for minutes? Not a walking policy. A policy trained on the ground is out of distribution with its feet in the air. The tilt check would latch it limp the first time the hanging body swings past 1.0 to 1.5 rad, and a stray `/emergency_stop` does the same. The stock forward command controllers can hold a pose indefinitely. In the jazzy source (https://github.com/ros-controls/ros2_controllers/blob/jazzy/forward_command_controller/src/forward_controllers_base.cpp) `update()` keeps writing the last received array, so a quiet topic means "keep holding". Before the first message after activation the array is all NaN and nothing is written, so the hardware keeps whatever was there (kp 0 after a neural controller). The controllers have no e-stop and no tilt check of their own, and they do not subscribe to `/emergency_stop`.

### Ears

The only ear code is `pupper_feelings/ear_control` (M/ros2_ws/src/pupper_feelings/pupper_feelings/ear_control.py, entry point in `setup.py`). It is a plain rclpy node, not part of ros2_control. It drives two hobby servos with gpiozero `Servo` on GPIO 16 (left) and GPIO 26 (right), pulse width 0.5 to 2.5 ms (lines 19-24). It subscribes to `/joy` and maps the right stick to ear angles on every message. The L2 gate is commented out (`if True:`, line 40), so it moves the ears whenever the stick moves. It has no service, no parameters and no enable flag. Neither the monorepo's nor `pupper_gait_deploy`'s `launch.py` starts it, and neither does our `gemini_pupper.launch.py`. Someone has to run `ros2 run pupper_feelings ear_control` by hand. I could not verify how the servos are powered, or whether our robot runs this node at all (check `ros2 node list` for `dualshock_servo_controller`).

### Battery

There is no ROS topic for battery state. No `sensor_msgs/BatteryState` publisher exists in either repo, and the motor board's SPI data struct has no voltage field (M/ros2_ws/src/control_board_hardware_interface/include/rt/rt_spi.h). Everything shells out to one script: M/robot/utils/check_batt_voltage.py. That includes the pupper-rs GUI (`--percentage_only`, `pupper-rs/src/system/battery.rs`), `llm_websocket_server`, `openai_bridge` and our `server.py` `/system/status`.

What the script does:

- It opens the Pi's I2C bus through Adafruit Blinka (`busio.I2C(board.SCL, board.SDA)`, which is `/dev/i2c-1`). If that fails (permission or OS error) it prints a hint to stderr and exits with code 1.
- It writes the byte `0x8C` to I2C address `0x48`, reads 2 bytes, interprets them as a big-endian unsigned integer and multiplies by `0.0013125` to get pack volts (lines 32-41). The ADC chip is not named in the code. The command byte looks like an ADS7830-style single-ended read of channel 0, but that is my guess and not verified. Resolution and accuracy are unknown.
- It converts to percent for a 5-cell pack (Dewalt 20 V). Per-cell breakpoints 4.05 / 3.6 / 3.4 / 3.3 V map to 100 / 66 / 33 / 0 %, linear in between. It clamps to 0 below 3.3 V per cell and reports 100 above 4.05. A value exactly on a breakpoint falls through to 100, a minor bug. Pack constants: `MIN_VOLTAGE` 16.5 V, `SHUTDOWN_VOLTAGE` 15.5 V, `MAX_VOLTAGE` 20.25 V.
- Output: with no flags it prints one line, `Battery:\t<int pct>%\t<volts with 2 decimals>V`, for example `Battery:	85%	18.73V`. With `--percentage_only` it prints only the integer percent, for example `85`. `--service_mode` is the systemd `battery_monitor.service` loop: every 10 s it `wall`s a warning below 16.5 V and schedules `shutdown -h +1` below 15.5 V. It skips readings under 5 V, which it takes to mean "on wall power". The loop never re-reads the voltage after startup, so as written the service cannot warn about a battery that drains after boot.

## Flight pose controller options

### Option A: the stock forward command controllers, fed a fixed pose

Add `forward_position_controller`, `forward_kp_controller` and `forward_kd_controller` to our own launch (copy the monorepo's YAML, spawn them inactive) plus a small node that publishes the flight pose, kp and kd at about 50 Hz while armed.

For: no C++. The plugin is upstream code that Pupper has used before. A quiet topic holds the last pose, so a crashed publisher does not drop the legs, and no tilt or `/emergency_stop` logic can relax the legs mid-air.

Against: it takes three controllers, which have to be switched in one `SwitchController` call together with the deactivation of the leg controllers. At activation the hardware still holds kp = 0 and position = 0 from the neural controller's deactivate, so the first position message must land before the first nonzero kp. Otherwise the joints snap toward zero. Nothing moves the legs smoothly from the standing pose to the flight pose unless the publisher interpolates. Depends on the apt package being installed (unverified).

The TA decides: the flight pose angles; kp and kd (7.5 / 0.25 matches every course controller and stays under kp_max 10); whether `robot_api.LEG_CONTROLLERS` should track three names; and what the publisher does if the drone disarms.

### Option B: a small custom `flight_pose_controller` plugin (recommended)

A ros2_control controller of about 150 lines, built next to `neural_controller`. It claims `position`, `kp` and `kd` for the twelve joints and reads `position` state. On activation it records the current angles and interpolates to a `flight_pose` parameter over `transition_s`, then holds with `kp`/`kd` parameters until it is deactivated. It subscribes to nothing, so there is no topic that can go quiet and no tilt check. It can optionally log the tilt from the IMU without acting on it.

For: one name, which already matches `FLIGHT_POSE_CONTROLLER` in `robot_api.py`, so one switch and one state to check. The smooth transition is built in, and every value it writes is defined from the first cycle, with no kp = 0 gap. The behaviour is explicit and easy to review, and the pattern copies the NeuralController's own init phase, which is proven on this hardware.

Against: new C++ that has to be built on the Pi, and it needs a bench test (robot on a stand, controller active for 5+ minutes, motor temperatures watched) before flight. Someone has to own it.

The TA decides: the pose and gains as above; `transition_s`; whether the controller should react to `/emergency_stop` at all (for example go to damping only when disarmed, and ignore it when armed, matching our `emergency_stop()` in `robot_api.py`); and whether it belongs in `pupper_gait_deploy` or in our repo.

### Option C: a NeuralController instance that never leaves its init phase (not recommended)

Spawn one more NeuralController with `init_duration` set very large. During init it only runs the PD interpolation and skips both e-stops (see above).

For: no new code. It is just a parameter file entry.

Against: it is a hack that depends on an implementation detail. It interpolates over `init_duration`, so with a huge value the legs effectively freeze wherever they were at activation and never reach a chosen pose. To get a specific pose you would need a policy JSON with that `default_joint_pos` and a carefully chosen duration. It still has to load a policy file at configure time. A later course update could move the e-stop checks and break the assumption without anyone noticing.

## Ears

Since nothing in the course stack starts `ear_control`, the simplest guarantee is to keep it off: do not launch it, and have our preflight refuse to arm if a node named `dualshock_servo_controller` is running. Options if we want ears at other times:

1. Stop the node before arming and restart it after landing. When the process exits, gpiozero releases the pins and the PWM stops. Most analog hobby servos then go limp, which means "not driven" rather than "held". Whether ours do is unverified.
2. Write our own ear node (or patch a copy) with an `enabled` parameter or a `~/freeze` service. When frozen it ignores `/joy` and either holds the last pulse width or calls `servo.detach()` / sets `value = None` to stop the pulses. This keeps the ears in a known place but means maintaining a fork. Software PWM through lgpio can jitter slightly even while "holding".
3. Cut servo power with a switch or a GPIO-driven load switch. This is the strongest guarantee, but it needs hardware, and I do not know where the servos take power from.

The TA decides: whether "must not move" means "held still" (option 2, holding) or "not driven" (options 1, 3 or 2 with detach), and whether ears are wanted on the flight robot at all.

## Battery reading

For the hop preflight, run `python3 /home/pi/pupperv3-monorepo/robot/utils/check_batt_voltage.py` with no flags. Parse the volts with `(\d+(?:\.\d+)?)V`, as `server.py` does. Use volts rather than the percent, because the percent comes from a coarse 4-point table. Treat any of these as a failed check: a nonzero exit, a timeout, or output that does not match. Treat a reading under 5 V as "on wall power, not a flight battery". Pick a go/no-go threshold well above the script's 16.5 V warning level, since the legs and motors will be under load in flight. That number, and whether the sensor reads accurately enough to trust (the chip and its resolution are unverified), are for the TA to decide. Allow a generous timeout: importing Blinka on a Pi can take a noticeable fraction of a second (unmeasured), and `server.py` uses 2 s. Avoid running two copies at once, because the script only locks the I2C bus within its own process.
