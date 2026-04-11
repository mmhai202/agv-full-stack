# agv_control

`agv_control` contains the operator control and path-tracking nodes used by the AGV stack:

- `keyboard_teleop`
- `mpc_path_follower`

Gazebo publishes the simulated wheel odometry, TF, and joint states through the plugins declared in `agv_description/urdf/robot.urdf.xacro`, so this package no longer carries a custom differential-drive controller.

System orchestration is owned by `agv_main`.

## Keyboard Teleop

Run in a second terminal while the system is running:

```bash
source /opt/ros/humble/setup.bash
source $HOME/agv-full-stack/install/setup.bash
ros2 run agv_control keyboard_teleop
```

Use teleop only when MPC is disabled, otherwise both nodes will try to publish `/cmd_vel`.

Controls:

- Hold Arrow Up/Down: accelerate forward/reverse toward `max_linear`
- Hold Arrow Left/Right: accelerate turn toward `max_angular`
- Release keys: auto-brake to zero
- Space or `s`: stop
- `q`: quit teleop

## MPC Path Follower

`mpc_path_follower` publishes `/cmd_vel` from a path and the current robot state.

- In the full system launch, `agv_main` configures it to follow `/local_path`.
- When run standalone, its default input path topic is `/planned_path`.
- It uses the robot pose from TF and current body velocity from `/odom`.
- It optimizes a short prediction horizon with costs for trajectory tracking, heading alignment, smoothness, and control effort.
- It publishes its predicted horizon on `/mpc_predicted_path`.

Run with the full system:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

Run standalone:

```bash
source /opt/ros/humble/setup.bash
source $HOME/agv-full-stack/install/setup.bash
ros2 run agv_control mpc_path_follower --ros-args -p path_topic:=/local_path
```

Important: avoid running keyboard teleop and MPC at the same time, because both can publish to `/cmd_vel`.
