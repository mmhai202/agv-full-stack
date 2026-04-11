# DEPENDENCIES

This file lists the external packages required to build and run the current AGV stack.

## Workspace Packages

- `agv_description`
- `agv_control`
- `agv_planning`
- `agv_slam`
- `agv_main`

## Base Requirement

The project assumes:

- Ubuntu 22.04
- ROS 2 Humble

Recommended base install:

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions
```

`ros-humble-desktop` already provides most common ROS 2 tools used here, such as:

- `rclpy`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `tf2_ros`
- `robot_state_publisher`
- `rviz2`
- `xacro`
- `launch`
- `launch_ros`
- `ros2launch`
- `lifecycle_msgs`

## Additional Runtime Packages

Install the extra ROS packages used by simulation, SLAM, localization, and map serving:

```bash
sudo apt-get update
sudo apt-get install -y \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-plugins \
  ros-humble-slam-toolbox \
  ros-humble-nav2-map-server \
  ros-humble-robot-state-publisher \
  ros-humble-xacro
```

## What Each Package Uses

Used by `agv_main` system launch:

- `gazebo_ros`
- `gazebo_plugins`
- `lifecycle_msgs`
- `nav2_map_server`
- `robot_state_publisher`
- `slam_toolbox`
- `rviz2`
- `xacro`
- `launch`
- `launch_ros`
- `ros2launch`

Used by `agv_control`:

- `rclpy`
- `geometry_msgs`
- `nav_msgs`
- `tf2_ros`

Used by `agv_planning`:

- `rclpy`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `tf2_ros`

## Build

```bash
./scripts/clean_workspace.sh
cd $HOME/agv-full-stack
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The generated `build/`, `install/`, and `log/` folders can be removed safely before a clean rebuild.

If the environment cannot write to `~/.ros/log`, export:

```bash
export ROS_LOG_DIR=/tmp/roslog
```

## Main Runs

Mapping:

```bash
ros2 launch agv_main system.launch.py mode:=mapping use_planning:=false use_mpc:=false
```

Localization + planning + MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

Localization + planning only:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
```

Localization only:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_planning:=false use_mpc:=false
```

## Mapping Artifacts

Localization uses these files:

- serialized pose graph: `$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph`
- saved occupancy map: `$HOME/agv-full-stack/src/agv_slam/maps/slam_map.yaml`

Save them while running mapping:

```bash
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$HOME/agv-full-stack/src/agv_slam/maps/slam_map'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph'}"
```

## Notes

- If the terminal cannot find `agv_main`, run `source $HOME/agv-full-stack/install/setup.bash` again after build.
- Use `ros2 run agv_control keyboard_teleop` only when `use_mpc:=false`.
- Gazebo publishes `/odom` and the odometry TF through the plugins embedded in `agv_description/urdf/robot.urdf.xacro`.
