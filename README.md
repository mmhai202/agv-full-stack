# agv-full-stack

ROS 2 Humble workspace for an AGV simulation stack with SLAM, global planning, local replanning, and MPC tracking.

- `agv_description`: robot description assets (URDF/Xacro)
- `agv_control`: keyboard teleop and MPC path tracking
- `agv_planning`: global A* planning and local scan-based replanning
- `agv_slam`: SLAM assets (world, RViz config, slam_toolbox config)
- `agv_main`: main orchestration package

Current end-to-end pipeline:

- Gazebo simulation
- `slam_toolbox` mapping/localization
- A* global planning on `/planned_path`
- local A* obstacle bypass on `/local_path` with `/local_replan_path` debug output
- MPC tracking on `/cmd_vel`

## Build

From workspace root:

```bash
cd ~/agv-full-stack
./scripts/clean_workspace.sh
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Generated workspace folders such as `build/`, `install/`, and `log/` are disposable and are intentionally ignored by Git.

If your environment cannot write to `~/.ros/log`, export:

```bash
export ROS_LOG_DIR=/tmp/roslog
```

## Main Runs

Full localization + planning + MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

Localization + planning, without MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
```

Localization only, without planning or MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_planning:=false use_mpc:=false
```

Mapping only:

```bash
ros2 launch agv_main system.launch.py mode:=mapping use_planning:=false use_mpc:=false
```

Explicit localization inputs:

```bash
ros2 launch agv_main system.launch.py \
  mode:=localization \
  serialized_map_path:=$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph \
  saved_map_yaml:=$HOME/agv-full-stack/src/agv_slam/maps/slam_map.yaml
```

## How To Use

### 1. Create map

```bash
ros2 launch agv_main system.launch.py mode:=mapping use_planning:=false use_mpc:=false
```

In another terminal, drive manually:

```bash
source /opt/ros/humble/setup.bash
source $HOME/agv-full-stack/install/setup.bash
ros2 run agv_control keyboard_teleop
```

Save the map and pose graph:

```bash
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$HOME/agv-full-stack/src/agv_slam/maps/slam_map'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph'}"
```

### 2. Run localization + planning + tracking

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

In RViz:

- use `SetGoal` / `2D Goal Pose`
- click on the map to send a goal on `/goal_pose`
- A* publishes `/planned_path`
- local planning treats the current `/scan` as the local safety truth and replans a local A* bypass when a scanned obstacle blocks `/planned_path`
- MPC follows `/local_path` and drives the robot

![Demo](./images/local_planning.png)

### 3. Manual localization only

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
ros2 run agv_control keyboard_teleop
```

## Useful Debug Commands

```bash
ros2 topic list -t
ros2 topic echo /scan
ros2 topic echo /odom
ros2 topic echo /map
ros2 topic echo /saved_map --once
ros2 topic echo /planned_path --once
ros2 topic echo /local_path --once
ros2 topic echo /local_replan_path --once
ros2 topic echo /mpc_predicted_path --once
ros2 node list
ros2 node info /slam_toolbox
ros2 node info /astar_planner
ros2 node info /mpc_path_follower
ros2 lifecycle get /saved_map_server
```

## Notes

- The robot model uses `2` drive wheels and `1` rear caster.
- `base_footprint` is the controller base frame.
- `base_link` carries geometry and sensors.
- The lidar scan topic is `/scan`.
- Gazebo publishes `/odom`, odometry TF, and joint states through the robot plugins defined in the Xacro file.
- In localization mode, RViz shows both `/saved_map` and live `/map`.
- If `ros2 launch agv_main ...` reports `Package 'agv_main' not found`, source `install/setup.bash` in that terminal.

Saved map artifacts:

- `$HOME/agv-full-stack/src/agv_slam/maps/slam_map.yaml`
- `$HOME/agv-full-stack/src/agv_slam/maps/slam_map.pgm`
- `$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph.posegraph`
- `$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph.data`
