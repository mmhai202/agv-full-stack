# agv_main

This package owns the single system launch entrypoint.

Default launch:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

Mapping only:

```bash
ros2 launch agv_main system.launch.py mode:=mapping use_planning:=false use_mpc:=false
```

Localization only:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_planning:=false use_mpc:=false
```

Localization + planning, without MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
```

Full localization + planning + MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

What happens in localization mode:

- `slam_toolbox` loads `$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph`
- `saved_map_server` publishes `/saved_map` from `$HOME/agv-full-stack/src/agv_slam/maps/slam_map.yaml`
- RViz overlays `SavedMap` and the live `/map` topic for comparison
- `agv_planning` runs A* on `/saved_map` in localization mode and publishes `/planned_path`
- `agv_planning/local_path_planner` uses `/scan` as the local safety truth and reruns local A* on a submap when `/planned_path` or its safety corridor is blocked
- `agv_planning/local_path_planner` publishes the blue RViz debug path on `/local_replan_path`
- `agv_control/mpc_path_follower` consumes `/local_path` and drives the robot through `/cmd_vel`
- Gazebo continues to publish `/odom`, odometry TF, and joint states from the robot plugins
