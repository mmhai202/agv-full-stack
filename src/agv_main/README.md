# agv_main

This package owns the single system launch entrypoint.

Main launch:

```bash
ros2 launch agv_main system.launch.py
```

Mapping:

```bash
ros2 launch agv_main system.launch.py mode:=mapping use_mpc:=false
```

Localization:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

Localization without planner:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_planning:=false
```

Localization without MPC:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
```

What happens in localization mode:

- `slam_toolbox` loads `$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph`
- `saved_map_server` publishes `/saved_map` from `$HOME/agv-full-stack/src/agv_slam/maps/slam_map.yaml`
- RViz overlays `SavedMap` and the live `/map` topic for comparison
- `agv_planning` runs A* on `/saved_map` in localization mode and publishes `/planned_path`
- `agv_control/mpc_path_follower` consumes `/planned_path` and drives the robot through `/cmd_vel`
