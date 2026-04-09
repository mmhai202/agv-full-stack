# agv_slam/maps

Store SLAM map artifacts here.

Current project files:

- `slam_map.yaml` + `slam_map.pgm`: saved occupancy map used for visualization and future planning
- `slam_posegraph.posegraph` + `slam_posegraph.data`: serialized `slam_toolbox` pose graph used by localization mode

Launch usage:

```bash
ros2 launch agv_main system.launch.py mode:=localization
```

The launch file defaults to:

- serialized pose graph base path: `$HOME/agv-full-stack/src/agv_slam/maps/slam_posegraph`
- occupancy map yaml: `$HOME/agv-full-stack/src/agv_slam/maps/slam_map.yaml`
