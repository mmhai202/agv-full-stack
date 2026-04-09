# agv_planning

`agv_planning` provides an A* planner for the AGV.

What it does:

- subscribes to an `OccupancyGrid` map topic such as `/saved_map` or `/map`
- reads map width, height, origin, and resolution directly from the map metadata
- chooses a planning grid automatically from the map resolution and the configured robot size
- inflates occupied cells using the robot radius and safety margin
- reads goals from `/goal_pose`
- resolves the start pose from TF `map -> base_footprint`
- publishes the planned path on `/planned_path`

Typical usage:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
```

Then use RViz `SetGoal` / `2D Goal Pose` to publish a goal on `/goal_pose`.

Run standalone:

```bash
ros2 run agv_planning astar_planner --ros-args -p map_topic:=/saved_map
```
