# agv_planning

`agv_planning` provides the global and local path planning nodes for the AGV.

Responsibilities:

- subscribes to an `OccupancyGrid` map topic such as `/saved_map` or `/map`
- reads map width, height, origin, and resolution directly from the map metadata
- chooses a planning grid automatically from the map resolution and the configured robot size
- inflates occupied cells using the robot radius and safety margin
- reads goals from `/goal_pose`
- resolves the start pose from TF `map -> base_footprint`
- publishes the planned path on `/planned_path`
- treats current `/scan` obstacles as the local safety source, even when they overlap the static map
- detects one or more blocked regions along the upcoming path corridor
- replans a local A* bypass on a submap covering those blocked regions and publishes it through `/local_path`
- publishes the current local replanning segment on `/local_replan_path` for RViz

Typical launch profile:

```bash
ros2 launch agv_main system.launch.py mode:=localization use_mpc:=false
```

Then use RViz `SetGoal` / `2D Goal Pose` to publish a goal on `/goal_pose`.

Standalone examples:

```bash
ros2 run agv_planning astar_planner --ros-args -p map_topic:=/saved_map
ros2 run agv_planning local_path_planner --ros-args -p map_topic:=/saved_map
```
