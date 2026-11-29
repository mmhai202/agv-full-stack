# Maps

- `slam_map.yaml` + `slam_map.pgm`: occupancy map for global planning and RViz.
- `slam_posegraph.posegraph` + `slam_posegraph.data`: pose graph for localization.

The system launch loads these files from the installed `agv_slam` package.
To create a replacement map, run from the workspace root:

```bash
./scripts/run.sh --mapping
```

In another terminal:

```bash
./scripts/run.sh --teleop
```

After exploring, quit teleop and save both map formats in that terminal:

```bash
source scripts/setup.sh
agv_activate_conda
agv_source_workspace
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
  "{name: {data: '$PWD/src/agv_slam/maps/slam_map'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$PWD/src/agv_slam/maps/slam_posegraph'}"
./scripts/clean_ws.sh --stop-only
./scripts/build.sh
./scripts/run.sh
```

Custom map inputs:

```bash
./scripts/run.sh serialized_map_path:=/path/to/slam_posegraph saved_map_yaml:=/path/to/slam_map.yaml
```
