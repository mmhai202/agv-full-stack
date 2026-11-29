# agv-simulation

AGV simulation with ROS 2 Humble, Gazebo, SLAM, A* planning and MPC tracking.

## Setup

Requires Linux and Miniforge/Miniconda with `conda` on `PATH`. Run from the workspace root:

```bash
./scripts/setup.sh
```

Dependencies are installed in `.conda/`, then the workspace is built.

## Build

To rebuild after code changes:

```bash
./scripts/build.sh
```

## Run

```bash
./scripts/run.sh                     # Localization + planning + MPC
./scripts/run.sh --mapping           # Create a map with manual control
./scripts/run.sh --localization-only # Localization with manual control
./scripts/run.sh --no-mpc            # Planning with manual control
./scripts/run.sh --teleop            # Keyboard control in a second terminal
```

In RViz, use **2D Goal Pose** to send a goal. A* plans the route, the local
planner avoids scan-detected obstacles, and MPC follows `/local_path`.
Use teleop with mapping, localization-only, or `--no-mpc`.

| Global A* route | Local obstacle avoidance |
| --- | --- |
| ![Global path in RViz](tests/global_planning.png) | ![Local replanning in RViz](tests/local_planning.png) |

Launch arguments can be appended, for example `./scripts/run.sh use_rviz:=false gui:=false`.
Map saving: [mapping guide](src/agv_slam/maps/README.md).

## Tests

```bash
source scripts/setup.sh
agv_activate_conda
agv_source_workspace
python3 -m pytest tests/test.py src
```

Checks script behavior, global/local A*, MPC limits and stopping, launch modes,
and the robot model.

## Cleanup

```bash
./scripts/clean_ws.sh             # Stop this workspace and remove build/install/log
./scripts/clean_ws.sh --stop-only # Stop the simulation and keep the build
```

Cleanup also removes Python caches and keeps `.conda/` and saved maps.
Run `./scripts/build.sh` before launching after a full cleanup.
System architecture: [architecture.md](architecture.md).
