# Architecture

ROS 2 Humble workspace with Gazebo Classic 11, slam_toolbox, A* planning and MPC tracking.
The system is launched through [system.launch.py](src/agv_main/launch/system.launch.py).

## Packages

| Package | Responsibility |
| --- | --- |
| [agv_main](src/agv_main/README.md) | Launch simulation, SLAM, map server, planners and controller. |
| [agv_description](src/agv_description/README.md) | Robot Xacro, differential drive, lidar and Gazebo plugins. |
| [agv_slam](src/agv_slam/README.md) | World, SLAM configuration, saved maps and RViz configuration. |
| [agv_planning](src/agv_planning/README.md) | Global A* route and local obstacle avoidance. |
| [agv_control](src/agv_control/README.md) | MPC path tracking and keyboard teleoperation. |

## Navigation flow

```mermaid
flowchart TD
    Gazebo -->|/scan| SLAM[slam_toolbox]
    SLAM -->|/map in mapping mode| Global[Global A*]
    Saved[Saved map server] -->|/saved_map in localization mode| Global
    RViz -->|/goal_pose| Global
    Global -->|/planned_path| Local[Local A*]
    Gazebo -->|/scan| Local
    Local -->|/local_path| MPC
    Gazebo -->|/odom| MPC
    MPC -->|/cmd_vel| Gazebo
```

Global A* inflates map obstacles using the robot radius and safety margin.
The local planner uses the same map and live lidar scans to bypass blocked sections
of the global route. MPC follows the resulting path with speed and acceleration limits.
An empty local path stops tracking.

RViz displays the global route, `/local_replan_path` for the bypass segment,
and `/mpc_predicted_path` for the controller prediction.

## Modes and frames

| Run option | Behavior |
| --- | --- |
| Default | Load the saved pose graph and occupancy map; run planning and MPC. |
| `--mapping` | Build a map with slam_toolbox; use keyboard teleop to explore. |
| `--localization-only` | Load the saved map without planning or MPC. |
| `--no-mpc` | Keep localization and planning; drive manually. |

The TF chain is `map → odom → base_footprint → base_link → sensors/wheels`.
slam_toolbox publishes `map → odom`; Gazebo publishes odometry TF and joint states;
robot_state_publisher supplies the robot transforms from the Xacro model.
Localization starts at the configured spawn pose (`x_pose`, `y_pose`, `yaw`).

Saved maps live in [agv_slam/maps](src/agv_slam/maps/README.md) and are installed
with the package. Keyboard teleop and MPC both publish `/cmd_vel`, so disable MPC
before driving manually.

## Workspace lifecycle

[setup.sh](scripts/setup.sh) installs dependencies into `.conda/` and builds the workspace.
[build.sh](scripts/build.sh) rebuilds it; [run.sh](scripts/run.sh) activates the environment,
loads the workspace and launches the selected mode.
[clean_ws.sh](scripts/clean_ws.sh) stops workspace processes before removing generated
files, preserving the environment and saved maps. `--stop-only` keeps the build too.

Dependencies are declared in `scripts/setup.sh`. Set `AGV_CONDA_PREFIX` to use another
dedicated environment, or `ROS_LOG_DIR` to override the default `log/ros` location.
Test commands are listed in the [README](README.md#tests).
