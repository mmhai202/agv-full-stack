"""Collision and coordinate regressions without starting a ROS graph."""

import math
from unittest.mock import Mock

import pytest
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException

from agv_planning import astar_planner, local_path_planner

from agv_planning.astar_planner import AStarPlanner, PlanningGrid, quaternion_from_yaw
from agv_planning.local_path_planner import LocalPathPlanner, MapGrid


def global_planner(width=7, height=7, obstacles=()):
    planner = object.__new__(AStarPlanner)
    planner.current_grid = PlanningGrid(
        width, height, width, height, 1, 1.0, 0.0, 0.0, 0.0, 'map',
        [(x, y) in obstacles for y in range(height) for x in range(width)],
    )
    return planner


def local_planner(width=7, height=7, obstacles=()):
    planner = object.__new__(LocalPathPlanner)
    blocked = [(x, y) in obstacles for y in range(height) for x in range(width)]
    planner.static_grid = MapGrid(width, height, 1.0, 0.0, 0.0, 0.0, 'map', blocked[:], blocked)
    return planner


def test_global_astar_passes_through_only_gap():
    wall = {(3, y) for y in range(7) if y != 5}
    planner = global_planner(obstacles=wall)
    path = planner._astar((1, 1), (5, 1))
    assert path[0] == (1, 1) and path[-1] == (5, 1)
    assert (3, 5) in path
    assert not wall.intersection(path)


def test_global_astar_reports_unreachable_goal():
    planner = global_planner(obstacles={(3, y) for y in range(7)})
    assert planner._astar((1, 1), (5, 1)) == []


def test_global_astar_cannot_cut_diagonal_corner():
    planner = global_planner(2, 2, {(1, 0), (0, 1)})
    assert planner._astar((0, 0), (1, 1)) == []


def test_global_astar_start_equals_goal():
    assert global_planner()._astar((1, 1), (1, 1)) == [(1, 1)]


def test_grid_coordinates_with_rotation_and_partial_edge_cells():
    grid = PlanningGrid(3, 2, 5, 3, 2, 0.2, 4.0, -3.0, math.pi / 2, 'map', [False] * 6)
    assert grid.cell_center_world((2, 1)) == pytest.approx((3.5, -2.1))
    for y in range(grid.height):
        for x in range(grid.width):
            assert grid.world_to_cell(*grid.cell_center_world((x, y))) == (x, y)
    assert grid.world_to_cell(4.1, -3.0) is None


@pytest.mark.parametrize('allow_unknown', [False, True])
def test_map_inflates_obstacles_and_respects_unknown_policy(allow_unknown):
    planner = global_planner(5, 5)
    planner.robot_radius = 1.0
    planner.safety_margin = 0.0
    planner.requested_planning_resolution = 1.0
    planner.occupied_threshold = 65
    planner.allow_unknown = allow_unknown
    planner.map_frame = 'map'
    msg = OccupancyGrid()
    msg.info.width = msg.info.height = 5
    msg.info.resolution = 1.0
    msg.info.origin.orientation = quaternion_from_yaw(0.0)
    msg.data = [0] * 25
    msg.data[12] = 100
    msg.data[0] = -1
    grid = planner._build_planning_grid(msg)
    for cell in ((2, 2), (1, 2), (3, 2), (2, 1), (2, 3)):
        assert grid.is_blocked(cell)
    assert not grid.is_blocked((3, 3))
    assert grid.is_blocked((0, 0)) is (not allow_unknown)


def test_local_astar_bypasses_dynamic_obstacle():
    planner = local_planner()
    obstacle = {(3, y) for y in range(1, 6)}
    path = planner._astar((0, 6, 0, 6), (1, 3), (5, 3), obstacle, set())
    assert path[0] == (1, 3) and path[-1] == (5, 3)
    assert not obstacle.intersection(path)
    assert (3, 0) in path or (3, 6) in path


def test_local_astar_respects_submap_bounds():
    planner = local_planner()
    obstacle = {(3, y) for y in range(7)}
    assert planner._astar((1, 5, 1, 5), (1, 3), (5, 3), obstacle, set()) == []


def test_local_astar_cannot_cut_dynamic_corner():
    planner = local_planner(2, 2)
    assert planner._astar((0, 1, 0, 1), (0, 0), (1, 1), {(1, 0), (0, 1)}, set()) == []


def test_local_free_override_only_clears_requested_cells():
    planner = local_planner(obstacles={(1, 1), (2, 1)})
    assert not planner._is_merged_blocked((1, 1), {(1, 1)}, {(1, 1)})
    assert planner._is_merged_blocked((2, 1), set(), {(1, 1)})
    assert planner._is_merged_blocked((-1, 1), set(), set())


@pytest.mark.parametrize(('module', 'node_class'), [
    (astar_planner, 'AStarPlanner'), (local_path_planner, 'LocalPathPlanner'),
])
@pytest.mark.parametrize('shutdown_error', [KeyboardInterrupt, ExternalShutdownException])
def test_planner_shutdown_cleans_up_once(monkeypatch, module, node_class, shutdown_error):
    node = Mock()
    monkeypatch.setattr(module, node_class, Mock(return_value=node))
    monkeypatch.setattr(module.rclpy, 'init', Mock())
    monkeypatch.setattr(module.rclpy, 'spin', Mock(side_effect=shutdown_error))
    shutdown = Mock()
    monkeypatch.setattr(module.rclpy, 'try_shutdown', shutdown)
    module.main()
    node.destroy_node.assert_called_once()
    shutdown.assert_called_once()
