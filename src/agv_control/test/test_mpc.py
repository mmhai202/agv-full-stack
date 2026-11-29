"""MPC motion limits, angle interpolation and stop behavior."""

import math
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException

from agv_control import mpc_path_follower

from agv_control.mpc_path_follower import (
    MpcPathFollower, Pose2D, VehicleState, interpolate_angle,
    quaternion_from_yaw, wrap_to_pi, yaw_from_quaternion,
)


@pytest.mark.parametrize('yaw', [-math.pi, -1.0, 0.0, 2.4, math.pi])
def test_quaternion_yaw_round_trip(yaw):
    assert wrap_to_pi(yaw_from_quaternion(quaternion_from_yaw(yaw)) - yaw) == pytest.approx(0.0)


def test_interpolation_takes_short_turn_across_pi():
    result = interpolate_angle(math.radians(170), math.radians(-170), 0.5)
    assert abs(result) == pytest.approx(math.pi)


def test_vehicle_motion_uses_heading_and_wraps_yaw():
    follower = object.__new__(MpcPathFollower)
    follower.horizon_dt = 0.1
    state = VehicleState(1.0, 2.0, math.pi / 2, 0.0, 0.0)
    result = follower._propagate_state(state, 1.0, 0.0)
    assert (result.x, result.y, result.yaw) == pytest.approx((1.0, 2.1, math.pi / 2))
    result = follower._propagate_state(VehicleState(0.0, 0.0, math.pi, 0.0, 0.0), 0.0, 1.0)
    assert result.yaw == pytest.approx(-math.pi + 0.1)


def test_empty_path_stops_robot_and_clears_prediction():
    follower = object.__new__(MpcPathFollower)
    follower.tracking_active = True
    follower.last_command = (0.5, 0.1)
    follower.stop_sent = False
    follower.path_frame = 'map'
    follower.get_logger = Mock()
    follower.cmd_vel_pub = Mock()
    follower._publish_empty_prediction = Mock()
    follower._on_path(Path())
    assert not follower.tracking_active
    assert follower.path_points == [] and follower.path_distances == []
    command = follower.cmd_vel_pub.publish.call_args.args[0]
    assert command.linear.x == 0.0 and command.angular.z == 0.0
    follower._publish_empty_prediction.assert_called_once_with('map')
    follower._publish_stop_once()
    follower.cmd_vel_pub.publish.assert_called_once()


def test_mpc_moves_toward_goal_within_speed_and_acceleration_limits():
    follower = object.__new__(MpcPathFollower)
    settings = dict(
        horizon_dt=0.1, beam_width=8, max_linear_accel=0.8, max_angular_accel=2.5,
        min_linear_speed=0.0, max_linear_speed=1.0, max_angular_speed=1.5,
        lateral_error_weight=14.0, longitudinal_error_weight=4.0,
        heading_error_weight=5.0, terminal_position_weight=18.0,
        terminal_heading_weight=8.0, linear_smoothness_weight=1.2,
        angular_smoothness_weight=0.7, linear_effort_weight=0.15,
        angular_effort_weight=0.08,
    )
    for name, value in settings.items():
        setattr(follower, name, value)
    follower.linear_accel_levels = follower._build_accel_levels(5)
    follower.angular_accel_levels = follower._build_accel_levels(5)
    initial = VehicleState(0.0, 0.0, 0.0, 0.0, 0.0)
    goal = Pose2D(1.0, 0.0, 0.0)
    references = [Pose2D(0.1 * i, 0.0, 0.0) for i in range(1, 6)]
    candidate = follower._solve_mpc(initial, references, goal)
    linear, angular = candidate.first_command
    assert 0.0 < linear <= follower.max_linear_accel * follower.horizon_dt
    assert abs(angular) <= follower.max_angular_accel * follower.horizon_dt
    assert candidate.state.x > initial.x
    assert len(candidate.trajectory) == len(references) + 1
    previous_linear = previous_angular = 0.0
    for previous, current in zip(candidate.trajectory, candidate.trajectory[1:]):
        speed = math.hypot(current.x - previous.x, current.y - previous.y) / follower.horizon_dt
        turn = wrap_to_pi(current.yaw - previous.yaw) / follower.horizon_dt
        assert speed <= follower.max_linear_speed + 1e-9
        assert abs(turn) <= follower.max_angular_speed + 1e-9
        assert abs(speed - previous_linear) <= follower.max_linear_accel * follower.horizon_dt + 1e-9
        assert abs(turn - previous_angular) <= follower.max_angular_accel * follower.horizon_dt + 1e-9
        previous_linear, previous_angular = speed, turn


@pytest.mark.parametrize('shutdown_error', [KeyboardInterrupt, ExternalShutdownException])
def test_shutdown_does_not_publish_into_closed_context(monkeypatch, shutdown_error):
    node = Mock()
    monkeypatch.setattr(mpc_path_follower, 'MpcPathFollower', Mock(return_value=node))
    monkeypatch.setattr(mpc_path_follower.rclpy, 'init', Mock())
    monkeypatch.setattr(mpc_path_follower.rclpy, 'spin', Mock(side_effect=shutdown_error))
    monkeypatch.setattr(mpc_path_follower.rclpy, 'ok', Mock(return_value=False))
    shutdown = Mock()
    monkeypatch.setattr(mpc_path_follower.rclpy, 'try_shutdown', shutdown)
    mpc_path_follower.main()
    node._publish_cmd_vel.assert_not_called()
    node.destroy_node.assert_called_once()
    shutdown.assert_called_once()
