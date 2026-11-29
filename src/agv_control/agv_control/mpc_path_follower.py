import bisect
import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass
class VehicleState:
    x: float
    y: float
    yaw: float
    linear: float
    angular: float


@dataclass
class BeamCandidate:
    total_cost: float
    state: VehicleState
    first_command: Optional[Tuple[float, float]]
    last_command: Tuple[float, float]
    trajectory: List[Pose2D]


def clamp(value: float, min_value: float, max_value: float) -> float:
    return max(min_value, min(value, max_value))


def wrap_to_pi(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def yaw_from_quaternion(quaternion: Quaternion) -> float:
    siny_cosp = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy_cosp = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    quaternion = Quaternion()
    quaternion.z = math.sin(yaw * 0.5)
    quaternion.w = math.cos(yaw * 0.5)
    return quaternion


def interpolate_angle(start: float, end: float, ratio: float) -> float:
    return wrap_to_pi(start + wrap_to_pi(end - start) * ratio)


class MpcPathFollower(Node):
    def __init__(self) -> None:
        super().__init__('mpc_path_follower')

        self.declare_parameter('path_topic', '/planned_path')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('predicted_path_topic', '/mpc_predicted_path')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('horizon_steps', 10)
        self.declare_parameter('horizon_dt', 0.1)
        self.declare_parameter('beam_width', 18)
        self.declare_parameter('reference_speed', 1.00)
        self.declare_parameter('minimum_reference_speed', 0.08)
        self.declare_parameter('goal_slowdown_distance', 0.80)
        self.declare_parameter('goal_tolerance', 0.12)
        self.declare_parameter('goal_heading_tolerance', 0.25)
        self.declare_parameter('path_sampling_resolution', 0.08)
        self.declare_parameter('min_linear_speed', 0.0)
        self.declare_parameter('max_linear_speed', 1.00)
        self.declare_parameter('max_angular_speed', 1.50)
        self.declare_parameter('max_linear_accel', 0.80)
        self.declare_parameter('max_angular_accel', 2.50)
        self.declare_parameter('linear_accel_samples', 5)
        self.declare_parameter('angular_accel_samples', 5)
        self.declare_parameter('lateral_error_weight', 14.0)
        self.declare_parameter('longitudinal_error_weight', 4.0)
        self.declare_parameter('heading_error_weight', 5.0)
        self.declare_parameter('terminal_position_weight', 18.0)
        self.declare_parameter('terminal_heading_weight', 8.0)
        self.declare_parameter('linear_smoothness_weight', 1.2)
        self.declare_parameter('angular_smoothness_weight', 0.7)
        self.declare_parameter('linear_effort_weight', 0.15)
        self.declare_parameter('angular_effort_weight', 0.08)

        self.path_topic = self.get_parameter('path_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.predicted_path_topic = self.get_parameter('predicted_path_topic').value
        self.robot_frame = self.get_parameter('robot_frame').value

        self.control_rate = float(self.get_parameter('control_rate').value)
        self.horizon_steps = int(self.get_parameter('horizon_steps').value)
        self.horizon_dt = float(self.get_parameter('horizon_dt').value)
        self.beam_width = int(self.get_parameter('beam_width').value)
        self.reference_speed = float(self.get_parameter('reference_speed').value)
        self.minimum_reference_speed = float(self.get_parameter('minimum_reference_speed').value)
        self.goal_slowdown_distance = float(self.get_parameter('goal_slowdown_distance').value)
        self.goal_tolerance = float(self.get_parameter('goal_tolerance').value)
        self.goal_heading_tolerance = float(self.get_parameter('goal_heading_tolerance').value)
        self.path_sampling_resolution = float(self.get_parameter('path_sampling_resolution').value)
        self.min_linear_speed = float(self.get_parameter('min_linear_speed').value)
        self.max_linear_speed = float(self.get_parameter('max_linear_speed').value)
        self.max_angular_speed = float(self.get_parameter('max_angular_speed').value)
        self.max_linear_accel = float(self.get_parameter('max_linear_accel').value)
        self.max_angular_accel = float(self.get_parameter('max_angular_accel').value)
        self.linear_accel_samples = max(3, int(self.get_parameter('linear_accel_samples').value))
        self.angular_accel_samples = max(3, int(self.get_parameter('angular_accel_samples').value))

        self.lateral_error_weight = float(self.get_parameter('lateral_error_weight').value)
        self.longitudinal_error_weight = float(self.get_parameter('longitudinal_error_weight').value)
        self.heading_error_weight = float(self.get_parameter('heading_error_weight').value)
        self.terminal_position_weight = float(self.get_parameter('terminal_position_weight').value)
        self.terminal_heading_weight = float(self.get_parameter('terminal_heading_weight').value)
        self.linear_smoothness_weight = float(self.get_parameter('linear_smoothness_weight').value)
        self.angular_smoothness_weight = float(self.get_parameter('angular_smoothness_weight').value)
        self.linear_effort_weight = float(self.get_parameter('linear_effort_weight').value)
        self.angular_effort_weight = float(self.get_parameter('angular_effort_weight').value)

        self.linear_accel_levels = self._build_accel_levels(self.linear_accel_samples)
        self.angular_accel_levels = self._build_accel_levels(self.angular_accel_samples)

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.predicted_path_pub = self.create_publisher(Path, self.predicted_path_topic, 10)
        self.create_subscription(Path, self.path_topic, self._on_path, 10)
        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.path_points: List[Pose2D] = []
        self.path_distances: List[float] = []
        self.path_frame = 'map'
        self.tracking_active = False
        self.stop_sent = False
        self.last_command = (0.0, 0.0)
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.has_odom = False

        self.create_timer(1.0 / self.control_rate, self._on_timer)
        self.get_logger().info(
            f'MPC follower ready. Listening on {self.path_topic} and publishing {self.cmd_vel_topic}.'
        )

    def _build_accel_levels(self, sample_count: int) -> List[float]:
        if sample_count <= 1:
            return [0.0]
        midpoint = (sample_count - 1) * 0.5
        return [(index - midpoint) / midpoint for index in range(sample_count)]

    def _on_path(self, msg: Path) -> None:
        if not msg.poses:
            was_tracking = self.tracking_active or self.last_command != (0.0, 0.0)
            if self.tracking_active:
                self.get_logger().info('Received an empty path. MPC follower is stopping.')
            self.path_points = []
            self.path_distances = []
            self.tracking_active = False
            if was_tracking:
                self._publish_stop_once()
            self._publish_empty_prediction(msg.header.frame_id or self.path_frame)
            return

        self.path_frame = msg.header.frame_id or 'map'
        raw_path_points = [
            Pose2D(
                x=float(pose.pose.position.x),
                y=float(pose.pose.position.y),
                yaw=yaw_from_quaternion(pose.pose.orientation),
            )
            for pose in msg.poses
        ]
        self.path_points = self._resample_path(raw_path_points)
        self.path_distances = [0.0]
        for index in range(1, len(self.path_points)):
            previous_pose = self.path_points[index - 1]
            current_pose = self.path_points[index]
            segment_length = math.hypot(
                current_pose.x - previous_pose.x,
                current_pose.y - previous_pose.y,
            )
            self.path_distances.append(self.path_distances[-1] + segment_length)

        self.tracking_active = True
        self.stop_sent = False
        self.get_logger().info(
            f'Received path with {len(raw_path_points)} poses, resampled to '
            f'{len(self.path_points)} poses in frame {self.path_frame}.'
        )

    def _on_odom(self, msg: Odometry) -> None:
        self.current_linear = float(msg.twist.twist.linear.x)
        self.current_angular = float(msg.twist.twist.angular.z)
        self.has_odom = True

    def _on_timer(self) -> None:
        if not self.tracking_active or not self.path_points:
            return

        current_pose = self._lookup_robot_pose(self.path_frame)
        if current_pose is None:
            return

        current_state = VehicleState(
            x=current_pose.x,
            y=current_pose.y,
            yaw=current_pose.yaw,
            linear=self.current_linear if self.has_odom else self.last_command[0],
            angular=self.current_angular if self.has_odom else self.last_command[1],
        )

        goal_pose = self.path_points[-1]
        if self._goal_reached(current_state, goal_pose):
            self.tracking_active = False
            self.last_command = (0.0, 0.0)
            self._publish_stop_once()
            self._publish_empty_prediction(self.path_frame)
            self.get_logger().info('Goal reached. MPC follower stopped at the end of the path.')
            return

        nearest_index = self._nearest_path_index(current_state.x, current_state.y)
        reference_trajectory = self._build_reference_trajectory(current_state, nearest_index)
        candidate = self._solve_mpc(current_state, reference_trajectory, goal_pose)
        if candidate is None or candidate.first_command is None:
            self.get_logger().warning('MPC did not produce a valid command. Sending stop once.')
            self._publish_stop_once()
            self._publish_empty_prediction(self.path_frame)
            return

        linear_cmd, angular_cmd = candidate.first_command
        self.last_command = (linear_cmd, angular_cmd)
        self.stop_sent = False
        self._publish_cmd_vel(linear_cmd, angular_cmd)
        self._publish_prediction(candidate.trajectory)

    def _lookup_robot_pose(self, target_frame: str) -> Optional[Pose2D]:
        try:
            transform = self.tf_buffer.lookup_transform(target_frame, self.robot_frame, Time())
        except TransformException as exc:
            self.get_logger().debug(f'Robot transform lookup failed: {exc}')
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return Pose2D(
            x=float(translation.x),
            y=float(translation.y),
            yaw=yaw_from_quaternion(rotation),
        )

    def _goal_reached(self, state: VehicleState, goal_pose: Pose2D) -> bool:
        position_error = math.hypot(goal_pose.x - state.x, goal_pose.y - state.y)
        heading_error = abs(wrap_to_pi(goal_pose.yaw - state.yaw))
        return (
            position_error <= self.goal_tolerance
            and heading_error <= self.goal_heading_tolerance
        )

    def _nearest_path_index(self, x: float, y: float) -> int:
        best_index = 0
        best_distance_sq = float('inf')
        for index, pose in enumerate(self.path_points):
            distance_sq = (pose.x - x) ** 2 + (pose.y - y) ** 2
            if distance_sq < best_distance_sq:
                best_distance_sq = distance_sq
                best_index = index
        return best_index

    def _build_reference_trajectory(
        self,
        state: VehicleState,
        nearest_index: int,
    ) -> List[Pose2D]:
        if len(self.path_points) == 1:
            return [self.path_points[0] for _ in range(self.horizon_steps)]

        progress = self.path_distances[nearest_index]
        goal_pose = self.path_points[-1]
        distance_to_goal = math.hypot(goal_pose.x - state.x, goal_pose.y - state.y)

        target_speed = min(self.reference_speed, self.max_linear_speed)
        if distance_to_goal < self.goal_slowdown_distance:
            slowdown_ratio = max(distance_to_goal / max(self.goal_slowdown_distance, 1e-6), 0.25)
            target_speed *= slowdown_ratio
        if distance_to_goal > self.goal_tolerance:
            target_speed = max(target_speed, self.minimum_reference_speed)

        # Keep reference spacing tied to target speed (ds = v_ref * dt).
        step_distance = max(target_speed * self.horizon_dt, 1e-3)
        references: List[Pose2D] = []
        final_progress = self.path_distances[-1]
        for step in range(1, self.horizon_steps + 1):
            sample_progress = min(progress + step * step_distance, final_progress)
            references.append(self._interpolate_path_pose(sample_progress))
        return references

    def _resample_path(self, path_points: Sequence[Pose2D]) -> List[Pose2D]:
        if len(path_points) <= 1 or self.path_sampling_resolution <= 0.0:
            return list(path_points)

        distances = [0.0]
        for index in range(1, len(path_points)):
            previous_pose = path_points[index - 1]
            current_pose = path_points[index]
            distances.append(
                distances[-1]
                + math.hypot(current_pose.x - previous_pose.x, current_pose.y - previous_pose.y)
            )

        total_length = distances[-1]
        if total_length <= self.path_sampling_resolution:
            return list(path_points)

        resampled_points = [path_points[0]]
        sample_distance = self.path_sampling_resolution
        while sample_distance < total_length:
            resampled_points.append(self._interpolate_pose_along_path(path_points, distances, sample_distance))
            sample_distance += self.path_sampling_resolution

        if total_length - distances[0] > 1e-6:
            resampled_points.append(path_points[-1])
        return resampled_points

    def _interpolate_pose_along_path(
        self,
        path_points: Sequence[Pose2D],
        distances: Sequence[float],
        progress: float,
    ) -> Pose2D:
        if progress <= 0.0:
            return path_points[0]
        if progress >= distances[-1]:
            return path_points[-1]

        upper_index = bisect.bisect_left(distances, progress)
        lower_index = max(0, upper_index - 1)
        lower_distance = distances[lower_index]
        upper_distance = distances[upper_index]
        if upper_distance <= lower_distance:
            return path_points[upper_index]

        ratio = (progress - lower_distance) / (upper_distance - lower_distance)
        lower_pose = path_points[lower_index]
        upper_pose = path_points[upper_index]
        return Pose2D(
            x=lower_pose.x + (upper_pose.x - lower_pose.x) * ratio,
            y=lower_pose.y + (upper_pose.y - lower_pose.y) * ratio,
            yaw=interpolate_angle(lower_pose.yaw, upper_pose.yaw, ratio),
        )

    def _interpolate_path_pose(self, progress: float) -> Pose2D:
        if progress <= 0.0 or len(self.path_points) == 1:
            return self.path_points[0]

        if progress >= self.path_distances[-1]:
            return self.path_points[-1]

        upper_index = bisect.bisect_left(self.path_distances, progress)
        lower_index = max(0, upper_index - 1)
        lower_progress = self.path_distances[lower_index]
        upper_progress = self.path_distances[upper_index]
        if upper_progress <= lower_progress:
            return self.path_points[upper_index]

        ratio = (progress - lower_progress) / (upper_progress - lower_progress)
        lower_pose = self.path_points[lower_index]
        upper_pose = self.path_points[upper_index]
        return Pose2D(
            x=lower_pose.x + (upper_pose.x - lower_pose.x) * ratio,
            y=lower_pose.y + (upper_pose.y - lower_pose.y) * ratio,
            yaw=interpolate_angle(lower_pose.yaw, upper_pose.yaw, ratio),
        )

    def _solve_mpc(
        self,
        initial_state: VehicleState,
        references: Sequence[Pose2D],
        goal_pose: Pose2D,
    ) -> Optional[BeamCandidate]:
        beam = [
            BeamCandidate(
                total_cost=0.0,
                state=initial_state,
                first_command=None,
                last_command=(initial_state.linear, initial_state.angular),
                trajectory=[Pose2D(initial_state.x, initial_state.y, initial_state.yaw)],
            )
        ]

        for step_index, reference_pose in enumerate(references):
            expanded: List[BeamCandidate] = []
            for candidate in beam:
                previous_linear, previous_angular = candidate.last_command
                for linear_scale in self.linear_accel_levels:
                    next_linear = clamp(
                        previous_linear + linear_scale * self.max_linear_accel * self.horizon_dt,
                        self.min_linear_speed,
                        self.max_linear_speed,
                    )
                    for angular_scale in self.angular_accel_levels:
                        next_angular = clamp(
                            previous_angular + angular_scale * self.max_angular_accel * self.horizon_dt,
                            -self.max_angular_speed,
                            self.max_angular_speed,
                        )
                        next_state = self._propagate_state(candidate.state, next_linear, next_angular)
                        stage_cost = self._stage_cost(
                            previous_command=candidate.last_command,
                            command=(next_linear, next_angular),
                            predicted_state=next_state,
                            reference_pose=reference_pose,
                            goal_pose=goal_pose,
                            step_index=step_index,
                            last_step_index=len(references) - 1,
                        )
                        expanded.append(
                            BeamCandidate(
                                total_cost=candidate.total_cost + stage_cost,
                                state=next_state,
                                first_command=candidate.first_command or (next_linear, next_angular),
                                last_command=(next_linear, next_angular),
                                trajectory=candidate.trajectory
                                + [Pose2D(next_state.x, next_state.y, next_state.yaw)],
                            )
                        )

            if not expanded:
                return None
            expanded.sort(key=lambda item: item.total_cost)
            beam = expanded[: self.beam_width]

        return beam[0] if beam else None

    def _propagate_state(
        self,
        state: VehicleState,
        linear_cmd: float,
        angular_cmd: float,
    ) -> VehicleState:
        heading = state.yaw + angular_cmd * self.horizon_dt * 0.5
        next_x = state.x + linear_cmd * math.cos(heading) * self.horizon_dt
        next_y = state.y + linear_cmd * math.sin(heading) * self.horizon_dt
        next_yaw = wrap_to_pi(state.yaw + angular_cmd * self.horizon_dt)
        return VehicleState(
            x=next_x,
            y=next_y,
            yaw=next_yaw,
            linear=linear_cmd,
            angular=angular_cmd,
        )

    def _stage_cost(
        self,
        previous_command: Tuple[float, float],
        command: Tuple[float, float],
        predicted_state: VehicleState,
        reference_pose: Pose2D,
        goal_pose: Pose2D,
        step_index: int,
        last_step_index: int,
    ) -> float:
        dx = predicted_state.x - reference_pose.x
        dy = predicted_state.y - reference_pose.y
        cos_yaw = math.cos(reference_pose.yaw)
        sin_yaw = math.sin(reference_pose.yaw)
        longitudinal_error = cos_yaw * dx + sin_yaw * dy
        lateral_error = -sin_yaw * dx + cos_yaw * dy
        heading_error = wrap_to_pi(predicted_state.yaw - reference_pose.yaw)

        linear_cmd, angular_cmd = command
        previous_linear, previous_angular = previous_command

        cost = 0.0
        cost += self.lateral_error_weight * (lateral_error ** 2)
        cost += self.longitudinal_error_weight * (longitudinal_error ** 2)
        cost += self.heading_error_weight * (heading_error ** 2)
        cost += self.linear_smoothness_weight * ((linear_cmd - previous_linear) ** 2)
        cost += self.angular_smoothness_weight * ((angular_cmd - previous_angular) ** 2)
        cost += self.linear_effort_weight * (linear_cmd ** 2)
        cost += self.angular_effort_weight * (angular_cmd ** 2)

        if step_index == last_step_index:
            goal_dx = predicted_state.x - goal_pose.x
            goal_dy = predicted_state.y - goal_pose.y
            goal_heading_error = wrap_to_pi(predicted_state.yaw - goal_pose.yaw)
            cost += self.terminal_position_weight * (goal_dx ** 2 + goal_dy ** 2)
            cost += self.terminal_heading_weight * (goal_heading_error ** 2)

        return cost

    def _publish_cmd_vel(self, linear: float, angular: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_vel_pub.publish(msg)

    def _publish_stop_once(self) -> None:
        if self.stop_sent:
            return
        self._publish_cmd_vel(0.0, 0.0)
        self.stop_sent = True

    def _publish_prediction(self, trajectory: Sequence[Pose2D]) -> None:
        msg = Path()
        msg.header.frame_id = self.path_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for pose in trajectory:
            pose_msg = self._pose_stamped_from_pose(pose, msg.header.frame_id)
            pose_msg.header.stamp = msg.header.stamp
            msg.poses.append(pose_msg)
        self.predicted_path_pub.publish(msg)

    def _publish_empty_prediction(self, frame_id: str) -> None:
        msg = Path()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        self.predicted_path_pub.publish(msg)

    def _pose_stamped_from_pose(self, pose: Pose2D, frame_id: str) -> PoseStamped:
        pose_msg = PoseStamped()
        pose_msg.header.frame_id = frame_id
        pose_msg.pose.position.x = pose.x
        pose_msg.pose.position.y = pose.y
        pose_msg.pose.orientation = quaternion_from_yaw(pose.yaw)
        return pose_msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MpcPathFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node._publish_cmd_vel(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
