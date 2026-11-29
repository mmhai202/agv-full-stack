"""Local path replanner that bypasses scan-detected obstacles around a global plan."""

import bisect
import heapq
import math
from dataclasses import dataclass
from itertools import count
from typing import Dict, List, Optional, Sequence, Set, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


GridCell = Tuple[int, int]
Bounds = Tuple[int, int, int, int]


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


@dataclass
class MapGrid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    map_frame: str
    occupied: List[bool]
    blocked: List[bool]

    def in_bounds(self, cell: GridCell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def index(self, cell: GridCell) -> int:
        return cell[1] * self.width + cell[0]

    def is_occupied(self, cell: GridCell) -> bool:
        return self.in_bounds(cell) and self.occupied[self.index(cell)]

    def is_blocked(self, cell: GridCell) -> bool:
        return not self.in_bounds(cell) or self.blocked[self.index(cell)]

    def world_to_cell(self, x: float, y: float) -> Optional[GridCell]:
        local_x, local_y = rotate_2d(x - self.origin_x, y - self.origin_y, -self.origin_yaw)
        cell_x = int(math.floor(local_x / self.resolution))
        cell_y = int(math.floor(local_y / self.resolution))
        cell = (cell_x, cell_y)
        return cell if self.in_bounds(cell) else None

    def cell_center_world(self, cell: GridCell) -> Tuple[float, float]:
        local_x = (cell[0] + 0.5) * self.resolution
        local_y = (cell[1] + 0.5) * self.resolution
        rotated_x, rotated_y = rotate_2d(local_x, local_y, self.origin_yaw)
        return self.origin_x + rotated_x, self.origin_y + rotated_y


@dataclass
class BlockedRegion:
    start_progress: float
    end_progress: float
    min_clearance: float
    sample_poses: List[Pose2D]


def rotate_2d(x: float, y: float, yaw: float) -> Tuple[float, float]:
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        cos_yaw * x - sin_yaw * y,
        sin_yaw * x + cos_yaw * y,
    )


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


class LocalPathPlanner(Node):
    def __init__(self) -> None:
        super().__init__('local_path_planner')

        self.declare_parameter('map_topic', '/saved_map')
        self.declare_parameter('global_path_topic', '/planned_path')
        self.declare_parameter('local_path_topic', '/local_path')
        self.declare_parameter('local_replan_topic', '/local_replan_path')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('planning_rate', 12.0)
        self.declare_parameter('path_sampling_resolution', 0.08)
        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('allow_unknown', False)
        self.declare_parameter('robot_radius', 0.30)
        self.declare_parameter('safety_margin', 0.05)
        self.declare_parameter('dynamic_obstacle_inflation', 0.35)
        self.declare_parameter('dynamic_obstacle_range', 4.0)
        self.declare_parameter('blocking_lookahead_distance', 2.50)
        self.declare_parameter('blocking_sample_step', 0.10)
        self.declare_parameter('local_submap_margin', 1.00)
        self.declare_parameter('rejoin_search_distance', 4.00)
        self.declare_parameter('rejoin_min_offset', 0.70)
        self.declare_parameter('rejoin_step', 0.20)
        self.declare_parameter('rejoin_clearance_distance', 0.40)
        self.declare_parameter('active_plan_refresh_distance', 0.60)
        self.declare_parameter('clear_start_radius', 0.20)
        self.declare_parameter('block_confirm_frames', 2)
        self.declare_parameter('clear_confirm_frames', 3)
        self.declare_parameter('active_replan_block_confirm_frames', 2)

        self.map_topic = self.get_parameter('map_topic').value
        self.global_path_topic = self.get_parameter('global_path_topic').value
        self.local_path_topic = self.get_parameter('local_path_topic').value
        self.local_replan_topic = self.get_parameter('local_replan_topic').value
        self.scan_topic = self.get_parameter('scan_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value

        self.planning_rate = float(self.get_parameter('planning_rate').value)
        self.path_sampling_resolution = float(self.get_parameter('path_sampling_resolution').value)
        self.occupied_threshold = int(self.get_parameter('occupied_threshold').value)
        self.allow_unknown = bool(self.get_parameter('allow_unknown').value)
        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        self.dynamic_obstacle_inflation = float(self.get_parameter('dynamic_obstacle_inflation').value)
        self.dynamic_obstacle_range = float(self.get_parameter('dynamic_obstacle_range').value)
        self.blocking_lookahead_distance = float(self.get_parameter('blocking_lookahead_distance').value)
        self.blocking_sample_step = float(self.get_parameter('blocking_sample_step').value)
        self.local_submap_margin = float(self.get_parameter('local_submap_margin').value)
        self.rejoin_search_distance = float(self.get_parameter('rejoin_search_distance').value)
        self.rejoin_min_offset = float(self.get_parameter('rejoin_min_offset').value)
        self.rejoin_step = float(self.get_parameter('rejoin_step').value)
        self.rejoin_clearance_distance = float(self.get_parameter('rejoin_clearance_distance').value)
        self.active_plan_refresh_distance = float(self.get_parameter('active_plan_refresh_distance').value)
        self.clear_start_radius = float(self.get_parameter('clear_start_radius').value)
        self.block_confirm_frames = max(1, int(self.get_parameter('block_confirm_frames').value))
        self.clear_confirm_frames = max(1, int(self.get_parameter('clear_confirm_frames').value))
        self.active_replan_block_confirm_frames = max(
            1,
            int(self.get_parameter('active_replan_block_confirm_frames').value),
        )

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.local_path_pub = self.create_publisher(Path, self.local_path_topic, 10)
        self.local_replan_pub = self.create_publisher(Path, self.local_replan_topic, 10)
        self.create_subscription(OccupancyGrid, self.map_topic, self._on_map, map_qos)
        self.create_subscription(Path, self.global_path_topic, self._on_global_path, 10)
        self.create_subscription(LaserScan, self.scan_topic, self._on_scan, 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.static_grid: Optional[MapGrid] = None
        self.global_path_points: List[Pose2D] = []
        self.global_path_distances: List[float] = []
        self.path_frame = self.map_frame
        self.latest_scan: Optional[LaserScan] = None

        self.active_local_path: List[Pose2D] = []
        self.active_local_distances: List[float] = []
        self.active_replan_path: List[Pose2D] = []
        self.active_replan_distances: List[float] = []
        self.local_avoidance_committed = False
        self.replan_failure_reported = False
        self.blocked_counter = 0
        self.clear_counter = 0
        self.active_replan_blocked_counter = 0

        self.create_timer(1.0 / self.planning_rate, self._on_timer)
        self.get_logger().info(
            f'Local planner ready. Reading {self.map_topic}, {self.global_path_topic}, and {self.scan_topic}; '
            f'publishing {self.local_path_topic} with debug path {self.local_replan_topic}.'
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.static_grid = self._build_static_grid(msg)

    def _on_global_path(self, msg: Path) -> None:
        self.path_frame = msg.header.frame_id or self.map_frame
        if not msg.poses:
            self.global_path_points = []
            self.global_path_distances = []
            self._clear_active_replan()
            self._publish_path(self.local_path_pub, [])
            self._publish_path(self.local_replan_pub, [])
            return

        raw_path_points = [
            Pose2D(
                x=float(pose.pose.position.x),
                y=float(pose.pose.position.y),
                yaw=yaw_from_quaternion(pose.pose.orientation),
            )
            for pose in msg.poses
        ]
        self.global_path_points = self._resample_path(raw_path_points)
        self.global_path_distances = self._compute_path_distances(self.global_path_points)
        self._clear_active_replan()

    def _on_scan(self, msg: LaserScan) -> None:
        self.latest_scan = msg

    def _on_timer(self) -> None:
        if not self.global_path_points:
            return

        robot_pose = self._lookup_robot_pose(self.path_frame)
        if robot_pose is None:
            return

        current_progress = self._nearest_path_progress(robot_pose.x, robot_pose.y)
        global_remaining = self._compose_path_from_robot(
            robot_pose,
            self._build_remaining_global_path(current_progress),
        )

        if self.static_grid is None or self.static_grid.map_frame != self.path_frame:
            self._clear_active_replan()
            self._publish_path(self.local_path_pub, global_remaining)
            self._publish_path(self.local_replan_pub, [])
            return

        obstacle_points = self._scan_points_in_frame(self.path_frame)
        dynamic_blocked = self._build_dynamic_blocked_cells(obstacle_points)
        blocked_regions = self._find_blocked_regions(current_progress, obstacle_points)
        blocked_detected = bool(blocked_regions)
        if blocked_detected:
            self.local_avoidance_committed = True

        active_blocked = False
        active_block_distance: Optional[float] = None
        active_remaining_distance = 0.0
        active_replan_remaining_distance = 0.0
        if self.active_replan_path:
            active_block_distance = self._first_blocking_distance_on_path(
                self.active_replan_path,
                robot_pose,
                self.active_replan_distances,
                dynamic_blocked,
            )
            active_blocked = active_block_distance is not None
            active_replan_remaining_distance = self._remaining_distance_on_path(
                self.active_replan_path,
                self.active_replan_distances,
                robot_pose,
            )
        if self.active_local_path:
            active_remaining_distance = self._remaining_distance_on_path(
                self.active_local_path,
                self.active_local_distances,
                robot_pose,
            )

        if blocked_detected:
            self.blocked_counter += 1
            self.clear_counter = 0
        else:
            self.clear_counter += 1
            self.blocked_counter = 0

        if active_blocked:
            self.active_replan_blocked_counter += 1
        else:
            self.active_replan_blocked_counter = 0

        if (
            self.active_local_path
            and (
                not active_blocked
                or (active_block_distance is not None and active_block_distance > self.active_plan_refresh_distance)
            )
            and active_replan_remaining_distance > self.path_sampling_resolution
        ):
            self.replan_failure_reported = False
            self._publish_path(self.local_path_pub, self.active_local_path)
            self._publish_path(self.local_replan_pub, self.active_replan_path)
            return

        if (
            self.active_local_path
            and active_blocked
            and self.active_replan_blocked_counter < self.active_replan_block_confirm_frames
        ):
            if active_remaining_distance > 0.0:
                self.replan_failure_reported = False
                self._publish_path(self.local_path_pub, self.active_local_path)
                self._publish_path(self.local_replan_pub, self.active_replan_path)
                return

        if not self.local_avoidance_committed:
            self.replan_failure_reported = False
            self._publish_path(self.local_path_pub, global_remaining)
            self._publish_path(self.local_replan_pub, [])
            return

        if not blocked_regions:
            if self.local_avoidance_committed and self.clear_counter < self.clear_confirm_frames:
                if self.active_local_path and active_remaining_distance > 0.0:
                    self.replan_failure_reported = False
                    self._publish_path(self.local_path_pub, self.active_local_path)
                    self._publish_path(self.local_replan_pub, self.active_replan_path)
                    return
                self.replan_failure_reported = False
                self._publish_path(self.local_path_pub, [])
                self._publish_path(self.local_replan_pub, [])
                return
            if self.active_local_path and self.clear_counter < self.clear_confirm_frames and active_remaining_distance > 0.0:
                self.replan_failure_reported = False
                self._publish_path(self.local_path_pub, self.active_local_path)
                self._publish_path(self.local_replan_pub, self.active_replan_path)
                return
            self._clear_active_replan()
            self.replan_failure_reported = False
            self._publish_path(self.local_path_pub, global_remaining)
            self._publish_path(self.local_replan_pub, [])
            return

        if not self.active_local_path and self.blocked_counter < self.block_confirm_frames:
            self.replan_failure_reported = False
            self._publish_path(self.local_path_pub, [])
            self._publish_path(self.local_replan_pub, [])
            return

        replanned = self._compute_local_replan(
            robot_pose=robot_pose,
            current_progress=current_progress,
            blocked_regions=blocked_regions,
            obstacle_points=obstacle_points,
            dynamic_blocked=dynamic_blocked,
        )
        if replanned is not None:
            full_path, replan_segment = replanned
            self.active_local_path = full_path
            self.active_local_distances = self._compute_path_distances(full_path)
            self.active_replan_path = replan_segment
            self.active_replan_distances = self._compute_path_distances(replan_segment)
            self.blocked_counter = 0
            self.clear_counter = 0
            self.active_replan_blocked_counter = 0
            self.replan_failure_reported = False
            self._publish_path(self.local_path_pub, self.active_local_path)
            self._publish_path(self.local_replan_pub, self.active_replan_path)
            return

        if (
            self.active_local_path
            and active_remaining_distance > 0.0
            and (
                not active_blocked
                or (active_block_distance is not None and active_block_distance > self.path_sampling_resolution)
            )
        ):
            self.replan_failure_reported = False
            self._publish_path(self.local_path_pub, self.active_local_path)
            self._publish_path(self.local_replan_pub, self.active_replan_path)
            return

        if not self.replan_failure_reported:
            self.get_logger().warning('Local A* could not find a bypass on the blocked regions. Stopping for safety.')
            self.replan_failure_reported = True
        self._publish_path(self.local_path_pub, [])
        self._publish_path(self.local_replan_pub, [])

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

    def _build_static_grid(self, msg: OccupancyGrid) -> Optional[MapGrid]:
        width = int(msg.info.width)
        height = int(msg.info.height)
        resolution = float(msg.info.resolution)
        if width <= 0 or height <= 0 or resolution <= 0.0:
            self.get_logger().warning('Received invalid map metadata for local replanning.')
            return None

        occupied = [False] * (width * height)
        for index, value in enumerate(msg.data):
            if value < 0:
                occupied[index] = not self.allow_unknown
            else:
                occupied[index] = value >= self.occupied_threshold

        inflation_radius = max(0.0, self.robot_radius + self.safety_margin)
        inflation_cells = max(0, int(math.ceil(inflation_radius / resolution)))
        blocked = self._inflate_cells(
            blocked=occupied,
            width=width,
            height=height,
            inflation_radius_cells=inflation_cells,
        )

        return MapGrid(
            width=width,
            height=height,
            resolution=resolution,
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            origin_yaw=yaw_from_quaternion(msg.info.origin.orientation),
            map_frame=msg.header.frame_id or self.map_frame,
            occupied=occupied,
            blocked=blocked,
        )

    def _inflate_cells(
        self,
        blocked: Sequence[bool],
        width: int,
        height: int,
        inflation_radius_cells: int,
    ) -> List[bool]:
        inflated = list(blocked)
        if inflation_radius_cells <= 0:
            return inflated

        offsets = self._circle_offsets(inflation_radius_cells)
        for index, is_blocked in enumerate(blocked):
            if not is_blocked:
                continue
            source_x = index % width
            source_y = index // width
            for delta_x, delta_y in offsets:
                target_x = source_x + delta_x
                target_y = source_y + delta_y
                if 0 <= target_x < width and 0 <= target_y < height:
                    inflated[target_y * width + target_x] = True
        return inflated

    def _circle_offsets(self, radius_cells: int) -> List[GridCell]:
        offsets: List[GridCell] = []
        radius_sq = radius_cells * radius_cells
        for delta_y in range(-radius_cells, radius_cells + 1):
            for delta_x in range(-radius_cells, radius_cells + 1):
                if (delta_x * delta_x) + (delta_y * delta_y) <= radius_sq:
                    offsets.append((delta_x, delta_y))
        return offsets

    def _scan_points_in_frame(self, target_frame: str) -> List[Tuple[float, float]]:
        if self.latest_scan is None:
            return []

        scan = self.latest_scan
        source_frame = scan.header.frame_id or self.robot_frame
        translation_x = 0.0
        translation_y = 0.0
        rotation_yaw = 0.0

        if source_frame != target_frame:
            try:
                transform = self.tf_buffer.lookup_transform(target_frame, source_frame, Time())
            except TransformException as exc:
                self.get_logger().debug(f'Scan transform lookup failed: {exc}')
                return []
            translation_x = float(transform.transform.translation.x)
            translation_y = float(transform.transform.translation.y)
            rotation_yaw = yaw_from_quaternion(transform.transform.rotation)

        max_range = self.dynamic_obstacle_range
        if max_range <= 0.0:
            max_range = float(scan.range_max)
        else:
            max_range = min(max_range, float(scan.range_max))

        obstacle_points: List[Tuple[float, float]] = []
        angle = float(scan.angle_min)
        for distance in scan.ranges:
            if math.isfinite(distance) and float(scan.range_min) <= distance <= max_range:
                local_x = float(distance) * math.cos(angle)
                local_y = float(distance) * math.sin(angle)
                rotated_x, rotated_y = rotate_2d(local_x, local_y, rotation_yaw)
                obstacle_points.append((translation_x + rotated_x, translation_y + rotated_y))
            angle += float(scan.angle_increment)

        return obstacle_points

    def _build_dynamic_blocked_cells(self, obstacle_points: Sequence[Tuple[float, float]]) -> Set[GridCell]:
        if self.static_grid is None or not obstacle_points:
            return set()

        raw_cells: Set[GridCell] = set()
        for obstacle_x, obstacle_y in obstacle_points:
            cell = self.static_grid.world_to_cell(obstacle_x, obstacle_y)
            if cell is not None:
                raw_cells.add(cell)

        if not raw_cells:
            return set()

        inflation_cells = max(
            0,
            int(math.ceil(self.dynamic_obstacle_inflation / self.static_grid.resolution)),
        )
        inflated_cells = set(raw_cells)
        if inflation_cells > 0:
            offsets = self._circle_offsets(inflation_cells)
            for cell_x, cell_y in raw_cells:
                for delta_x, delta_y in offsets:
                    candidate = (cell_x + delta_x, cell_y + delta_y)
                    if self.static_grid.in_bounds(candidate):
                        inflated_cells.add(candidate)
        return inflated_cells

    def _find_blocked_regions(
        self,
        start_progress: float,
        obstacle_points: Sequence[Tuple[float, float]],
    ) -> List[BlockedRegion]:
        if not obstacle_points or self.static_grid is None:
            return []

        final_progress = min(
            start_progress + self.blocking_lookahead_distance,
            self.global_path_distances[-1],
        )
        safety_radius = self._path_safety_radius()
        region_gap = max(self.blocking_sample_step * 2.0, self.path_sampling_resolution)
        blocked_regions: List[BlockedRegion] = []
        current_region: Optional[BlockedRegion] = None

        progress = start_progress
        while progress <= final_progress + 1e-6:
            pose = self._interpolate_path_pose(progress)
            clearance = self._nearest_obstacle_distance(pose, obstacle_points)
            if clearance <= safety_radius:
                if current_region is None:
                    current_region = BlockedRegion(
                        start_progress=progress,
                        end_progress=progress,
                        min_clearance=clearance,
                        sample_poses=[pose],
                    )
                elif progress - current_region.end_progress > region_gap:
                    blocked_regions.append(current_region)
                    current_region = BlockedRegion(
                        start_progress=progress,
                        end_progress=progress,
                        min_clearance=clearance,
                        sample_poses=[pose],
                    )
                else:
                    current_region.end_progress = progress
                    current_region.min_clearance = min(current_region.min_clearance, clearance)
                    current_region.sample_poses.append(pose)
            elif current_region is not None:
                blocked_regions.append(current_region)
                current_region = None
            progress += self.blocking_sample_step

        if current_region is not None:
            blocked_regions.append(current_region)
        return blocked_regions

    def _compute_local_replan(
        self,
        robot_pose: Pose2D,
        current_progress: float,
        blocked_regions: Sequence[BlockedRegion],
        obstacle_points: Sequence[Tuple[float, float]],
        dynamic_blocked: Set[GridCell],
    ) -> Optional[Tuple[List[Pose2D], List[Pose2D]]]:
        if self.static_grid is None or not blocked_regions:
            return None

        # Escalate the local search window gradually: first try the smallest,
        # fastest replan region, then widen the rejoin search if the robot is
        # still wrapping around an obstacle and needs to see farther ahead
        # before it can safely merge back to the global path.
        prefer_far_rejoin = bool(self.active_local_path)
        for search_scale in (1.0, 1.5, 2.0):
            candidate_progresses = self._candidate_rejoin_progresses(
                current_progress=current_progress,
                blocked_regions=blocked_regions,
                dynamic_blocked=dynamic_blocked,
                search_distance=self.rejoin_search_distance * search_scale,
                prefer_far_rejoin=prefer_far_rejoin and search_scale > 1.0,
            )
            if not candidate_progresses:
                continue

            for candidate_progress in candidate_progresses:
                goal_pose = self._interpolate_path_pose(candidate_progress)
                replan_segment = self._plan_local_segment(
                    start_pose=robot_pose,
                    blocked_regions=blocked_regions,
                    goal_pose=goal_pose,
                    dynamic_blocked=dynamic_blocked,
                    extra_margin=(search_scale - 1.0) * self.local_submap_margin,
                )
                if replan_segment is None:
                    continue

                global_tail = self._build_remaining_global_path(candidate_progress)
                full_path = self._merge_pose_sequences(replan_segment, global_tail)
                return full_path, replan_segment
        return None

    def _candidate_rejoin_progresses(
        self,
        current_progress: float,
        blocked_regions: Sequence[BlockedRegion],
        dynamic_blocked: Set[GridCell],
        search_distance: float,
        prefer_far_rejoin: bool = False,
    ) -> List[float]:
        if not blocked_regions:
            return []

        blocked_progress = blocked_regions[-1].end_progress
        final_progress = self.global_path_distances[-1]
        max_progress = min(current_progress + search_distance, final_progress)
        if max_progress <= blocked_progress:
            return []

        clear_progress = self._find_clear_progress_after_block(
            blocked_progress=blocked_progress,
            max_progress=max_progress,
            dynamic_blocked=dynamic_blocked,
        )
        start_progress = max(
            blocked_progress + self.rejoin_min_offset,
            clear_progress if clear_progress is not None else blocked_progress + self.rejoin_min_offset,
        )
        start_progress = min(start_progress, max_progress)

        candidates: List[float] = []
        progress = start_progress
        while progress <= max_progress + 1e-6:
            pose = self._interpolate_path_pose(progress)
            if self._pose_is_free(pose, dynamic_blocked):
                candidates.append(progress)
            progress += self.rejoin_step

        if not candidates and self._pose_is_free(self._interpolate_path_pose(max_progress), dynamic_blocked):
            candidates.append(max_progress)
        if prefer_far_rejoin:
            candidates.reverse()
        return candidates

    def _find_clear_progress_after_block(
        self,
        blocked_progress: float,
        max_progress: float,
        dynamic_blocked: Set[GridCell],
    ) -> Optional[float]:
        if self.static_grid is None:
            return None

        clear_run = 0.0
        progress = blocked_progress
        while progress <= max_progress + 1e-6:
            pose = self._interpolate_path_pose(progress)
            cell = self.static_grid.world_to_cell(pose.x, pose.y)
            if cell is not None and cell in dynamic_blocked:
                clear_run = 0.0
            else:
                clear_run += self.blocking_sample_step
                if clear_run >= self.rejoin_clearance_distance:
                    return progress
            progress += self.blocking_sample_step
        return None

    def _pose_is_free(self, pose: Pose2D, dynamic_blocked: Set[GridCell]) -> bool:
        if self.static_grid is None:
            return False
        cell = self.static_grid.world_to_cell(pose.x, pose.y)
        if cell is None:
            return False
        return not self._is_merged_blocked(cell, dynamic_blocked, set())

    def _plan_local_segment(
        self,
        start_pose: Pose2D,
        blocked_regions: Sequence[BlockedRegion],
        goal_pose: Pose2D,
        dynamic_blocked: Set[GridCell],
        extra_margin: float = 0.0,
    ) -> Optional[List[Pose2D]]:
        if self.static_grid is None or not blocked_regions:
            return None

        start_cell = self.static_grid.world_to_cell(start_pose.x, start_pose.y)
        goal_cell = self.static_grid.world_to_cell(goal_pose.x, goal_pose.y)
        if start_cell is None or goal_cell is None:
            return None

        blocked_cells = self._blocked_region_cells(blocked_regions)
        if not blocked_cells:
            return None

        bounds = self._build_local_bounds(
            start_cell,
            blocked_cells,
            goal_cell,
            blocked_regions,
            extra_margin=extra_margin,
        )
        free_overrides = self._cells_within_radius(start_cell, self.clear_start_radius)
        resolved_goal = self._nearest_free_cell(goal_cell, bounds, dynamic_blocked, free_overrides)
        if resolved_goal is None:
            return None

        cell_path = self._astar(bounds, start_cell, resolved_goal, dynamic_blocked, free_overrides)
        if not cell_path:
            return None

        cell_path = self._compress_cell_path(cell_path)
        path = [Pose2D(start_pose.x, start_pose.y, start_pose.yaw)]
        for cell in cell_path[1:-1]:
            world_x, world_y = self.static_grid.cell_center_world(cell)
            path.append(Pose2D(world_x, world_y, 0.0))
        path.append(goal_pose)
        return self._resample_path(self._dedupe_path(path))

    def _build_local_bounds(
        self,
        start_cell: GridCell,
        blocked_cells: Sequence[GridCell],
        goal_cell: GridCell,
        blocked_regions: Sequence[BlockedRegion],
        extra_margin: float = 0.0,
    ) -> Bounds:
        assert self.static_grid is not None
        worst_clearance = min(region.min_clearance for region in blocked_regions)
        severity = max(0.0, self._path_safety_radius() - worst_clearance)
        adaptive_margin = (
            self.local_submap_margin
            + extra_margin
            + (1.5 * severity)
            + (0.25 * max(0, len(blocked_regions) - 1))
        )
        margin_cells = max(1, int(math.ceil(adaptive_margin / self.static_grid.resolution)))

        region_x = [cell[0] for cell in blocked_cells]
        region_y = [cell[1] for cell in blocked_cells]
        min_x = max(0, min([start_cell[0], goal_cell[0], *region_x]) - margin_cells)
        max_x = min(self.static_grid.width - 1, max([start_cell[0], goal_cell[0], *region_x]) + margin_cells)
        min_y = max(0, min([start_cell[1], goal_cell[1], *region_y]) - margin_cells)
        max_y = min(self.static_grid.height - 1, max([start_cell[1], goal_cell[1], *region_y]) + margin_cells)
        return (min_x, max_x, min_y, max_y)

    def _blocked_region_cells(self, blocked_regions: Sequence[BlockedRegion]) -> List[GridCell]:
        assert self.static_grid is not None
        cells: List[GridCell] = []
        for region in blocked_regions:
            for pose in region.sample_poses:
                cell = self.static_grid.world_to_cell(pose.x, pose.y)
                if cell is not None:
                    cells.append(cell)
        return cells

    def _cells_within_radius(self, center_cell: GridCell, radius_m: float) -> Set[GridCell]:
        assert self.static_grid is not None
        radius_cells = max(0, int(math.ceil(radius_m / self.static_grid.resolution)))
        cells: Set[GridCell] = set()
        for delta_x, delta_y in self._circle_offsets(radius_cells):
            candidate = (center_cell[0] + delta_x, center_cell[1] + delta_y)
            if self.static_grid.in_bounds(candidate):
                cells.add(candidate)
        return cells

    def _nearest_free_cell(
        self,
        requested: GridCell,
        bounds: Bounds,
        dynamic_blocked: Set[GridCell],
        free_overrides: Set[GridCell],
    ) -> Optional[GridCell]:
        if self._in_bounds(requested, bounds) and not self._is_merged_blocked(requested, dynamic_blocked, free_overrides):
            return requested

        max_radius = max(bounds[1] - bounds[0] + 1, bounds[3] - bounds[2] + 1)
        for radius in range(1, max_radius + 1):
            best_cell: Optional[GridCell] = None
            best_distance = float('inf')
            for delta_y in range(-radius, radius + 1):
                for delta_x in range(-radius, radius + 1):
                    if max(abs(delta_x), abs(delta_y)) != radius:
                        continue
                    candidate = (requested[0] + delta_x, requested[1] + delta_y)
                    if not self._in_bounds(candidate, bounds):
                        continue
                    if self._is_merged_blocked(candidate, dynamic_blocked, free_overrides):
                        continue
                    distance = math.hypot(delta_x, delta_y)
                    if distance < best_distance:
                        best_distance = distance
                        best_cell = candidate
            if best_cell is not None:
                return best_cell
        return None

    def _astar(
        self,
        bounds: Bounds,
        start: GridCell,
        goal: GridCell,
        dynamic_blocked: Set[GridCell],
        free_overrides: Set[GridCell],
    ) -> List[GridCell]:
        queue: List[Tuple[float, int, GridCell]] = []
        counter = count()
        heapq.heappush(queue, (0.0, next(counter), start))

        came_from: Dict[GridCell, GridCell] = {}
        g_score: Dict[GridCell, float] = {start: 0.0}
        closed = set()

        while queue:
            _, _, current = heapq.heappop(queue)
            if current in closed:
                continue
            if current == goal:
                return self._reconstruct_path(came_from, current)

            closed.add(current)
            current_cost = g_score[current]
            for neighbor, step_cost in self._neighbors(bounds, current, dynamic_blocked, free_overrides):
                tentative_cost = current_cost + step_cost
                if tentative_cost >= g_score.get(neighbor, float('inf')):
                    continue
                came_from[neighbor] = current
                g_score[neighbor] = tentative_cost
                priority = tentative_cost + self._heuristic(neighbor, goal)
                heapq.heappush(queue, (priority, next(counter), neighbor))

        return []

    def _neighbors(
        self,
        bounds: Bounds,
        cell: GridCell,
        dynamic_blocked: Set[GridCell],
        free_overrides: Set[GridCell],
    ) -> List[Tuple[GridCell, float]]:
        neighbors: List[Tuple[GridCell, float]] = []
        for delta_y in (-1, 0, 1):
            for delta_x in (-1, 0, 1):
                if delta_x == 0 and delta_y == 0:
                    continue
                candidate = (cell[0] + delta_x, cell[1] + delta_y)
                if not self._in_bounds(candidate, bounds):
                    continue
                if self._is_merged_blocked(candidate, dynamic_blocked, free_overrides):
                    continue
                if delta_x != 0 and delta_y != 0:
                    side_a = (cell[0] + delta_x, cell[1])
                    side_b = (cell[0], cell[1] + delta_y)
                    if (
                        self._is_merged_blocked(side_a, dynamic_blocked, free_overrides)
                        or self._is_merged_blocked(side_b, dynamic_blocked, free_overrides)
                    ):
                        continue
                neighbors.append((candidate, math.sqrt(2.0) if delta_x != 0 and delta_y != 0 else 1.0))
        return neighbors

    def _is_merged_blocked(
        self,
        cell: GridCell,
        dynamic_blocked: Set[GridCell],
        free_overrides: Set[GridCell],
    ) -> bool:
        assert self.static_grid is not None
        if cell in free_overrides:
            return False
        return self.static_grid.is_blocked(cell) or cell in dynamic_blocked

    def _in_bounds(self, cell: GridCell, bounds: Bounds) -> bool:
        return bounds[0] <= cell[0] <= bounds[1] and bounds[2] <= cell[1] <= bounds[3]

    def _heuristic(self, current: GridCell, goal: GridCell) -> float:
        return math.hypot(goal[0] - current[0], goal[1] - current[1])

    def _reconstruct_path(self, came_from: Dict[GridCell, GridCell], current: GridCell) -> List[GridCell]:
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    def _compress_cell_path(self, cell_path: Sequence[GridCell]) -> List[GridCell]:
        if len(cell_path) <= 2:
            return list(cell_path)

        compressed = [cell_path[0]]
        previous_direction: Optional[GridCell] = None
        for index in range(1, len(cell_path)):
            direction = (
                cell_path[index][0] - cell_path[index - 1][0],
                cell_path[index][1] - cell_path[index - 1][1],
            )
            if previous_direction is None:
                previous_direction = direction
                continue
            if direction != previous_direction:
                compressed.append(cell_path[index - 1])
            previous_direction = direction
        compressed.append(cell_path[-1])
        return compressed

    def _first_blocking_distance_on_path(
        self,
        path: Sequence[Pose2D],
        robot_pose: Pose2D,
        distances: Sequence[float],
        dynamic_blocked: Set[GridCell],
    ) -> Optional[float]:
        if not path or not distances or self.static_grid is None or not dynamic_blocked:
            return None

        start_index = self._nearest_pose_index(robot_pose, path)
        start_distance = distances[start_index]
        for index in range(start_index, len(path)):
            pose = path[index]
            cell = self.static_grid.world_to_cell(pose.x, pose.y)
            if cell is not None and cell in dynamic_blocked:
                return max(0.0, distances[index] - start_distance)
        return None

    def _path_safety_radius(self) -> float:
        return max(self.dynamic_obstacle_inflation, self.robot_radius + self.safety_margin)

    def _nearest_obstacle_distance(
        self,
        pose: Pose2D,
        obstacle_points: Sequence[Tuple[float, float]],
    ) -> float:
        if not obstacle_points:
            return float('inf')
        return math.sqrt(
            min(
                ((pose.x - obstacle_x) ** 2) + ((pose.y - obstacle_y) ** 2)
                for obstacle_x, obstacle_y in obstacle_points
            )
        )

    def _remaining_distance_on_path(
        self,
        path: Sequence[Pose2D],
        distances: Sequence[float],
        robot_pose: Pose2D,
    ) -> float:
        if not path or not distances:
            return 0.0
        nearest_index = self._nearest_pose_index(robot_pose, path)
        return distances[-1] - distances[nearest_index]

    def _nearest_pose_index(self, pose: Pose2D, path: Sequence[Pose2D]) -> int:
        best_index = 0
        best_distance_sq = float('inf')
        for index, candidate in enumerate(path):
            distance_sq = (candidate.x - pose.x) ** 2 + (candidate.y - pose.y) ** 2
            if distance_sq < best_distance_sq:
                best_distance_sq = distance_sq
                best_index = index
        return best_index

    def _build_remaining_global_path(self, start_progress: float) -> List[Pose2D]:
        final_progress = self.global_path_distances[-1]
        if final_progress <= start_progress:
            return [self.global_path_points[-1]]

        path = [self._interpolate_path_pose(start_progress)]
        progress = start_progress + self.path_sampling_resolution
        while progress < final_progress:
            path.append(self._interpolate_path_pose(progress))
            progress += self.path_sampling_resolution
        path.append(self.global_path_points[-1])
        return self._dedupe_path(path)

    def _compose_path_from_robot(self, robot_pose: Pose2D, tail: Sequence[Pose2D]) -> List[Pose2D]:
        path = [Pose2D(robot_pose.x, robot_pose.y, robot_pose.yaw)]
        for pose in tail:
            if self._distance(path[-1], pose) > 1e-3:
                path.append(Pose2D(pose.x, pose.y, pose.yaw))
        return self._dedupe_path(path)

    def _merge_pose_sequences(self, first: Sequence[Pose2D], second: Sequence[Pose2D]) -> List[Pose2D]:
        merged = [Pose2D(pose.x, pose.y, pose.yaw) for pose in first]
        for pose in second:
            if not merged or self._distance(merged[-1], pose) > 1e-3:
                merged.append(Pose2D(pose.x, pose.y, pose.yaw))
        return self._dedupe_path(merged)

    def _compute_path_distances(self, path: Sequence[Pose2D]) -> List[float]:
        if not path:
            return []
        distances = [0.0]
        for index in range(1, len(path)):
            distances.append(distances[-1] + self._distance(path[index - 1], path[index]))
        return distances

    def _nearest_path_progress(self, x: float, y: float) -> float:
        nearest_index = self._nearest_path_index(x, y)
        return self.global_path_distances[nearest_index]

    def _nearest_path_index(self, x: float, y: float) -> int:
        best_index = 0
        best_distance_sq = float('inf')
        for index, pose in enumerate(self.global_path_points):
            distance_sq = (pose.x - x) ** 2 + (pose.y - y) ** 2
            if distance_sq < best_distance_sq:
                best_distance_sq = distance_sq
                best_index = index
        return best_index

    def _dedupe_path(self, path: Sequence[Pose2D]) -> List[Pose2D]:
        deduped: List[Pose2D] = []
        for pose in path:
            if not deduped or self._distance(deduped[-1], pose) > 1e-3:
                deduped.append(Pose2D(pose.x, pose.y, pose.yaw))
        return deduped

    def _distance(self, first: Pose2D, second: Pose2D) -> float:
        return math.hypot(first.x - second.x, first.y - second.y)

    def _publish_path(self, publisher, poses: Sequence[Pose2D]) -> None:
        msg = Path()
        msg.header.frame_id = self.path_frame
        msg.header.stamp = self.get_clock().now().to_msg()

        for index, pose in enumerate(poses):
            pose_msg = PoseStamped()
            pose_msg.header = msg.header
            pose_msg.pose.position.x = float(pose.x)
            pose_msg.pose.position.y = float(pose.y)
            if index + 1 < len(poses):
                next_pose = poses[index + 1]
                yaw = math.atan2(next_pose.y - pose.y, next_pose.x - pose.x)
            else:
                yaw = pose.yaw
            pose_msg.pose.orientation = quaternion_from_yaw(yaw)
            msg.poses.append(pose_msg)

        publisher.publish(msg)

    def _clear_active_replan(self) -> None:
        self.active_local_path = []
        self.active_local_distances = []
        self.active_replan_path = []
        self.active_replan_distances = []
        self.local_avoidance_committed = False
        self.blocked_counter = 0
        self.clear_counter = 0
        self.active_replan_blocked_counter = 0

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
            resampled_points.append(
                self._interpolate_pose_along_path(path_points, distances, sample_distance)
            )
            sample_distance += self.path_sampling_resolution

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
        if progress <= 0.0 or len(self.global_path_points) == 1:
            return self.global_path_points[0]

        if progress >= self.global_path_distances[-1]:
            return self.global_path_points[-1]

        upper_index = bisect.bisect_left(self.global_path_distances, progress)
        lower_index = max(0, upper_index - 1)
        lower_progress = self.global_path_distances[lower_index]
        upper_progress = self.global_path_distances[upper_index]
        if upper_progress <= lower_progress:
            return self.global_path_points[upper_index]

        ratio = (progress - lower_progress) / (upper_progress - lower_progress)
        lower_pose = self.global_path_points[lower_index]
        upper_pose = self.global_path_points[upper_index]
        return Pose2D(
            x=lower_pose.x + (upper_pose.x - lower_pose.x) * ratio,
            y=lower_pose.y + (upper_pose.y - lower_pose.y) * ratio,
            yaw=interpolate_angle(lower_pose.yaw, upper_pose.yaw, ratio),
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalPathPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
