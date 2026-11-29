import heapq
import math
from dataclasses import dataclass
from itertools import count
from typing import Dict, List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


GridCell = Tuple[int, int]


@dataclass
class WorldPose2D:
    x: float
    y: float
    yaw: Optional[float] = None


@dataclass
class PlanningGrid:
    width: int
    height: int
    source_width: int
    source_height: int
    cell_span: int
    map_resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    map_frame: str
    blocked: List[bool]

    def in_bounds(self, cell: GridCell) -> bool:
        x, y = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def is_blocked(self, cell: GridCell) -> bool:
        if not self.in_bounds(cell):
            return True
        return self.blocked[cell[1] * self.width + cell[0]]

    def world_to_cell(self, x: float, y: float) -> Optional[GridCell]:
        local_x, local_y = rotate_2d(x - self.origin_x, y - self.origin_y, -self.origin_yaw)
        map_x = int(math.floor(local_x / self.map_resolution))
        map_y = int(math.floor(local_y / self.map_resolution))
        if map_x < 0 or map_y < 0 or map_x >= self.source_width or map_y >= self.source_height:
            return None
        return map_x // self.cell_span, map_y // self.cell_span

    def cell_center_world(self, cell: GridCell) -> Tuple[float, float]:
        start_x = cell[0] * self.cell_span
        end_x = min(start_x + self.cell_span, self.source_width)
        start_y = cell[1] * self.cell_span
        end_y = min(start_y + self.cell_span, self.source_height)

        local_x = ((start_x + end_x) / 2.0) * self.map_resolution
        local_y = ((start_y + end_y) / 2.0) * self.map_resolution
        rotated_x, rotated_y = rotate_2d(local_x, local_y, self.origin_yaw)
        return self.origin_x + rotated_x, self.origin_y + rotated_y

    @property
    def planning_resolution(self) -> float:
        return self.cell_span * self.map_resolution


def rotate_2d(x: float, y: float, yaw: float) -> Tuple[float, float]:
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        cos_yaw * x - sin_yaw * y,
        sin_yaw * x + cos_yaw * y,
    )


def yaw_from_quaternion(quaternion: Quaternion) -> float:
    siny_cosp = 2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y)
    cosy_cosp = 1.0 - 2.0 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    quaternion = Quaternion()
    quaternion.z = math.sin(yaw / 2.0)
    quaternion.w = math.cos(yaw / 2.0)
    return quaternion


class AStarPlanner(Node):
    def __init__(self) -> None:
        super().__init__('astar_planner')

        self.declare_parameter('map_topic', '/saved_map')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('path_topic', '/planned_path')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('robot_frame', 'base_footprint')
        self.declare_parameter('occupied_threshold', 65)
        self.declare_parameter('allow_unknown', False)
        self.declare_parameter('robot_radius', 0.30)
        self.declare_parameter('safety_margin', 0.05)
        self.declare_parameter('planning_resolution', 0.0)
        self.declare_parameter('replan_on_map_update', True)

        self.map_topic = self.get_parameter('map_topic').value
        self.goal_topic = self.get_parameter('goal_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.map_frame = self.get_parameter('map_frame').value
        self.robot_frame = self.get_parameter('robot_frame').value
        self.occupied_threshold = int(self.get_parameter('occupied_threshold').value)
        self.allow_unknown = bool(self.get_parameter('allow_unknown').value)
        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.safety_margin = float(self.get_parameter('safety_margin').value)
        self.requested_planning_resolution = float(self.get_parameter('planning_resolution').value)
        self.replan_on_map_update = bool(self.get_parameter('replan_on_map_update').value)

        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.path_publisher = self.create_publisher(Path, self.path_topic, 10)
        self.map_subscription = self.create_subscription(
            OccupancyGrid,
            self.map_topic,
            self._on_map,
            map_qos,
        )
        self.goal_subscription = self.create_subscription(
            PoseStamped,
            self.goal_topic,
            self._on_goal,
            10,
        )

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.current_grid: Optional[PlanningGrid] = None
        self.current_goal: Optional[PoseStamped] = None
        self._last_grid_signature: Optional[Tuple[int, int, float, int]] = None

        self.get_logger().info(
            f'Listening for map on {self.map_topic}, goals on {self.goal_topic}, publishing paths on {self.path_topic}.'
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.current_grid = self._build_planning_grid(msg)
        if self.current_grid is None:
            return

        signature = (
            self.current_grid.source_width,
            self.current_grid.source_height,
            self.current_grid.map_resolution,
            self.current_grid.cell_span,
        )
        if signature != self._last_grid_signature:
            self._last_grid_signature = signature
            self.get_logger().info(
                'Planning grid ready: '
                f'map {self.current_grid.source_width}x{self.current_grid.source_height} '
                f'@ {self.current_grid.map_resolution:.3f} m/cell -> '
                f'planner {self.current_grid.width}x{self.current_grid.height} '
                f'@ {self.current_grid.planning_resolution:.3f} m/cell.'
            )

        if self.current_goal is not None and self.replan_on_map_update:
            self._plan_to_goal(self.current_goal)

    def _on_goal(self, msg: PoseStamped) -> None:
        self.current_goal = msg
        self._plan_to_goal(msg)

    def _build_planning_grid(self, msg: OccupancyGrid) -> Optional[PlanningGrid]:
        width = int(msg.info.width)
        height = int(msg.info.height)
        map_resolution = float(msg.info.resolution)
        if width <= 0 or height <= 0 or map_resolution <= 0.0:
            self.get_logger().warning('Received invalid map metadata; skipping planning grid update.')
            return None

        effective_radius = max(0.0, self.robot_radius + self.safety_margin)
        target_resolution = self.requested_planning_resolution
        if target_resolution <= 0.0:
            # Keep the planning grid coarser than the raw map, but not so coarse
            # that narrow indoor passages disappear after obstacle inflation.
            target_resolution = max(map_resolution, effective_radius / 2.0)
        cell_span = max(1, int(math.ceil(target_resolution / map_resolution)))

        source_blocked = [False] * (width * height)
        for index, value in enumerate(msg.data):
            if value < 0:
                source_blocked[index] = not self.allow_unknown
            else:
                source_blocked[index] = value >= self.occupied_threshold

        inflation_radius_cells = max(0, int(math.ceil(effective_radius / map_resolution)))
        inflated_blocked = self._inflate_obstacles(
            source_blocked,
            width,
            height,
            inflation_radius_cells,
        )

        planner_width = int(math.ceil(width / cell_span))
        planner_height = int(math.ceil(height / cell_span))
        planner_blocked = [False] * (planner_width * planner_height)

        for planner_y in range(planner_height):
            source_start_y = planner_y * cell_span
            source_end_y = min(source_start_y + cell_span, height)
            for planner_x in range(planner_width):
                source_start_x = planner_x * cell_span
                source_end_x = min(source_start_x + cell_span, width)

                blocked = False
                for source_y in range(source_start_y, source_end_y):
                    row_offset = source_y * width
                    for source_x in range(source_start_x, source_end_x):
                        if inflated_blocked[row_offset + source_x]:
                            blocked = True
                            break
                    if blocked:
                        break
                planner_blocked[planner_y * planner_width + planner_x] = blocked

        return PlanningGrid(
            width=planner_width,
            height=planner_height,
            source_width=width,
            source_height=height,
            cell_span=cell_span,
            map_resolution=map_resolution,
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            origin_yaw=yaw_from_quaternion(msg.info.origin.orientation),
            map_frame=msg.header.frame_id or self.map_frame,
            blocked=planner_blocked,
        )

    def _inflate_obstacles(
        self,
        blocked: List[bool],
        width: int,
        height: int,
        inflation_radius_cells: int,
    ) -> List[bool]:
        if inflation_radius_cells <= 0:
            return blocked.copy()

        inflated = blocked.copy()
        offsets: List[Tuple[int, int]] = []
        radius_sq = inflation_radius_cells * inflation_radius_cells
        for delta_y in range(-inflation_radius_cells, inflation_radius_cells + 1):
            for delta_x in range(-inflation_radius_cells, inflation_radius_cells + 1):
                if delta_x * delta_x + delta_y * delta_y <= radius_sq:
                    offsets.append((delta_x, delta_y))

        for index, is_blocked in enumerate(blocked):
            if not is_blocked:
                continue
            source_x = index % width
            source_y = index // width
            for delta_x, delta_y in offsets:
                inflated_x = source_x + delta_x
                inflated_y = source_y + delta_y
                if inflated_x < 0 or inflated_y < 0 or inflated_x >= width or inflated_y >= height:
                    continue
                inflated[inflated_y * width + inflated_x] = True
        return inflated

    def _plan_to_goal(self, goal_msg: PoseStamped) -> None:
        if self.current_grid is None:
            self.get_logger().warning('No map available yet, waiting before planning.')
            return

        start_pose = self._lookup_robot_pose(self.current_grid.map_frame)
        if start_pose is None:
            self.get_logger().warning('Could not resolve the robot pose in the map frame yet.')
            return

        goal_pose = self._pose_in_frame(goal_msg, self.current_grid.map_frame)
        if goal_pose is None:
            self.get_logger().warning('Could not transform the goal pose into the map frame.')
            return

        start_cell = self.current_grid.world_to_cell(start_pose.x, start_pose.y)
        goal_cell = self.current_grid.world_to_cell(goal_pose.x, goal_pose.y)
        if start_cell is None or goal_cell is None:
            self.get_logger().warning('Start or goal lies outside the current map bounds.')
            self._publish_empty_path(self.current_grid.map_frame)
            return

        resolved_start = self._nearest_free_cell(start_cell)
        resolved_goal = self._nearest_free_cell(goal_cell)
        if resolved_start is None or resolved_goal is None:
            self.get_logger().warning('Could not find a free start or goal cell on the planning grid.')
            self._publish_empty_path(self.current_grid.map_frame)
            return

        path_cells = self._astar(resolved_start, resolved_goal)
        if not path_cells:
            self.get_logger().warning('A* failed to find a path to the requested goal.')
            self._publish_empty_path(self.current_grid.map_frame)
            return

        path_msg = self._build_path_message(path_cells, start_pose, goal_pose)
        self.path_publisher.publish(path_msg)
        self.get_logger().info(
            f'Published path with {len(path_msg.poses)} poses from '
            f'({start_pose.x:.2f}, {start_pose.y:.2f}) to ({goal_pose.x:.2f}, {goal_pose.y:.2f}).'
        )

    def _lookup_robot_pose(self, target_frame: str) -> Optional[WorldPose2D]:
        try:
            transform = self.tf_buffer.lookup_transform(target_frame, self.robot_frame, Time())
        except TransformException as exc:
            self.get_logger().debug(f'Robot pose lookup failed: {exc}')
            return None

        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return WorldPose2D(
            x=float(translation.x),
            y=float(translation.y),
            yaw=yaw_from_quaternion(rotation),
        )

    def _pose_in_frame(self, pose_msg: PoseStamped, target_frame: str) -> Optional[WorldPose2D]:
        source_frame = pose_msg.header.frame_id or target_frame
        world_pose = WorldPose2D(
            x=float(pose_msg.pose.position.x),
            y=float(pose_msg.pose.position.y),
            yaw=yaw_from_quaternion(pose_msg.pose.orientation),
        )
        if source_frame == target_frame:
            return world_pose

        try:
            transform = self.tf_buffer.lookup_transform(target_frame, source_frame, Time())
        except TransformException as exc:
            self.get_logger().debug(f'Goal transform lookup failed: {exc}')
            return None

        rotation_yaw = yaw_from_quaternion(transform.transform.rotation)
        rotated_x, rotated_y = rotate_2d(world_pose.x, world_pose.y, rotation_yaw)
        return WorldPose2D(
            x=float(transform.transform.translation.x + rotated_x),
            y=float(transform.transform.translation.y + rotated_y),
            yaw=world_pose.yaw + rotation_yaw if world_pose.yaw is not None else None,
        )

    def _nearest_free_cell(self, requested: GridCell) -> Optional[GridCell]:
        if self.current_grid is None:
            return None
        if not self.current_grid.is_blocked(requested):
            return requested

        max_radius = max(self.current_grid.width, self.current_grid.height)
        best_cell: Optional[GridCell] = None
        best_distance = float('inf')

        for radius in range(1, max_radius + 1):
            found = False
            for delta_y in range(-radius, radius + 1):
                for delta_x in range(-radius, radius + 1):
                    if max(abs(delta_x), abs(delta_y)) != radius:
                        continue
                    candidate = (requested[0] + delta_x, requested[1] + delta_y)
                    if self.current_grid.is_blocked(candidate):
                        continue
                    distance = math.hypot(delta_x, delta_y)
                    if distance < best_distance:
                        best_distance = distance
                        best_cell = candidate
                        found = True
            if found:
                return best_cell
        return best_cell

    def _astar(self, start: GridCell, goal: GridCell) -> List[GridCell]:
        if self.current_grid is None:
            return []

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
            current_g = g_score[current]
            for neighbor, step_cost in self._neighbors(current):
                tentative_g = current_g + step_cost
                if tentative_g >= g_score.get(neighbor, float('inf')):
                    continue
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                priority = tentative_g + self._heuristic(neighbor, goal)
                heapq.heappush(queue, (priority, next(counter), neighbor))

        return []

    def _neighbors(self, cell: GridCell) -> List[Tuple[GridCell, float]]:
        if self.current_grid is None:
            return []

        neighbors: List[Tuple[GridCell, float]] = []
        for delta_y in (-1, 0, 1):
            for delta_x in (-1, 0, 1):
                if delta_x == 0 and delta_y == 0:
                    continue
                candidate = (cell[0] + delta_x, cell[1] + delta_y)
                if self.current_grid.is_blocked(candidate):
                    continue
                if delta_x != 0 and delta_y != 0:
                    side_a = (cell[0] + delta_x, cell[1])
                    side_b = (cell[0], cell[1] + delta_y)
                    if self.current_grid.is_blocked(side_a) or self.current_grid.is_blocked(side_b):
                        continue
                neighbors.append((candidate, math.sqrt(2.0) if delta_x != 0 and delta_y != 0 else 1.0))
        return neighbors

    def _heuristic(self, cell: GridCell, goal: GridCell) -> float:
        return math.hypot(goal[0] - cell[0], goal[1] - cell[1])

    def _reconstruct_path(self, came_from: Dict[GridCell, GridCell], current: GridCell) -> List[GridCell]:
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    def _build_path_message(
        self,
        path_cells: List[GridCell],
        start_pose: WorldPose2D,
        goal_pose: WorldPose2D,
    ) -> Path:
        if self.current_grid is None:
            return Path()

        points: List[WorldPose2D] = []
        for index, cell in enumerate(path_cells):
            if index == 0:
                points.append(start_pose)
                continue
            if index == len(path_cells) - 1:
                points.append(goal_pose)
                continue
            center_x, center_y = self.current_grid.cell_center_world(cell)
            points.append(WorldPose2D(center_x, center_y))

        if len(points) == 1:
            points.append(goal_pose)

        path = Path()
        path.header.frame_id = self.current_grid.map_frame
        path.header.stamp = self.get_clock().now().to_msg()

        for index, point in enumerate(points):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = point.x
            pose.pose.position.y = point.y

            if index + 1 < len(points):
                next_point = points[index + 1]
                yaw = math.atan2(next_point.y - point.y, next_point.x - point.x)
            elif point.yaw is not None:
                yaw = point.yaw
            else:
                previous_point = points[index - 1]
                yaw = math.atan2(point.y - previous_point.y, point.x - previous_point.x)

            pose.pose.orientation = quaternion_from_yaw(yaw)
            path.poses.append(pose)

        return path

    def _publish_empty_path(self, frame_id: str) -> None:
        path = Path()
        path.header.frame_id = frame_id
        path.header.stamp = self.get_clock().now().to_msg()
        self.path_publisher.publish(path)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarPlanner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
