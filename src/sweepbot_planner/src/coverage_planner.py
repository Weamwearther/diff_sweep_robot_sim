#!/usr/bin/env python3
import heapq
import math

import rclpy
from coverage_core import (
    boustrophedon_path,
    decompose_free_space,
    held_karp_order,
    nearest_neighbor_order,
)
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_to_quat(yaw):
    qz = math.sin(yaw * 0.5)
    qw = math.cos(yaw * 0.5)
    return (0.0, 0.0, qz, qw)


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__("coverage_planner")
        self.declare_parameter("map_topic", "map")
        self.declare_parameter("path_topic", "global_path")
        self.declare_parameter("command_topic", "sweepbot/command")
        self.declare_parameter("goal_topic", "goal_pose")
        self.declare_parameter("inflated_map_topic", "inflated_map")
        self.declare_parameter("robot_radius", 0.265)
        self.declare_parameter("global_safety_margin", 0.12)
        self.declare_parameter("raster_clearance_padding", 0.04)
        self.declare_parameter("inflation_radius", 0.65)
        self.declare_parameter("cost_scaling_factor", 5.0)
        self.declare_parameter("astar_cost_weight", 4.0)
        self.declare_parameter("cleaning_width", 0.45)
        self.declare_parameter("turn_clearance", 0.15)
        self.declare_parameter("obstacle_threshold", 50)
        self.declare_parameter("unknown_is_obstacle", True)
        self.declare_parameter("simplify_step", 2)
        self.declare_parameter("min_region_area", 0.35)
        self.declare_parameter("max_slab_width", 3.0)
        self.declare_parameter("tsp_exact_limit", 12)
        self.declare_parameter("decomposition_topic", "coverage_regions")
        self.declare_parameter("dock_x", -4.05)
        self.declare_parameter("dock_y", 2.95)
        self.declare_parameter("dock_yaw", -1.57)

        self.map = None
        self.grid = None
        self.free = None
        self.raw_free = None
        self.costmap_data = None
        self.width = 0
        self.height = 0
        self.resolution = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.pending_command = None
        self.pending_reason = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_sub = self.create_subscription(
            OccupancyGrid, str(self.get_parameter("map_topic").value), self.on_map, map_qos
        )
        self.cmd_sub = self.create_subscription(
            String, str(self.get_parameter("command_topic").value), self.on_command, 10
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, str(self.get_parameter("goal_topic").value), self.on_goal_pose, 10
        )
        self.path_pub = self.create_publisher(Path, str(self.get_parameter("path_topic").value), 1)
        costmap_qos = QoSProfile(depth=1)
        costmap_qos.reliability = ReliabilityPolicy.RELIABLE
        costmap_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.inflated_map_pub = self.create_publisher(
            OccupancyGrid,
            str(self.get_parameter("inflated_map_topic").value),
            costmap_qos,
        )
        self.decomposition_pub = self.create_publisher(
            OccupancyGrid,
            str(self.get_parameter("decomposition_topic").value),
            costmap_qos,
        )
        self.status_pub = self.create_publisher(String, "sweepbot/planner_status", 10)
        self.retry_timer = self.create_timer(0.5, self.retry_pending_command)
        self.get_logger().info("Planner ready. Publish /goal_pose for point navigation, or send START_CLEANING.")

    def on_map(self, msg):
        self.map = msg
        self.width = msg.info.width
        self.height = msg.info.height
        self.resolution = msg.info.resolution
        self.origin_x = msg.info.origin.position.x
        self.origin_y = msg.info.origin.position.y
        threshold = int(self.get_parameter("obstacle_threshold").value)
        unknown_block = bool(self.get_parameter("unknown_is_obstacle").value)
        self.grid = list(msg.data)
        obstacle = [False] * (self.width * self.height)
        for i, value in enumerate(self.grid):
            obstacle[i] = value >= threshold or (unknown_block and value < 0)
        self.raw_free = [not occupied for occupied in obstacle]
        self.free, self.costmap_data = self.build_inflated_costmap(obstacle)
        self.publish_inflated_map(msg)
        self.publish_status(
            f"MAP_READY:{self.width}x{self.height},resolution={self.resolution:.3f}"
        )

    def on_command(self, msg):
        command = msg.data.strip().upper()
        self.execute_command(command)

    def execute_command(self, command):
        if command == "STOP":
            self.pending_command = None
            self.pending_reason = None
            self.publish_path([], "STOPPED")
            return
        if self.map is None:
            self.defer_command(command, "WAITING_FOR_MAP")
            return
        if command == "START_CLEANING":
            robot = self.robot_cell()
            if robot is None:
                self.defer_command(command, "WAITING_FOR_ROBOT_TF")
                return
            self.pending_command = None
            self.pending_reason = None
            path_cells = self.build_coverage_cells(robot)
            path_cells = self.connect_robot_to_coverage_path(path_cells, robot)
            self.publish_path(path_cells, "COVERAGE_PATH_READY")
        elif command == "RETURN_DOCK":
            start = self.robot_cell()
            goal = self.world_to_cell(
                float(self.get_parameter("dock_x").value),
                float(self.get_parameter("dock_y").value),
            )
            if start is None:
                self.defer_command(command, "WAITING_FOR_ROBOT_TF")
                return
            self.pending_command = None
            self.pending_reason = None
            dock_escape = self.escape_to_safe(goal)
            safe_goal = dock_escape[-1] if dock_escape else None
            cells = self.astar_from_start(start, safe_goal)
            if cells and dock_escape:
                cells = self.remove_duplicate_runs(
                    cells + list(reversed(dock_escape))[1:]
                )
            self.publish_path(cells, "RETURN_PATH_READY")

    def defer_command(self, command, reason):
        self.pending_command = command
        if reason != self.pending_reason:
            self.pending_reason = reason
            self.publish_status(reason)

    def retry_pending_command(self):
        if self.pending_command is not None:
            self.execute_command(self.pending_command)

    def on_goal_pose(self, msg):
        if self.map is None:
            self.publish_status("WAITING_FOR_MAP")
            return
        start = self.robot_cell()
        goal = self.world_to_cell(msg.pose.position.x, msg.pose.position.y)
        if start is None:
            self.publish_status("NO_ROBOT_POSE")
            return
        if goal is None:
            self.publish_status("GOAL_OUTSIDE_MAP")
            return
        if not self.is_free(goal):
            nearest = self.nearest_free_cell(goal)
            if nearest is None:
                self.publish_status("NO_FREE_GOAL_CELL")
                return
            goal = nearest
        cells = self.astar_from_start(start, goal)
        if not cells:
            self.publish_status("NO_PATH_TO_GOAL")
            return
        self.publish_path(cells, "GOAL_PATH_READY")

    def build_inflated_costmap(self, obstacle):
        """Build a graded global costmap and a lethal-cell planning mask."""
        robot_radius = float(self.get_parameter("robot_radius").value)
        lethal_radius = robot_radius + float(
            self.get_parameter("global_safety_margin").value
        )
        inflation_radius = max(
            lethal_radius, float(self.get_parameter("inflation_radius").value)
        )
        scaling = float(self.get_parameter("cost_scaling_factor").value)
        raster_padding = max(
            0.0, float(self.get_parameter("raster_clearance_padding").value)
        )
        propagation_radius = inflation_radius + raster_padding
        distances = [float("inf")] * len(obstacle)
        queue = []
        for index, occupied in enumerate(obstacle):
            if occupied:
                distances[index] = 0.0
                heapq.heappush(queue, (0.0, index))

        while queue:
            distance, index = heapq.heappop(queue)
            if distance > distances[index] or distance > propagation_radius:
                continue
            x, y = index % self.width, index // self.width
            for nx, ny in self.neighbors8((x, y)):
                step = self.resolution * math.hypot(nx - x, ny - y)
                candidate = distance + step
                neighbor_index = self.index(nx, ny)
                if candidate < distances[neighbor_index] and candidate <= propagation_radius:
                    distances[neighbor_index] = candidate
                    heapq.heappush(queue, (candidate, neighbor_index))

        free = [True] * len(obstacle)
        costs = [0] * len(obstacle)
        for index, distance in enumerate(distances):
            # Distance propagation measures obstacle-cell centre to path-cell
            # centre. Subtract half a cell diagonal (configured as a rounded
            # conservative value) to bound distance to the occupied surface.
            clearance = max(0.0, distance - raster_padding)
            if clearance <= lethal_radius:
                free[index] = False
                costs[index] = 100
            elif clearance <= inflation_radius:
                costs[index] = max(
                    1,
                    min(99, int(round(99.0 * math.exp(-scaling * (clearance - lethal_radius))))),
                )
        return free, costs

    def publish_inflated_map(self, source_map):
        msg = OccupancyGrid()
        msg.header = source_map.header
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = source_map.info
        msg.data = self.costmap_data
        self.inflated_map_pub.publish(msg)

    def build_coverage_cells(self, robot=None):
        lane_step = max(
            1,
            int(round(float(self.get_parameter("cleaning_width").value) / self.resolution)),
        )
        sample_step = max(1, int(self.get_parameter("simplify_step").value))
        turn_inset = max(
            0,
            int(round(float(self.get_parameter("turn_clearance").value) / self.resolution)),
        )
        min_area_cells = max(
            1,
            int(round(float(self.get_parameter("min_region_area").value) / self.resolution ** 2)),
        )
        max_slab_cells = max(
            0,
            int(round(float(self.get_parameter("max_slab_width").value) / self.resolution)),
        )
        robot = robot if robot is not None else self.robot_cell()
        if robot is None:
            self.publish_status("NO_ROBOT_POSE_FOR_COVERAGE")
            return []
        start_escape = self.escape_to_safe(robot)
        if not start_escape:
            self.publish_status("NO_RAW_FREE_ESCAPE_FROM_DOCK")
            return []
        reachable_seed = start_escape[-1]
        planning_free = self.reachable_free_mask(reachable_seed)
        regions = decompose_free_space(
            planning_free,
            self.width,
            self.height,
            min_area_cells=min_area_cells,
            max_slab_width=max_slab_cells,
        )
        if not regions:
            self.publish_status("NO_COVERAGE_REGIONS")
            return []
        self.publish_decomposition(regions)

        centers = []
        for region in regions:
            centers.append(
                min(region.cells, key=lambda cell: self.euclidean(cell, region.centroid))
            )

        costs = [[float("inf")] * len(regions) for _ in regions]
        for i in range(len(regions)):
            costs[i][i] = 0.0
            for j in range(i + 1, len(regions)):
                connector = self.astar(centers[i], centers[j])
                distance = self.path_length(connector)
                costs[i][j] = costs[j][i] = distance

        start_costs = (
            [self.path_length(self.astar(reachable_seed, center)) for center in centers]
            if reachable_seed is not None
            else [0.0] * len(centers)
        )
        exact_limit = max(1, int(self.get_parameter("tsp_exact_limit").value))
        if len(regions) <= exact_limit:
            order = held_karp_order(costs, start_costs)
            solver = "DP"
        else:
            order = nearest_neighbor_order(costs, start_costs)
            solver = "NEAREST"
        if not order:
            self.publish_status("NO_CONNECTED_REGION_ORDER")
            return []

        ordered = []
        current = reachable_seed
        for index in order:
            region_path = boustrophedon_path(
                regions[index], lane_step, sample_step, turn_inset
            )
            if not region_path:
                continue
            if current is not None:
                forward = self.euclidean(current, region_path[0])
                reverse = self.euclidean(current, region_path[-1])
                if reverse < forward:
                    region_path.reverse()
                connector = self.astar(current, region_path[0])
                if not connector:
                    self.publish_status(f"SKIP_UNREACHABLE_REGION:{index}")
                    continue
                ordered.extend(connector[:-1])
            ordered.extend(region_path)
            current = region_path[-1]

        self.publish_status(f"REGIONS_READY:{len(regions)},solver={solver},order={order}")
        return self.remove_duplicate_runs(ordered)

    def reachable_free_mask(self, start):
        """Keep only the collision-free component containing the robot."""
        mask = [False] * len(self.free)
        if start is None or not self.is_free(start):
            return mask
        queue = [start]
        mask[self.index(*start)] = True
        cursor = 0
        while cursor < len(queue):
            current = queue[cursor]
            cursor += 1
            for neighbor in self.neighbors8(current):
                if not self.is_free(neighbor) or mask[self.index(*neighbor)]:
                    continue
                dx = neighbor[0] - current[0]
                dy = neighbor[1] - current[1]
                if dx and dy and (
                    not self.is_free((current[0] + dx, current[1]))
                    or not self.is_free((current[0], current[1] + dy))
                ):
                    continue
                mask[self.index(*neighbor)] = True
                queue.append(neighbor)
        excluded = sum(self.free) - sum(mask)
        if excluded:
            self.get_logger().warn(
                f"Ignoring {excluded} free cells outside the robot's reachable component."
            )
        return mask

    def publish_decomposition(self, regions):
        msg = OccupancyGrid()
        msg.header = self.map.header
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = self.map.info
        data = [-1 if not cell_free else 0 for cell_free in self.free]
        for region in regions:
            value = 1 + (region.region_id * 17) % 98
            for x, y in region.cells:
                data[self.index(x, y)] = value
        msg.data = data
        self.decomposition_pub.publish(msg)

    def path_length(self, cells):
        if not cells:
            return float("inf")
        return sum(self.euclidean(a, b) for a, b in zip(cells, cells[1:]))

    def connect_robot_to_coverage_path(self, coverage_cells, start=None):
        if not coverage_cells:
            return []
        start = start if start is not None else self.robot_cell()
        if start is None:
            return coverage_cells
        escape = [start]
        safe_start = start
        if not self.is_free(start):
            escape = self.escape_to_safe(start)
            if not escape:
                self.publish_status("NO_SAFE_ESCAPE_FROM_START")
                return []
            safe_start = escape[-1]
        if safe_start == coverage_cells[0]:
            return self.remove_duplicate_runs(escape + coverage_cells[1:])
        connector = self.astar(safe_start, coverage_cells[0])
        if not connector:
            self.publish_status("NO_CONNECTOR_TO_COVERAGE_START")
            return []
        return self.remove_duplicate_runs(
            escape + connector[1:] + coverage_cells[1:]
        )

    def escape_to_safe(self, start):
        """Find a short path from a dock pose inside inflation to hard-safe space."""
        if start is None or self.raw_free is None or not self.is_raw_free(start):
            return []
        if self.is_free(start):
            return [start]
        queue = [start]
        parent = {start: None}
        cursor = 0
        while cursor < len(queue):
            current = queue[cursor]
            cursor += 1
            if self.is_free(current):
                path = []
                while current is not None:
                    path.append(current)
                    current = parent[current]
                return list(reversed(path))
            for neighbor in self.neighbors8(current):
                if neighbor in parent or not self.is_raw_free(neighbor):
                    continue
                dx = neighbor[0] - current[0]
                dy = neighbor[1] - current[1]
                if dx and dy and (
                    not self.is_raw_free((current[0] + dx, current[1]))
                    or not self.is_raw_free((current[0], current[1] + dy))
                ):
                    continue
                parent[neighbor] = current
                queue.append(neighbor)
        return []

    def astar_from_start(self, start, goal):
        """Plan normally, with a controlled escape when start lies in inflation."""
        if start is None or goal is None:
            return []
        escape = [start] if self.is_free(start) else self.escape_to_safe(start)
        if not escape:
            return []
        safe_start = escape[-1]
        connector = self.astar(safe_start, goal)
        if not connector:
            return []
        return self.remove_duplicate_runs(escape + connector[1:])

    def remove_duplicate_runs(self, cells):
        result = []
        last = None
        for cell in cells:
            if cell != last:
                result.append(cell)
                last = cell
        return result

    def astar(self, start, goal):
        if start is None or goal is None or not self.is_free(goal):
            return []
        open_set = [(0.0, start)]
        came_from = {}
        g_score = {start: 0.0}
        visited = set()
        while open_set:
            _, current = heapq.heappop(open_set)
            if current in visited:
                continue
            visited.add(current)
            if current == goal:
                return self.reconstruct(came_from, current)
            for neighbor in self.neighbors8(current):
                if not self.is_free(neighbor):
                    continue
                dx = neighbor[0] - current[0]
                dy = neighbor[1] - current[1]
                if dx and dy and (
                    not self.is_free((current[0] + dx, current[1]))
                    or not self.is_free((current[0], current[1] + dy))
                ):
                    continue
                move_cost = math.hypot(neighbor[0] - current[0], neighbor[1] - current[1])
                cost_weight = max(
                    0.0, float(self.get_parameter("astar_cost_weight").value)
                )
                move_cost *= 1.0 + cost_weight * (
                    self.costmap_data[self.index(*neighbor)] / 100.0
                )
                tentative = g_score[current] + move_cost
                if tentative < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative
                    f_score = tentative + self.euclidean(neighbor, goal)
                    heapq.heappush(open_set, (f_score, neighbor))
        return []

    def nearest_free_cell(self, center):
        if center is None:
            return None
        if self.is_free(center):
            return center
        max_radius = max(self.width, self.height)
        cx, cy = center
        for radius in range(1, max_radius):
            candidates = []
            for dx in range(-radius, radius + 1):
                candidates.append((cx + dx, cy - radius))
                candidates.append((cx + dx, cy + radius))
            for dy in range(-radius + 1, radius):
                candidates.append((cx - radius, cy + dy))
                candidates.append((cx + radius, cy + dy))
            valid = [cell for cell in candidates if self.is_free(cell)]
            if valid:
                return min(valid, key=lambda cell: self.euclidean(center, cell))
        return None

    def reconstruct(self, came_from, current):
        path = [current]
        while current in came_from:
            current = came_from[current]
            path.append(current)
        path.reverse()
        return path

    def publish_path(self, cells, status):
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for i, cell in enumerate(cells):
            x, y = self.cell_to_world(cell)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            if i + 1 < len(cells):
                nx, ny = self.cell_to_world(cells[i + 1])
                yaw = math.atan2(ny - y, nx - x)
            else:
                yaw = 0.0
            qx, qy, qz, qw = yaw_to_quat(yaw)
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            path.poses.append(pose)
        self.path_pub.publish(path)
        self.publish_status(f"{status}:{len(cells)}")

    def publish_status(self, text):
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)

    def robot_cell(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_footprint", Time())
        except TransformException as exc:
            self.get_logger().warn(f"Cannot get robot pose: {exc}")
            return None
        return self.world_to_cell(tf.transform.translation.x, tf.transform.translation.y)

    def index(self, x, y):
        return y * self.width + x

    def is_free(self, cell):
        x, y = cell
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return False
        return self.free[self.index(x, y)]

    def is_raw_free(self, cell):
        x, y = cell
        if x < 0 or y < 0 or x >= self.width or y >= self.height:
            return False
        return self.raw_free[self.index(x, y)]

    def world_to_cell(self, x, y):
        cx = int((x - self.origin_x) / self.resolution)
        cy = int((y - self.origin_y) / self.resolution)
        if cx < 0 or cy < 0 or cx >= self.width or cy >= self.height:
            return None
        return (cx, cy)

    def cell_to_world(self, cell):
        x, y = cell
        return (
            self.origin_x + (x + 0.5) * self.resolution,
            self.origin_y + (y + 0.5) * self.resolution,
        )

    def neighbors4(self, cell):
        x, y = cell
        for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
            if 0 <= nx < self.width and 0 <= ny < self.height:
                yield nx, ny

    def neighbors8(self, cell):
        x, y = cell
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = x + dx, y + dy
                if 0 <= nx < self.width and 0 <= ny < self.height:
                    yield nx, ny

    def manhattan(self, a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def euclidean(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])


def main():
    rclpy.init()
    node = CoveragePlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
