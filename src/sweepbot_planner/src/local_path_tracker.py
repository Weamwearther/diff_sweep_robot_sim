#!/usr/bin/env python3
"""Path tracking local planner with laser-based dynamic obstacle avoidance.

The node keeps the project's lightweight topic interface, but replaces the old
front-sector stop rule with a small Dynamic Window Approach (DWA) planner.  It
samples feasible differential-drive commands, simulates each command, rejects
colliding trajectories, and scores the remaining trajectories against the
global path, heading, clearance, and forward speed.
"""
import math
import heapq

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class LocalPathTracker(Node):
    def __init__(self):
        super().__init__("local_path_tracker")
        defaults = {
            "path_topic": "global_path",
            "cmd_vel_topic": "cmd_vel_raw",
            "scan_topic": "scan",
            "local_trajectory_topic": "local_trajectory",
            "local_costmap_topic": "local_costmap",
            "global_costmap_topic": "inflated_map",
            "static_lethal_cost": 100,
            "static_cost_weight": 2.0,
            "path_progress_topic": "sweepbot/path_progress",
            "base_frame": "base_footprint",
            "global_frame": "map",
            "lookahead_distance": 0.65,
            "corner_angle_threshold": 1.20,
            "corner_slowdown_distance": 0.55,
            "corner_stop_distance": 0.08,
            "heading_stop_angle": 1.05,
            "turn_exit_angle": 0.18,
            "turn_kp": 1.8,
            "waypoint_tolerance": 0.09,
            "path_search_window": 30,
            "path_reference_window": 15,
            "goal_tolerance": 0.12,
            "max_linear_speed": 0.24,
            "max_angular_speed": 0.9,
            "max_linear_accel": 0.45,
            "max_angular_accel": 2.2,
            "min_turn_radius": 0.18,
            "control_period": 0.10,
            "simulation_time": 1.6,
            "simulation_step": 0.10,
            "linear_samples": 7,
            "angular_samples": 17,
            "robot_radius": 0.265,
            "safety_margin": 0.035,
            "laser_max_range": 3.0,
            "scan_timeout": 0.6,
            "local_costmap_size": 4.0,
            "local_costmap_resolution": 0.05,
            "local_inflation_radius": 0.40,
            "path_weight": 4.0,
            "goal_weight": 1.5,
            "heading_weight": 1.0,
            "clearance_weight": 0.8,
            "speed_weight": 0.45,
            "turning_weight": 0.35,
            "stuck_timeout": 2.0,
            "recovery_backup_speed": 0.07,
            "recovery_backup_duration": 1.0,
            "recovery_turn_duration": 1.5,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.path = []
        self.global_costmap = None
        self.robot_world_pose = None
        self.enforce_static_costmap = False
        self.turning_in_place = False
        self.path_frame = str(self.get_parameter("global_frame").value)
        self.current_index = 0
        self.scan_points = []
        self.last_scan_time = None
        self.active = False
        self.current_v = 0.0
        self.current_w = 0.0
        self.no_motion_since = None
        self.turning_in_place = False
        self.last_status = None
        self.last_command_log_time = None
        self.last_progress_index = 0
        self.last_progress_time = self.get_clock().now()
        self.recovery_start = None
        self.recovery_turn_sign = 1.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.path_sub = self.create_subscription(
            Path, str(self.get_parameter("path_topic").value), self.on_path, 1
        )
        self.scan_sub = self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self.on_scan,
            qos_profile_sensor_data,
        )
        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.global_costmap_sub = self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter("global_costmap_topic").value),
            self.on_global_costmap,
            map_qos,
        )
        self.cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter("cmd_vel_topic").value), 10
        )
        self.trajectory_pub = self.create_publisher(
            Path, str(self.get_parameter("local_trajectory_topic").value), 10
        )
        self.local_costmap_pub = self.create_publisher(
            OccupancyGrid,
            str(self.get_parameter("local_costmap_topic").value),
            10,
        )
        self.progress_pub = self.create_publisher(
            Float32, str(self.get_parameter("path_progress_topic").value), 10
        )
        self.status_pub = self.create_publisher(String, "sweepbot/tracker_status", 10)
        self.timer = self.create_timer(float(self.get_parameter("control_period").value), self.tick)
        self.get_logger().info("DWA local planner ready.")

    def on_path(self, msg):
        self.path_frame = msg.header.frame_id or str(self.get_parameter("global_frame").value)
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.current_index = 0
        self.active = bool(self.path)
        self.no_motion_since = None
        self.turning_in_place = False
        self.last_progress_index = 0
        self.last_progress_time = self.get_clock().now()
        self.recovery_start = None
        self.publish_status(f"PATH_RECEIVED:{len(self.path)}")
        if not self.active:
            self.stop()

    def on_scan(self, msg):
        raw_points = []
        limit = float(self.get_parameter("laser_max_range").value)
        for i, distance in enumerate(msg.ranges):
            if not math.isfinite(distance) or distance < msg.range_min:
                continue
            if distance > limit:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            raw_points.append((distance * math.cos(angle), distance * math.sin(angle)))

        base_frame = str(self.get_parameter("base_frame").value)
        scan_frame = msg.header.frame_id or base_frame
        if scan_frame != base_frame:
            try:
                transform = self.tf_buffer.lookup_transform(
                    base_frame, scan_frame, Time.from_msg(msg.header.stamp)
                )
            except TransformException:
                try:
                    transform = self.tf_buffer.lookup_transform(
                        base_frame, scan_frame, Time()
                    )
                except TransformException as exc:
                    self.publish_status(f"NO_SCAN_TF:{scan_frame}->{base_frame}")
                    self.get_logger().warn(f"Cannot transform laser scan: {exc}")
                    return
            tx = transform.transform.translation.x
            ty = transform.transform.translation.y
            angle = yaw_from_quat(transform.transform.rotation)
            cosine, sine = math.cos(angle), math.sin(angle)
            points = [
                (tx + cosine * x - sine * y, ty + sine * x + cosine * y)
                for x, y in raw_points
            ]
        else:
            points = raw_points
        self.scan_points = points
        self.last_scan_time = self.get_clock().now()
        self.publish_local_costmap(msg)

    def on_global_costmap(self, msg):
        self.global_costmap = msg

    def publish_local_costmap(self, scan):
        base_frame = str(self.get_parameter("base_frame").value)
        try:
            transform = self.tf_buffer.lookup_transform(
                self.path_frame, base_frame, Time()
            )
        except TransformException:
            return
        robot_x = transform.transform.translation.x
        robot_y = transform.transform.translation.y
        robot_yaw = yaw_from_quat(transform.transform.rotation)

        resolution = float(self.get_parameter("local_costmap_resolution").value)
        map_size = float(self.get_parameter("local_costmap_size").value)
        width = max(10, int(round(map_size / resolution)))
        height = width
        origin_x = robot_x - 0.5 * width * resolution
        origin_y = robot_y - 0.5 * height * resolution
        obstacle = [False] * (width * height)

        for px, py in self.scan_points:
            world_x = robot_x + math.cos(robot_yaw) * px - math.sin(robot_yaw) * py
            world_y = robot_y + math.sin(robot_yaw) * px + math.cos(robot_yaw) * py
            cell_x = int((world_x - origin_x) / resolution)
            cell_y = int((world_y - origin_y) / resolution)
            if 0 <= cell_x < width and 0 <= cell_y < height:
                obstacle[cell_y * width + cell_x] = True

        inflation_radius = float(self.get_parameter("local_inflation_radius").value)
        lethal_radius = (
            float(self.get_parameter("robot_radius").value)
            + float(self.get_parameter("safety_margin").value)
        )
        distances = [float("inf")] * len(obstacle)
        queue = []
        for index, occupied in enumerate(obstacle):
            if occupied:
                distances[index] = 0.0
                heapq.heappush(queue, (0.0, index))

        while queue:
            distance, index = heapq.heappop(queue)
            if distance > distances[index] or distance >= inflation_radius:
                continue
            x, y = index % width, index // width
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < width and 0 <= ny < height):
                    continue
                neighbor = ny * width + nx
                candidate = distance + resolution * math.hypot(dx, dy)
                if candidate < distances[neighbor] and candidate <= inflation_radius:
                    distances[neighbor] = candidate
                    heapq.heappush(queue, (candidate, neighbor))

        costs = [0] * len(obstacle)
        for index, distance in enumerate(distances):
            if not math.isfinite(distance):
                continue
            if distance <= lethal_radius:
                costs[index] = 100
            else:
                ratio = (inflation_radius - distance) / max(
                    resolution, inflation_radius - lethal_radius
                )
                costs[index] = max(1, min(99, int(round(99.0 * ratio))))

        # Overlay the static global inflation layer so RViz shows the same
        # hard constraints that the DWA trajectory checker uses.
        for y in range(height):
            world_y = origin_y + (y + 0.5) * resolution
            for x in range(width):
                world_x = origin_x + (x + 0.5) * resolution
                static_cost = self.global_cost_at_world(world_x, world_y)
                if static_cost is not None:
                    index = y * width + x
                    costs[index] = max(costs[index], static_cost)

        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = self.path_frame
        grid.info.resolution = resolution
        grid.info.width = width
        grid.info.height = height
        grid.info.origin.position.x = origin_x
        grid.info.origin.position.y = origin_y
        grid.info.origin.orientation.w = 1.0
        grid.info.origin.orientation.w = 1.0
        grid.data = costs
        self.local_costmap_pub.publish(grid)

    def tick(self):
        if not self.active or not self.path:
            return
        scan_timeout = float(self.get_parameter("scan_timeout").value)
        if self.last_scan_time is None or (
            self.get_clock().now() - self.last_scan_time
        ).nanoseconds * 1e-9 > scan_timeout:
            self.stop()
            self.publish_status("WAITING_FOR_SCAN")
            return
        pose = self.robot_pose()
        if pose is None:
            self.stop()
            return
        rx, ry, yaw = pose
        self.robot_world_pose = pose
        current_static_cost = self.global_cost_at_world(rx, ry)
        lethal = int(self.get_parameter("static_lethal_cost").value)
        self.enforce_static_costmap = (
            current_static_cost is not None and current_static_cost < lethal
        )
        goal_tolerance = float(self.get_parameter("goal_tolerance").value)

        self.update_path_index(rx, ry)
        if self.current_index > self.last_progress_index:
            self.last_progress_index = self.current_index
            self.last_progress_time = self.get_clock().now()
            self.recovery_start = None

        gx, gy = self.path[-1]
        if self.current_index >= len(self.path) - 1 and math.hypot(gx - rx, gy - ry) <= goal_tolerance:
            self.stop()
            self.active = False
            self.publish_progress(1.0)
            self.publish_status("GOAL_REACHED")
            return

        target = self.lookahead_target(rx, ry)
        target_local = self.to_local(target[0], target[1], rx, ry, yaw)
        heading_error = math.atan2(target_local[1], target_local[0])
        stalled_for = (
            self.get_clock().now() - self.last_progress_time
        ).nanoseconds * 1e-9
        if self.recovery_start is not None or stalled_for >= float(
            self.get_parameter("stuck_timeout").value
        ):
            if self.execute_stuck_recovery(heading_error):
                self.publish_progress(self.current_index / max(1, len(self.path) - 1))
                return
        speed_cap = self.corner_speed_cap(rx, ry)
        if abs(heading_error) >= float(self.get_parameter("heading_stop_angle").value):
            self.turning_in_place = True
        if self.turning_in_place:
            if abs(heading_error) <= float(self.get_parameter("turn_exit_angle").value):
                self.turning_in_place = False
            else:
                self.execute_turn_in_place(heading_error)
                self.publish_progress(self.current_index / max(1, len(self.path) - 1))
                return
        reference_window = max(
            5, int(self.get_parameter("path_reference_window").value)
        )
        reference_local = [
            self.to_local(px, py, rx, ry, yaw)
            for px, py in self.path[
                self.current_index:min(
                    len(self.path), self.current_index + reference_window
                )
            ]
        ]
        best = self.choose_velocity(target_local, reference_local, speed_cap)
        if best is None:
            self.stop()
            self.publish_status("BLOCKED_NO_SAFE_TRAJECTORY")
            return

        v, w, trajectory = best
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)
        self.current_v, self.current_w = v, w
        self.publish_trajectory(trajectory, rx, ry, yaw)
        self.publish_progress(self.current_index / max(1, len(self.path) - 1))
        self.publish_status("AVOIDING" if abs(w) > 0.65 and v < 0.12 else "TRACKING")
        now = self.get_clock().now()
        if self.last_command_log_time is None or (
            now - self.last_command_log_time
        ).nanoseconds * 1e-9 >= 2.0:
            self.get_logger().info(f"LOCAL_CMD:v={v:.3f},w={w:.3f}")
            self.last_command_log_time = now

    def lookahead_target(self, rx, ry):
        lookahead = float(self.get_parameter("lookahead_distance").value)
        target_index = self.current_index
        accumulated = 0.0
        while target_index < len(self.path) - 1:
            x0, y0 = self.path[target_index]
            x1, y1 = self.path[target_index + 1]
            accumulated += math.hypot(x1 - x0, y1 - y0)
            target_index += 1
            if self.is_sharp_corner(target_index):
                break
            if accumulated >= lookahead:
                break
        return self.path[target_index]

    def is_sharp_corner(self, index):
        if index <= 0 or index >= len(self.path) - 1:
            return False
        ax = self.path[index][0] - self.path[index - 1][0]
        ay = self.path[index][1] - self.path[index - 1][1]
        bx = self.path[index + 1][0] - self.path[index][0]
        by = self.path[index + 1][1] - self.path[index][1]
        norm_a = math.hypot(ax, ay)
        norm_b = math.hypot(bx, by)
        if norm_a < 1e-6 or norm_b < 1e-6:
            return False
        cosine = max(-1.0, min(1.0, (ax * bx + ay * by) / (norm_a * norm_b)))
        return math.acos(cosine) >= float(
            self.get_parameter("corner_angle_threshold").value
        )

    def corner_speed_cap(self, rx, ry):
        max_v = float(self.get_parameter("max_linear_speed").value)
        if not self.path or self.current_index >= len(self.path) - 1:
            return 0.0
        distance = math.hypot(
            self.path[self.current_index][0] - rx,
            self.path[self.current_index][1] - ry,
        )
        corner_distance = None
        for index in range(self.current_index + 1, len(self.path) - 1):
            distance += math.hypot(
                self.path[index][0] - self.path[index - 1][0],
                self.path[index][1] - self.path[index - 1][1],
            )
            if self.is_sharp_corner(index):
                corner_distance = distance
                break
        slowdown = max(
            0.01, float(self.get_parameter("corner_slowdown_distance").value)
        )
        if corner_distance is None or corner_distance >= slowdown:
            return max_v
        stop_distance = max(
            0.0, float(self.get_parameter("corner_stop_distance").value)
        )
        accel = max(0.01, float(self.get_parameter("max_linear_accel").value))
        braking_cap = math.sqrt(
            2.0 * accel * max(0.0, corner_distance - stop_distance)
        )
        return min(max_v, braking_cap)

    def update_path_index(self, rx, ry):
        """Advance monotonically, one path segment at a time.

        A broad nearest-point search is unsafe for lawnmower coverage paths:
        the adjacent sweep row is spatially close and can be selected before
        the current row reaches its end. Segment projection preserves the path
        ordering while still advancing past waypoints that were cut slightly.
        """
        if not self.path:
            return
        search_start = max(0, self.current_index - 3)
        if self.current_index == 0:
            # Only use a short initial acquisition window. Once acquired, all
            # progress is strictly segment ordered.
            search_end = min(len(self.path), 8)
            nearest = min(
                range(search_start, search_end),
                key=lambda i: math.hypot(self.path[i][0] - rx, self.path[i][1] - ry),
            )
            self.current_index = nearest

        max_steps = max(5, int(self.get_parameter("path_search_window").value))
        for _ in range(max_steps):
            if self.current_index >= len(self.path) - 1:
                break
            x0, y0 = self.path[self.current_index]
            x1, y1 = self.path[self.current_index + 1]
            sx, sy = x1 - x0, y1 - y0
            length_sq = sx * sx + sy * sy
            if length_sq < 1e-9:
                self.current_index += 1
                continue
            projection = ((rx - x0) * sx + (ry - y0) * sy) / length_sq
            current_distance = math.hypot(rx - x0, ry - y0)
            next_distance = math.hypot(rx - x1, ry - y1)
            waypoint_tolerance = float(self.get_parameter("waypoint_tolerance").value)
            if (
                next_distance <= waypoint_tolerance
                or projection >= 0.5
                or next_distance < current_distance
            ):
                self.current_index += 1
            else:
                break

    def execute_turn_in_place(self, heading_error):
        period = float(self.get_parameter("control_period").value)
        max_accel = float(self.get_parameter("max_linear_accel").value)
        max_alpha = float(self.get_parameter("max_angular_accel").value)
        max_w = float(self.get_parameter("max_angular_speed").value)
        if self.current_v > 0.02:
            self.current_v = max(0.0, self.current_v - max_accel * period)
            self.current_w += max(
                -max_alpha * period,
                min(max_alpha * period, -self.current_w),
            )
            command = Twist()
            self.cmd_pub.publish(command)
            self.publish_status("TURN_BRAKING")
            return
        desired_w = max(
            -max_w,
            min(
                max_w,
                float(self.get_parameter("turn_kp").value) * heading_error,
            ),
        )
        self.current_w += max(
            -max_alpha * period,
            min(max_alpha * period, desired_w - self.current_w),
        )
        self.current_v = 0.0
        command = Twist()
        command.angular.z = self.current_w
        self.cmd_pub.publish(command)
        self.publish_status("TURN_IN_PLACE")

    def execute_stuck_recovery(self, heading_error):
        """Back out of a concave corner, rotate, then retry path tracking."""
        now = self.get_clock().now()
        if self.recovery_start is None:
            self.recovery_start = now
            self.recovery_turn_sign = self.choose_recovery_turn_sign(heading_error)
            self.turning_in_place = False
        elapsed = (now - self.recovery_start).nanoseconds * 1e-9
        backup_duration = float(
            self.get_parameter("recovery_backup_duration").value
        )
        turn_duration = float(self.get_parameter("recovery_turn_duration").value)

        if elapsed < backup_duration:
            speed = -abs(float(self.get_parameter("recovery_backup_speed").value))
            trajectory, _ = self.simulate(speed, 0.0)
            if trajectory is not None:
                command = Twist()
                command.linear.x = speed
                self.cmd_pub.publish(command)
                self.current_v = speed
                self.current_w = 0.0
                self.publish_status("RECOVERY_BACKUP")
                return True

        if elapsed < backup_duration + turn_duration:
            max_w = float(self.get_parameter("max_angular_speed").value)
            desired_w = self.recovery_turn_sign * min(0.55, max_w)
            trajectory, _ = self.simulate(0.0, desired_w)
            if trajectory is not None:
                command = Twist()
                command.angular.z = desired_w
                self.cmd_pub.publish(command)
                self.current_v = 0.0
                self.current_w = desired_w
                self.publish_status("RECOVERY_TURN")
                return True

        self.cmd_pub.publish(Twist())
        self.current_v = 0.0
        self.current_w = 0.0
        self.recovery_start = None
        self.last_progress_time = now
        self.publish_status("RECOVERY_RETRY")
        return True

    def choose_recovery_turn_sign(self, heading_error):
        if abs(heading_error) > 0.2:
            return 1.0 if heading_error > 0.0 else -1.0
        collision_radius = (
            float(self.get_parameter("robot_radius").value)
            + float(self.get_parameter("safety_margin").value)
        )
        left = min(
            (math.hypot(x, y) - collision_radius for x, y in self.scan_points if y >= 0.0),
            default=float("inf"),
        )
        right = min(
            (math.hypot(x, y) - collision_radius for x, y in self.scan_points if y < 0.0),
            default=float("inf"),
        )
        return 1.0 if left >= right else -1.0

    def choose_velocity(self, target, reference_path, speed_cap=None):
        period = float(self.get_parameter("control_period").value)
        max_v = float(self.get_parameter("max_linear_speed").value)
        max_w = float(self.get_parameter("max_angular_speed").value)
        max_dv = float(self.get_parameter("max_linear_accel").value) * period
        max_dw = float(self.get_parameter("max_angular_accel").value) * period
        v_min = max(0.0, self.current_v - max_dv)
        desired_max = max_v if speed_cap is None else max(0.0, min(max_v, speed_cap))
        v_max = max(v_min, min(desired_max, self.current_v + max_dv))
        w_min = max(-max_w, self.current_w - max_dw)
        w_max = min(max_w, self.current_w + max_dw)
        linear_samples = max(2, int(self.get_parameter("linear_samples").value))
        angular_samples = max(3, int(self.get_parameter("angular_samples").value))

        velocities = [v_min + (v_max - v_min) * i / (linear_samples - 1) for i in range(linear_samples)]
        angulars = [w_min + (w_max - w_min) * i / (angular_samples - 1) for i in range(angular_samples)]
        if w_min <= 0.0 <= w_max:
            angulars.append(0.0)

        best = None
        best_score = -float("inf")
        for v in velocities:
            for w in angulars:
                min_radius = max(0.0, float(self.get_parameter("min_turn_radius").value))
                if min_radius > 0.0 and abs(v) > 1e-3 and abs(w) > abs(v) / min_radius:
                    continue
                trajectory, clearance = self.simulate(v, w)
                if trajectory is None:
                    continue
                score = self.score_trajectory(
                    trajectory, clearance, v, w, target, reference_path
                )
                if score > best_score:
                    best_score = score
                    best = (v, w, trajectory)
        return best

    def simulate(self, v, w):
        horizon = float(self.get_parameter("simulation_time").value)
        dt = float(self.get_parameter("simulation_step").value)
        collision_radius = (
            float(self.get_parameter("robot_radius").value)
            + float(self.get_parameter("safety_margin").value)
        )
        x = y = theta = 0.0
        trajectory = [(x, y, theta)]
        initial_clearance = self.clearance_at(0.0, 0.0, collision_radius)
        min_clearance = initial_clearance
        previous_clearance = initial_clearance
        steps = max(1, int(math.ceil(horizon / dt)))
        for _ in range(steps):
            x += v * math.cos(theta) * dt
            y += v * math.sin(theta) * dt
            theta = normalize_angle(theta + w * dt)
            trajectory.append((x, y, theta))
            if self.enforce_static_costmap:
                static_cost = self.global_cost_at_local(x, y)
                if static_cost is not None and static_cost >= int(
                    self.get_parameter("static_lethal_cost").value
                ):
                    return None, 0.0
            position_clearance = self.clearance_at(x, y, collision_radius)
            min_clearance = min(min_clearance, position_clearance)
            if position_clearance <= 0.0 and abs(v) > 1e-4:
                # If the conservative footprint already overlaps an obstacle,
                # permit only motion that monotonically increases clearance.
                # This lets the robot leave a wall-adjacent dock without ever
                # accepting a trajectory that moves deeper into the obstacle.
                if initial_clearance >= 0.0 or position_clearance < previous_clearance - 0.002:
                    return None, 0.0
            previous_clearance = position_clearance
        return trajectory, min(min_clearance, 2.0)

    def clearance_at(self, x, y, collision_radius):
        if not self.scan_points:
            return float("inf")
        return min(
            math.hypot(ox - x, oy - y) - collision_radius
            for ox, oy in self.scan_points
        )

    def global_cost_at_local(self, x, y):
        if self.robot_world_pose is None:
            return None
        rx, ry, yaw = self.robot_world_pose
        world_x = rx + math.cos(yaw) * x - math.sin(yaw) * y
        world_y = ry + math.sin(yaw) * x + math.cos(yaw) * y
        return self.global_cost_at_world(world_x, world_y)

    def global_cost_at_world(self, world_x, world_y):
        if self.global_costmap is None:
            return None
        info = self.global_costmap.info
        x = int((world_x - info.origin.position.x) / info.resolution)
        y = int((world_y - info.origin.position.y) / info.resolution)
        if x < 0 or y < 0 or x >= info.width or y >= info.height:
            return 100
        value = self.global_costmap.data[y * info.width + x]
        return 100 if value < 0 else int(value)

    def score_trajectory(self, trajectory, clearance, v, w, target, reference_path):
        x, y, theta = trajectory[-1]
        tx, ty = target
        target_distance = math.hypot(tx - x, ty - y)
        target_heading = math.atan2(ty - y, tx - x)
        heading_error = abs(normalize_angle(target_heading - theta))
        path_distance = min(
            (math.hypot(px - x, py - y) for px, py in reference_path),
            default=target_distance,
        )
        max_v = max(0.01, float(self.get_parameter("max_linear_speed").value))
        static_cost = self.global_cost_at_local(x, y) or 0
        return (
            -float(self.get_parameter("path_weight").value) * path_distance
            -float(self.get_parameter("goal_weight").value) * target_distance
            -float(self.get_parameter("heading_weight").value) * heading_error
            +float(self.get_parameter("clearance_weight").value) * clearance
            +float(self.get_parameter("speed_weight").value) * (v / max_v)
            -float(self.get_parameter("turning_weight").value) * abs(w)
            -float(self.get_parameter("static_cost_weight").value) * static_cost / 100.0
        )

    @staticmethod
    def to_local(x, y, rx, ry, yaw):
        dx, dy = x - rx, y - ry
        return (
            math.cos(yaw) * dx + math.sin(yaw) * dy,
            -math.sin(yaw) * dx + math.cos(yaw) * dy,
        )

    def robot_pose(self):
        base_frame = str(self.get_parameter("base_frame").value)
        try:
            tf = self.tf_buffer.lookup_transform(self.path_frame, base_frame, Time())
        except TransformException as exc:
            self.publish_status(f"NO_TF:{self.path_frame}->{base_frame}")
            self.get_logger().warn(f"Cannot transform {self.path_frame}->{base_frame}: {exc}")
            return None
        trans = tf.transform.translation
        return trans.x, trans.y, yaw_from_quat(tf.transform.rotation)

    def publish_trajectory(self, trajectory, rx, ry, yaw):
        path = Path()
        path.header.frame_id = self.path_frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, theta in trajectory:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = rx + math.cos(yaw) * x - math.sin(yaw) * y
            pose.pose.position.y = ry + math.sin(yaw) * x + math.cos(yaw) * y
            world_yaw = yaw + theta
            pose.pose.orientation.z = math.sin(world_yaw * 0.5)
            pose.pose.orientation.w = math.cos(world_yaw * 0.5)
            path.poses.append(pose)
        self.trajectory_pub.publish(path)

    def publish_progress(self, value):
        msg = Float32()
        msg.data = float(max(0.0, min(1.0, value)))
        self.progress_pub.publish(msg)

    def publish_status(self, value):
        msg = String()
        msg.data = value
        self.status_pub.publish(msg)
        if value != self.last_status:
            self.get_logger().info(value)
            self.last_status = value

    def stop(self):
        self.current_v = 0.0
        self.current_w = 0.0
        self.cmd_pub.publish(Twist())


def main():
    rclpy.init()
    node = LocalPathTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
