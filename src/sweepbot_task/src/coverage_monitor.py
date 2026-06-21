#!/usr/bin/env python3
"""Measure cleaned area from robot motion instead of path-index completion."""
import math

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener


class CoverageMonitor(Node):
    def __init__(self):
        super().__init__("coverage_monitor")
        self.declare_parameter("map_topic", "inflated_map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("cleaning_radius", 0.18)
        self.declare_parameter("update_period", 0.20)
        self.declare_parameter("progress_topic", "sweepbot/coverage_progress")
        self.declare_parameter("coverage_map_topic", "cleaned_map")
        self.declare_parameter("cleanable_min_value", 1)

        self.map = None
        self.cleanable = []
        self.cleaned = []
        self.cleanable_count = 0
        self.cleaned_count = 0
        self.active = False
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_sub = self.create_subscription(
            OccupancyGrid, str(self.get_parameter("map_topic").value), self.on_map, qos
        )
        self.command_sub = self.create_subscription(
            String, "sweepbot/command", self.on_command, 10
        )
        self.progress_pub = self.create_publisher(
            Float32, str(self.get_parameter("progress_topic").value), 10
        )
        self.map_pub = self.create_publisher(
            OccupancyGrid, str(self.get_parameter("coverage_map_topic").value), qos
        )
        self.timer = self.create_timer(
            float(self.get_parameter("update_period").value), self.tick
        )

    def on_map(self, msg):
        geometry_changed = (
            self.map is None
            or self.map.info.width != msg.info.width
            or self.map.info.height != msg.info.height
            or self.map.info.resolution != msg.info.resolution
        )
        self.map = msg
        minimum = int(self.get_parameter("cleanable_min_value").value)
        self.cleanable = [minimum <= value < 100 for value in msg.data]
        self.cleanable_count = sum(self.cleanable)
        if geometry_changed or len(self.cleaned) != len(msg.data):
            self.reset()

    def on_command(self, msg):
        command = msg.data.strip().upper()
        if command == "START_CLEANING":
            self.reset()
            self.active = True
        elif command in ("RETURN_DOCK", "STOP"):
            self.active = False

    def reset(self):
        if self.map is None:
            return
        self.cleaned = [False] * len(self.map.data)
        self.cleaned_count = 0
        self.publish_progress()

    def tick(self):
        if not self.active or self.map is None or not self.cleaned:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                str(self.get_parameter("global_frame").value),
                str(self.get_parameter("base_frame").value),
                Time(),
            )
        except TransformException:
            return
        self.mark_disk(tf.transform.translation.x, tf.transform.translation.y)
        self.publish_progress()
        self.publish_coverage_map()

    def mark_disk(self, world_x, world_y):
        resolution = self.map.info.resolution
        origin = self.map.info.origin.position
        cx = int((world_x - origin.x) / resolution)
        cy = int((world_y - origin.y) / resolution)
        radius = max(0, int(math.ceil(
            float(self.get_parameter("cleaning_radius").value) / resolution
        )))
        radius_sq = (float(self.get_parameter("cleaning_radius").value) / resolution) ** 2
        width, height = self.map.info.width, self.map.info.height
        for y in range(max(0, cy - radius), min(height, cy + radius + 1)):
            for x in range(max(0, cx - radius), min(width, cx + radius + 1)):
                if (x - cx) ** 2 + (y - cy) ** 2 > radius_sq:
                    continue
                index = y * width + x
                if self.cleanable[index] and not self.cleaned[index]:
                    self.cleaned[index] = True
                    self.cleaned_count += 1

    def publish_progress(self):
        msg = Float32()
        msg.data = self.cleaned_count / max(1, self.cleanable_count)
        self.progress_pub.publish(msg)

    def publish_coverage_map(self):
        msg = OccupancyGrid()
        msg.header = self.map.header
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = self.map.info
        msg.data = [
            (100 if was_cleaned else 0) if can_clean else -1
            for can_clean, was_cleaned in zip(self.cleanable, self.cleaned)
        ]
        self.map_pub.publish(msg)


def main():
    rclpy.init()
    node = CoverageMonitor()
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
