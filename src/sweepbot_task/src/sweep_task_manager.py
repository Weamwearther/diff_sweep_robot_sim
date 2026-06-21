#!/usr/bin/env python3
from enum import Enum

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32, String


class TaskState(Enum):
    WAITING_FOR_MAP = "WAITING_FOR_MAP"
    CLEANING = "CLEANING"
    RETURNING_DOCK = "RETURNING_DOCK"
    FINISHED = "FINISHED"
    STOPPED = "STOPPED"


class SweepTaskManager(Node):
    def __init__(self):
        super().__init__("sweep_task_manager")
        self.declare_parameter("autostart", True)
        self.declare_parameter("start_delay_sec", 5.0)
        self.declare_parameter("complete_threshold", 0.995)
        self.declare_parameter("return_complete_threshold", 0.98)
        self.declare_parameter("status_period_sec", 1.0)

        self.state = TaskState.WAITING_FOR_MAP
        self.have_map = False
        self.have_odom = False
        self.last_progress = 0.0
        self.last_path_progress = 0.0
        self.start_time = self.get_clock().now()
        self.clean_command_sent = False
        self.return_command_sent = False

        self.command_pub = self.create_publisher(String, "sweepbot/command", 10)
        self.state_pub = self.create_publisher(String, "sweepbot/task_state", 10)
        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_sub = self.create_subscription(OccupancyGrid, "map", self.on_map, map_qos)
        self.odom_sub = self.create_subscription(Odometry, "odom", self.on_odom, 10)
        self.progress_sub = self.create_subscription(Float32, "sweepbot/coverage_progress", self.on_progress, 10)
        self.path_progress_sub = self.create_subscription(
            Float32, "sweepbot/path_progress", self.on_path_progress, 10
        )
        self.external_cmd_sub = self.create_subscription(String, "sweepbot/task_command", self.on_external_command, 10)
        self.timer = self.create_timer(float(self.get_parameter("status_period_sec").value), self.tick)

    def on_map(self, _msg):
        self.have_map = True

    def on_odom(self, _msg):
        self.have_odom = True

    def on_progress(self, msg):
        self.last_progress = float(msg.data)

    def on_path_progress(self, msg):
        self.last_path_progress = float(msg.data)

    def on_external_command(self, msg):
        command = msg.data.strip().upper()
        if command == "START":
            self.start_cleaning(force=True)
        elif command == "RETURN_DOCK":
            self.start_return(force=True)
        elif command == "STOP":
            self.send_planner_command("STOP")
            self.state = TaskState.STOPPED

    def tick(self):
        self.publish_state()
        if self.state == TaskState.WAITING_FOR_MAP:
            if not self.have_map or not self.have_odom:
                return
            elapsed = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
            if bool(self.get_parameter("autostart").value) and elapsed >= float(self.get_parameter("start_delay_sec").value):
                self.start_cleaning()
        elif self.state == TaskState.CLEANING:
            if self.last_progress >= float(self.get_parameter("complete_threshold").value):
                self.start_return()
        elif self.state == TaskState.RETURNING_DOCK:
            if self.last_path_progress >= float(self.get_parameter("return_complete_threshold").value):
                self.state = TaskState.FINISHED
                self.send_planner_command("STOP")

    def start_cleaning(self, force=False):
        if self.clean_command_sent and not force:
            return
        self.last_progress = 0.0
        self.last_path_progress = 0.0
        self.clean_command_sent = True
        self.return_command_sent = False
        self.state = TaskState.CLEANING
        self.send_planner_command("START_CLEANING")
        self.get_logger().info("Cleaning task started.")

    def start_return(self, force=False):
        if self.return_command_sent and not force:
            return
        self.last_path_progress = 0.0
        self.return_command_sent = True
        self.state = TaskState.RETURNING_DOCK
        self.send_planner_command("RETURN_DOCK")
        self.get_logger().info("Coverage complete, returning to dock.")

    def send_planner_command(self, command):
        msg = String()
        msg.data = command
        self.command_pub.publish(msg)

    def publish_state(self):
        msg = String()
        msg.data = self.state.value
        self.state_pub.publish(msg)


def main():
    rclpy.init()
    node = SweepTaskManager()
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
