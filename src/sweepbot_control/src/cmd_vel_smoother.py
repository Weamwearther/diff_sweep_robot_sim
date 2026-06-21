#!/usr/bin/env python3
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


def clamp(value, low, high):
    return max(low, min(high, value))


class CmdVelSmoother(Node):
    def __init__(self):
        super().__init__("cmd_vel_smoother")
        self.declare_parameter("input_topic", "cmd_vel_raw")
        self.declare_parameter("output_topic", "cmd_vel")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("max_linear_speed", 0.35)
        self.declare_parameter("max_angular_speed", 1.4)
        self.declare_parameter("max_linear_accel", 0.55)
        self.declare_parameter("max_angular_accel", 2.2)
        self.declare_parameter("command_timeout", 0.6)
        self.declare_parameter("wheel_separation", 0.345)
        self.declare_parameter("wheel_radius", 0.055)
        self.declare_parameter("max_wheel_speed", 9.0)
        self.declare_parameter("wheel_speed_topic", "wheel_speeds")

        self.max_v = float(self.get_parameter("max_linear_speed").value)
        self.max_w = float(self.get_parameter("max_angular_speed").value)
        self.max_a = float(self.get_parameter("max_linear_accel").value)
        self.max_alpha = float(self.get_parameter("max_angular_accel").value)
        self.timeout = float(self.get_parameter("command_timeout").value)
        self.rate_hz = float(self.get_parameter("rate_hz").value)

        self.target = Twist()
        self.current = Twist()
        self.last_cmd_time = self.get_clock().now()
        self.last_tick = self.get_clock().now()

        self.sub = self.create_subscription(
            Twist,
            str(self.get_parameter("input_topic").value),
            self.on_cmd,
            10,
        )
        self.pub = self.create_publisher(Twist, str(self.get_parameter("output_topic").value), 10)
        self.wheel_pub = self.create_publisher(
            Float32MultiArray, str(self.get_parameter("wheel_speed_topic").value), 10
        )
        self.timer = self.create_timer(1.0 / self.rate_hz, self.tick)

    def on_cmd(self, msg):
        self.target.linear.x = clamp(msg.linear.x, -self.max_v, self.max_v)
        self.target.angular.z = clamp(msg.angular.z, -self.max_w, self.max_w)
        self.last_cmd_time = self.get_clock().now()

    def slew(self, current, target, max_delta):
        return current + clamp(target - current, -max_delta, max_delta)

    def tick(self):
        now = self.get_clock().now()
        dt = max(1.0 / self.rate_hz, (now - self.last_tick).nanoseconds * 1e-9)
        self.last_tick = now

        if (now - self.last_cmd_time).nanoseconds * 1e-9 > self.timeout:
            target_v = 0.0
            target_w = 0.0
        else:
            target_v = self.target.linear.x
            target_w = self.target.angular.z

        self.current.linear.x = self.slew(self.current.linear.x, target_v, self.max_a * dt)
        self.current.angular.z = self.slew(self.current.angular.z, target_w, self.max_alpha * dt)

        if math.isclose(self.current.linear.x, 0.0, abs_tol=1e-4):
            self.current.linear.x = 0.0
        if math.isclose(self.current.angular.z, 0.0, abs_tol=1e-4):
            self.current.angular.z = 0.0
        left, right = self.wheel_speeds(
            self.current.linear.x, self.current.angular.z
        )
        max_wheel_speed = max(0.01, float(self.get_parameter("max_wheel_speed").value))
        peak = max(abs(left), abs(right))
        if peak > max_wheel_speed:
            scale = max_wheel_speed / peak
            self.current.linear.x *= scale
            self.current.angular.z *= scale
            left *= scale
            right *= scale
        self.pub.publish(self.current)
        wheels = Float32MultiArray()
        wheels.data = [left, right]
        self.wheel_pub.publish(wheels)

    def wheel_speeds(self, linear, angular):
        separation = float(self.get_parameter("wheel_separation").value)
        radius = max(1e-6, float(self.get_parameter("wheel_radius").value))
        left_linear = linear - 0.5 * separation * angular
        right_linear = linear + 0.5 * separation * angular
        return left_linear / radius, right_linear / radius


def main():
    rclpy.init()
    node = CmdVelSmoother()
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
