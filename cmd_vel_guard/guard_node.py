# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def step_toward(current: float, target: float, max_delta: float) -> float:
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


class CmdVelGuard(Node):

    def __init__(self) -> None:
        super().__init__('cmd_vel_guard')

        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('max_linear_accel', 0.5)
        self.declare_parameter('max_angular_accel', 2.0)
        self.declare_parameter('timeout_sec', 0.5)
        self.declare_parameter('control_rate', 20.0)

        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.max_linear_accel = float(self.get_parameter('max_linear_accel').value)
        self.max_angular_accel = float(self.get_parameter('max_angular_accel').value)
        self.timeout_sec = float(self.get_parameter('timeout_sec').value)
        self.control_rate = float(self.get_parameter('control_rate').value)

        self.target_linear = 0.0
        self.target_angular = 0.0
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.last_cmd_time = None
        self.last_update_time = self.get_clock().now()

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'guard_status', 10)
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_callback, 10
        )
        self.timer = self.create_timer(
            1.0 / self.control_rate, self.control_callback
        )

    def cmd_callback(self, msg: Twist) -> None:
        self.last_cmd_time = self.get_clock().now()
        self.target_linear = clamp(msg.linear.x, self.max_linear_vel)
        self.target_angular = clamp(msg.angular.z, self.max_angular_vel)

    def control_callback(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds * 1e-9
        dt = max(0.0, min(dt, 0.2))
        self.last_update_time = now

        if self.last_cmd_time is None:
            status = 'IDLE'
            goal_linear = 0.0
            goal_angular = 0.0
        elif (now - self.last_cmd_time).nanoseconds * 1e-9 > self.timeout_sec:
            status = 'TIMEOUT'
            self.target_linear = 0.0
            self.target_angular = 0.0
            goal_linear = 0.0
            goal_angular = 0.0
        else:
            status = 'ACTIVE'
            goal_linear = self.target_linear
            goal_angular = self.target_angular

        self.current_linear = step_toward(
            self.current_linear, goal_linear, self.max_linear_accel * dt
        )
        self.current_angular = step_toward(
            self.current_angular, goal_angular, self.max_angular_accel * dt
        )

        out = Twist()
        out.linear.x = self.current_linear
        out.angular.z = self.current_angular
        self.cmd_pub.publish(out)

        status_msg = String()
        status_msg.data = status
        self.status_pub.publish(status_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
