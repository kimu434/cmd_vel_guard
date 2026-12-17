# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


class CmdVelGuard(Node):

    def __init__(self) -> None:
        super().__init__('cmd_vel_guard')

        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 1.5)

        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'guard_status', 10)
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_callback, 10
        )

    def cmd_callback(self, msg: Twist) -> None:
        out = Twist()
        out.linear.x = clamp(msg.linear.x, self.max_linear_vel)
        out.angular.z = clamp(msg.angular.z, self.max_angular_vel)
        self.cmd_pub.publish(out)

        status = String()
        status.data = 'ACTIVE'
        self.status_pub.publish(status)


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
