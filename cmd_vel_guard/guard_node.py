# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def step_toward(current: float, target: float, max_delta: float) -> float:
    diff = target - current
    if abs(diff) <= max_delta:
        return target
    return current + math.copysign(max_delta, diff)


def is_valid_twist(msg: Twist) -> bool:
    values = (
        msg.linear.x,
        msg.linear.y,
        msg.linear.z,
        msg.angular.x,
        msg.angular.y,
        msg.angular.z,
    )
    return all(math.isfinite(v) for v in values)


class CmdVelGuard(Node):

    def __init__(self) -> None:
        super().__init__('cmd_vel_guard')

        self.max_linear_vel = self._declare_positive_param('max_linear_vel', 0.5)
        self.max_angular_vel = self._declare_positive_param('max_angular_vel', 1.5)
        self.max_linear_accel = self._declare_positive_param('max_linear_accel', 0.5)
        self.max_angular_accel = self._declare_positive_param('max_angular_accel', 2.0)
        self.timeout_sec = self._declare_positive_param('timeout_sec', 0.5)
        self.control_rate = self._declare_positive_param('control_rate', 20.0)

        self.target_linear = 0.0
        self.target_angular = 0.0
        self.current_linear = 0.0
        self.current_angular = 0.0
        self.estop = False
        self.invalid_input = False
        self.last_cmd_time = None
        self.last_update_time = self.get_clock().now()

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.status_pub = self.create_publisher(String, 'guard_status', 10)
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_raw', self.cmd_callback, 10
        )
        self.estop_srv = self.create_service(
            SetBool, 'emergency_stop', self.estop_callback
        )
        self.timer = self.create_timer(
            1.0 / self.control_rate, self.control_callback
        )

    def _declare_positive_param(self, name: str, default: float) -> float:
        self.declare_parameter(name, default)
        value = float(self.get_parameter(name).value)
        if not math.isfinite(value) or value <= 0.0:
            self.get_logger().warn(
                f'Parameter {name} must be positive; using default {default}'
            )
            return default
        return value

    def _publish_output(self, status: str) -> None:
        out = Twist()
        out.linear.x = self.current_linear
        out.angular.z = self.current_angular
        self.cmd_pub.publish(out)

        status_msg = String()
        status_msg.data = status
        self.status_pub.publish(status_msg)

    def cmd_callback(self, msg: Twist) -> None:
        now = self.get_clock().now()
        if not is_valid_twist(msg):
            self.get_logger().warn(
                'Received non-finite velocity command; decelerating to stop'
            )
            self.invalid_input = True
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.last_cmd_time = now
            return

        self.invalid_input = False
        self.last_cmd_time = now
        if not self.estop:
            self.target_linear = clamp(msg.linear.x, self.max_linear_vel)
            self.target_angular = clamp(msg.angular.z, self.max_angular_vel)

    def estop_callback(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        if request.data:
            self.estop = True
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.current_linear = 0.0
            self.current_angular = 0.0
            self._publish_output('ESTOP')
            self.get_logger().warn('Emergency stop activated')
            response.success = True
            response.message = 'Emergency stop activated'
        else:
            self.estop = False
            self.invalid_input = False
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.last_cmd_time = None
            self.get_logger().info('Emergency stop released')
            response.success = True
            response.message = 'Emergency stop released'
        return response

    def control_callback(self) -> None:
        now = self.get_clock().now()
        dt = (now - self.last_update_time).nanoseconds * 1e-9
        dt = max(0.0, min(dt, 0.2))
        self.last_update_time = now

        if self.estop:
            self.current_linear = 0.0
            self.current_angular = 0.0
            self._publish_output('ESTOP')
            return

        if self.last_cmd_time is None:
            status = 'IDLE'
            goal_linear = 0.0
            goal_angular = 0.0
        elif (now - self.last_cmd_time).nanoseconds * 1e-9 > self.timeout_sec:
            status = 'TIMEOUT'
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.invalid_input = False
            goal_linear = 0.0
            goal_angular = 0.0
        elif self.invalid_input:
            status = 'INVALID_INPUT'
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
        self._publish_output(status)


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
