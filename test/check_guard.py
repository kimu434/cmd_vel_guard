#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

import math
import sys
import time

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool


class GuardTester(Node):

    def __init__(self) -> None:
        super().__init__('cmd_vel_guard_tester')
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_raw', 10)
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel', self._cmd_cb, 10
        )
        self.status_sub = self.create_subscription(
            String, 'guard_status', self._status_cb, 10
        )
        self.estop_client = self.create_client(SetBool, 'emergency_stop')

        self.latest_cmd = None
        self.latest_status = None
        self.cmd_history = []

    def _cmd_cb(self, msg: Twist) -> None:
        self.latest_cmd = msg
        self.cmd_history.append((msg.linear.x, msg.angular.z))

    def _status_cb(self, msg: String) -> None:
        self.latest_status = msg.data

    def spin_for(self, duration: float, publish_twist=None) -> None:
        end = time.monotonic() + duration
        while time.monotonic() < end:
            if publish_twist is not None:
                self.cmd_pub.publish(publish_twist)
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, predicate, timeout: float = 5.0, publish_twist=None) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if publish_twist is not None:
                self.cmd_pub.publish(publish_twist)
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def call_estop(self, enable: bool) -> SetBool.Response:
        if not self.estop_client.wait_for_service(timeout_sec=5.0):
            raise AssertionError('emergency_stop service not available')
        req = SetBool.Request()
        req.data = enable
        future = self.estop_client.call_async(req)
        if not self.wait_until(future.done, timeout=5.0):
            raise AssertionError('emergency_stop service call timed out')
        return future.result()


def make_twist(linear_x: float, angular_z: float) -> Twist:
    msg = Twist()
    msg.linear.x = linear_x
    msg.angular.z = angular_z
    return msg


def run_tests(tester: GuardTester) -> None:
    # 1. Initial IDLE state
    ok = tester.wait_until(
        lambda: tester.latest_status == 'IDLE' and tester.latest_cmd is not None,
        timeout=5.0,
    )
    assert ok, f'Expected IDLE on startup, got {tester.latest_status}'
    assert math.isclose(tester.latest_cmd.linear.x, 0.0, abs_tol=1e-6)
    assert math.isclose(tester.latest_cmd.angular.z, 0.0, abs_tol=1e-6)
    print('[PASS] Initial IDLE state')

    # 2. Positive clamping and acceleration ramp
    tester.cmd_history.clear()
    high_cmd = make_twist(1.5, 3.0)
    ok = tester.wait_until(
        lambda: (
            tester.latest_status == 'ACTIVE'
            and tester.latest_cmd is not None
            and math.isclose(tester.latest_cmd.linear.x, 0.5, abs_tol=1e-3)
            and math.isclose(tester.latest_cmd.angular.z, 1.5, abs_tol=1e-3)
        ),
        timeout=3.0,
        publish_twist=high_cmd,
    )
    assert ok, f'Failed to converge to clamped speed: {tester.latest_cmd}'
    intermediate = [vx for vx, _ in tester.cmd_history if 0.05 < vx < 0.45]
    assert len(intermediate) > 0, 'Expected gradual acceleration ramp'
    assert all(vx <= 0.5 + 1e-6 for vx, _ in tester.cmd_history)
    print('[PASS] Positive clamping and acceleration limit')

    # 3. Negative velocity clamping (reverse and right turn)
    neg_cmd = make_twist(-2.0, -4.0)
    ok = tester.wait_until(
        lambda: (
            tester.latest_cmd is not None
            and math.isclose(tester.latest_cmd.linear.x, -0.5, abs_tol=1e-3)
            and math.isclose(tester.latest_cmd.angular.z, -1.5, abs_tol=1e-3)
        ),
        timeout=4.0,
        publish_twist=neg_cmd,
    )
    assert ok, f'Failed negative clamp: {tester.latest_cmd}'
    print('[PASS] Negative velocity clamping')

    # 4. Emergency stop immediately zeros output and blocks new commands
    res = tester.call_estop(True)
    assert res.success, 'E-stop activation failed'
    tester.spin_for(0.3, publish_twist=make_twist(0.4, 0.5))
    assert tester.latest_status == 'ESTOP', f'Expected ESTOP, got {tester.latest_status}'
    assert math.isclose(tester.latest_cmd.linear.x, 0.0, abs_tol=1e-6)
    assert math.isclose(tester.latest_cmd.angular.z, 0.0, abs_tol=1e-6)
    print('[PASS] Emergency stop activation')

    # 5. Emergency stop release returns to IDLE without sudden movement
    res = tester.call_estop(False)
    assert res.success, 'E-stop release failed'
    ok = tester.wait_until(lambda: tester.latest_status == 'IDLE', timeout=2.0)
    assert ok, f'Expected IDLE after E-stop release, got {tester.latest_status}'
    assert math.isclose(tester.latest_cmd.linear.x, 0.0, abs_tol=1e-6)
    print('[PASS] Emergency stop release')

    # 6. NaN and Inf input handling
    ok = tester.wait_until(
        lambda: tester.latest_cmd is not None and tester.latest_cmd.linear.x > 0.15,
        timeout=2.0,
        publish_twist=make_twist(0.3, 0.0),
    )
    assert ok, 'Failed to accelerate before NaN test'

    nan_cmd = make_twist(float('nan'), 0.0)
    ok = tester.wait_until(
        lambda: (
            tester.latest_status == 'INVALID_INPUT'
            and math.isclose(tester.latest_cmd.linear.x, 0.0, abs_tol=1e-3)
        ),
        timeout=3.0,
        publish_twist=nan_cmd,
    )
    assert ok, f'Failed NaN handling: status={tester.latest_status}, cmd={tester.latest_cmd}'

    inf_cmd = make_twist(0.0, float('inf'))
    ok = tester.wait_until(
        lambda: (
            tester.latest_status == 'INVALID_INPUT'
            and math.isclose(tester.latest_cmd.angular.z, 0.0, abs_tol=1e-3)
        ),
        timeout=2.0,
        publish_twist=inf_cmd,
    )
    assert ok, f'Failed Inf handling: status={tester.latest_status}, cmd={tester.latest_cmd}'
    print('[PASS] NaN and Inf input handling')

    # 7. Watchdog timeout deceleration
    ok = tester.wait_until(
        lambda: (
            tester.latest_status == 'ACTIVE'
            and tester.latest_cmd is not None
            and tester.latest_cmd.linear.x > 0.2
        ),
        timeout=2.0,
        publish_twist=make_twist(0.4, 0.5),
    )
    assert ok, 'Failed to move before timeout test'

    ok = tester.wait_until(
        lambda: (
            tester.latest_status == 'TIMEOUT'
            and math.isclose(tester.latest_cmd.linear.x, 0.0, abs_tol=1e-3)
            and math.isclose(tester.latest_cmd.angular.z, 0.0, abs_tol=1e-3)
        ),
        timeout=3.0,
        publish_twist=None,
    )
    assert ok, f'Failed watchdog timeout: status={tester.latest_status}, cmd={tester.latest_cmd}'
    print('[PASS] Watchdog timeout deceleration')


def main() -> int:
    rclpy.init()
    tester = GuardTester()
    try:
        run_tests(tester)
    except AssertionError as exc:
        print(f'[FAIL] {exc}', file=sys.stderr)
        return 1
    finally:
        tester.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('ALL TESTS PASSED')
    return 0


if __name__ == '__main__':
    sys.exit(main())
