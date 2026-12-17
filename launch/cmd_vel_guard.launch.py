# SPDX-FileCopyrightText: 2026 Kazutoshi Murata
# SPDX-License-Identifier: BSD-3-Clause

import launch
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import launch_ros.actions
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('max_linear_vel', default_value='0.5'),
        DeclareLaunchArgument('max_angular_vel', default_value='1.5'),
        DeclareLaunchArgument('max_linear_accel', default_value='0.5'),
        DeclareLaunchArgument('max_angular_accel', default_value='2.0'),
        DeclareLaunchArgument('timeout_sec', default_value='0.5'),
        DeclareLaunchArgument('control_rate', default_value='20.0'),
    ]

    guard_node = launch_ros.actions.Node(
        package='cmd_vel_guard',
        executable='cmd_vel_guard',
        name='cmd_vel_guard',
        output='screen',
        parameters=[{
            'max_linear_vel': ParameterValue(
                LaunchConfiguration('max_linear_vel'), value_type=float
            ),
            'max_angular_vel': ParameterValue(
                LaunchConfiguration('max_angular_vel'), value_type=float
            ),
            'max_linear_accel': ParameterValue(
                LaunchConfiguration('max_linear_accel'), value_type=float
            ),
            'max_angular_accel': ParameterValue(
                LaunchConfiguration('max_angular_accel'), value_type=float
            ),
            'timeout_sec': ParameterValue(
                LaunchConfiguration('timeout_sec'), value_type=float
            ),
            'control_rate': ParameterValue(
                LaunchConfiguration('control_rate'), value_type=float
            ),
        }],
    )

    return launch.LaunchDescription(args + [guard_node])
