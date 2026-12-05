#!/usr/bin/env python3
"""Launch file for Module A: Mock Sensors + Static IMU TF + Fixed EKF Node."""

import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build launch description for localization stack."""
    launch_dir = os.path.dirname(os.path.abspath(__file__))
    module_dir = os.path.dirname(launch_dir)
    solution_root = os.path.dirname(module_dir)

    default_ekf_params = os.path.join(module_dir, 'ekf_fixed.yaml')
    mock_sensors_script = os.path.join(solution_root, 'resources', 'mock_sensors.py')

    start_mock_sensors = LaunchConfiguration('start_mock_sensors')
    ekf_params_file = LaunchConfiguration('ekf_params_file')

    return LaunchDescription([
        DeclareLaunchArgument(
            'start_mock_sensors',
            default_value='true',
            description='Start resources/mock_sensors.py alongside EKF.',
        ),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=default_ekf_params,
            description='Path to EKF YAML parameter file.',
        ),
        ExecuteProcess(
            cmd=[sys.executable, mock_sensors_script],
            output='screen',
            condition=IfCondition(start_mock_sensors),
        ),
        # mock_sensors.py publishes base_footprint -> base_link (z=0.15).
        # Publish base_link -> imu_link so /imu/data transforms into base_footprint.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_static_tf_publisher',
            arguments=[
                '--x', '0.0',
                '--y', '0.0',
                '--z', '0.05',
                '--roll', '0.0',
                '--pitch', '0.0',
                '--yaw', '0.0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'imu_link',
            ],
            output='screen',
        ),
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_params_file],
        ),
    ])
