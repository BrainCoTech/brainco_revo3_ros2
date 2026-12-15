#!/usr/bin/env python3
"""Shared acquisition entry for dual-hand launch or standalone use; no GUI.

The single-hand revo3_system.launch.py creates the same node directly.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare("revo3_driver"), "config", "vitai_sensor.yaml",
    ])
    return LaunchDescription([
        DeclareLaunchArgument(
            "vitai_config_file", default_value=default_config,
            description="Absolute ViTai sensor YAML path; defaults to the installed package config.",
        ),
        Node(
            package="revo3_driver",
            executable="vitai_sensor_node",
            name="vitai_sensor",
            # ROS status/errors stay on screen; SDK/libjpeg stderr remains
            # in a separate launch log, without repetitive console output.
            additional_env={"RCUTILS_LOGGING_USE_STDOUT": "1"},
            output={"stdout": ["screen", "log"], "stderr": "own_log"},
            parameters=[LaunchConfiguration("vitai_config_file")],
        ),
    ])
