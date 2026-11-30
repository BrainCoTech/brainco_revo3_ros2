#!/usr/bin/env python3
"""Launch only the subscriber dashboard; acquisition is started separately."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("hand_side", default_value="right", choices=["left", "right"]),
        DeclareLaunchArgument("refresh_hz", default_value="5.0"),
        DeclareLaunchArgument("stale_after_s", default_value="2.0"),
        # XYZ depth units remain configurable; force units are fixed in the viewer.
        DeclareLaunchArgument("xyz_z_unit", default_value="unverified"),
        Node(package="revo3_driver", executable="vitai_viewer", output="screen",
             parameters=[{
                 "xyz_z_unit": ParameterValue(LaunchConfiguration("xyz_z_unit"), value_type=str),
                 "hand_side": LaunchConfiguration("hand_side"),
                 "refresh_hz": ParameterValue(LaunchConfiguration("refresh_hz"), value_type=float),
                 "stale_after_s": ParameterValue(LaunchConfiguration("stale_after_s"), value_type=float),
             }]),
    ])
