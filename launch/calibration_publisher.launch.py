# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Publish a saved calibration as a static TF: calibration_file:=handeye_calibration.yaml

    ros2 launch auto_handeye_calibration calibration_publisher.launch.py calibration_file:=cal.yaml \\
        camera_root_frame:=kinect_1_camera_base

camera_root_frame (optional): root of the camera driver's TF tree; the node then publishes
parent -> camera_root_frame (composed with the driver TF root -> optical) instead of
parent -> optical, so the optical frame keeps a single parent.  See calibration_publisher.py.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

OPTIONAL = {"parent_frame": "", "child_frame": "", "camera_root_frame": "", "tf_timeout": "10.0"}


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument("calibration_file")]
        + [DeclareLaunchArgument(k, default_value=v) for k, v in OPTIONAL.items()]
        + [Node(package="auto_handeye_calibration", executable="calibration_publisher", name="calibration_publisher",
                parameters=[{"calibration_file": LaunchConfiguration("calibration_file"),
                             **{k: ParameterValue(LaunchConfiguration(k),
                                                  value_type=float if k == "tf_timeout" else str)
                                for k in OPTIONAL}}],
                output="screen")]
    )
