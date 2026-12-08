# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Built-in fiducial detector (optional TF source; any tracker publishing camera->marker TF works).

    ros2 launch auto_handeye_calibration fiducial_detector.launch.py image_topic:=/rgb/image_raw \\
        camera_info_topic:=/rgb/camera_info target_file:=my_robot.yaml marker_frame:=calibration_target

target_file: a profile (detection.target), a generate_board *_target.yaml or a bare target definition;
unknown or missing target keys stop the node with a message naming the key.  Parameters are
read-only (read once at start-up): relaunch to change them.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = {"image_topic": "/camera/image_raw", "camera_info_topic": "/camera/camera_info", "camera_frame": "",
        "marker_frame": "calibration_target", "target_file": "", "max_rate": "0.0"}


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()]
        + [Node(package="auto_handeye_calibration", executable="fiducial_detector", name="fiducial_detector",
                output="screen",
                parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=float if k == "max_rate" else str)
                             for k in ARGS}])]
    )
