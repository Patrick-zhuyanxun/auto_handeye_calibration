# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Start the hand-eye calibration GUI (+ optional RViz). Does NOT start the robot, MoveIt or a camera.

    ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py profile:=my_robot.yaml rviz:=true
    ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py base_frame:=base_link tool_frame:=tool0 \\
        tracking_base_frame:=camera_color_optical_frame tracking_marker_frame:=calibration_target
    # allow motion (only here, on the command line):
    ros2 launch auto_handeye_calibration auto_handeye_calibration.launch.py profile:=my_robot.yaml execute_motion:=true

Parameter precedence: node defaults < params_file < profile < launch arguments given here.
"""
import json
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory("auto_handeye_calibration")

# Launch arguments forwarded as parameters when non-empty (see ros_interface.DEFAULT_PARAMS for defaults).
FORWARD = [
    "move_group_name", "base_frame", "tool_frame", "joint_states_topic", "ik_service", "move_group_action",
    "execute_action", "execution_event_topic", "velocity_scaling", "acceleration_scaling", "settle_time",
    "joint_jump_threshold_deg", "sample_mode", "trigger_service", "handeye_namespace", "setup",
    "robot_base_frame", "robot_effector_frame", "tracking_base_frame", "tracking_marker_frame",
    "detector_status_topic", "solver_method", "tf_source", "image_topic", "camera_info_topic",
    "preview_image_topic", "language",
]
FLOATS = {"velocity_scaling", "acceleration_scaling", "settle_time", "joint_jump_threshold_deg"}


def setup(context):
    from auto_handeye_calibration.profile import check_target, load_profile
    from auto_handeye_calibration.ros_interface import DEFAULT_PARAMS

    params = {}
    pf = LaunchConfiguration("params_file").perform(context)
    if pf:
        with open(pf) as f:
            for node in (yaml.safe_load(f) or {}).values():
                params.update((node or {}).get("ros__parameters", {}))
        params.pop("execute_motion", None)  # never from a file
    prof = LaunchConfiguration("profile").perform(context)
    if prof:
        loaded = load_profile(prof, DEFAULT_PARAMS)
        params.update(loaded.params)
    for name in FORWARD:
        v = LaunchConfiguration(name).perform(context)
        if v != "":
            params[name] = float(v) if name in FLOATS else v
    if prof:
        check_target(params, prof)  # tf_source may come from a launch argument
    params["execute_motion"] = LaunchConfiguration("execute_motion").perform(context).lower() in ("true", "1", "yes")
    prof_arg = ["--profile-name", os.path.basename(prof)] if prof else []
    if prof and loaded.sampling:
        prof_arg += ["--sampling", json.dumps(loaded.sampling)]
    result_file = LaunchConfiguration("result_file").perform(context)
    if result_file:
        prof_arg += ["--result-file", os.path.abspath(os.path.expanduser(result_file))]
    nodes = [Node(package="auto_handeye_calibration", executable="calibration_gui", name="auto_handeye_calibration",
                  output="screen", parameters=[params], arguments=prof_arg)]
    if LaunchConfiguration("rviz").perform(context).lower() in ("true", "1", "yes"):
        base = params.get("base_frame") or "base_link"  # RViz Fixed Frame follows base_frame
        with open(LaunchConfiguration("rviz_config").perform(context)) as f:
            cfg = f.read().replace("Fixed Frame: base_link", f"Fixed Frame: {base}")
        tmp = tempfile.NamedTemporaryFile("w", suffix=".rviz", prefix="auto_handeye_calibration_", delete=False)
        tmp.write(cfg)
        tmp.close()
        nodes.append(Node(package="rviz2", executable="rviz2", name="auto_handeye_calibration_rviz",
                          arguments=["-d", tmp.name], output="log"))
    return nodes


def generate_launch_description():
    decl = [DeclareLaunchArgument(n, default_value="", description=f"parameter {n} (empty: profile/default)")
            for n in FORWARD]
    decl += [
        DeclareLaunchArgument("profile", default_value="", description="robot/camera profile YAML"),
        DeclareLaunchArgument("params_file", default_value="", description="ROS parameter YAML"),
        DeclareLaunchArgument("execute_motion", default_value="false",
                              description="SAFETY: true allows robot motion. Only settable here."),
        DeclareLaunchArgument("result_file", default_value="",
                              description="save every computed result here automatically (empty: only with Save)"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(SHARE, "rviz", "auto_handeye_calibration.rviz")),
    ]
    return LaunchDescription(decl + [OpaqueFunction(function=setup)])
