# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""TEST ONLY: mock CRX-30iA + move_group for exercising auto_handeye_calibration.

Requires the FANUC packages fanuc_crx_description and fanuc_moveit_config
(https://github.com/FANUC-CORPORATION) to be built and sourced. Unlike the
vendor's fanuc_moveit.launch.py this uses plain mock_components hardware, the
stock JointTrajectoryController and MoveItSimpleControllerManager (no
moveit_ros_control_interface needed) and a configurable KDL timeout.
Mock hardware only.

    ros2 launch <this file> [ik_timeout:=0.005]
"""
import os

import xacro
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))


def _yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def setup(context):
    from ament_index_python.packages import get_package_share_directory

    cfg = get_package_share_directory("fanuc_moveit_config")
    urdf = xacro.process_file(os.path.join(HERE, "crx30ia_mock.urdf.xacro")).toxml()
    with open(os.path.join(cfg, "srdf", "crx30ia.srdf")) as f:
        srdf = f.read()
    description = {"robot_description": urdf}
    semantic = {"robot_description_semantic": srdf}
    kinematics = {
        "robot_description_kinematics": {
            "manipulator": {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_search_resolution": 0.005,
                "kinematics_solver_timeout": float(LaunchConfiguration("ik_timeout").perform(context)),
            }
        }
    }
    ompl = _yaml(os.path.join(cfg, "config", "ompl_planning.yaml"))
    planning = {"planning_pipelines": ["ompl"], "default_planning_pipeline": "ompl", "ompl": ompl}
    limits = {"robot_description_planning": _yaml(os.path.join(cfg, "config", "joint_limits.yaml"))}
    controllers = {
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": {
            "controller_names": ["joint_trajectory_controller"],
            "joint_trajectory_controller": {
                "type": "FollowJointTrajectory",
                "action_ns": "follow_joint_trajectory",
                "default": True,
                "joints": ["J1", "J2", "J3", "J4", "J5", "J6"],
            },
        },
        "trajectory_execution.allowed_execution_duration_scaling": 2.0,
        "trajectory_execution.allowed_goal_duration_margin": 5.0,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }
    psm = {
        "publish_robot_description": True,
        "publish_robot_description_semantic": True,
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }
    ctrl_yaml = os.path.join(HERE, "mock_controllers.yaml")
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[description], output="log"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[description, ctrl_yaml], output="log"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "joint_trajectory_controller",
                        "--controller-manager-timeout", "60"], output="log"),
        Node(package="moveit_ros_move_group", executable="move_group", output="log",
             parameters=[description, semantic, kinematics, planning, limits, controllers, psm]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ik_timeout", default_value="0.05"),
        OpaqueFunction(function=setup),
    ])
