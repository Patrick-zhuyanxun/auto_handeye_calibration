# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Publish a saved calibration result as a static TF.

    ros2 run auto_handeye_calibration calibration_publisher --ros-args -p calibration_file:=cal.yaml

The calibration is ``parent -> camera optical frame`` (eye_on_base: robot base -> camera;
eye_in_hand: robot effector -> camera).  Published as is, the optical frame usually gets a
second parent, because the camera driver already publishes a TF tree for the camera, e.g.
Azure Kinect ``kinect_N_camera_base -> ... -> kinect_N_rgb_camera_link``.  TF allows one parent
per frame, so set ``camera_root_frame`` to the root of the driver's camera tree:

    ... -p calibration_file:=cal.yaml -p camera_root_frame:=kinect_1_camera_base

At start-up the node then waits (up to ``tf_timeout`` s) for the driver TF
``camera_root_frame -> child_frame`` (root_T_optical), composes
``parent_T_root = parent_T_optical * inv(root_T_optical)`` and publishes
``parent -> camera_root_frame`` instead, so the optical frame keeps its single driver parent and
``parent -> optical`` through the chain equals the calibration.  If the TF does not arrive in
time the node exits with an error.  The driver tree is read once: restart this node if the
driver's internal camera TF changes.

Parameters (read-only, read once at start-up):
  calibration_file   saved calibration (required)
  parent_frame       override the parent frame stored in the file
  child_frame        override the child (camera optical) frame stored in the file
  camera_root_frame  root of the camera driver's TF tree; empty: publish parent -> child_frame
  tf_timeout         s, how long to wait for camera_root_frame -> child_frame (default 10)
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener

from auto_handeye_calibration import handeye_solver as hs


def parent_T_root(parent_T_optical: np.ndarray, root_T_optical: np.ndarray) -> np.ndarray:
    """Transform to publish as parent -> camera root so that parent -> optical (via the driver's
    root -> optical) equals the calibration."""
    return np.asarray(parent_T_optical, np.float64) @ np.linalg.inv(np.asarray(root_T_optical, np.float64))


def wait_for_transform(node: Node, target: str, source: str, timeout: float) -> np.ndarray:
    """target_T_source (4x4) from TF, waiting up to ``timeout`` s; RuntimeError if unavailable."""
    # a short-lived helper node spun here, so the publisher node itself never joins another executor
    helper = Node(node.get_name() + "_tf_wait", context=node.context)
    buf = Buffer()
    listener = TransformListener(buf, helper)
    executor = SingleThreadedExecutor(context=node.context)
    executor.add_node(helper)
    try:
        deadline = time.monotonic() + timeout
        while not buf.can_transform(target, source, Time()):
            if time.monotonic() > deadline:
                frames = buf.all_frames_as_string().strip() or "(no TF received)"
                raise RuntimeError(f"TF {target} -> {source} not available after {timeout:g} s; is the camera "
                                   f"driver running and is camera_root_frame '{target}' an ancestor of '{source}'? "
                                   f"Known frames:\n{frames}")
            executor.spin_once(timeout_sec=0.05)
        tr = buf.lookup_transform(target, source, Time())
    finally:
        listener.unregister()
        executor.remove_node(helper)
        executor.shutdown()
        helper.destroy_node()
    q, p = tr.transform.rotation, tr.transform.translation
    return hs.make_T(hs.R_from_quat((q.x, q.y, q.z, q.w)), (p.x, p.y, p.z))


class CalibrationPublisher(Node):
    def __init__(self, **kwargs):
        super().__init__("calibration_publisher", **kwargs)
        ro = ParameterDescriptor(read_only=True)  # read once at start-up; runtime changes would be ignored
        self.declare_parameter("calibration_file", "", ro)
        self.declare_parameter("parent_frame", "", ro)  # override the frames stored in the file
        self.declare_parameter("child_frame", "", ro)
        self.declare_parameter("camera_root_frame", "", ro)
        self.declare_parameter("tf_timeout", 10.0, ro)
        path = self.get_parameter("calibration_file").value
        if not path:
            raise RuntimeError("parameter calibration_file is required")
        d = hs.load(path)
        res = d.get("result")
        if not res:
            raise RuntimeError(f"{path} has no result (compute the calibration first)")
        T = hs.T_from_dict(res["transform"])
        parent = self.get_parameter("parent_frame").value or res["parent_frame"]
        child = self.get_parameter("child_frame").value or res["child_frame"]
        root = self.get_parameter("camera_root_frame").value
        note = ""
        if root:
            if root in (child, parent):
                raise RuntimeError(f"camera_root_frame '{root}' must differ from the parent ('{parent}') "
                                   f"and child ('{child}') frames")
            timeout = float(self.get_parameter("tf_timeout").value)
            self.get_logger().info(f"waiting up to {timeout:g} s for the camera driver TF {root} -> {child}")
            T = parent_T_root(T, wait_for_transform(self, root, child, timeout))
            note = f" (calibration {parent} -> {child} composed with the driver TF {root} -> {child})"
            child = root
        if not np.isfinite(T).all():
            raise RuntimeError("calibration transform is not finite")
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = (float(v) for v in T[:3, 3])
        q = hs.quat_from_R(T[:3, :3])
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
        self.transform = t
        self.br = StaticTransformBroadcaster(self)
        self.br.sendTransform(t)
        self.get_logger().info(f"static TF {t.header.frame_id} -> {t.child_frame_id}{note} from {path} "
                               f"({d['setup']}, residual RMS {res['rms_mm']:.2f} mm / {res['rms_deg']:.3f} deg)")


def main(args=None):
    rclpy.init(args=args)
    try:
        node = CalibrationPublisher()
    except (RuntimeError, ValueError, OSError) as exc:
        print(f"calibration_publisher: {exc}")
        if rclpy.ok():
            rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    main()
