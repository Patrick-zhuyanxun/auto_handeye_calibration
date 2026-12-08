# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""calibration_publisher: camera_root_frame composition (one TF parent per frame, review item 10)
and read-only parameters."""
import os

import numpy as np
import pytest
import yaml

os.environ.setdefault("ROS_DOMAIN_ID", "85")
os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
rclpy = pytest.importorskip("rclpy")
pytest.importorskip("tf2_ros")
from auto_handeye_calibration import calibration_publisher as cp  # noqa: E402
from auto_handeye_calibration import handeye_solver as hs  # noqa: E402

# calibration: base -> optical
T_BASE_OPT = hs.make_T(hs.from_rotvec([0.3, -1.2, 0.4]), [1.2, -0.3, 0.9])
# driver: root -> optical (rotation + translation, like camera_base -> rgb_camera_link)
T_ROOT_OPT = hs.make_T(hs.from_rotvec([-1.4, 0.1, -1.5]), [0.032, -0.002, 0.004])


def test_parent_T_root_math():
    T_base_root = cp.parent_T_root(T_BASE_OPT, T_ROOT_OPT)
    # parent -> optical through the published root and the driver chain equals the calibration
    assert np.allclose(T_base_root @ T_ROOT_OPT, T_BASE_OPT, atol=1e-12)


def _cal_file(tmp_path, parent="t_base", child="t_optical"):
    p = tmp_path / "cal.yaml"
    p.write_text(yaml.safe_dump({
        "format": hs.FORMAT, "version": 1, "setup": "eye_on_base", "method": "park", "frames": {}, "samples": [],
        "result": {"transform": hs.T_to_dict(T_BASE_OPT), "parent_frame": parent, "child_frame": child,
                   "rms_mm": 0.1, "rms_deg": 0.01}}))
    return str(p)


@pytest.fixture
def ctx():
    c = rclpy.Context()
    rclpy.init(context=c)
    yield c
    rclpy.shutdown(context=c)


def _T(tr):
    q, p = tr.transform.rotation, tr.transform.translation
    return hs.make_T(hs.R_from_quat((q.x, q.y, q.z, q.w)), (p.x, p.y, p.z))


def _publisher(ctx, **params):
    from rclpy.parameter import Parameter

    return cp.CalibrationPublisher(context=ctx, parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])


def test_without_root_publishes_optical(ctx, tmp_path):
    node = _publisher(ctx, calibration_file=_cal_file(tmp_path))
    try:
        t = node.transform
        assert (t.header.frame_id, t.child_frame_id) == ("t_base", "t_optical")
        assert np.allclose(_T(t), T_BASE_OPT, atol=1e-9)
    finally:
        node.destroy_node()


def test_camera_root_frame_composes_driver_tf(ctx, tmp_path):
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from tf2_ros import StaticTransformBroadcaster

    pid = os.getpid()
    root, opt = f"t_root_{pid}", f"t_optical_{pid}"
    driver = Node(f"t_driver_{pid}", context=ctx)
    br = StaticTransformBroadcaster(driver)
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = root, opt
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = T_ROOT_OPT[:3, 3]
    q = hs.quat_from_R(T_ROOT_OPT[:3, :3])
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    br.sendTransform(t)  # transient local: delivered to the publisher's listener when it joins
    try:
        node = _publisher(ctx, calibration_file=_cal_file(tmp_path, child=opt), camera_root_frame=root,
                          tf_timeout=10.0)
        try:
            out = node.transform
            assert (out.header.frame_id, out.child_frame_id) == ("t_base", root)
            assert np.allclose(_T(out) @ T_ROOT_OPT, T_BASE_OPT, atol=1e-6)
        finally:
            node.destroy_node()
    finally:
        driver.destroy_node()


def test_camera_root_frame_timeout_fails_clearly(ctx, tmp_path):
    with pytest.raises(RuntimeError, match="not available after 0.3 s"):
        _publisher(ctx, calibration_file=_cal_file(tmp_path), camera_root_frame=f"t_missing_{os.getpid()}",
                   tf_timeout=0.3)


def test_camera_root_frame_must_differ(ctx, tmp_path):
    with pytest.raises(RuntimeError, match="must differ"):
        _publisher(ctx, calibration_file=_cal_file(tmp_path), camera_root_frame="t_optical")


def test_parameters_read_only(ctx, tmp_path):
    from rclpy.parameter import Parameter

    node = _publisher(ctx, calibration_file=_cal_file(tmp_path))
    try:
        for p in (Parameter("parent_frame", value="x"), Parameter("camera_root_frame", value="y"),
                  Parameter("calibration_file", value="z")):
            assert not node.set_parameters([p])[0].successful
    finally:
        node.destroy_node()
