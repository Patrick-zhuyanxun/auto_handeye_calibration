# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Detector tests on synthetic images: the generated target image is projected through a known
camera (K + rational_polynomial distortion) at a known pose, then detected."""
import math
import os

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
fd = pytest.importorskip("auto_handeye_calibration.fiducial")

W, H = 1280, 960
K = np.array([[1000.0, 0, 640.5], [0, 1000.0, 479.5], [0, 0, 1]])
D_RAT = np.array([0.08, -0.05, 0.0005, -0.0003, 0.01, 0.06, -0.04, 0.008])  # rational_polynomial (8)
PX_PER_M = 8000.0


def pose(rx_deg, ry_deg, rz_deg, t):
    R = cv2.Rodrigues(np.array([math.radians(rx_deg), 0, 0]))[0] @ \
        cv2.Rodrigues(np.array([0, math.radians(ry_deg), 0]))[0] @ \
        cv2.Rodrigues(np.array([0, 0, math.radians(rz_deg)]))[0]
    T = np.eye(4)
    # target z must point towards the camera: start from a 180 deg flip about x
    T[:3, :3] = R @ cv2.Rodrigues(np.array([math.pi, 0, 0]))[0]
    T[:3, 3] = t
    return T


_SIMS = {}


def synth_image(cfg, T, D=D_RAT, noise=2.0, seed=0):
    key = (repr(cfg), tuple(np.round(D, 9)))
    if key not in _SIMS:
        _SIMS[key] = fd.ViewSimulator(cfg, K, D, W, H, PX_PER_M)
    img = _SIMS[key].view(T, noise=noise, seed=seed)
    return cv2.cvtColor(img, cv2.COLOR_GRAY2BGRA)  # BGRA, as many RGB-D drivers publish


def err(T_est, T):
    return float(np.linalg.norm(T_est[:3, 3] - T[:3, 3]) * 1000), fd.rotation_error_deg(T_est, T)


CASES = [
    ("aruco_single", dict(type="aruco", dictionary="DICT_5X5_100", marker_id=7, marker_size=0.10), 3.0, 1.0),
    ("apriltag_single", dict(type="apriltag", dictionary="DICT_APRILTAG_36h11", marker_id=3, marker_size=0.10), 3.0, 1.0),
    ("aprilgrid", dict(type="grid", dictionary="DICT_APRILTAG_36h11", rows=4, cols=5, marker_size=0.04,
                       separation=0.012, first_id=10, min_markers=4), 1.0, 0.2),
    ("aruco_grid", dict(type="grid", dictionary="DICT_4X4_50", rows=3, cols=4, marker_size=0.05,
                        separation=0.01, min_markers=4), 1.0, 0.2),
    ("charuco", dict(type="charuco", dictionary="DICT_5X5_100", rows=5, cols=7, square_size=0.035,
                     marker_size=0.026, min_markers=4), 1.0, 0.2),
]


@pytest.mark.parametrize("name,cfg,max_mm,max_deg", CASES, ids=[c[0] for c in CASES])
@pytest.mark.parametrize("view", [(25, -15, 10, (0.03, -0.02, 0.55)), (-20, 30, -40, (-0.05, 0.04, 0.70))])
def test_detect_known_pose(name, cfg, max_mm, max_deg, view):
    c = fd.TargetConfig(**cfg)
    T = pose(view[0], view[1], view[2], view[3])
    img = synth_image(c, T)
    det = fd.detect(img, K, D_RAT, c)
    assert det.ok, det.reason
    e_mm, e_deg = err(det.T, T)
    assert e_mm < max_mm and e_deg < max_deg, (e_mm, e_deg, det.rms_px)
    assert det.rms_px < 0.5
    n_layout = len(c.marker_layout())
    assert det.n_markers == n_layout


def test_plumb_bob_distortion():
    c = fd.TargetConfig(type="grid", dictionary="DICT_APRILTAG_36h11", rows=3, cols=3, marker_size=0.05,
                        separation=0.01)
    D5 = np.array([-0.1, 0.05, 0.0, 0.0, 0.0])
    T = pose(15, 10, 0, (0.0, 0.0, 0.6))
    det = fd.detect(synth_image(c, T, D=D5), K, D5, c)
    assert det.ok and err(det.T, T)[0] < 1.0


def test_ambiguity_rejected_near_frontal_single_marker():
    c = fd.TargetConfig(type="aruco", dictionary="DICT_5X5_100", marker_id=7, marker_size=0.04,
                        max_reprojection_px=5.0)
    T = pose(0.5, -0.5, 0, (0.0, 0.0, 1.2))  # small, far, frontal: the two IPPE poses are indistinguishable
    det = fd.detect(synth_image(c, T, noise=3.0), K, D_RAT, c)
    assert not det.ok and "ambiguous" in det.reason, (det.reason, det.ambiguity_ratio)
    assert det.T is None


def test_ambiguity_resolved_when_tilted():
    c = fd.TargetConfig(type="aruco", dictionary="DICT_5X5_100", marker_id=7, marker_size=0.10)
    T = pose(35, 0, 0, (0.0, 0.0, 0.5))
    det = fd.detect(synth_image(c, T), K, D_RAT, c)
    assert det.ok and det.ambiguity_ratio > 2.0 and err(det.T, T)[1] < 1.0


def test_rejections():
    c = fd.TargetConfig(type="grid", dictionary="DICT_APRILTAG_36h11", rows=4, cols=5, marker_size=0.04,
                        separation=0.012, min_markers=30)
    T = pose(10, 10, 0, (0, 0, 0.6))
    det = fd.detect(synth_image(c, T), K, D_RAT, c)
    assert not det.ok and "min_markers" in det.reason
    # wrong intrinsics -> large reprojection error -> rejected, no pose
    c.min_markers = 4
    Kbad = K.copy()
    det = fd.detect(synth_image(c, T), Kbad, np.zeros(8) + np.array([0.5, 0, 0, 0, 0, 0, 0, 0]), c)
    assert not det.ok and det.T is None and "reprojection" in det.reason
    # other target id range -> not part of the target
    c2 = fd.TargetConfig(type="aruco", dictionary="DICT_APRILTAG_36h11", marker_id=99, marker_size=0.04)
    det = fd.detect(synth_image(c, T), K, D_RAT, c2)
    assert not det.ok and "not part" in det.reason


def test_no_false_positive_on_noise_and_blank():
    rng = np.random.default_rng(0)
    c = fd.TargetConfig()
    for img in (np.full((H, W), 128, np.uint8), rng.integers(0, 255, (H, W)).astype(np.uint8)):
        assert not fd.detect(img, K, D_RAT, c).ok


def test_render_size_matches_config():
    c = fd.TargetConfig(type="grid", rows=4, cols=6, marker_size=0.04, separation=0.01)
    img = fd.render(c, 10000.0, margin_m=0.01)
    w, h = c.physical_size()
    assert img.shape == (round((h + 0.02) * 10000), round((w + 0.02) * 10000))
    assert (w, h) == pytest.approx((0.29, 0.19))


def test_distortion_models():
    assert len(fd.camera_info_distortion("rational_polynomial", np.zeros(8))) == 8
    with pytest.raises(ValueError):
        fd.camera_info_distortion("equidistant", np.zeros(4))


def test_config_validation():
    with pytest.raises(ValueError):
        fd.TargetConfig(type="apriltag", dictionary="DICT_4X4_50").validate()
    with pytest.raises(ValueError):
        fd.TargetConfig(type="charuco", square_size=0.02, marker_size=0.03).validate()
    with pytest.raises(ValueError):
        fd.TargetConfig(dictionary="DICT_NOPE").validate()


REAL = os.environ.get("AHC_REAL_NPZ", "")


@pytest.mark.skipif(not REAL or not os.path.exists(REAL), reason="set AHC_REAL_NPZ to a capture with rgb, K, D")
def test_real_capture_no_false_positive():
    d = np.load(REAL)
    for cfg in (fd.TargetConfig(), fd.TargetConfig(type="charuco", dictionary="DICT_5X5_100"),
                fd.TargetConfig(type="aruco", dictionary="DICT_4X4_50", marker_id=0)):
        det = fd.detect(d["rgb"], d["K"], d["D"], cfg)
        print(cfg.type, cfg.dictionary, det.ok, det.reason)
        assert not det.ok


# ----------------------------------------------------------------------------- board pose ambiguity
# Camera used in the board tests: 2048x1536, fx = fy = 974 px, principal point at the centre, rational_polynomial.
CELL_W, CELL_H = 2048, 1536
CELL_K = np.array([[974.0, 0, 1023.5], [0, 974.0, 767.5], [0, 0, 1]])
CELL_TARGET = dict(type="grid", dictionary="DICT_APRILTAG_36h11", rows=2, cols=3, marker_size=0.08,
                   separation=0.024, first_id=0, min_markers=1)


def _rot(axis, deg):
    a = np.asarray(axis, float)
    return cv2.Rodrigues(a / np.linalg.norm(a) * math.radians(deg))[0]


def sweep_poses(dists, angles, seed=1, lateral=0.15):
    """distance x tilt axis (x, y, both diagonals) x tilt angle, random roll about the optical
    axis and a random lateral offset (deterministic)."""
    rng = np.random.default_rng(seed)
    out = []
    for d in dists:
        for ax in ((1, 0, 0), (0, 1, 0), (1, 1, 0), (1, -1, 0)):
            for a in angles:
                T = np.eye(4)
                T[:3, :3] = _rot(ax, a) @ _rot((0, 0, 1), rng.uniform(-180, 180)) @ _rot((1, 0, 0), 180)
                off = rng.uniform(-lateral, lateral, 2) * d
                T[:3, 3] = (off[0], off[1], d)
                out.append(T)
    return out


def run_sweep(cfgs, Kc, w, h, poses, px_per_m):
    """Detect every pose with each config (same images). Per config a dict: acc (accepted),
    wrong_deg (accepted, rotation > 3 deg), wrong_mm (accepted, translation > 10 mm),
    wrong_mm_silent (as wrong_mm but without a small-marker warning), amb (rejected as ambiguous)."""
    sim = fd.ViewSimulator(cfgs[0], Kc, D_RAT, w, h, px_per_m)
    out = [dict(acc=0, wrong_deg=0, wrong_mm=0, wrong_mm_silent=0, amb=0, n=len(poses)) for _ in cfgs]
    for i, T in enumerate(poses):
        img = sim.view(T, noise=2.0, seed=i)
        for cfg, r in zip(cfgs, out):
            det = fd.detect(img, Kc, D_RAT, cfg)
            if not det.ok:
                r["amb"] += "ambiguous" in det.reason
                continue
            e_mm, e_deg = err(det.T, T)
            r["acc"] += 1
            r["wrong_deg"] += e_deg > 3.0
            r["wrong_mm"] += e_mm > 10.0
            r["wrong_mm_silent"] += e_mm > 10.0 and not det.warnings
    return out


def test_cell_board_no_wrong_pose_accepted():
    """2x3 grid of 80 mm AprilTag 36h11 (24 mm gaps) seen by that camera at 0.7-1.5 m, tilts up
    to 25 deg.  Full sweep (240 frames, scratch script): before the board ambiguity check 240/240
    accepted, 0 wrong; after 221/240 (92 %) accepted, 0 wrong (rejected: near-frontal frames)."""
    poses = sweep_poses([0.7, 1.1, 1.5], [0, 8, 16, 25])
    r, = run_sweep([fd.TargetConfig(**CELL_TARGET)], CELL_K, CELL_W, CELL_H, poses, 3000.0)
    print("cell", r)
    assert r["wrong_deg"] == 0 and r["wrong_mm"] == 0, r
    assert r["acc"] >= 0.8 * len(poses), r


SMALL_BOARDS = [
    ("1x2_30mm_0.4-1.0m", dict(type="grid", dictionary="DICT_APRILTAG_36h11", rows=1, cols=2, marker_size=0.03,
                               separation=0.01), [0.4, 0.6, 0.8, 1.0]),
    ("2x3_30mm_1.0-2.0m", dict(type="grid", dictionary="DICT_APRILTAG_36h11", rows=2, cols=3, marker_size=0.03,
                               separation=0.01), [1.0, 1.25, 1.5, 2.0]),
]


@pytest.mark.parametrize("name,tgt,dists", SMALL_BOARDS, ids=[b[0] for b in SMALL_BOARDS])
def test_small_far_board_flips_rejected(name, tgt, dists):
    """Small / far boards: the mirrored pose reprojects almost as well.  With the ambiguity gate
    disabled the sweep accepts flipped poses (proves the scene is sensitive); with it none."""
    poses = sweep_poses(dists, [0, 10, 20, 30], lateral=0.05)
    off = fd.TargetConfig(**tgt, min_ambiguity_ratio=0.0, ambiguity_min_px=0.0)
    r_off, r = run_sweep([off, fd.TargetConfig(**tgt)], K, W, H, poses, 8000.0)
    print(name, "gate off", r_off, "gate on", r)
    assert r_off["wrong_deg"] > 0, r_off
    assert r["wrong_deg"] == 0 and r["amb"] > 0, r
    assert r["wrong_mm_silent"] == 0, r  # depth errors > 10 mm only with a small-marker warning


# ----------------------------------------------------------------------------- input validation
GRID = dict(type="grid", dictionary="DICT_APRILTAG_36h11", rows=3, cols=3, marker_size=0.05, separation=0.01)


@pytest.mark.parametrize("Kbad,match", [
    (np.zeros((3, 3)), "fx=0"),
    (np.full((3, 3), np.nan), "non-finite"),
    (np.array([[1000.0, 0, 640], [0, -1000.0, 480], [0, 0, 1]]), "must be > 0"),
    (np.zeros(4), "9 values"),
])
def test_invalid_K_rejected_no_nan_pose(Kbad, match):
    c = fd.TargetConfig(**GRID)
    det = fd.detect(synth_image(c, pose(15, 10, 0, (0.0, 0.0, 0.6))), Kbad, D_RAT, c)
    assert not det.ok and det.T is None and match in det.reason, det.reason


@pytest.mark.parametrize("n", [1, 2, 3, 6, 9])
def test_bad_distortion_length_rejected(n):
    c = fd.TargetConfig(**GRID)
    det = fd.detect(synth_image(c, pose(15, 10, 0, (0.0, 0.0, 0.6))), K, np.zeros(n), c)
    assert not det.ok and f"{n} coefficients" in det.reason
    assert fd.camera_problem(K, np.zeros(n))


@pytest.mark.parametrize("n", fd.DISTORTION_LENGTHS)
def test_opencv_distortion_lengths_accepted(n):
    assert fd.camera_problem(K, np.zeros(n)) == ""


def test_camera_info_distortion_lengths():
    assert len(fd.camera_info_distortion("plumb_bob", np.zeros(5))) == 5
    with pytest.raises(ValueError, match="needs 8"):
        fd.camera_info_distortion("rational_polynomial", np.zeros(5))
    with pytest.raises(ValueError, match="needs 5"):
        fd.camera_info_distortion("plumb_bob", np.zeros(3))
    with pytest.raises(ValueError, match="3 coefficients"):
        fd.camera_info_distortion("", np.zeros(3))


def test_nan_rms_gate_fails(monkeypatch):
    """Every gate must fail on NaN (NaN > thr is False, so 'if rms > thr: reject' accepted NaN)."""
    c = fd.TargetConfig(**GRID)
    img = synth_image(c, pose(15, 10, 0, (0.0, 0.0, 0.6)))
    monkeypatch.setattr(fd, "_rms", lambda *a: float("nan"))
    det = fd.detect(img, K, D_RAT, c)
    assert not det.ok and det.T is None


def test_image_size_problem():
    assert fd.image_size_problem(1280, 960, 1280, 960) == ""
    assert "differs" in fd.image_size_problem(640, 480, 1280, 960)
    assert "0" in fd.image_size_problem(640, 480, 0, 0)
    assert "binning" in fd.image_size_problem(640, 480, 1280, 960, 2, 2)
    assert "ROI" in fd.image_size_problem(640, 480, 1280, 960, roi=(10, 10, 640, 480))
    assert fd.image_size_problem(1280, 960, 1280, 960, roi=(0, 0, 1280, 960)) == ""


def test_half_resolution_image_with_full_K_gives_wrong_pose():
    """Why the node compares sizes: detect() itself cannot know the image was downscaled."""
    c = fd.TargetConfig(**GRID)
    T = pose(15, 10, 0, (0.0, 0.0, 0.6))
    img = cv2.resize(synth_image(c, T), (W // 2, H // 2), interpolation=cv2.INTER_AREA)
    det = fd.detect(img, K, D_RAT, c)
    assert not det.ok or err(det.T, T)[0] > 50


def test_single_marker_of_board_clear_reason():
    c = fd.TargetConfig(type="grid", dictionary="DICT_APRILTAG_36h11", rows=1, cols=2, marker_size=0.05,
                        separation=0.01)
    T = pose(20, 10, 0, (0.0, 0.0, 0.6))
    img = synth_image(c, T)
    img[:, W // 2:] = 180  # hide the right-hand marker
    det = fd.detect(img, K, D_RAT, c)
    assert not det.ok and det.n_markers == 1 and "needs >= 2 markers" in det.reason, det.reason
    assert "reprojection" not in det.reason


def test_small_marker_warning_not_rejection():
    c = fd.TargetConfig(**{**GRID, "marker_size": 0.03, "separation": 0.008})
    T = pose(25, 15, 0, (0.0, 0.0, 1.3))  # 30 mm at 1.3 m with f = 1000: ~23 px edge
    det = fd.detect(synth_image(c, T), K, D_RAT, c)
    assert det.min_marker_px < fd.MIN_MARKER_EDGE_PX
    assert any("smallest marker edge" in w for w in det.warnings)
    near = fd.detect(synth_image(c, pose(25, 15, 0, (0.0, 0.0, 0.5))), K, D_RAT, c)
    assert near.ok and near.warnings == [] and near.min_marker_px > fd.MIN_MARKER_EDGE_PX


# ----------------------------------------------------------------------------- detector node (no DDS traffic needed)
@pytest.fixture
def ros_ctx():
    os.environ.setdefault("ROS_DOMAIN_ID", "85")
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")
    rclpy = pytest.importorskip("rclpy")
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    yield ctx
    rclpy.shutdown(context=ctx)


def _node(ctx, **params):
    from rclpy.parameter import Parameter

    fn = pytest.importorskip("auto_handeye_calibration.fiducial_node")
    defaults = {"target_" + k: v for k, v in GRID.items()}
    defaults.update(params)
    node = fn.FiducialNode(node_name="test_fiducial_detector", context=ctx,
                           parameter_overrides=[Parameter(k, value=v) for k, v in defaults.items()])
    node.sent_status, node.sent_tf = [], []
    node.status_pub.publish = node.sent_status.append
    node.tf.sendTransform = node.sent_tf.append
    return node


def _info(Kc, d, w, h, model="rational_polynomial"):
    from sensor_msgs.msg import CameraInfo

    m = CameraInfo(width=w, height=h, distortion_model=model)
    m.k = [float(v) for v in np.asarray(Kc).reshape(-1)]
    m.d = [float(v) for v in d]
    return m


def _img(gray):
    from sensor_msgs.msg import Image

    m = Image(height=gray.shape[0], width=gray.shape[1], encoding="mono8", step=gray.shape[1])
    m.header.frame_id = "cam"
    m.data = gray.tobytes()
    return m


def _status(node):
    return {v.key: v.value for v in node.sent_status[-1].status[0].values}


def _gray(c, T):
    return cv2.cvtColor(synth_image(c, T), cv2.COLOR_BGRA2GRAY)


def test_node_publishes_finite_tf_and_refuses_zero_K(ros_ctx):
    node = _node(ros_ctx)
    try:
        img = _img(_gray(fd.TargetConfig(**GRID), pose(15, 10, 0, (0.0, 0.0, 0.6))))
        node._on_info(_info(np.zeros((3, 3)), D_RAT, W, H))
        node._on_image(img)
        st = _status(node)
        assert st["detected"] == "false" and "camera_info refused" in st["reason"] and not node.sent_tf
        node._on_info(_info(K, D_RAT, W, H))
        node._last = 0.0
        node._on_image(img)
        st = _status(node)
        assert st["detected"] == "true" and len(node.sent_tf) == 1, st
        tr = node.sent_tf[0].transform
        assert all(math.isfinite(v) for v in (tr.translation.x, tr.translation.y, tr.translation.z,
                                              tr.rotation.x, tr.rotation.y, tr.rotation.z, tr.rotation.w))
        assert "warning" in st and "min_marker_px" in st
    finally:
        node.destroy_node()


def test_node_refuses_image_size_mismatch(ros_ctx):
    node = _node(ros_ctx)
    try:
        node._on_info(_info(K, D_RAT, W, H))
        half = cv2.resize(_gray(fd.TargetConfig(**GRID), pose(15, 10, 0, (0.0, 0.0, 0.6))), (W // 2, H // 2))
        node._on_image(_img(half))
        st = _status(node)
        assert st["detected"] == "false" and "differs from camera_info" in st["reason"] and not node.sent_tf
    finally:
        node.destroy_node()


def test_node_refuses_bad_distortion_length(ros_ctx):
    node = _node(ros_ctx)
    try:
        node._on_info(_info(K, np.zeros(3), W, H, model="plumb_bob"))
        node._on_image(_img(np.full((H, W), 128, np.uint8)))
        assert "needs 5 coefficients" in _status(node)["reason"]
    finally:
        node.destroy_node()


def test_node_parameters_read_only(ros_ctx):
    from rclpy.parameter import Parameter

    node = _node(ros_ctx, max_rate=3.0)  # overrides still apply at start-up
    try:
        assert node.get_parameter("max_rate").value == 3.0
        for p in (Parameter("max_rate", value=5.0), Parameter("target_rows", value=5),
                  Parameter("marker_frame", value="x")):
            assert not node.set_parameters([p])[0].successful
        assert node.get_parameter("max_rate").value == 3.0
    finally:
        node.destroy_node()


def test_node_target_file_v2_profile(ros_ctx, tmp_path):
    import yaml

    p = tmp_path / "prof.yaml"
    p.write_text(yaml.safe_dump({"format": "auto_handeye_calibration/profile", "version": 2, "detection": {
        "target": {"type": "charuco", "dictionary": "DICT_5X5_100", "rows": 5, "cols": 7, "square_size": 0.035,
                   "marker_size": 0.026}}}))
    node = _node(ros_ctx, target_file=str(p))
    try:
        assert (node.target.type, node.target.rows, node.target.cols) == ("charuco", 5, 7)
    finally:
        node.destroy_node()
