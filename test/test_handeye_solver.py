# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
import math

import numpy as np
import pytest

hs = pytest.importorskip("auto_handeye_calibration.handeye_solver")
cv2 = pytest.importorskip("cv2")


def rand_T(rng, rot_deg, trans):
    w = rng.normal(size=3)
    w = w / np.linalg.norm(w) * math.radians(rng.uniform(0, rot_deg))
    return hs.make_T(hs.from_rotvec(w), rng.uniform(-trans, trans, 3))


def synth(setup, n=20, seed=0, rot_deg=25.0, noise_mm=0.0, noise_deg=0.0, single_axis=False):
    """Ground truth: X (hand-eye) and the constant transform; noise is added to camera_T_marker."""
    rng = np.random.default_rng(seed)
    X = hs.make_T(hs.from_rotvec([0.3, -0.5, 1.2]), [0.12, -0.05, 0.31])  # base_T_cam or eff_T_cam
    F = hs.make_T(hs.from_rotvec([0.1, 0.2, -0.3]), [0.02, 0.01, 0.15])  # eff_T_marker or base_T_marker
    home = hs.make_T(hs.from_rotvec([math.pi, 0, 0]), [0.8, 0.0, 0.6])
    samples = []
    for i in range(n):
        if single_axis:
            d = hs.make_T(hs.from_rotvec([0, 0, math.radians(rng.uniform(-30, 30))]), rng.uniform(-0.05, 0.05, 3))
        else:
            d = rand_T(rng, rot_deg, 0.08)
        bTe = home @ d
        if setup == "eye_on_base":  # cam_T_marker = inv(X) bTe F
            cTm = hs.inv_T(X) @ bTe @ F
        else:  # base_T_marker F = bTe X cTm
            cTm = hs.inv_T(X) @ hs.inv_T(bTe) @ F
        if noise_mm or noise_deg:
            w = rng.normal(size=3) * math.radians(noise_deg)
            cTm = cTm @ hs.make_T(hs.from_rotvec(w), rng.normal(size=3) * noise_mm / 1000.0)
        samples.append(hs.Sample(bTe, cTm, stamp=float(i)))
    return X, F, samples


@pytest.mark.parametrize("setup", hs.SETUPS)
@pytest.mark.parametrize("method", ["park", "tsai", "daniilidis"])
def test_noiseless_recovers_ground_truth(setup, method):
    X, F, samples = synth(setup)
    r = hs.solve(samples, setup, method, allow_unreliable=True)  # small rotations: fine on every version
    dt, dr = hs.T_diff(r.transform, X)
    assert dt < 1e-6 and dr < 1e-6  # mm, deg: numerical precision
    dt, dr = hs.T_diff(r.fixed, F)
    assert dt < 1e-6 and dr < 1e-6
    assert r.rms_mm < 1e-6 and r.max_deg < 1e-6
    assert not any(x.outlier for x in r.residuals)


@pytest.mark.parametrize("setup", hs.SETUPS)
def test_noisy_within_bound(setup):
    """Stated bound. Noise on camera_T_marker: sigma 0.5 mm per axis and 0.1 deg per axis,
    20 samples with up to 25 deg / 80 mm effector motions, 30 random data sets:
    median translation error < 4 mm, max < 10 mm, max rotation error < 1 deg.
    (Measured over 100 sets with park: median 2.6-2.8 mm, max 7-8.3 mm, max 0.58-0.75 deg.)"""
    errs = []
    for seed in range(30):
        X, F, samples = synth(setup, n=20, seed=seed, noise_mm=0.5, noise_deg=0.1)
        r = hs.solve(samples, setup)
        errs.append(hs.T_diff(r.transform, X))
        assert 0.2 < r.rms_mm < 5.0  # residuals reflect the noise level
    e = np.array(errs)
    assert np.median(e[:, 0]) < 4.0 and e[:, 0].max() < 10.0 and e[:, 1].max() < 1.0, e


@pytest.mark.parametrize("setup", hs.SETUPS)
def test_outlier_flagged(setup):
    X, F, samples = synth(setup, n=15, seed=2, noise_mm=0.3, noise_deg=0.05)
    bad = samples[7]
    bad.camera_T_marker = bad.camera_T_marker @ hs.make_T(np.eye(3), [0.03, 0, 0])  # 30 mm error
    r = hs.solve(samples, setup)
    flagged = [i for i, x in enumerate(r.residuals) if x.outlier]
    assert 7 in flagged
    assert any("outlier" in w for w in r.warnings)


@pytest.mark.parametrize("setup", hs.SETUPS)
def test_single_axis_rotation_detected(setup):
    _, _, samples = synth(setup, single_axis=True)
    div = hs.rotation_diversity(samples)
    assert div["second_axis_deg"] < 0.01 and div["max_pair_deg"] > 20
    with pytest.raises(hs.DegenerateSamples):
        hs.solve(samples, setup)


def test_too_few_samples():
    _, _, samples = synth("eye_on_base", n=2)
    with pytest.raises(ValueError):
        hs.solve(samples, "eye_on_base")


def test_bad_args():
    _, _, samples = synth("eye_on_base", n=5)
    with pytest.raises(ValueError):
        hs.solve(samples, "eye_on_top")
    with pytest.raises(ValueError):
        hs.solve(samples, "eye_on_base", method="magic")


def test_save_load_round_trip(tmp_path):
    X, F, samples = synth("eye_in_hand", n=10, seed=3, noise_mm=0.2, noise_deg=0.05)
    samples[0].info = {"pose_index": 0, "marker_count": 12, "reprojection_rms_px": 0.21}
    r = hs.solve(samples, "eye_in_hand")
    frames = {"robot_base": "base", "robot_effector": "tool0", "tracking_base": "cam", "tracking_marker": "board"}
    p = tmp_path / "cal.yaml"
    hs.save(str(p), samples, frames, "eye_in_hand", r, created="2026-12-01T00:00:00")
    d = hs.load(str(p))
    assert d["setup"] == "eye_in_hand" and d["frames"] == frames and d["method"] == "park"
    assert d["result"]["parent_frame"] == "tool0" and d["result"]["child_frame"] == "cam"
    assert len(d["samples"]) == 10 and d["samples"][0].info["marker_count"] == 12
    for a, b in zip(samples, d["samples"]):
        assert np.allclose(a.base_T_effector, b.base_T_effector, atol=1e-12)
        assert np.allclose(a.camera_T_marker, b.camera_T_marker, atol=1e-12)
    assert np.allclose(hs.T_from_dict(d["result"]["transform"]), r.transform, atol=1e-12)
    assert len(d["result"]["residuals"]) == 10
    r2 = hs.solve(d["samples"], d["setup"])  # re-solve from the file gives the same result
    assert hs.T_diff(r2.transform, r.transform)[0] < 1e-6


def samples_from_effector_poses(setup, poses, noise=None):
    """Exact samples for given base_T_effector poses (same ground truth as synth)."""
    X = hs.make_T(hs.from_rotvec([0.3, -0.5, 1.2]), [0.12, -0.05, 0.31])
    F = hs.make_T(hs.from_rotvec([0.1, 0.2, -0.3]), [0.02, 0.01, 0.15])
    out = []
    for i, bTe in enumerate(poses):
        cTm = hs.inv_T(X) @ bTe @ F if setup == "eye_on_base" else hs.inv_T(X) @ hs.inv_T(bTe) @ F
        out.append(hs.Sample(bTe, cTm, stamp=float(i)))
    return X, F, out


def axis_rot(axis, deg):
    w = np.zeros(3)
    w["xyz".index(axis)] = math.radians(deg)
    return hs.from_rotvec(w)


HOME = hs.make_T(hs.from_rotvec([math.pi, 0, 0]), [0.8, 0.0, 0.6])


def test_leave_one_out_matches_independent_recomputation():
    setup = "eye_in_hand"
    X, F, samples = synth(setup, n=6, seed=4, noise_mm=0.3, noise_deg=0.05)
    r = hs.solve(samples, setup)
    assert r.loo_computed and r.loo_subsets == 6 and r.loo_failed == 0
    d = []
    for i in range(len(samples)):
        Xi = hs._raw_solve([s for k, s in enumerate(samples) if k != i], setup, "park")
        d.append(hs.T_diff(Xi, r.transform))
    d = np.array(d)
    assert r.loo_max_mm == pytest.approx(d[:, 0].max(), rel=1e-9)
    assert r.loo_max_deg == pytest.approx(d[:, 1].max(), rel=1e-9)
    assert r.loo_rms_mm == pytest.approx(math.sqrt(np.mean(d[:, 0] ** 2)), rel=1e-9)
    assert r.loo_rms_deg == pytest.approx(math.sqrt(np.mean(d[:, 1] ** 2)), rel=1e-9)
    assert r.loo_max_mm > 0.0


def test_leave_one_out_not_computed_at_min_samples():
    for seed in range(20):  # first non-degenerate 3-sample set
        _, _, samples = synth("eye_on_base", n=3, seed=seed, noise_mm=0.5, noise_deg=0.1)
        try:
            r = hs.solve(samples, "eye_on_base")
            break
        except hs.DegenerateSamples:
            continue
    assert not r.loo_computed and r.loo_subsets == 0 and r.loo_failed == 0
    assert r.loo_max_mm == 0.0
    assert "not computed" in r.summary()


def test_leave_one_out_counts_degenerate_subsets():
    """Three poses rotate about z only, one is tilted: leaving the tilted one out is degenerate."""
    poses = [HOME @ hs.make_T(axis_rot("z", a), [0.01 * k, 0.02, 0.0]) for k, a in enumerate((-20, 0, 25))]
    poses.append(HOME @ hs.make_T(axis_rot("x", 20) @ axis_rot("z", 10), [0.0, -0.03, 0.02]))
    X, F, samples = samples_from_effector_poses("eye_on_base", poses)
    r = hs.solve(samples, "eye_on_base")
    assert r.loo_failed == 1 and r.loo_subsets == 3 and r.loo_computed
    assert hs.T_diff(r.transform, X)[0] < 1e-6


@pytest.mark.parametrize("setup", hs.SETUPS)
def test_rotation_only_outlier_flagged(setup):
    X, F, samples = synth(setup, n=15, seed=5, noise_mm=0.3, noise_deg=0.05)
    bad = samples[4]
    t_before = bad.camera_T_marker[:3, 3].copy()
    bad.camera_T_marker = bad.camera_T_marker @ hs.make_T(axis_rot("y", 3.0), [0, 0, 0])  # 3 deg, no shift
    assert np.allclose(bad.camera_T_marker[:3, 3], t_before)
    r = hs.solve(samples, setup)
    assert 4 in [i for i, x in enumerate(r.residuals) if x.outlier]
    assert max(range(len(r.residuals)), key=lambda i: r.residuals[i].rotation_deg) == 4
    assert r.residuals[4].rotation_deg > 2.0


@pytest.mark.parametrize("setup", hs.SETUPS)
def test_two_axis_rotations_solve(setup):
    """Rotations about exactly two axes (x and z, never y) determine the solution."""
    rng = np.random.default_rng(7)
    poses = [HOME @ hs.make_T(axis_rot("x", rng.uniform(-20, 20)) @ axis_rot("z", rng.uniform(-30, 30)),
                              rng.uniform(-0.05, 0.05, 3)) for _ in range(10)]
    X, F, samples = samples_from_effector_poses(setup, poses)
    div = hs.rotation_diversity(samples)
    assert div["second_axis_deg"] > 6.0 and div["singular_values_deg"][2] < 0.5 * div["singular_values_deg"][1]
    r = hs.solve(samples, setup)
    dt, dr = hs.T_diff(r.transform, X)
    assert dt < 1e-6 and dr < 1e-6
    assert not any(k == "r.w.marginal_diversity" for k, _ in r.warning_items)


def test_mean_T_reflection_fix():
    """Rx(pi) + Ry(pi) + Rz(pi) = -I: the plain SVD projection U Vt would have det -1."""
    Ts = [hs.make_T(axis_rot(a, 180.0), [k, 0, 0]) for k, a in enumerate("xyz")]
    M = sum(T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(M)
    assert np.linalg.det(U @ Vt) < 0  # the case the fix handles
    R = hs.mean_T(Ts)[:3, :3]
    assert np.linalg.det(R) == pytest.approx(1.0, abs=1e-9)
    assert np.allclose(R.T @ R, np.eye(3), atol=1e-9)
    assert np.allclose(hs.mean_T(Ts)[:3, 3], [1.0, 0, 0])


@pytest.mark.parametrize("setup", hs.SETUPS)
def test_marginal_diversity_warning(setup):
    """Mostly z rotations with a small x tilt: diversity between min (3 deg) and 2 x min."""
    rng = np.random.default_rng(1)
    poses = [HOME @ hs.make_T(axis_rot("x", rng.uniform(-6, 6)) @ axis_rot("z", rng.uniform(-30, 30)),
                              rng.uniform(-0.05, 0.05, 3)) for _ in range(12)]
    X, F, samples = samples_from_effector_poses(setup, poses)
    sec = hs.rotation_diversity(samples)["second_axis_deg"]
    assert 3.0 <= sec < 6.0, sec
    r = hs.solve(samples, setup)
    assert ("r.w.marginal_diversity", {"deg": pytest.approx(sec)}) in r.warning_items
    assert any("diversity is marginal" in w for w in r.warnings)


def test_available_methods():
    m = hs.available_methods()
    assert m[0] == "park" == hs.DEFAULT_METHOD and set(m) <= set(hs.METHODS)
    assert hs.available_methods((4, 5)) == ("park", "horaud", "andreff")
    assert hs.available_methods((4, 11)) == ("park", "horaud", "andreff", "daniilidis")
    assert "tsai" not in hs.available_methods((4, 11))
    assert hs.opencv_version() == tuple(int(v) for v in cv2.__version__.split(".")[:2])


def test_unreliable_method_refused():
    X, F, samples = synth("eye_on_base", n=8)
    with pytest.raises(hs.UnreliableMethod, match="tsai") as e:
        hs.solve(samples, "eye_on_base", "tsai")
    assert isinstance(e.value, ValueError) and "allow_unreliable" in str(e.value)
    r = hs.solve(samples, "eye_on_base", "tsai", allow_unreliable=True)
    assert r.method == "tsai"
    for m in hs.available_methods():
        hs.solve(samples, "eye_on_base", m)
