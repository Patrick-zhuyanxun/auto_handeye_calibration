# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
import math

import numpy as np
import pytest

from auto_handeye_calibration import sampling as s


def centre_pose():
    # Tool pointing down-ish with some arbitrary rotation.
    r = s.rot_z(0.3) @ s.rot_x(math.pi) @ s.rot_y(0.2)
    t = np.eye(4)
    t[:3, :3] = r
    t[:3, 3] = (0.8, -0.1, 0.6)
    return s.Pose.from_matrix(t)


def asym_settings(**kw):
    base = dict(
        x=(-0.02, 0.08), y=(0.0, 0.05), z=(-0.10, -0.01),
        rx=(-5.0, 20.0), ry=(-30.0, 0.0), rz=(10.0, 40.0),
        count=60, mode="random", seed=7, order=True,
    )
    base.update(kw)
    return s.SamplerSettings(**base)


def test_quat_roundtrip():
    for a in np.linspace(-3, 3, 7):
        m = s.rot_x(a) @ s.rot_y(a / 2) @ s.rot_z(-a)
        assert np.allclose(s.quat_to_matrix(s.matrix_to_quat(m)), m, atol=1e-9)


def test_centre_first_and_count():
    c = centre_pose()
    poses = s.generate(c, asym_settings())
    assert len(poses) == 60
    assert poses[0].is_centre
    assert poses[0].pose == c
    assert sum(p.is_centre for p in poses) == 1


@pytest.mark.parametrize("mode", ["random", "halton"])
def test_asymmetric_ranges_respected(mode):
    st = asym_settings(mode=mode)
    poses = s.generate(centre_pose(), st)
    offs = np.array([p.offset for p in poses if not p.is_centre])
    for i, ax in enumerate(s.AXES):
        lo, hi = getattr(st, ax)
        assert offs[:, i].min() >= lo - 1e-12
        assert offs[:, i].max() <= hi + 1e-12
        # samples actually spread over the range
        assert offs[:, i].max() - offs[:, i].min() > 0.5 * (hi - lo)


def test_base_frame_translation_matches_offset():
    c = centre_pose()
    st = asym_settings(rx=(0, 0), ry=(0, 0), rz=(0, 0), translation_frame="base")
    for p in s.generate(c, st):
        d = np.array(p.pose.position) - np.array(c.position)
        assert np.allclose(d, p.offset[:3], atol=1e-9)
        assert np.allclose(p.pose.matrix()[:3, :3], c.matrix()[:3, :3], atol=1e-9)


def test_tool_frame_translation():
    c = centre_pose()
    st = asym_settings(rx=(0, 0), ry=(0, 0), rz=(0, 0), translation_frame="tool")
    rc = c.matrix()[:3, :3]
    for p in s.generate(c, st):
        d_tool = rc.T @ (np.array(p.pose.position) - np.array(c.position))
        assert np.allclose(d_tool, p.offset[:3], atol=1e-9)


def test_tool_frame_translation_uses_centre_orientation_even_with_rotation():
    c = centre_pose()
    p = s.apply_offset(c, (0.1, 0, 0, 0, 45, 0), "tool")
    rc = c.matrix()[:3, :3]
    assert np.allclose(np.array(p.position), np.array(c.position) + rc @ [0.1, 0, 0], atol=1e-9)


def test_rotation_magnitude_bounds():
    st = asym_settings()
    c = centre_pose()
    rc = c.matrix()[:3, :3]
    bound = math.radians(max(abs(v) for v in st.rx) + max(abs(v) for v in st.ry) + max(abs(v) for v in st.rz))
    for p in s.generate(c, st):
        r_off = rc.T @ p.pose.matrix()[:3, :3]
        assert np.allclose(r_off, s.offset_rotation(*p.offset[3:]), atol=1e-9)
        assert s.rotation_angle(r_off) <= bound + 1e-9


def test_single_axis_rotation_angle_exact():
    c = centre_pose()
    for ax in range(3):
        o = [0, 0, 0, 0, 0, 0]
        o[3 + ax] = 25.0
        p = s.apply_offset(c, o)
        r_off = c.matrix()[:3, :3].T @ p.matrix()[:3, :3]
        assert math.isclose(math.degrees(s.rotation_angle(r_off)), 25.0, abs_tol=1e-7)
        assert np.allclose(p.position, c.position)  # pivot at tool origin


def test_pivot_point_fixed_under_pure_rotation():
    c = centre_pose()
    pivot = (0.03, -0.02, 0.15)
    pivot_world = c.matrix() @ np.array([*pivot, 1.0])
    st = asym_settings(x=(0, 0), y=(0, 0), z=(0, 0), pivot=pivot)
    moved = 0
    for p in s.generate(c, st):
        pw = p.pose.matrix() @ np.array([*pivot, 1.0])
        assert np.allclose(pw, pivot_world, atol=1e-9)
        if np.linalg.norm(np.array(p.pose.position) - np.array(c.position)) > 1e-3:
            moved += 1
    assert moved > 0  # tool origin does move when pivot is offset


def test_pivot_plus_translation():
    c = centre_pose()
    pivot = (0.0, 0.0, 0.2)
    p = s.apply_offset(c, (0.01, 0.02, 0.03, 10, -10, 5), "base", pivot)
    pw0 = c.matrix() @ np.array([*pivot, 1.0])
    pw1 = p.matrix() @ np.array([*pivot, 1.0])
    assert np.allclose(pw1[:3] - pw0[:3], [0.01, 0.02, 0.03], atol=1e-9)


@pytest.mark.parametrize("mode", ["random", "halton"])
def test_determinism_by_seed(mode):
    a = s.generate(centre_pose(), asym_settings(mode=mode, seed=3))
    b = s.generate(centre_pose(), asym_settings(mode=mode, seed=3))
    c = s.generate(centre_pose(), asym_settings(mode=mode, seed=4))
    assert [p.offset for p in a] == [p.offset for p in b]
    assert [p.offset for p in a] != [p.offset for p in c]


def test_grid_counts():
    c = centre_pose()
    z = (0.0, 0.0)
    # 2 levels over x,y -> 4 corners + centre
    st = s.SamplerSettings(x=(-0.1, 0.1), y=(-0.05, 0.05), z=z, rx=z, ry=z, rz=z, mode="grid", grid_levels=2)
    poses = s.generate(c, st)
    assert len(poses) == 5 == s.grid_pose_count(st)
    # 3 levels over x,y,rz -> 27 including the zero offset == centre (deduplicated)
    st = s.SamplerSettings(x=(-0.1, 0.1), y=(-0.05, 0.05), z=z, rx=z, ry=z, rz=(-10, 10), mode="grid", grid_levels=3)
    poses = s.generate(c, st)
    assert len(poses) == 27 == s.grid_pose_count(st)
    assert sum(p.is_centre for p in poses) == 1
    # asymmetric grid: values are exactly the range ends
    st = s.SamplerSettings(x=(-0.02, 0.08), y=z, z=z, rx=z, ry=z, rz=z, mode="grid", grid_levels=2)
    xs = sorted(p.offset[0] for p in s.generate(c, st))
    assert xs == pytest.approx([-0.02, 0.0, 0.08])


def test_grid_too_large_rejected():
    st = s.SamplerSettings(mode="grid", grid_levels=5)  # 5^6 = 15625
    with pytest.raises(ValueError):
        s.generate(centre_pose(), st)


def test_invalid_range_rejected():
    with pytest.raises(ValueError):
        s.generate(centre_pose(), asym_settings(x=(0.1, -0.1)))


def test_ordering_shortens_path():
    c = centre_pose()
    unordered = s.generate(c, asym_settings(order=False, count=40))
    ordered = s.generate(c, asym_settings(order=True, count=40))
    assert ordered[0].is_centre
    assert sorted(p.offset for p in ordered) == sorted(p.offset for p in unordered)
    assert s.path_length(ordered) < s.path_length(unordered)


def test_yaml_round_trip(tmp_path):
    c = centre_pose()
    st = asym_settings(mode="halton", pivot=(0.0, 0.0123456, 0.1), translation_frame="tool",
                       x=(-0.0123456, 0.0876543), order=False, rotation_weight=0.37)
    poses = s.generate(c, st)
    cj = {"J1": 0.1, "J2": -0.2, "J3": 0.3, "J4": 0.0, "J5": -1.2, "J6": 3.0}
    path = tmp_path / "set.yaml"
    s.save_pose_set(str(path), s.PoseSet(c, st, poses, "base_link", "flange", cj))
    ps = s.load_pose_set(str(path))
    assert (ps.base_frame, ps.tool_frame) == ("base_link", "flange")
    assert ps.settings == st  # lossless, incl. order / rotation_weight / un-rounded floats
    assert ps.centre_joints == cj
    assert np.allclose(ps.centre.matrix(), c.matrix())
    assert len(ps.samples) == len(poses)
    for a, b in zip(poses, ps.samples):
        assert np.allclose(a.pose.matrix(), b.pose.matrix(), atol=1e-12)
        assert a.offset == pytest.approx(b.offset)
        assert a.is_centre == b.is_centre


def test_yaml_v1_loads_without_centre_joints(tmp_path):
    c = centre_pose()
    d = s.pose_set_to_dict(c, asym_settings(), s.generate(c, asym_settings(count=3)), "b", "t")
    d["version"] = 1
    del d["centre_joints"]
    ps = s.pose_set_from_dict(d)
    assert ps.centre_joints is None and len(ps.samples) == 3


@pytest.mark.parametrize("patch", [{"version": 99}, {"version": 0}, {"format": "other"}])
def test_yaml_rejects_bad_header(patch):
    c = centre_pose()
    d = s.pose_set_to_dict(c, asym_settings(), s.generate(c, asym_settings(count=2)))
    d.update(patch)
    with pytest.raises(ValueError):
        s.pose_set_from_dict(d)


def test_yaml_rejects_unknown_mode():
    c = centre_pose()
    d = s.pose_set_to_dict(c, asym_settings(), s.generate(c, asym_settings(count=2)))
    d["settings"]["mode"] = "sobol"
    with pytest.raises(ValueError):
        s.pose_set_from_dict(d)


# ---------------------------------------------------------------- rotation convention
Rot = pytest.importorskip("scipy.spatial.transform").Rotation


def test_offset_rotation_matches_scipy_intrinsic_xyz():
    rng = np.random.default_rng(0)
    for _ in range(200):
        a = rng.uniform(-170, 170, 3)
        ref = Rot.from_euler("XYZ", a, degrees=True).as_matrix()  # intrinsic X then Y then Z
        assert np.allclose(s.offset_rotation(*a), ref, atol=1e-12)


def test_apply_offset_matches_independent_reference():
    rng = np.random.default_rng(1)
    c = centre_pose()
    tc = c.matrix()
    for frame in ("base", "tool"):
        for _ in range(100):
            o = np.concatenate([rng.uniform(-0.1, 0.1, 3), rng.uniform(-60, 60, 3)])
            piv = rng.uniform(-0.2, 0.2, 3)
            r_off = Rot.from_euler("XYZ", o[3:], degrees=True).as_matrix()
            d = o[:3] if frame == "base" else tc[:3, :3] @ o[:3]
            r_ref = tc[:3, :3] @ r_off
            p_ref = tc[:3, 3] + d + tc[:3, :3] @ piv - r_ref @ piv
            p = s.apply_offset(c, o, frame, piv)
            m = p.matrix()
            assert np.allclose(m[:3, :3], r_ref, atol=1e-9)
            assert np.allclose(m[:3, 3], p_ref, atol=1e-9)


@pytest.mark.parametrize("axis,angle,col,expected", [
    (3, 90.0, 1, (0, 0, 1)),    # +rx: tool y -> +z
    (3, -90.0, 1, (0, 0, -1)),  # -rx: tool y -> -z
    (4, 90.0, 2, (1, 0, 0)),    # +ry: tool z -> +x
    (4, 90.0, 0, (0, 0, -1)),   # +ry: tool x -> -z
    (5, 90.0, 0, (0, 1, 0)),    # +rz: tool x -> +y
    (5, -90.0, 0, (0, -1, 0)),
])
def test_rotation_sign_cases(axis, angle, col, expected):
    ident = s.Pose((0, 0, 0), (0, 0, 0, 1))
    o = [0.0] * 6
    o[axis] = angle
    m = s.apply_offset(ident, o).matrix()
    assert np.allclose(m[:3, col], expected, atol=1e-12)


def test_rotations_are_intrinsic_tool_frame():
    # rx=90 then ry=90 (intrinsic): second rotation is about the *new* y axis.
    ident = s.Pose((0, 0, 0), (0, 0, 0, 1))
    m = s.apply_offset(ident, (0, 0, 0, 90, 90, 0)).matrix()[:3, :3]
    assert np.allclose(m, s.rot_x(math.pi / 2) @ s.rot_y(math.pi / 2), atol=1e-12)
    assert not np.allclose(m, s.rot_y(math.pi / 2) @ s.rot_x(math.pi / 2), atol=1e-3)
    # with a rotated centre the offset is applied on the right (tool frame), not the left
    c = centre_pose()
    rc = c.matrix()[:3, :3]
    m = s.apply_offset(c, (0, 0, 0, 0, 0, 30)).matrix()[:3, :3]
    assert np.allclose(m, rc @ s.rot_z(math.radians(30)), atol=1e-12)
    assert not np.allclose(m, s.rot_z(math.radians(30)) @ rc, atol=1e-3)


# ---------------------------------------------------------------- misc
@pytest.mark.parametrize("mode", ["random", "halton"])
def test_count_one_is_centre_only(mode):
    poses = s.generate(centre_pose(), asym_settings(mode=mode, count=1))
    assert len(poses) == 1 and poses[0].is_centre


def test_quaternion_normalised():
    p = s.Pose((0, 0, 0), (0, 0, 0, 2.0))
    assert p.quaternion == (0.0, 0.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        s.Pose((0, 0, 0), (0, 0, 0, 0))
    poses = s.generate(s.Pose((1, 2, 3), (0.0, 0.0, 0.2, 0.2)), asym_settings(count=3))
    assert np.isclose(np.linalg.norm(poses[0].pose.quaternion), 1.0)


def _naive_order(samples, w):
    remaining = list(samples[1:])
    out = [samples[0]]
    while remaining:
        j = min(range(len(remaining)), key=lambda k: s.pose_distance(out[-1].pose, remaining[k].pose, w))
        out.append(remaining.pop(j))
    return out


def test_vectorised_ordering_matches_naive():
    poses = s.generate(centre_pose(), asym_settings(order=False, count=80))
    fast = s.order_nearest_neighbour(poses, 0.2)
    slow = _naive_order(poses, 0.2)
    assert [p.offset for p in fast] == [p.offset for p in slow]


def test_ordering_2000_is_fast():
    import time
    t = time.time()
    poses = s.generate(centre_pose(), asym_settings(count=2000))
    assert len(poses) == 2000
    assert time.time() - t < 5.0


def _radical_inverse_ref(i, base):
    # digits of i in `base`, mirrored about the radix point
    digits = []
    while i:
        i, d = divmod(i, base)
        digits.append(d)
    return sum(d * base ** -(k + 1) for k, d in enumerate(digits))


def test_halton_skips_index_zero_and_matches_definition():
    seed = 7
    u = s._unit_samples(8, "halton", seed)
    shift = np.random.default_rng(seed).random(6)  # same seeded Cranley-Patterson shift
    primes = (2, 3, 5, 7, 11, 13)
    for n in range(8):
        expect = [(_radical_inverse_ref(n + 1, b) + shift[j]) % 1.0 for j, b in enumerate(primes)]
        assert u[n] == pytest.approx(expect, abs=1e-12)
    # index 0 (all-zero point) skipped: the first sample is not just the shift
    assert not np.allclose(u[0], shift)
    assert u[0][0] == pytest.approx((0.5 + shift[0]) % 1.0)
    # scaled: first offsets are not all at the range minimum (unshifted Halton index 0 would be)
    st = asym_settings(mode="halton", seed=seed, order=False, count=9)
    offs = np.array([p.offset for p in s.generate(centre_pose(), st)[1:]])
    mins = np.array([r[0] for r in st.ranges()])
    assert not np.allclose(offs[0], mins)
    assert not np.any(np.all(np.isclose(offs, mins), axis=1))


def test_sweep_order_sorts_along_one_axis_centre_first():
    c = s.Pose((0.5, 0.1, 0.4), (0.0, 0.0, 0.0, 1.0))
    base = s.generate(c, s.SamplerSettings(count=20, order=False))
    for axis, k, sign in (("x", 0, 1), ("-x", 0, -1), ("-y", 1, -1), ("z", 2, 1)):
        out = s.generate(c, s.SamplerSettings(count=20, sweep_axis=axis))
        v = [sign * p.offset[k] for p in out[1:]]
        assert out[0].is_centre and v == sorted(v)
        assert sorted(p.offset for p in out) == sorted(p.offset for p in base)
    with pytest.raises(ValueError):
        s.SamplerSettings(sweep_axis="left").validate()
