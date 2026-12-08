# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
import math

import numpy as np
import pytest

from auto_handeye_calibration import angles as a
from auto_handeye_calibration import sampling as s

D = math.radians


@pytest.mark.parametrize("deg,exp", [
    (179.9, 179.9), (180.0, 180.0), (180.1, -179.9), (-179.9, -179.9), (-180.0, 180.0), (-180.1, 179.9),
    (0.0, 0.0), (359.9, -0.1), (360.0, 0.0), (360.1, 0.1), (-0.1, -0.1), (540.0, 180.0), (-540.0, 180.0),
    (725.0, 5.0),
])
def test_wrap_deg_and_pi(deg, exp):
    assert a.wrap_deg(deg) == pytest.approx(exp, abs=1e-9)
    assert math.degrees(a.wrap_pi(D(deg))) == pytest.approx(exp, abs=1e-9)
    assert -180.0 < a.wrap_deg(deg) <= 180.0


@pytest.mark.parametrize("value,ref,exp", [
    (-179.0, 179.0, 181.0),   # crossing +-180: nearest equivalent is +181
    (179.0, -179.0, -181.0),
    (1.0, 359.0, 361.0),      # crossing 0/360
    (359.0, 1.0, -1.0),
    (10.0, 10.0, 10.0),
    (370.0, 0.0, 10.0),
])
def test_continuous_closest(value, ref, exp):
    assert math.degrees(a.closest_equivalent(D(value), D(ref), continuous=True)) == pytest.approx(exp, abs=1e-9)


def test_continuous_travel_across_boundaries():
    assert math.degrees(a.joint_travel(D(-179), D(179), continuous=True)) == pytest.approx(2.0)
    assert math.degrees(a.joint_travel(D(1), D(359), continuous=True)) == pytest.approx(2.0)
    assert math.degrees(a.joint_travel(D(-179), D(179), continuous=False)) == pytest.approx(-358.0)


# CRX-30iA J6: +-225 deg ; J4: +-190 deg ; J3: +-270 deg ; J1: +-179.9 deg
@pytest.mark.parametrize("value,ref,lo,hi", [
    (-178.0, 178.0, -225, 225),   # multi-turn joint, crossing +-180
    (178.0, -178.0, -225, 225),
    (-130.0, 220.0, -225, 225),   # nearer equivalent (230) excluded by the limit
    (150.0, -200.0, -225, 225),
    (2.0, 358.0, -270, 270),      # crossing 0/360 on a 540 deg joint
    (-350.0, 0.0, -270, 270),     # value outside the limits normalised into them
    (100.0, 0.0, -179.9, 179.9),  # < 360 deg range: single equivalent
    (-185.0, 175.0, -190, 190),
])
def test_revolute_closest_within_limits(value, ref, lo, hi):
    got = math.degrees(a.closest_equivalent(D(value), D(ref), D(lo), D(hi)))
    assert lo - 1e-6 <= got <= hi + 1e-6
    cands = [value + 360 * k for k in range(-3, 4) if lo - 1e-6 <= value + 360 * k <= hi + 1e-6]
    assert got == pytest.approx(min(cands, key=lambda c: abs(c - ref)), abs=1e-9)


def test_revolute_examples_explicit():
    # J6 at the centre = 220 deg, pose needs 230 (outside +225): only -130 is legal -> real travel 350 deg
    got = a.closest_equivalent(D(-130), D(220), D(-225), D(225))
    assert math.degrees(got) == pytest.approx(-130)
    assert abs(math.degrees(a.joint_travel(got, D(220)))) == pytest.approx(350)
    # J4 (+-190): centre 185, IK returns -170 (== 190): within limits -> 190, travel 5 deg
    got = a.closest_equivalent(D(-170), D(185), D(-190), D(190))
    assert math.degrees(got) == pytest.approx(190)
    # J6 centre 178, IK returns -178 -> 182 (travel 4 deg, not 356)
    got = a.closest_equivalent(D(-178), D(178), D(-225), D(225))
    assert math.degrees(a.joint_travel(got, D(178))) == pytest.approx(4)


def test_unknown_limits_unchanged():
    assert a.closest_equivalent(D(-179), D(179)) == D(-179)
    assert a.closest_equivalent(D(-179), D(179), float("nan"), float("nan")) == D(-179)


def _brute_closest(value, ref, lower, upper, eps=1e-9):
    """Reference: the original loop over every 2*pi multiple inside the limits."""
    k_lo = math.ceil((lower - eps - value) / a.TWO_PI)
    k_hi = math.floor((upper + eps - value) / a.TWO_PI)
    best = None
    for k in range(k_lo, k_hi + 1):
        c = value + k * a.TWO_PI
        if best is None or abs(c - ref) < abs(best - ref):
            best = c
    return value if best is None else best


def test_closest_matches_brute_force_randomized():
    rng = np.random.default_rng(12345)
    turn = a.TWO_PI
    for _ in range(20000):
        lo, hi = sorted(rng.uniform(-3 * turn, 3 * turn, 2))
        if rng.random() < 0.2:  # symmetric limits like real joints
            hi = abs(hi)
            lo = -hi
        value = rng.uniform(-5 * turn, 5 * turn)
        ref = rng.uniform(-4 * turn, 4 * turn)
        if rng.random() < 0.1:  # exact half-way ties
            ref = value + (rng.integers(-3, 3) + 0.5) * turn
        assert a.closest_equivalent(value, ref, lo, hi) == _brute_closest(value, ref, lo, hi)


def test_closest_only_legal_equivalent():
    # 130 deg, ref -224: the nearer equivalent -230 is outside +-225 -> 130
    assert math.degrees(a.closest_equivalent(D(130), D(-224), D(-225), D(225))) == pytest.approx(130)


@pytest.mark.parametrize("lo,hi", [(-1e9, 1e9), (-math.inf, math.inf), (-math.inf, 1e9), (-1e9, math.inf)])
def test_closest_huge_or_infinite_limits_fast(lo, hi):
    import time
    t = time.perf_counter()
    got = a.closest_equivalent(D(-178), D(178), lo, hi)
    assert time.perf_counter() - t < 0.01
    assert math.degrees(got) == pytest.approx(182)


def test_closest_one_sided_infinite_limit():
    # upper limit 200 deg, unlimited below: nearest-to-ref value must respect the finite side
    assert math.degrees(a.closest_equivalent(D(-130), D(220), -math.inf, D(200))) == pytest.approx(-130)
    assert math.degrees(a.closest_equivalent(D(-130), D(-1000), -math.inf, D(200))) == pytest.approx(-850)
    # no equivalent inside: unchanged
    assert a.closest_equivalent(1.0, 0.0, math.inf, math.inf) == 1.0
    assert a.closest_equivalent(1.0, 0.0, -math.inf, -math.inf) == 1.0
    assert a.closest_equivalent(1.0, 0.0, 2.0, 3.0) == 1.0


def test_closest_nan_value_or_ref_returned_unchanged():
    nan = float("nan")
    assert math.isnan(a.closest_equivalent(nan, 0.0, D(-225), D(225)))
    assert math.isnan(a.closest_equivalent(nan, 0.0, continuous=True))
    assert a.closest_equivalent(D(10), nan, D(-225), D(225)) == D(10)
    assert a.closest_equivalent(D(10), nan, continuous=True) == D(10)
    assert a.closest_equivalent(math.inf, 0.0, D(-225), D(225)) == math.inf
    assert a.closest_equivalent(D(10), 0.0, nan, D(225)) == D(10)  # NaN limit = unknown


def test_quaternion_sign_canonical():
    q = (0.1, -0.2, 0.3, -0.9)
    p1 = s.Pose((0, 0, 0), q)
    p2 = s.Pose((0, 0, 0), tuple(-v for v in q))
    assert p1.quaternion == p2.quaternion
    assert p1.quaternion[3] > 0
    # w == 0 (180 deg rotation): sign fixed by the first non-zero component
    assert s.Pose((0, 0, 0), (0, -1, 0, 0)).quaternion == s.Pose((0, 0, 0), (0, 1, 0, 0)).quaternion


@pytest.mark.parametrize("rpy", [(179.9, 0, 0), (-179.9, 0, 0), (180, 0, 0), (0, 0, 180), (0, 0, -179.99),
                                 (170, 30, -175), (-180, 45, 180)])
def test_rpy_display_range(rpy):
    r, p, y = (D(v) for v in rpy)
    m = s.rot_z(y) @ s.rot_y(p) @ s.rot_x(r)
    out = s.matrix_to_rpy_deg(m)
    assert all(-180 < v <= 180 for v in out)
    r2, p2, y2 = (D(v) for v in out)
    assert np.allclose(s.rot_z(y2) @ s.rot_y(p2) @ s.rot_x(r2), m, atol=1e-9)


def test_offsets_near_180_centre_are_wrap_free():
    # centre rotated ~180 deg about z; +-5 deg rz offsets must give +-5 deg relative rotations
    c = s.Pose((0, 0, 0), s.matrix_to_quat(s.rot_z(D(179.9))))
    for rz in (-5.0, 5.0):
        p = s.apply_offset(c, (0, 0, 0, 0, 0, rz))
        rel = c.matrix()[:3, :3].T @ p.matrix()[:3, :3]
        assert math.degrees(s.rotation_angle(rel)) == pytest.approx(5.0, abs=1e-9)


def test_rotation_range_beyond_180_rejected():
    with pytest.raises(ValueError):
        s.SamplerSettings(rx=(170, 190)).validate()
