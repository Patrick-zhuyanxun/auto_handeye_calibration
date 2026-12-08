# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Unit tests for the pure joint model: group joints from SRDF/URDF (incl. mimic, link, subgroup,
continuous, prismatic), normalisation, jump check and planned-path validation."""
import math

import pytest

from auto_handeye_calibration.i18n import key_of
from auto_handeye_calibration.joints import JointModel, Thresholds

D = math.radians

URDF = """<robot name="r">
  <link name="world"/><link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="l4"/>
  <link name="tool"/><link name="finger_a"/><link name="finger_b"/><link name="rail"/>
  <joint name="fix" type="fixed"><parent link="world"/><child link="rail"/></joint>
  <joint name="slide" type="prismatic"><parent link="rail"/><child link="base"/>
    <limit lower="-0.5" upper="0.5" effort="1" velocity="1"/></joint>
  <joint name="j1" type="revolute"><parent link="base"/><child link="l1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/></joint>
  <joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/>
    <limit lower="-3.927" upper="3.927" effort="1" velocity="1"/></joint>
  <joint name="j3" type="continuous"><parent link="l2"/><child link="l3"/></joint>
  <joint name="j4" type="revolute"><parent link="l3"/><child link="l4"/>
    <limit lower="-1.0" upper="1.0" effort="1" velocity="1"/></joint>
  <joint name="flange" type="fixed"><parent link="l4"/><child link="tool"/></joint>
  <joint name="fa" type="prismatic"><parent link="tool"/><child link="finger_a"/>
    <limit lower="0" upper="0.04" effort="1" velocity="1"/></joint>
  <joint name="fb" type="prismatic"><parent link="tool"/><child link="finger_b"/>
    <limit lower="0" upper="0.04" effort="1" velocity="1"/><mimic joint="fa"/></joint>
</robot>"""

SRDF = """<robot name="r">
  <group name="arm"><chain base_link="base" tip_link="tool"/></group>
  <group name="rail"><joint name="slide"/></group>
  <group name="gripper"><link name="finger_a"/><link name="finger_b"/></group>
  <group name="whole"><group name="rail"/><group name="arm"/><group name="gripper"/></group>
  <group name="broken"><chain base_link="world" tip_link="nonexistent"/></group>
</robot>"""


@pytest.fixture
def jm():
    m = JointModel()
    m.set_urdf(URDF)
    m.set_srdf(SRDF)
    return m


def test_group_joints_chain_link_subgroup_mimic(jm):
    assert jm.group_joints("arm") == ["j1", "j2", "j3", "j4"]  # fixed joint 'flange' excluded
    assert jm.group_joints("rail") == ["slide"]
    assert jm.group_joints("gripper") == ["fa"]  # mimic joint fb excluded
    assert jm.group_joints("whole") == ["slide", "j1", "j2", "j3", "j4", "fa"]  # URDF order
    assert jm.group_joints("broken") == [] and jm.group_joints("nope") == []
    assert JointModel().group_joints("arm") == []  # no URDF/SRDF yet: fail closed (empty)


def test_travel_continuous_wrapped(jm):
    assert jm.travel("j3", D(-179), D(179)) == pytest.approx(D(2))
    assert jm.travel("j2", D(-179), D(179)) == pytest.approx(D(-358))
    assert jm.travel("slide", 0.3, 0.1) == pytest.approx(0.2)


def test_normalise(jm):
    names = jm.group_joints("whole")
    ref = {"slide": 0.0, "j1": 0.0, "j2": D(170), "j3": D(178), "j4": 0.0, "fa": 0.0}
    pos = {"slide": 0.1, "j1": D(10), "j2": D(-170), "j3": D(-178), "j4": 0.2, "fa": 0.01}
    out, err = jm.normalise(pos, ref, names)
    assert err == ""
    assert out["j2"] == pytest.approx(D(190))  # +-225 deg joint: equivalent near the reference
    assert out["j3"] == pytest.approx(D(182))  # continuous: nearest to ref
    assert out["slide"] == 0.1 and out["fa"] == 0.01  # prismatic untouched
    out, err = jm.normalise({**pos, "j4": 2.0}, ref, names)  # outside +-1 rad, no equivalent inside
    assert key_of(err) == "m.limit"


def test_worst_jump_units(jm):
    names = jm.group_joints("whole")
    a = {n: 0.0 for n in names}
    thr = Thresholds(jump_deg=90.0, jump_m=0.2)
    r, desc, max_deg = jm.worst_jump({**a, "slide": 0.3}, a, names, thr)
    assert r == pytest.approx(1.5) and key_of(desc) == "m.jump_m" and max_deg == 0.0
    assert "300 mm" in desc  # prismatic shown in mm, not degrees
    r, desc, max_deg = jm.worst_jump({**a, "j3": D(350)}, a, names, thr)
    assert max_deg == pytest.approx(10.0)  # continuous: 350 deg == -10 deg
    r, desc, _ = jm.worst_jump({**a, "j2": D(135)}, a, names, thr)
    assert r == pytest.approx(1.5) and key_of(desc) == "m.jump_deg"


def _path(names, start, goal, n=20, bump=None):
    pts = []
    for k in range(n + 1):
        t = k / n
        p = [start[j] + (goal[j] - start[j]) * t for j in names]
        if bump:
            for j, amp in bump.items():
                p[names.index(j)] += amp * math.sin(math.pi * t)
        pts.append(p)
    return pts


def test_check_path_ok_and_each_rejection(jm):
    names = jm.group_joints("arm")
    thr = Thresholds(jump_deg=90, excursion_deg=10, step_deg=30, move_deg=90)
    s = {"j1": 0.0, "j2": 0.0, "j3": 0.0, "j4": 0.0}
    g = {"j1": D(40), "j2": D(10), "j3": D(-20), "j4": 0.3}
    assert jm.check_path(names, _path(names, s, g), s, g, thr, centre=s) is None
    # excursion beyond the start/goal span (J1 swings 30 deg past its goal and back)
    bad = jm.check_path(names, _path(names, s, g, bump={"j1": D(30)}), s, g, thr)
    assert key_of(bad) == "m.path_excursion"
    # small detours are allowed
    assert jm.check_path(names, _path(names, s, g, bump={"j1": D(5)}), s, g, thr) is None
    # joint limit at an intermediate point (j4 limit +-1 rad)
    bad = jm.check_path(names, _path(names, s, g, bump={"j4": 0.9}), s, g, Thresholds(excursion_deg=90))
    assert key_of(bad) == "m.path_limit"
    # discontinuity
    pts = _path(names, s, g)
    pts[10][names.index("j2")] += D(60)
    assert key_of(jm.check_path(names, pts, s, g, thr)) == "m.path_discontinuous"
    # final point is not the goal
    assert key_of(jm.check_path(names, _path(names, s, {**g, "j1": D(45)}), s, g, thr)) == "m.path_goal_mismatch"
    # far from the centre configuration somewhere along the path
    far = {"j1": D(100), "j2": 0.0, "j3": 0.0, "j4": 0.0}
    bad = jm.check_path(names, _path(names, s, far), s, far, thr, centre=s, check_move=False)
    assert key_of(bad) == "m.path_far_from_centre"
    # move too long (consecutive-move travel bound), even without a centre
    bad = jm.check_path(names, _path(names, s, far), s, far, Thresholds(move_deg=60, excursion_deg=10))
    assert key_of(bad) == "m.move_too_long"
    # non-finite value / empty path
    pts = _path(names, s, g)
    pts[3][0] = float("nan")
    assert key_of(jm.check_path(names, pts, s, g, thr)) == "m.path_nonfinite"
    assert key_of(jm.check_path(names, [], s, g, thr)) == "m.path_empty"


def test_check_path_continuous_wrap_is_continuous(jm):
    names = ["j3"]
    s, g = {"j3": D(170)}, {"j3": D(-170)}  # 20 deg move across +-180
    pts = [[(math.radians(170 + 2 * k) + math.pi) % (2 * math.pi) - math.pi] for k in range(11)]  # reported wrapped
    assert jm.check_path(names, pts, s, g, Thresholds()) is None


def test_check_path_prismatic_units(jm):
    names = ["slide"]
    s, g = {"slide": 0.0}, {"slide": 0.1}
    bad = jm.check_path(names, _path(names, s, g, bump={"slide": 0.15}), s, g, Thresholds(excursion_m=0.02))
    assert key_of(bad) == "m.path_excursion_m" and "mm" in bad


# ------------------------------------------------------------------ user ranges and weights
from auto_handeye_calibration.joints import parse_joint_map  # noqa: E402


def test_parse_joint_map():
    assert parse_joint_map(["J6:-90:90", " J4 : -180 : 180 "], 2, "x") == {"J6": (-90.0, 90.0), "J4": (-180.0, 180.0)}
    assert parse_joint_map(["J6:-90:90, J4:-1:1; J2:0:1"], 2, "x") == {"J6": (-90.0, 90.0), "J4": (-1.0, 1.0),
                                                                     "J2": (0.0, 1.0)}
    assert parse_joint_map(["", ""], 2, "x") == {}
    assert parse_joint_map(["J6:3", "J1:0.5"], 1, "w") == {"J6": (3.0,), "J1": (0.5,)}
    for bad in (["J6:90:-90"], ["J6:-90"], ["J6:a:b"], [":1:2"], ["J6:nan:1"]):
        with pytest.raises(ValueError):
            parse_joint_map(bad, 2, "x")
    with pytest.raises(ValueError):
        parse_joint_map(["J6:-1"], 1, "w")


def test_user_range_intersects_urdf_and_names_itself(jm):
    jm.set_user_limits({"j2": (D(-90), D(90)), "j3": (D(-45), D(45))})
    ji = jm.info("j2")
    assert ji.lower == pytest.approx(D(-90)) and ji.upper == pytest.approx(D(90)) and ji.user_limited
    assert jm.info("j1").lower == pytest.approx(-3.14)  # untouched joint keeps the URDF limits
    assert jm.info("j3").limits_known()  # a continuous joint with a user range becomes limited
    names = jm.group_joints("arm")
    ref = {n: 0.0 for n in names}
    out, err = jm.normalise({**ref, "j2": D(120)}, ref, names)
    assert key_of(err) == "m.user_limit" and "user range" in err
    # 2*pi equivalent chosen inside the user range
    out, err = jm.normalise({**ref, "j3": D(-330)}, ref, names)
    assert out["j3"] == pytest.approx(D(30)) and err == ""
    # every path point must stay inside the user range, not only the goal
    s, g = dict(ref), dict(ref)  # start and goal inside the range, the middle of the path is not
    bad = jm.check_path(names, _path(names, s, g, bump={"j2": D(120)}), s, g, Thresholds(excursion_deg=180))
    assert key_of(bad) == "m.path_user_limit"
    jm.set_user_limits({})


def test_weighted_cost_prefers_cheap_joints(jm):
    names = ["j1", "j3"]
    c = {"j1": 0.0, "j3": 0.0}
    a = {"j1": D(90), "j3": 0.0}  # moves the base
    b = {"j1": 0.0, "j3": D(90)}  # moves the wrist
    w = {"j3": 4.0, "j1": 0.25}
    assert jm.weighted_cost(b, c, names, w) > jm.weighted_cost(a, c, names, w)
    assert jm.weighted_cost(a, c, names, {}) == pytest.approx(jm.weighted_cost(b, c, names, {}))
    # continuous joint: distance uses the wrapped travel
    assert jm.weighted_cost({"j1": 0.0, "j3": D(350)}, c, names, {}) == pytest.approx(D(10))
