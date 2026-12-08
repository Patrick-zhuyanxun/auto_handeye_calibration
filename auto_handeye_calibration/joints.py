# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Joint model from URDF + SRDF and joint-space checks (pure: no ROS).

* group joints: active (non-fixed, non-mimic) joints of an SRDF group (chain / joint / link /
  subgroup), in URDF order;
* travel between two values: plain difference for revolute (absolute, multi-turn) and prismatic
  joints, wrapped for continuous joints;
* normalisation of IK solutions to the 2*pi equivalent nearest a reference inside the limits;
* jump check against a reference configuration (deg for rotary joints, m for prismatic);
* planned-path validation: limits at every point, continuity, final point = goal, excursion beyond
  the start/goal span, distance from the centre configuration at every point, length of the move.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

from auto_handeye_calibration.angles import closest_equivalent, joint_travel, wrap_pi
from auto_handeye_calibration.i18n import Msg

NAN = float("nan")


@dataclass
class JointInfo:
    name: str
    type: str  # revolute | continuous | prismatic | fixed | floating | planar
    lower: float = NAN  # effective limits: URDF limits intersected with the user range (if any)
    upper: float = NAN
    mimic: bool = False
    user_lower: float = NAN  # user range (rad / m), NaN = none
    user_upper: float = NAN

    @property
    def rotary(self) -> bool:
        return self.type in ("revolute", "continuous")

    @property
    def user_limited(self) -> bool:
        return math.isfinite(self.user_lower) and math.isfinite(self.user_upper)

    def limits_known(self) -> bool:
        return math.isfinite(self.lower) and math.isfinite(self.upper)


def parse_joint_map(entries, value_count: int, what: str) -> Dict[str, Tuple[float, ...]]:
    """Parse ["J6:-90:90", "J4: -180 : 180"] (value_count=2) or ["J6:3.0"] (value_count=1); also accepts
    one string with ';' or ',' separated entries.  Empty strings are ignored.  Raises ValueError."""
    out: Dict[str, Tuple[float, ...]] = {}
    items = []
    for e in entries or []:
        items += [x for x in str(e).replace(";", ",").split(",")]
    for item in items:
        item = item.strip()
        if not item:
            continue
        parts = [x.strip() for x in item.split(":")]
        if len(parts) != value_count + 1 or not parts[0]:
            raise ValueError(f"{what}: '{item}' must look like " + ("NAME:MIN:MAX" if value_count == 2 else "NAME:VALUE"))
        try:
            vals = tuple(float(x) for x in parts[1:])
        except ValueError:
            raise ValueError(f"{what}: '{item}' has a non-numeric value")
        if not all(math.isfinite(v) for v in vals):
            raise ValueError(f"{what}: '{item}' has a non-finite value")
        if value_count == 2 and vals[0] > vals[1]:
            raise ValueError(f"{what}: '{item}' has min > max")
        if value_count == 1 and vals[0] < 0:
            raise ValueError(f"{what}: '{item}' has a negative weight")
        out[parts[0]] = vals
    return out


@dataclass
class Thresholds:
    jump_deg: float = 90.0  # max distance from the centre configuration (rotary)
    jump_m: float = 0.2  # same for prismatic joints
    excursion_deg: float = 10.0  # how far a path may leave the [start, goal] span
    excursion_m: float = 0.02
    step_deg: float = 30.0  # max change between consecutive trajectory points (continuity)
    step_m: float = 0.05
    move_deg: float = 90.0  # max travel of one move
    move_m: float = 0.2
    goal_rad: float = 0.01  # final point vs goal
    goal_m: float = 0.001


class JointModel:
    def __init__(self):
        self.joints: Dict[str, JointInfo] = {}
        self.tree: Dict[str, Tuple[str, str]] = {}  # child link -> (joint name, parent link)
        self.order: List[str] = []
        self.groups: Dict[str, ET.Element] = {}
        self.user_limits: Dict[str, Tuple[float, float]] = {}  # joint -> (lo, hi) in rad / m

    # ----------------------------------------------------------------- parsing
    def set_urdf(self, xml: str):
        root = ET.fromstring(xml)
        joints, tree, order = {}, {}, []
        for j in root.findall("joint"):
            name, jt = j.get("name"), j.get("type")
            lim = j.find("limit")
            lo = float(lim.get("lower", "nan")) if lim is not None else NAN
            hi = float(lim.get("upper", "nan")) if lim is not None else NAN
            joints[name] = JointInfo(name, jt, lo, hi, mimic=j.find("mimic") is not None)
            par, chi = j.find("parent"), j.find("child")
            if par is not None and chi is not None:
                tree[chi.get("link")] = (name, par.get("link"))
            order.append(name)
        self.joints, self.tree, self.order = joints, tree, order

    def set_srdf(self, xml: str):
        root = ET.fromstring(xml)
        self.groups = {g.get("name"): g for g in root.findall("group") if g.get("name")}

    @property
    def has_urdf(self) -> bool:
        return bool(self.joints)

    def set_user_limits(self, limits: Dict[str, Tuple[float, float]]):
        """User ranges (rad for rotary, m for prismatic), applied on top of the URDF limits everywhere."""
        self.user_limits = {k: (float(v[0]), float(v[1])) for k, v in (limits or {}).items()}

    def info(self, name: str) -> JointInfo:
        base = self.joints.get(name) or JointInfo(name, "revolute")
        if name not in self.user_limits:
            return base
        ulo, uhi = self.user_limits[name]
        lo = ulo if not math.isfinite(base.lower) else max(base.lower, ulo)
        hi = uhi if not math.isfinite(base.upper) else min(base.upper, uhi)
        return JointInfo(name, base.type, lo, hi, base.mimic, ulo, uhi)

    def limit_msg(self, ji: JointInfo, v: float, point: Optional[int] = None) -> Msg:
        """Why ``v`` is outside the effective limits (names the user range when that is the cause)."""
        if ji.type == "prismatic":
            vals = dict(value=v * 1000, lo=ji.lower * 1000, hi=ji.upper * 1000)
            unit = "_m"
        else:
            vals = dict(value=math.degrees(v), lo=math.degrees(ji.lower), hi=math.degrees(ji.upper))
            unit = ""
        user = ji.user_limited and not (ji.user_lower - 1e-6 <= v <= ji.user_upper + 1e-6)
        if point is None:
            return Msg(("m.user_limit" if user else "m.limit") + unit, joint=ji.name, **vals)
        return Msg(("m.path_user_limit" if user else "m.path_limit") + unit, joint=ji.name, point=point, **vals)

    # ----------------------------------------------------------------- groups
    def group_joints(self, group: str, _seen=None) -> List[str]:
        """Active joints of an SRDF group; [] if the group / URDF is unknown or a chain is broken."""
        if group not in self.groups or not self.tree:
            return []
        seen = _seen if _seen is not None else set()
        if group in seen:
            return []
        seen.add(group)
        out = []
        g = self.groups[group]
        for ch in g.findall("chain"):
            link, base, path = ch.get("tip_link"), ch.get("base_link"), []
            while link != base and link in self.tree:
                name, parent = self.tree[link]
                path.append(name)
                link = parent
            if link != base:
                return []
            out += path
        out += [j.get("name") for j in g.findall("joint")]
        out += [self.tree[ln.get("name")][0] for ln in g.findall("link") if ln.get("name") in self.tree]
        for sg in g.findall("group"):
            out += self.group_joints(sg.get("name"), seen)
        idx = {n: i for i, n in enumerate(self.order)}
        active = {n for n, j in self.joints.items() if j.type not in ("fixed",) and not j.mimic}
        return sorted({j for j in out if j in active}, key=lambda j: idx.get(j, 1e9))

    # ----------------------------------------------------------------- values
    def travel(self, name: str, a: float, b: float) -> float:
        """Signed travel b -> a."""
        return joint_travel(a, b, continuous=self.info(name).type == "continuous")

    def normalise(self, pos: Dict[str, float], ref: Dict[str, float], names: Sequence[str]):
        """2*pi equivalents nearest ``ref`` inside the limits. Returns (positions, error Msg or "")."""
        out = dict(pos)
        err = ""
        for n in names:
            if n not in out or n not in ref:
                continue
            ji = self.info(n)
            if ji.rotary:
                unlimited_continuous = ji.type == "continuous" and not ji.limits_known()
                out[n] = closest_equivalent(out[n], ref[n], ji.lower, ji.upper, continuous=unlimited_continuous)
            v = out[n]
            if ji.limits_known() and not (ji.lower - 1e-6 <= v <= ji.upper + 1e-6) and not err:
                err = self.limit_msg(ji, v)
        return out, err

    def deviation(self, name: str, d: float, thr: Thresholds, kind: str = "jump"):
        """(ratio to the threshold, Msg) for a travel ``d`` of one joint."""
        ji = self.info(name)
        if ji.type == "prismatic":
            lim = {"jump": thr.jump_m, "move": thr.move_m}[kind]
            return abs(d) / lim, Msg("m.jump_m", joint=name, value=abs(d) * 1000, thr=lim * 1000)
        lim = {"jump": thr.jump_deg, "move": thr.move_deg}[kind]
        return math.degrees(abs(d)) / lim, Msg("m.jump_deg", joint=name, value=math.degrees(abs(d)), thr=lim)

    def worst_jump(self, a: Dict[str, float], b: Dict[str, float], names: Sequence[str], thr: Thresholds):
        """(ratio to the threshold, description Msg, max rotary change in deg)."""
        worst, text, max_deg = 0.0, "", 0.0
        for n in names:
            if n not in a or n not in b:
                continue
            d = self.travel(n, a[n], b[n])
            if self.info(n).rotary:
                max_deg = max(max_deg, math.degrees(abs(d)))
            r, desc = self.deviation(n, d, thr)
            if r > worst:
                worst, text = r, desc
        return worst, text, max_deg

    def weighted_cost(self, a: Dict[str, float], b: Dict[str, float], names: Sequence[str],
                      weights: Dict[str, float]) -> float:
        """sqrt(sum w_j * travel_j^2); travel in rad for rotary joints and m for prismatic joints;
        joints without a weight count 1.0."""
        return math.sqrt(sum(weights.get(n, 1.0) * self.travel(n, a[n], b[n]) ** 2
                             for n in names if n in a and n in b))

    def within_tolerance(self, name: str, d: float, tol_rad: float, tol_m: float) -> bool:
        return abs(d) <= (tol_m if self.info(name).type == "prismatic" else tol_rad)

    def describe(self, name: str, d: float) -> Msg:
        """A travel as text with the right unit."""
        if self.info(name).type == "prismatic":
            return Msg("m.joint_mm", joint=name, value=d * 1000)
        return Msg("m.joint_deg", joint=name, value=math.degrees(d))

    # ----------------------------------------------------------------- paths
    def check_path(self, names: Sequence[str], points: Sequence[Sequence[float]], start: Dict[str, float],
                   goal: Dict[str, float], thr: Thresholds, centre: Optional[Dict[str, float]] = None,
                   check_move: bool = True) -> Optional[Msg]:
        """Validate a planned joint trajectory. ``points``: positions per point in ``names`` order.
        Returns None if acceptable, else the first reason (Msg)."""
        if not points:
            return Msg("m.path_empty")
        idx = {n: i for i, n in enumerate(names)}
        for n in names:
            if n not in start or n not in goal:
                return Msg("m.path_joint_missing", joint=n)
        for n in names:
            ji = self.info(n)
            col = [float(p[idx[n]]) for p in points]
            if not all(math.isfinite(v) for v in col):
                return Msg("m.path_nonfinite", joint=n)
            # unwrapped continuity (continuous joints may be reported wrapped)
            unwrapped = [col[0]]
            for v in col[1:]:
                step = wrap_pi(v - unwrapped[-1]) if ji.type == "continuous" else v - unwrapped[-1]
                lim = math.radians(thr.step_deg) if ji.rotary else thr.step_m
                if abs(step) > lim:
                    return Msg("m.path_discontinuous", detail=self.describe(n, step))
                unwrapped.append(unwrapped[-1] + step)
            # limits at every point
            if ji.limits_known():
                vals = unwrapped if ji.type == "continuous" else col
                for k, v in enumerate(vals):
                    if not (ji.lower - 1e-6 <= v <= ji.upper + 1e-6):
                        return self.limit_msg(ji, v, point=k)
            # path starts at start and ends at the goal
            s = unwrapped[0]
            e = unwrapped[-1]
            if not self.within_tolerance(n, self.travel(n, e, goal[n]), thr.goal_rad, thr.goal_m):
                return Msg("m.path_goal_mismatch", detail=self.describe(n, self.travel(n, e, goal[n])))
            # excursion beyond the [start, end] span
            lo, hi = min(s, e), max(s, e)
            exc = max(max(lo - v, v - hi, 0.0) for v in unwrapped)
            lim = math.radians(thr.excursion_deg) if ji.rotary else thr.excursion_m
            if exc > lim:
                if ji.type == "prismatic":
                    return Msg("m.path_excursion_m", joint=n, value=exc * 1000, thr=lim * 1000)
                return Msg("m.path_excursion", joint=n, value=math.degrees(exc), thr=thr.excursion_deg)
            # every point near the centre configuration
            if centre is not None and n in centre:
                for v in unwrapped:
                    r, desc = self.deviation(n, self.travel(n, v, centre[n]), thr)
                    if r > 1.0:
                        return Msg("m.path_far_from_centre", desc=desc)
            # length of this move
            if check_move:
                r, desc = self.deviation(n, self.travel(n, goal[n], start[n]), thr, "move")
                if r > 1.0:
                    return Msg("m.move_too_long", desc=desc)
        return None
