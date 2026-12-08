# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Pure pose-sampling core for hand-eye calibration (no ROS imports).

Conventions
-----------
* A pose is ``Pose(position=(x, y, z) [m], quaternion=(x, y, z, w))`` of the
  tool frame expressed in the base frame.
* Translation offsets (m) are applied in the base frame or in the *centre*
  tool frame (``translation_frame``).
* Rotation offsets (deg) are intrinsic X-Y-Z (rx, then ry, then rz) composed
  in the tool frame: ``R = R_centre @ Rx(rx) @ Ry(ry) @ Rz(rz)``.  The rotation
  is applied about ``pivot`` (a point given in tool-frame coordinates, default
  the tool origin), so the pivot point does not move under a pure rotation
  offset.  Set the pivot to the board centre to keep the board roughly in place
  in the camera image while the wrist tilts.
* The centre pose is always the first pose of the generated list.
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

from auto_handeye_calibration.angles import wrap_deg

AXES = ("x", "y", "z", "rx", "ry", "rz")
MODES = ("random", "halton", "grid")
TRANSLATION_FRAMES = ("base", "tool")
MAX_GRID_POSES = 2000
FILE_FORMAT_VERSION = 2  # v2 adds centre_joints; v1 files still load


# ----------------------------------------------------------------------------
# Quaternion / rotation helpers (quaternions are (x, y, z, w))
# ----------------------------------------------------------------------------
def quat_to_matrix(q: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        raise ValueError("zero-length quaternion")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def matrix_to_quat(m: np.ndarray) -> Tuple[float, float, float, float]:
    m = np.asarray(m, dtype=float)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def offset_rotation(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """Intrinsic X-Y-Z rotation offset (tool frame)."""
    return rot_x(math.radians(rx_deg)) @ rot_y(math.radians(ry_deg)) @ rot_z(math.radians(rz_deg))


def matrix_to_rpy_deg(m: np.ndarray) -> Tuple[float, float, float]:
    """ROS-style roll/pitch/yaw (fixed X-Y-Z, R = Rz(y) Ry(p) Rx(r)) in degrees, each in (-180, 180].
    For display only - all maths uses matrices/quaternions."""
    m = np.asarray(m, dtype=float)
    pitch = math.asin(max(-1.0, min(1.0, -m[2, 0])))
    if abs(m[2, 0]) < 1 - 1e-9:
        roll = math.atan2(m[2, 1], m[2, 2])
        yaw = math.atan2(m[1, 0], m[0, 0])
    else:  # gimbal lock: put everything into yaw
        roll = 0.0
        yaw = math.atan2(-m[0, 1], m[1, 1])
    return tuple(wrap_deg(math.degrees(a)) for a in (roll, pitch, yaw))


def rotation_angle(m: np.ndarray) -> float:
    """Rotation angle (rad) of a rotation matrix."""
    c = (np.trace(m) - 1.0) / 2.0
    return math.acos(max(-1.0, min(1.0, c)))


# ----------------------------------------------------------------------------
# Data classes
# ----------------------------------------------------------------------------
@dataclass
class Pose:
    position: Tuple[float, float, float]
    quaternion: Tuple[float, float, float, float]  # x, y, z, w (normalised on construction)

    def __post_init__(self):
        self.position = tuple(float(v) for v in self.position)
        q = np.asarray(self.quaternion, dtype=float)
        n = float(np.linalg.norm(q))
        if q.shape != (4,) or n < 1e-9:
            raise ValueError(f"invalid quaternion {self.quaternion}")
        q = q / n
        # canonical sign: q and -q are the same rotation; keep w > 0 (or first non-zero component > 0)
        for v in (q[3], q[0], q[1], q[2]):
            if abs(v) > 1e-12:
                if v < 0:
                    q = -q
                break
        self.quaternion = tuple(float(v) for v in q)

    def matrix(self) -> np.ndarray:
        t = np.eye(4)
        t[:3, :3] = quat_to_matrix(self.quaternion)
        t[:3, 3] = self.position
        return t

    @staticmethod
    def from_matrix(t: np.ndarray) -> "Pose":
        return Pose(tuple(float(v) for v in t[:3, 3]), matrix_to_quat(t[:3, :3]))


@dataclass
class SamplePose:
    """A generated pose plus the offsets that produced it (for display)."""

    pose: Pose
    offset: Tuple[float, float, float, float, float, float]  # x,y,z [m], rx,ry,rz [deg]
    is_centre: bool = False


SWEEP_AXES = ("travel", "x", "-x", "y", "-y", "z", "-z")


@dataclass
class SamplerSettings:
    # [min, max] per axis; translation in metres, rotation in degrees.
    x: Tuple[float, float] = (-0.05, 0.05)
    y: Tuple[float, float] = (-0.05, 0.05)
    z: Tuple[float, float] = (-0.03, 0.03)
    rx: Tuple[float, float] = (-15.0, 15.0)
    ry: Tuple[float, float] = (-15.0, 15.0)
    rz: Tuple[float, float] = (-20.0, 20.0)
    count: int = 15  # total poses incl. centre (random / halton)
    mode: str = "random"
    seed: int = 0
    grid_levels: int = 2  # levels per active axis (grid mode)
    translation_frame: str = "base"  # 'base' or 'tool'
    pivot: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # tool-frame point [m]
    rotation_weight: float = 0.2  # m per rad, used in travel-distance ordering
    order: bool = True
    # with order: visit the poses sorted along this offset axis ('x' ascending, '-x' descending, ...);
    # 'travel' = nearest neighbour
    sweep_axis: str = "travel"

    def validate(self) -> None:
        for ax in AXES:
            lo, hi = getattr(self, ax)
            if lo > hi:
                raise ValueError(f"{ax}: min {lo} > max {hi}")
            if ax.startswith("r") and (lo < -180.0 or hi > 180.0):
                raise ValueError(f"{ax}: rotation offsets must lie in [-180, 180] deg (got {lo}..{hi})")
        if self.mode not in MODES:  # also catches unknown modes from loaded files
            raise ValueError(f"unknown mode {self.mode!r}, expected one of {MODES}")
        if self.translation_frame not in TRANSLATION_FRAMES:
            raise ValueError(f"unknown translation_frame {self.translation_frame!r}")
        if self.sweep_axis not in SWEEP_AXES:
            raise ValueError(f"unknown sweep_axis {self.sweep_axis!r}, expected one of {SWEEP_AXES}")
        if self.count < 1:
            raise ValueError("count must be >= 1")
        if self.grid_levels < 1:
            raise ValueError("grid_levels must be >= 1")

    def ranges(self) -> List[Tuple[float, float]]:
        return [tuple(getattr(self, ax)) for ax in AXES]

    def to_dict(self) -> Dict:
        d = dataclasses.asdict(self)
        for k, v in d.items():
            if isinstance(v, tuple):
                d[k] = [float(x) for x in v]
        return d

    @staticmethod
    def from_dict(d: Dict) -> "SamplerSettings":
        names = {f.name for f in dataclasses.fields(SamplerSettings)}
        kwargs = {}
        for k, v in (d or {}).items():
            if k not in names:
                continue
            kwargs[k] = tuple(float(x) for x in v) if isinstance(v, (list, tuple)) else v
        s = SamplerSettings(**kwargs)
        s.count = int(s.count)
        s.seed = int(s.seed)
        s.grid_levels = int(s.grid_levels)
        s.order = bool(s.order)
        s.rotation_weight = float(s.rotation_weight)
        s.validate()
        return s


# ----------------------------------------------------------------------------
# Pose composition
# ----------------------------------------------------------------------------
def apply_offset(
    centre: Pose,
    offset: Sequence[float],
    translation_frame: str = "base",
    pivot: Sequence[float] = (0.0, 0.0, 0.0),
) -> Pose:
    """Apply a 6-D offset (x,y,z [m], rx,ry,rz [deg]) to ``centre``."""
    dx, dy, dz, rx, ry, rz = (float(v) for v in offset)
    t_c = centre.matrix()
    r_c = t_c[:3, :3]
    p_c = t_c[:3, 3]
    d = np.array([dx, dy, dz])
    if translation_frame == "tool":
        d = r_c @ d
    elif translation_frame != "base":
        raise ValueError(f"unknown translation_frame {translation_frame!r}")
    r_off = offset_rotation(rx, ry, rz)
    piv = np.asarray(pivot, dtype=float)
    r_new = r_c @ r_off
    # Keep the pivot point (tool frame coordinates) fixed under the rotation.
    p_new = p_c + d + r_c @ piv - r_new @ piv
    t = np.eye(4)
    t[:3, :3] = r_new
    t[:3, 3] = p_new
    return Pose.from_matrix(t)


# ----------------------------------------------------------------------------
# Offset generators (unit hypercube -> ranges)
# ----------------------------------------------------------------------------
_PRIMES = (2, 3, 5, 7, 11, 13)


def _radical_inverse(i: int, base: int) -> float:
    f, r = 1.0, 0.0
    while i > 0:
        f /= base
        r += f * (i % base)
        i //= base
    return r


def _unit_samples(n: int, mode: str, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    if n <= 0:
        return np.zeros((0, 6))
    if mode == "random":
        return rng.random((n, 6))
    if mode == "halton":
        # Halton with a random Cranley-Patterson shift (seeded) and a skip.
        pts = np.array([[_radical_inverse(i + 1, b) for b in _PRIMES] for i in range(n)])
        shift = rng.random(6)
        return (pts + shift) % 1.0
    raise ValueError(mode)


def _scale(unit: np.ndarray, ranges: Sequence[Tuple[float, float]]) -> np.ndarray:
    lo = np.array([r[0] for r in ranges])
    hi = np.array([r[1] for r in ranges])
    return lo + unit * (hi - lo)


def _grid_offsets(ranges: Sequence[Tuple[float, float]], levels: int) -> np.ndarray:
    axes_values = []
    for lo, hi in ranges:
        if hi - lo <= 0 or levels == 1:
            axes_values.append(np.array([(lo + hi) / 2.0 if levels == 1 else lo]))
        else:
            axes_values.append(np.linspace(lo, hi, levels))
    total = int(np.prod([len(v) for v in axes_values]))
    if total > MAX_GRID_POSES:
        raise ValueError(
            f"grid would produce {total} poses (> {MAX_GRID_POSES}); reduce levels or active axes"
        )
    mesh = np.meshgrid(*axes_values, indexing="ij")
    return np.stack([m.ravel() for m in mesh], axis=1)


def grid_pose_count(settings: SamplerSettings) -> int:
    """Number of poses ``generate`` returns in grid mode (incl. centre)."""
    offs = _grid_offsets(settings.ranges(), settings.grid_levels)
    has_zero = any(np.allclose(o, 0.0) for o in offs)
    return len(offs) + (0 if has_zero else 1)


# ----------------------------------------------------------------------------
# Ordering
# ----------------------------------------------------------------------------
def pose_distance(a: Pose, b: Pose, rotation_weight: float = 0.2) -> float:
    ta, tb = a.matrix(), b.matrix()
    dt = float(np.linalg.norm(ta[:3, 3] - tb[:3, 3]))
    dr = rotation_angle(ta[:3, :3].T @ tb[:3, :3])
    return dt + rotation_weight * dr


def order_nearest_neighbour(samples: List[SamplePose], rotation_weight: float = 0.2) -> List[SamplePose]:
    """Greedy nearest-neighbour tour starting at samples[0] (the centre). Vectorised, O(n^2)."""
    n = len(samples)
    if n <= 2:
        return list(samples)
    mats = np.array([s.pose.matrix() for s in samples])
    pos = mats[:, :3, 3]
    rot = mats[:, :3, :3].reshape(n, 9)
    remaining = np.ones(n, dtype=bool)
    remaining[0] = False
    order = [0]
    cur = 0
    for _ in range(n - 1):
        idx = np.nonzero(remaining)[0]
        dt = np.linalg.norm(pos[idx] - pos[cur], axis=1)
        c = np.clip((rot[idx] @ rot[cur] - 1.0) / 2.0, -1.0, 1.0)  # trace(Ra^T Rb) = sum(Ra*Rb)
        d = dt + rotation_weight * np.arccos(c)
        cur = int(idx[int(np.argmin(d))])
        remaining[cur] = False
        order.append(cur)
    return [samples[i] for i in order]


def order_sweep(samples: List[SamplePose], axis: str) -> List[SamplePose]:
    """Centre first, then sorted along one translation offset axis (stable for equal offsets)."""
    k, sign = "xyz".index(axis[-1]), -1.0 if axis.startswith("-") else 1.0
    return list(samples[:1]) + sorted(samples[1:], key=lambda s: round(sign * s.offset[k], 6))


def path_length(samples: Sequence[SamplePose], rotation_weight: float = 0.2) -> float:
    return sum(
        pose_distance(samples[i].pose, samples[i + 1].pose, rotation_weight) for i in range(len(samples) - 1)
    )


# ----------------------------------------------------------------------------
# Main entry point
# ----------------------------------------------------------------------------
def generate(centre: Pose, settings: SamplerSettings) -> List[SamplePose]:
    settings.validate()
    ranges = settings.ranges()
    if settings.mode == "grid":
        offsets = _grid_offsets(ranges, settings.grid_levels)
        offsets = np.array([o for o in offsets if not np.allclose(o, 0.0)]).reshape(-1, 6)
    else:
        offsets = _scale(_unit_samples(settings.count - 1, settings.mode, settings.seed), ranges)
    samples = [SamplePose(centre, (0.0,) * 6, is_centre=True)]
    for o in offsets:
        samples.append(
            SamplePose(
                apply_offset(centre, o, settings.translation_frame, settings.pivot),
                tuple(float(v) for v in o),
            )
        )
    return order_samples(samples, settings)


def order_samples(samples: List[SamplePose], settings: SamplerSettings) -> List[SamplePose]:
    """Sort as the settings ask; samples[0] (the centre) stays first."""
    if settings.order:
        if settings.sweep_axis == "travel":
            samples = order_nearest_neighbour(samples, settings.rotation_weight)
        else:
            samples = order_sweep(samples, settings.sweep_axis)
    return samples


# ----------------------------------------------------------------------------
# YAML persistence
# ----------------------------------------------------------------------------
def pose_set_to_dict(
    centre: Pose,
    settings: SamplerSettings,
    samples: Sequence[SamplePose],
    base_frame: str = "",
    tool_frame: str = "",
    extra: Optional[Dict] = None,
    centre_joints: Optional[Dict[str, float]] = None,
) -> Dict:
    def pose_d(p: Pose) -> Dict:
        return {"position": [float(v) for v in p.position], "quaternion_xyzw": [float(v) for v in p.quaternion]}

    d = {
        "format": "auto_handeye_calibration/pose_set",
        "version": FILE_FORMAT_VERSION,
        "base_frame": base_frame,
        "tool_frame": tool_frame,
        "settings": settings.to_dict(),
        "centre": pose_d(centre),
        # joint configuration the operator parked the arm in when the centre was captured
        "centre_joints": None if centre_joints is None else {str(k): float(v) for k, v in centre_joints.items()},
        "poses": [
            {**pose_d(s.pose), "offset": [float(v) for v in s.offset], "is_centre": bool(s.is_centre)}
            for s in samples
        ],
    }
    if extra:
        d["extra"] = extra
    return d


def pose_set_from_dict(d: Dict):
    if d.get("format") != "auto_handeye_calibration/pose_set":
        raise ValueError("not a auto_handeye_calibration pose set")
    ver = int(d.get("version", 0))
    if ver < 1 or ver > FILE_FORMAT_VERSION:
        raise ValueError(f"unsupported pose set version {ver} (supported 1..{FILE_FORMAT_VERSION})")

    def pose_of(e: Dict) -> Pose:
        return Pose(tuple(float(v) for v in e["position"]), tuple(float(v) for v in e["quaternion_xyzw"]))

    centre = pose_of(d["centre"])
    settings = SamplerSettings.from_dict(d.get("settings", {}))
    samples = [
        SamplePose(pose_of(e), tuple(float(v) for v in e.get("offset", [0.0] * 6)), bool(e.get("is_centre", False)))
        for e in d.get("poses", [])
    ]
    cj = d.get("centre_joints")
    centre_joints = None if not cj else {str(k): float(v) for k, v in cj.items()}
    return PoseSet(centre, settings, samples, d.get("base_frame", ""), d.get("tool_frame", ""), centre_joints)


@dataclass
class PoseSet:
    centre: Pose
    settings: SamplerSettings
    samples: List[SamplePose]
    base_frame: str = ""
    tool_frame: str = ""
    centre_joints: Optional[Dict[str, float]] = None


def save_pose_set(path: str, ps: PoseSet, extra: Optional[Dict] = None):
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(
            pose_set_to_dict(ps.centre, ps.settings, ps.samples, ps.base_frame, ps.tool_frame, extra, ps.centre_joints),
            f,
            sort_keys=False,
            allow_unicode=True,
        )


def load_pose_set(path: str) -> PoseSet:
    with open(path, "r", encoding="utf-8") as f:
        return pose_set_from_dict(yaml.safe_load(f))
