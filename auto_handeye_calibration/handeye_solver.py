# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Hand-eye calibration solver and quality metrics (pure: numpy + OpenCV, no ROS).

Setups and results
------------------
* ``eye_on_base``: camera fixed, board on the arm.  Result ``base_T_camera``.
  Constant transform used for residuals: ``effector_T_marker``.
* ``eye_in_hand``: camera on the arm, board fixed.  Result ``effector_T_camera``.
  Constant transform used for residuals: ``base_T_marker``.

Each sample holds ``base_T_effector`` (robot) and ``camera_T_marker`` (tracker), 4x4.

Solver: ``cv2.calibrateHandEye``.  Default method ``park`` (Park & Martin 1994):
a closed-form least-squares rotation over all motions (Lie-algebra formulation)
followed by linear least-squares translation.  It uses every motion pair in one
solve, degrades gracefully with noise and has no quaternion-sign issues; Tsai
is sensitive to small inter-station rotations and Daniilidis (dual quaternions)
is the least robust of the three with noisy data in OpenCV's implementation.

Method reliability depends on the OpenCV version (see ``available_methods``).
Measured on synthetic data (20 samples, noise 0.5 mm / 0.1 deg, 100 sets each;
failure = error > 20 mm or > 2 deg, both setups alike):

* OpenCV 4.5.4: Tsai and Daniilidis return wrong results once pair rotations
  get large (max pair rotation ~130 deg: Tsai 29-32 %, Daniilidis 11-16 %;
  ~156 deg: 70 % / 52-60 %).  Park, Horaud and Andreff: 0 % everywhere.
* OpenCV 4.11: Tsai returns a wrong result (only an OpenCV log line "Not enough
  informative motions") for small rotations that still pass the diversity
  check (effector rotations up to 10 deg: 89 %).  Daniilidis: 0-2 %.
* Andreff never failed but is less accurate (eye-on-base median 4.0 mm vs 2.8 mm).
Versions between 4.5.4 and 4.11 were not measured; the cut-off is 4.7.

Rotation-diversity criterion (degeneracy check)
----------------------------------------------
AX = XB is only well posed if the effector rotates about at least two
non-parallel axes.  For all sample pairs we take the relative effector rotation
as a rotation vector w = theta * axis and form S = mean(w w^T).  With singular
values s1 >= s2 >= s3 of S, ``sqrt(s2)`` is the RMS rotation (deg) about the
second-best axis.  If it is below ``min_second_axis_deg`` (default 3 deg) the
data are rotationally degenerate and ``solve`` raises ``DegenerateSamples``
instead of returning a meaningless result.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import yaml

SETUPS = ("eye_on_base", "eye_in_hand")
METHODS = {"tsai": "CALIB_HAND_EYE_TSAI", "park": "CALIB_HAND_EYE_PARK", "horaud": "CALIB_HAND_EYE_HORAUD",
           "andreff": "CALIB_HAND_EYE_ANDREFF", "daniilidis": "CALIB_HAND_EYE_DANIILIDIS"}
DEFAULT_METHOD = "park"
MIN_GOOD_SAMPLES = 8  # below this a result can at best be "marginal" (see report.verdict)
FORMAT = "auto_handeye_calibration/calibration"


class DegenerateSamples(ValueError):
    """Sample rotations do not determine the hand-eye transform."""

    def __init__(self, text, second_axis_deg=0.0, minimum=0.0):
        super().__init__(text)
        self.second_axis_deg, self.minimum = second_axis_deg, minimum


class UnreliableMethod(ValueError):
    """The method is known to fail on the running OpenCV version (see ``available_methods``)."""

    def __init__(self, method, available, version):
        super().__init__(f"solver method '{method}' is unreliable on OpenCV {version}; use one of "
                         f"{tuple(available)} (or pass allow_unreliable=True to use it anyway)")
        self.method, self.available, self.version = method, tuple(available), version


class TooFewSamples(ValueError):
    def __init__(self, n, minimum):
        super().__init__(f"need at least {minimum} samples (have {n})")
        self.n, self.minimum = n, minimum


# ----------------------------------------------------------------------------- SE(3) helpers
def make_T(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(t, dtype=float).reshape(3)
    return T


def inv_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def rot_angle(R: np.ndarray) -> float:
    """Rotation angle in rad, accurate near 0 (atan2 form instead of acos)."""
    s = 0.5 * math.sqrt((R[2, 1] - R[1, 2]) ** 2 + (R[0, 2] - R[2, 0]) ** 2 + (R[1, 0] - R[0, 1]) ** 2)
    return math.atan2(s, (np.trace(R) - 1.0) / 2.0)


def rotvec(R: np.ndarray) -> np.ndarray:
    import cv2

    return cv2.Rodrigues(np.asarray(R, dtype=float))[0].reshape(3)


def from_rotvec(w: Sequence[float]) -> np.ndarray:
    import cv2

    return cv2.Rodrigues(np.asarray(w, dtype=float).reshape(3, 1))[0]


def quat_from_R(R: np.ndarray) -> Tuple[float, float, float, float]:
    """(x, y, z, w) with w >= 0."""
    m = R
    tr = np.trace(m)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s]
    q = np.array(q) / np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


def R_from_quat(q: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def T_to_dict(T: np.ndarray) -> Dict:
    return {"translation": [float(v) for v in T[:3, 3]], "quaternion_xyzw": list(quat_from_R(T[:3, :3]))}


def T_from_dict(d: Dict) -> np.ndarray:
    return make_T(R_from_quat(d["quaternion_xyzw"]), d["translation"])


def mean_T(Ts: Sequence[np.ndarray]) -> np.ndarray:
    """Chordal mean rotation (SVD projection of the summed matrices) + mean translation."""
    M = sum(T[:3, :3] for T in Ts)
    U, _, Vt = np.linalg.svd(M)
    R = U @ np.diag([1.0, 1.0, np.linalg.det(U @ Vt)]) @ Vt
    return make_T(R, np.mean([T[:3, 3] for T in Ts], axis=0))


def T_diff(A: np.ndarray, B: np.ndarray) -> Tuple[float, float]:
    """(translation mm, rotation deg) between two transforms."""
    return float(np.linalg.norm(A[:3, 3] - B[:3, 3]) * 1000.0), math.degrees(rot_angle(A[:3, :3].T @ B[:3, :3]))


# ----------------------------------------------------------------------------- data
@dataclass
class Sample:
    base_T_effector: np.ndarray
    camera_T_marker: np.ndarray
    stamp: float = 0.0
    info: Dict = field(default_factory=dict)  # e.g. pose index, detector marker count / reprojection RMS

    def to_dict(self) -> Dict:
        return {"stamp": float(self.stamp), "base_T_effector": T_to_dict(self.base_T_effector),
                "camera_T_marker": T_to_dict(self.camera_T_marker), "info": dict(self.info)}

    @staticmethod
    def from_dict(d: Dict) -> "Sample":
        return Sample(T_from_dict(d["base_T_effector"]), T_from_dict(d["camera_T_marker"]),
                      float(d.get("stamp", 0.0)), dict(d.get("info") or {}))


@dataclass
class Residual:
    translation_mm: float
    rotation_deg: float
    outlier: bool = False


@dataclass
class Result:
    setup: str
    method: str
    transform: np.ndarray  # base_T_camera (eye_on_base) or effector_T_camera (eye_in_hand)
    fixed: np.ndarray  # effector_T_marker (eye_on_base) or base_T_marker (eye_in_hand)
    residuals: List[Residual]
    rms_mm: float
    rms_deg: float
    max_mm: float
    max_deg: float
    loo_max_mm: float
    loo_max_deg: float
    loo_rms_mm: float
    loo_rms_deg: float
    diversity: Dict
    warnings: List[str]
    warning_items: List = field(default_factory=list)  # (catalogue key, params) for translation
    loo_subsets: int = 0  # leave-one-out subsets solved; 0 = leave-one-out not computed (loo_* values are 0)
    loo_failed: int = 0  # leave-one-out subsets that could not be solved (exception or degenerate subset)

    @property
    def loo_computed(self) -> bool:
        return self.loo_subsets > 0

    def summary(self) -> str:
        t = self.transform[:3, 3]
        q = quat_from_R(self.transform[:3, :3])
        name = "base_T_camera" if self.setup == "eye_on_base" else "effector_T_camera"
        n_out = sum(r.outlier for r in self.residuals)
        lines = [
            f"{self.setup}, method {self.method}, {len(self.residuals)} samples",
            f"{name}: t [m] = {t[0]:.5f} {t[1]:.5f} {t[2]:.5f}; q xyzw = {q[0]:.6f} {q[1]:.6f} {q[2]:.6f} {q[3]:.6f}",
            f"residual (constant transform consistency): RMS {self.rms_mm:.2f} mm / {self.rms_deg:.3f} deg, "
            f"max {self.max_mm:.2f} mm / {self.max_deg:.3f} deg, outliers {n_out}",
            (f"leave-one-out spread ({self.loo_subsets} subsets"
             + (f", {self.loo_failed} failed" if self.loo_failed else "") + "): "
             f"RMS {self.loo_rms_mm:.2f} mm / {self.loo_rms_deg:.3f} deg, "
             f"max {self.loo_max_mm:.2f} mm / {self.loo_max_deg:.3f} deg") if self.loo_computed
            else "leave-one-out spread: not computed",
            f"rotation diversity: 2nd-axis RMS {self.diversity['second_axis_deg']:.1f} deg, "
            f"max pair rotation {self.diversity['max_pair_deg']:.1f} deg",
        ]
        lines += [f"WARNING: {w}" for w in self.warnings]
        return "\n".join(lines)


# ----------------------------------------------------------------------------- core
def rotation_diversity(samples: Sequence[Sample]) -> Dict:
    Rs = [s.base_T_effector[:3, :3] for s in samples]
    ws = []
    for i in range(len(Rs)):
        for j in range(i + 1, len(Rs)):
            ws.append(rotvec(Rs[i].T @ Rs[j]))
    if not ws:
        return {"singular_values_deg": [0.0, 0.0, 0.0], "second_axis_deg": 0.0, "max_pair_deg": 0.0}
    W = np.array(ws)
    S = W.T @ W / len(W)
    sv = np.sqrt(np.clip(np.linalg.eigvalsh(S)[::-1], 0, None))
    return {"singular_values_deg": [float(math.degrees(v)) for v in sv], "second_axis_deg": float(math.degrees(sv[1])),
            "max_pair_deg": float(math.degrees(max(np.linalg.norm(w) for w in W)))}


def opencv_version() -> Tuple[int, int]:
    import cv2

    try:
        major, minor = cv2.__version__.split(".")[:2]
        return int(major), int("".join(c for c in minor if c.isdigit()) or 0)
    except (AttributeError, ValueError):
        return (0, 0)


def available_methods(version: Optional[Tuple[int, int]] = None) -> Tuple[str, ...]:
    """Methods considered reliable for the running (or given) OpenCV version; ``park`` first (default).

    Tsai is excluded on every version (4.5.x: fails with large rotations; 4.11: returns a wrong result
    for small rotations that pass the diversity check).  Daniilidis is excluded before 4.7 (fails with
    large rotations on 4.5.4).  Measurements: module docstring."""
    v = opencv_version() if version is None else tuple(version)
    if v >= (4, 7):
        return ("park", "horaud", "andreff", "daniilidis")
    return ("park", "horaud", "andreff")


def _raw_solve(samples: Sequence[Sample], setup: str, method: str) -> np.ndarray:
    import cv2

    if setup not in SETUPS:
        raise ValueError(f"setup must be one of {SETUPS}")
    if method not in METHODS:
        raise ValueError(f"method must be one of {tuple(METHODS)}")
    Rg, tg, Rt, tt = [], [], [], []
    for s in samples:
        G = s.base_T_effector if setup == "eye_in_hand" else inv_T(s.base_T_effector)
        Rg.append(G[:3, :3])
        tg.append(G[:3, 3].reshape(3, 1))
        Rt.append(s.camera_T_marker[:3, :3])
        tt.append(s.camera_T_marker[:3, 3].reshape(3, 1))
    R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=getattr(cv2, METHODS[method]))
    return make_T(R, t.reshape(3))


def fixed_transforms(samples: Sequence[Sample], setup: str, X: np.ndarray) -> List[np.ndarray]:
    if setup == "eye_on_base":  # effector_T_marker = inv(base_T_eff) X cam_T_marker
        return [inv_T(s.base_T_effector) @ X @ s.camera_T_marker for s in samples]
    return [s.base_T_effector @ X @ s.camera_T_marker for s in samples]  # base_T_marker


def solve(samples: Sequence[Sample], setup: str, method: str = DEFAULT_METHOD, min_samples: int = 3,
          min_second_axis_deg: float = 3.0, outlier_factor: float = 3.0, outlier_floor_mm: float = 2.0,
          outlier_floor_deg: float = 0.3, allow_unreliable: bool = False) -> Result:
    """Solve and evaluate. Raises DegenerateSamples / ValueError for unusable input.

    A method outside ``available_methods()`` raises ``UnreliableMethod`` (a ValueError) unless
    ``allow_unreliable`` is set.

    Outlier rule: residual > outlier_factor x median residual AND above the floor
    (outlier_floor_mm / outlier_floor_deg), in translation or rotation.

    Leave-one-out: computed only when len(samples) > min_samples (each subset needs min_samples);
    a subset that raises or is rotationally degenerate counts as failed (``Result.loo_failed``).
    """
    if setup not in SETUPS:
        raise ValueError(f"setup must be one of {SETUPS}")
    if method not in METHODS:
        raise ValueError(f"method must be one of {tuple(METHODS)}")
    if not allow_unreliable and method not in available_methods():
        import cv2

        raise UnreliableMethod(method, available_methods(), cv2.__version__)
    if len(samples) < min_samples:
        raise TooFewSamples(len(samples), min_samples)
    div = rotation_diversity(samples)
    if div["second_axis_deg"] < min_second_axis_deg:
        raise DegenerateSamples(
            f"rotation diversity too small: RMS rotation about the 2nd axis {div['second_axis_deg']:.2f} deg "
            f"< {min_second_axis_deg} deg (rotations are (nearly) about a single axis; add rx/ry/rz variety)",
            div["second_axis_deg"], min_second_axis_deg)
    X = _raw_solve(samples, setup, method)
    F = fixed_transforms(samples, setup, X)
    Fm = mean_T(F)
    res = [Residual(*T_diff(f, Fm)) for f in F]
    tm = np.array([r.translation_mm for r in res])
    rd = np.array([r.rotation_deg for r in res])
    mt, mr = float(np.median(tm)), float(np.median(rd))
    for r in res:
        r.outlier = (r.translation_mm > max(outlier_factor * mt, outlier_floor_mm)
                     or r.rotation_deg > max(outlier_factor * mr, outlier_floor_deg))
    loo_t, loo_r, loo_failed = [], [], 0
    if len(samples) > min_samples:
        for i in range(len(samples)):
            sub = [s for k, s in enumerate(samples) if k != i]
            try:
                if rotation_diversity(sub)["second_axis_deg"] < min_second_axis_deg:
                    raise DegenerateSamples("degenerate leave-one-out subset")
                Xi = _raw_solve(sub, setup, method)
                dt, dr = T_diff(Xi, X)
                if not (math.isfinite(dt) and math.isfinite(dr)):
                    raise ValueError("non-finite leave-one-out result")
            except Exception:  # noqa: BLE001
                loo_failed += 1
                continue
            loo_t.append(dt)
            loo_r.append(dr)
    warnings, items = [], []
    if div["second_axis_deg"] < 2 * min_second_axis_deg:
        warnings.append(f"rotation diversity is marginal ({div['second_axis_deg']:.1f} deg on the 2nd axis)")
        items.append(("r.w.marginal_diversity", {"deg": div["second_axis_deg"]}))
    if any(r.outlier for r in res):
        lst = ", ".join(str(i) for i, r in enumerate(res) if r.outlier)
        warnings.append("outlier samples: " + lst)
        items.append(("r.w.outliers", {"list": lst}))
    if len(samples) < MIN_GOOD_SAMPLES:
        warnings.append(f"fewer than {MIN_GOOD_SAMPLES} samples: leave-one-out spread is not very informative")
        items.append(("r.w.few_samples", {}))

    def rms(a):
        return float(np.sqrt(np.mean(np.square(a)))) if len(a) else 0.0

    return Result(setup, method, X, Fm, res, rms(tm), rms(rd), float(tm.max()), float(rd.max()),
                  float(max(loo_t, default=0.0)), float(max(loo_r, default=0.0)), rms(loo_t), rms(loo_r), div, warnings,
                  items, len(loo_t), loo_failed)


# ----------------------------------------------------------------------------- persistence
def save(path: str, samples: Sequence[Sample], frames: Dict[str, str], setup: str, result: Optional[Result] = None,
         method: str = DEFAULT_METHOD, created: str = ""):
    d = {"format": FORMAT, "version": 1, "created": created, "setup": setup, "method": method, "frames": dict(frames),
         "samples": [s.to_dict() for s in samples], "result": None}
    if result is not None:
        d["result"] = {
            "transform": T_to_dict(result.transform),
            "parent_frame": frames.get("robot_base") if setup == "eye_on_base" else frames.get("robot_effector"),
            "child_frame": frames.get("tracking_base"),
            "fixed_transform": T_to_dict(result.fixed),
            "residuals": [{"translation_mm": r.translation_mm, "rotation_deg": r.rotation_deg, "outlier": r.outlier}
                          for r in result.residuals],
            "rms_mm": result.rms_mm, "rms_deg": result.rms_deg, "max_mm": result.max_mm, "max_deg": result.max_deg,
            "leave_one_out": {"computed": result.loo_computed, "subsets": result.loo_subsets,
                              "failed_subsets": result.loo_failed,
                              "max_mm": result.loo_max_mm if result.loo_computed else None,
                              "max_deg": result.loo_max_deg if result.loo_computed else None,
                              "rms_mm": result.loo_rms_mm if result.loo_computed else None,
                              "rms_deg": result.loo_rms_deg if result.loo_computed else None},
            "rotation_diversity": result.diversity, "warnings": list(result.warnings),
        }
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(d, f, sort_keys=False, allow_unicode=True)


def load(path: str) -> Dict:
    """Returns dict with keys setup, method, frames, samples (List[Sample]), result (dict or None)."""
    with open(path, "r", encoding="utf-8") as f:
        d = yaml.safe_load(f)
    if not isinstance(d, dict) or d.get("format") != FORMAT:
        raise ValueError("not an auto_handeye_calibration calibration file")
    if int(d.get("version", 0)) != 1:
        raise ValueError(f"unsupported calibration file version {d.get('version')}")
    d["samples"] = [Sample.from_dict(s) for s in d.get("samples") or []]
    return d
