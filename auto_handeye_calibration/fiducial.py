# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Fiducial target definition, detection and pose estimation (pure: OpenCV + numpy, no ROS).

Supported targets (``TargetConfig.type``):
  * ``aruco``    single ArUco marker (``dictionary`` e.g. DICT_5X5_100, ``marker_id``)
  * ``apriltag`` single AprilTag via OpenCV's AprilTag dictionaries (e.g. DICT_APRILTAG_36h11)
  * ``grid``     rows x cols grid of ArUco or AprilTag markers (``marker_size``, ``separation``,
                 ``first_id``); covers "AprilGrid"-style boards
  * ``charuco``  chessboard with markers in the white squares (``square_size``, ``marker_size``)

Geometry is defined here, not taken from OpenCV board classes (their layouts changed between
4.5 and 4.7), so detection, pose and the printable image always agree.  Target frame: origin at
the target centre, x to the right, y up (as printed), z out of the target towards the camera.

OpenCV API differences (legacy <= 4.6: ``detectMarkers`` / ``Dictionary_get`` /
``DetectorParameters_create``; 4.7+: ``ArucoDetector`` / ``getPredefinedDictionary``) are
hidden behind ``_Aruco`` and chosen at import time (``API`` is "legacy" or "4.7+").

Accuracy measures: sub-pixel corner refinement, one PnP over all corners of a board followed by
Levenberg-Marquardt refinement, rejection by minimum marker count and by reprojection RMS, and a
two-solution (IPPE) ambiguity check for EVERY planar target, single markers and boards alike:
a planar target seen small, far or nearly frontal has a second, mirrored pose that reprojects
almost as well (seen in simulation: a 1x2 board of 30 mm markers accepted with a 73 deg wrong
pose).  The frame is rejected unless the alternative reprojects clearly worse
(``min_ambiguity_ratio`` and ``ambiguity_min_px``) or both candidates are the same pose (within
``AMBIGUITY_SAME_POSE_DEG``; boards only).  A board needs at least two detected markers.

Warnings (``Detection.warnings``, not rejections): smallest detected marker edge below
``MIN_MARKER_EDGE_PX`` (25 px, about 3 px per AprilTag 36h11 code cell): in simulation the
depth of a 30 mm-marker board at 1 m was 10-12 mm off at 20-24 px while rotation stayed < 1 deg.
Move closer or use larger markers.

Inputs are validated: K must be finite with fx, fy > 0 (an all-zero K from an uncalibrated
camera_info used to give a NaN pose), the distortion vector must have 0, 4, 5, 8, 12 or 14
coefficients, and every gate is written so that NaN fails.

Target files: ``load_target_file`` reads a profile (v2 ``detection.target``, v1 ``target``), a
``{target: {...}}`` file as written by generate_board, or a bare target dict.
``TargetConfig.from_dict`` rejects unknown keys and keys missing for the chosen type.
"""
from __future__ import annotations

import difflib
import math
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

TYPES = ("aruco", "apriltag", "grid", "charuco")

# Keys a target definition must state; everything else has a sensible default.
REQUIRED_COMMON = ("type", "dictionary", "marker_size")
REQUIRED_BY_TYPE = {
    "aruco": ("marker_id",),
    "apriltag": ("marker_id",),
    "grid": ("rows", "cols", "separation"),
    "charuco": ("rows", "cols", "square_size"),
}
_INT_KEYS = ("marker_id", "rows", "cols", "first_id", "min_markers", "min_charuco_corners")
_FLOAT_KEYS = ("marker_size", "separation", "square_size", "max_reprojection_px", "min_ambiguity_ratio",
               "ambiguity_min_px")

# Warning (not rejection) when the smallest detected marker edge is shorter than this [px].
MIN_MARKER_EDGE_PX = 25.0
# Board: two IPPE candidates closer than this [deg] are the same pose, so the frame is not ambiguous.
AMBIGUITY_SAME_POSE_DEG = 1.0
# Distortion vector lengths OpenCV accepts.
DISTORTION_LENGTHS = (0, 4, 5, 8, 12, 14)
CAMERA_INFO_DISTORTION = {"plumb_bob": 5, "rational_polynomial": 8}


class TargetKeyError(ValueError):
    """A target definition key is unknown or missing; ``key`` names it."""

    def __init__(self, msg: str, key: str):
        super().__init__(msg)
        self.key = key


# ----------------------------------------------------------------------------- compat layer
class _Aruco:
    def __init__(self):
        a = cv2.aruco
        self.new = hasattr(a, "ArucoDetector")
        self.api = "4.7+" if self.new else "legacy"

    def dictionary(self, name: str):
        a = cv2.aruco
        if not hasattr(a, name):
            raise ValueError(f"unknown dictionary {name}")
        did = getattr(a, name)
        return a.getPredefinedDictionary(did) if self.new else a.Dictionary_get(did)

    def params(self):
        a = cv2.aruco
        p = a.DetectorParameters() if self.new else a.DetectorParameters_create()
        p.cornerRefinementMethod = a.CORNER_REFINE_SUBPIX
        p.cornerRefinementWinSize = 5
        p.cornerRefinementMaxIterations = 50
        p.cornerRefinementMinAccuracy = 0.01
        return p

    def detect(self, gray, dictionary, params):
        a = cv2.aruco
        if self.new:
            corners, ids, _ = a.ArucoDetector(dictionary, params).detectMarkers(gray)
        else:
            corners, ids, _ = a.detectMarkers(gray, dictionary, parameters=params)
        return corners, ids

    def marker_image(self, dictionary, marker_id: int, px: int):
        a = cv2.aruco
        if self.new:
            return a.generateImageMarker(dictionary, marker_id, px)
        return a.drawMarker(dictionary, marker_id, px)


ARUCO = _Aruco()
API = ARUCO.api


# ----------------------------------------------------------------------------- target
@dataclass
class TargetConfig:
    type: str = "grid"
    dictionary: str = "DICT_APRILTAG_36h11"
    marker_id: int = 0  # single marker types
    marker_size: float = 0.04  # m, black-border edge length of each marker
    rows: int = 4
    cols: int = 6
    separation: float = 0.01  # m, gap between markers (grid)
    square_size: float = 0.05  # m (charuco)
    first_id: int = 0
    # acceptance
    min_markers: int = 1
    max_reprojection_px: float = 1.0
    # single marker: the IPPE alternative must reproject clearly worse: ratio second/first >= this ...
    min_ambiguity_ratio: float = 2.0
    # ... and the alternative's RMS must exceed this (px, about the corner noise level)
    ambiguity_min_px: float = 1.0
    min_charuco_corners: int = 6

    def validate(self):
        if self.type not in TYPES:
            raise ValueError(f"target type must be one of {TYPES}")
        if self.type == "apriltag" and "APRILTAG" not in self.dictionary:
            raise ValueError("apriltag target needs a DICT_APRILTAG_* dictionary")
        if self.type == "charuco" and not (0 < self.marker_size < self.square_size):
            raise ValueError("charuco: marker_size must be smaller than square_size")
        if not (self.marker_size > 0) or self.rows < 1 or self.cols < 1:
            raise ValueError("invalid target size: marker_size must be > 0, rows and cols >= 1")
        if self.type == "grid" and not (self.separation >= 0):
            raise ValueError("grid: separation must be >= 0")
        if self.type == "charuco" and (self.rows < 2 or self.cols < 2):
            raise ValueError("charuco: rows and cols must be >= 2")
        ARUCO.dictionary(self.dictionary)

    def to_dict(self) -> Dict:
        return asdict(self)

    @staticmethod
    def from_dict(d: Dict) -> "TargetConfig":
        """Strict: unknown keys (typos such as ``marker_sise``) and keys required for the type
        (``REQUIRED_COMMON`` + ``REQUIRED_BY_TYPE``) missing raise ``TargetKeyError`` naming the key."""
        if not isinstance(d, dict):
            raise ValueError(f"target definition must be a mapping, got {type(d).__name__}")
        names = list(TargetConfig.__dataclass_fields__)
        for k in d:
            if k not in names:
                close = difflib.get_close_matches(str(k), names, n=1)
                hint = f" (did you mean '{close[0]}'?)" if close else f" (valid keys: {', '.join(names)})"
                raise TargetKeyError(f"unknown target key '{k}'{hint}", str(k))
        if "type" not in d:
            raise TargetKeyError(f"target key 'type' is required (one of {', '.join(TYPES)})", "type")
        if d["type"] not in TYPES:
            raise ValueError(f"target type '{d['type']}' is not one of {', '.join(TYPES)}")
        for k in REQUIRED_COMMON + REQUIRED_BY_TYPE[d["type"]]:
            if k not in d:
                raise TargetKeyError(f"target key '{k}' is required for type {d['type']}", k)
        vals = {}
        for k, v in d.items():
            if k in _INT_KEYS:
                if isinstance(v, bool) or not isinstance(v, (int, np.integer)):
                    raise ValueError(f"target key '{k}' must be an integer, got {v!r}")
                v = int(v)
            elif k in _FLOAT_KEYS:
                if isinstance(v, bool) or not isinstance(v, (int, float, np.integer, np.floating)) \
                        or not math.isfinite(float(v)):
                    raise ValueError(f"target key '{k}' must be a finite number, got {v!r}")
                v = float(v)
            elif not isinstance(v, str):
                raise ValueError(f"target key '{k}' must be a string, got {v!r}")
            vals[k] = v
        t = TargetConfig(**vals)
        t.validate()
        return t

    def physical_size(self) -> Tuple[float, float]:
        """Printed size (w, h) in metres of the target area (without margin)."""
        if self.type in ("aruco", "apriltag"):
            return self.marker_size, self.marker_size
        if self.type == "grid":
            return (self.cols * self.marker_size + (self.cols - 1) * self.separation,
                    self.rows * self.marker_size + (self.rows - 1) * self.separation)
        return self.cols * self.square_size, self.rows * self.square_size

    # -- layout in target coordinates (x right, y up, origin at centre), corners TL, TR, BR, BL
    def marker_layout(self) -> Dict[int, np.ndarray]:
        s = self.marker_size
        if self.type in ("aruco", "apriltag"):
            return {self.marker_id: _square(0.0, 0.0, s)}
        w, h = self.physical_size()
        out = {}
        mid = self.first_id
        if self.type == "grid":
            for r in range(self.rows):
                for c in range(self.cols):
                    cx = -w / 2 + s / 2 + c * (s + self.separation)
                    cy = h / 2 - s / 2 - r * (s + self.separation)
                    out[mid] = _square(cx, cy, s)
                    mid += 1
            return out
        q = self.square_size
        for r in range(self.rows):
            for c in range(self.cols):
                if (r + c) % 2 == 1:  # white squares (top-left square is black)
                    cx = -w / 2 + q / 2 + c * q
                    cy = h / 2 - q / 2 - r * q
                    out[mid] = _square(cx, cy, s)
                    mid += 1
        return out

    def chessboard_corners(self) -> np.ndarray:
        """Inner chessboard corners (charuco), shape (N, 3)."""
        if self.type != "charuco":
            return np.zeros((0, 3))
        w, h = self.physical_size()
        q = self.square_size
        pts = [(-w / 2 + c * q, h / 2 - r * q, 0.0) for r in range(1, self.rows) for c in range(1, self.cols)]
        return np.array(pts, dtype=np.float64)


def _square(cx, cy, s) -> np.ndarray:
    h = s / 2
    return np.array([[cx - h, cy + h, 0], [cx + h, cy + h, 0], [cx + h, cy - h, 0], [cx - h, cy - h, 0]], dtype=np.float64)


# ----------------------------------------------------------------------------- target files
PROFILE_FORMAT = "auto_handeye_calibration/profile"  # same as profile.FORMAT (no import: keep this module pure)


def target_dict_from_data(data, source: str = "target file") -> Dict:
    """The target definition inside parsed YAML ``data``: a profile (v2: ``detection.target``,
    v1: ``target``), a ``{target: {...}}`` file (generate_board output) or a bare target dict."""
    if not isinstance(data, dict):
        raise ValueError(f"{source}: expected a YAML mapping")
    if data.get("format") == PROFILE_FORMAT:
        ver = data.get("version")
        if ver == 2:
            t = (data.get("detection") or {}).get("target")
            where = "detection.target"
        elif ver == 1:
            t, where = data.get("target"), "target"
        else:
            raise ValueError(f"{source}: unsupported profile version {ver!r}")
        if not t:
            raise ValueError(f"{source}: profile version {ver} has no '{where}' section")
    elif "target" in data:
        extra = sorted(set(data) - {"target"})
        if extra:
            raise ValueError(f"{source}: unexpected top-level keys {extra} next to 'target' "
                             f"(a profile needs 'format: {PROFILE_FORMAT}')")
        t = data["target"]
    elif "detection" in data or "format" in data:
        raise ValueError(f"{source}: looks like a profile but is not one "
                         f"(needs 'format: {PROFILE_FORMAT}' and 'version: 2' with detection.target)")
    else:
        t = data
    if not isinstance(t, dict):
        raise ValueError(f"{source}: the target definition must be a mapping")
    return dict(t)


def read_target_dict(path: str) -> Dict:
    import yaml

    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f)
    return target_dict_from_data(data, path)


def load_target_file(path: str) -> TargetConfig:
    """TargetConfig from a profile, a generate_board ``_target.yaml`` or a bare target YAML (strict)."""
    d = read_target_dict(path)
    try:
        return TargetConfig.from_dict(d)
    except TargetKeyError as exc:
        raise TargetKeyError(f"{path}: {exc}", exc.key) from None
    except ValueError as exc:
        raise ValueError(f"{path}: {exc}") from None


# ----------------------------------------------------------------------------- rendering
def default_margin(cfg: TargetConfig) -> float:
    """White quiet zone around the target (m): at least a quarter of the marker edge and 10 mm.
    A narrower margin makes the detector merge the margin and marker contours (OpenCV
    minMarkerDistanceRate) and the outer markers are lost."""
    return max(0.01, 0.25 * max(cfg.marker_size, cfg.square_size if cfg.type == "charuco" else 0.0))


def render(cfg: TargetConfig, px_per_m: float, margin_m: Optional[float] = None) -> np.ndarray:
    """Grey image of the target at ``px_per_m`` with a white margin; same geometry as detection."""
    cfg.validate()
    if margin_m is None:
        margin_m = default_margin(cfg)
    w, h = cfg.physical_size()
    W, H = int(round((w + 2 * margin_m) * px_per_m)), int(round((h + 2 * margin_m) * px_per_m))
    img = np.full((H, W), 255, np.uint8)

    def to_px(x, y):
        return (x + w / 2 + margin_m) * px_per_m, (h / 2 + margin_m - y) * px_per_m

    if cfg.type == "charuco":
        q = cfg.square_size
        for r in range(cfg.rows):
            for c in range(cfg.cols):
                if (r + c) % 2 == 0:
                    x0, y0 = to_px(-w / 2 + c * q, h / 2 - r * q)
                    x1, y1 = to_px(-w / 2 + (c + 1) * q, h / 2 - (r + 1) * q)
                    img[int(round(y0)):int(round(y1)), int(round(x0)):int(round(x1))] = 0
    d = ARUCO.dictionary(cfg.dictionary)
    for mid, corners in cfg.marker_layout().items():
        x0, y0 = to_px(corners[0, 0], corners[0, 1])
        x1, y1 = to_px(corners[2, 0], corners[2, 1])
        x0, y0 = int(round(x0)), int(round(y0))
        n = int(round(cfg.marker_size * px_per_m))
        img[y0:y0 + n, x0:x0 + n] = ARUCO.marker_image(d, mid, n)
    return img


# ----------------------------------------------------------------------------- detection
@dataclass
class Detection:
    ok: bool
    reason: str = ""
    T: Optional[np.ndarray] = None  # camera_T_target 4x4
    n_markers: int = 0
    n_points: int = 0
    rms_px: float = float("nan")
    ambiguity_ratio: float = float("nan")
    ids: List[int] = field(default_factory=list)
    corners: List[np.ndarray] = field(default_factory=list)  # image corners of used markers
    rvec: Optional[np.ndarray] = None
    tvec: Optional[np.ndarray] = None
    min_marker_px: float = float("nan")  # shortest detected marker edge in the image
    warnings: List[str] = field(default_factory=list)  # not rejections (e.g. markers too small in the image)


def to_gray(img: np.ndarray) -> np.ndarray:
    if img.ndim == 2:
        return img if img.dtype == np.uint8 else cv2.convertScaleAbs(img, alpha=255.0 / max(1, int(img.max())))
    if img.shape[2] == 4:
        return cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def _rms(obj, img, rvec, tvec, K, D) -> float:
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    return float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - img.reshape(-1, 2)) ** 2, axis=1))))


def _T(rvec, tvec) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = np.asarray(tvec).reshape(3)
    return T


def camera_problem(K, D) -> str:
    """Why ``K`` / ``D`` cannot be used for pose estimation ("" if they can)."""
    K = np.asarray(K, dtype=np.float64)
    if K.size != 9:
        return f"camera matrix K must have 9 values, got {K.size}"
    K = K.reshape(3, 3)
    if not np.isfinite(K).all():
        return "camera matrix K has non-finite values"
    if not (K[0, 0] > 0 and K[1, 1] > 0):
        return (f"camera matrix K invalid: fx={K[0, 0]:g}, fy={K[1, 1]:g} must be > 0 "
                "(camera_info not calibrated / all zeros?)")
    if not np.allclose(K[2], (0.0, 0.0, 1.0)) or K[1, 0] != 0:
        return "camera matrix K invalid: expected [[fx, s, cx], [0, fy, cy], [0, 0, 1]]"
    D = np.asarray(D, dtype=np.float64).reshape(-1)
    if len(D) not in DISTORTION_LENGTHS:
        return (f"distortion vector has {len(D)} coefficients; OpenCV accepts "
                f"{', '.join(str(n) for n in DISTORTION_LENGTHS)}")
    if not np.isfinite(D).all():
        return "distortion vector has non-finite values"
    return ""


def image_size_problem(img_w: int, img_h: int, info_w: int, info_h: int, binning_x: int = 0, binning_y: int = 0,
                       roi: Tuple[int, int, int, int] = (0, 0, 0, 0)) -> str:
    """Why an image of ``img_w`` x ``img_h`` cannot be used with a CameraInfo (K) of
    ``info_w`` x ``info_h`` ("" if it can).  K is only valid for the image size it was calibrated
    at (a half-resolution image with full-resolution K gave a pose 633 mm / 25 deg wrong), so
    unknown sizes (0), binning and a partial ROI are refused rather than guessed."""
    if not (info_w > 0 and info_h > 0):
        return "camera_info width/height are 0: cannot check that K matches the image size"
    if (binning_x or 0) > 1 or (binning_y or 0) > 1:
        return f"camera_info binning {binning_x}x{binning_y} is not supported (K is for the unbinned image)"
    rx, ry, rw, rh = roi
    if (rw or rh) and (rx, ry, rw, rh) != (0, 0, info_w, info_h):
        return f"camera_info ROI {rw}x{rh}+{rx}+{ry} is not supported (K is for the full image)"
    if (img_w, img_h) != (info_w, info_h):
        return f"image size {img_w}x{img_h} differs from camera_info size {info_w}x{info_h}"
    return ""


def _angle_deg(rvec_a, rvec_b) -> float:
    Ra, Rb = cv2.Rodrigues(np.asarray(rvec_a, np.float64))[0], cv2.Rodrigues(np.asarray(rvec_b, np.float64))[0]
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c)))) if math.isfinite(c) else float("nan")


def detect(img: np.ndarray, K: np.ndarray, D: np.ndarray, cfg: TargetConfig) -> Detection:
    """Detect ``cfg`` in ``img`` and estimate camera_T_target. ``D`` in OpenCV order
    (plumb_bob: 5 coefficients, rational_polynomial: 8).  Never raises for bad K / D or an
    OpenCV failure: returns a rejected Detection with the reason instead."""
    prob = camera_problem(K, D)
    if prob:
        return Detection(False, prob)
    try:
        det = _detect(img, np.asarray(K, np.float64).reshape(3, 3), np.asarray(D, np.float64).reshape(-1), cfg)
    except cv2.error as exc:
        msg = str(exc).strip().splitlines()
        return Detection(False, "OpenCV error: " + (msg[-1] if msg else "?"))
    if det.ok and not (det.T is not None and np.isfinite(det.T).all()):
        det.ok, det.T, det.reason = False, None, "pose is not finite"
    if not det.ok:
        det.T = None
    return det


def _detect(img: np.ndarray, K: np.ndarray, D: np.ndarray, cfg: TargetConfig) -> Detection:
    gray = to_gray(img)
    corners, ids = ARUCO.detect(gray, ARUCO.dictionary(cfg.dictionary), ARUCO.params())
    layout = cfg.marker_layout()
    if ids is None or len(ids) == 0:
        return Detection(False, "no markers detected")
    used = [(int(i), c.reshape(4, 2)) for c, i in zip(corners, ids.reshape(-1)) if int(i) in layout]
    seen = [int(i) for i in ids.reshape(-1)]
    if len(set(i for i, _ in used)) != len(used):
        return Detection(False, f"duplicate marker ids {seen}")
    if not used:
        return Detection(False, f"markers {seen} are not part of the target")
    det = Detection(False, n_markers=len(used), ids=[i for i, _ in used], corners=[c for _, c in used])
    det.min_marker_px = float(min(np.linalg.norm(c - np.roll(c, 1, axis=0), axis=1).min() for _, c in used))
    if not (det.min_marker_px >= MIN_MARKER_EDGE_PX):
        det.warnings.append(f"smallest marker edge {det.min_marker_px:.1f} px < {MIN_MARKER_EDGE_PX:.0f} px: "
                            "noisy corners, move closer or use larger markers")
    if len(used) < cfg.min_markers:
        det.reason = f"{len(used)} markers < min_markers {cfg.min_markers}"
        return det
    board = cfg.type in ("grid", "charuco")
    if board and len(used) < 2:
        det.reason = ("only 1 marker of the board detected: a board pose needs >= 2 markers "
                      "(one small square has two near-equal poses)")
        return det
    obj = np.concatenate([layout[i] for i, _ in used])
    imgp = np.concatenate([c for _, c in used]).astype(np.float64)

    if cfg.type == "charuco":
        # markers only identify the board; the pose uses the sub-pixel chessboard corners, which are
        # far more accurate than marker corners sitting next to the black squares
        extra_o, extra_i = _charuco_corners(gray, cfg, used)
        if len(extra_o) < max(4, cfg.min_charuco_corners):
            det.reason = (f"{len(extra_o)} chessboard corners < min_charuco_corners "
                          f"{max(4, cfg.min_charuco_corners)}")
            return det
        obj, imgp = extra_o, extra_i

    # Every target is planar: IPPE gives both candidate poses (the true one and its mirror about
    # the line of sight).  Pick by reprojection error, refine only the winner (refining the loser
    # often slides it into the same minimum and hides the ambiguity), then gate.
    flag = cv2.SOLVEPNP_IPPE if board else cv2.SOLVEPNP_IPPE_SQUARE  # single marker: corners TL TR BR BL
    n, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, imgp, K, D, flags=flag)
    if n < 1:
        det.reason = "solvePnP failed"
        return det
    e = [_rms(obj, imgp, r, t, K, D) for r, t in zip(rvecs, tvecs)]
    e = [v if math.isfinite(v) else float("inf") for v in e]
    order = np.argsort(e)
    e1 = e[order[0]]
    e2 = e[order[1]] if n > 1 else float("inf")
    r0, t0 = rvecs[order[0]], tvecs[order[0]]
    same_pose = n > 1 and board and _angle_deg(r0, rvecs[order[1]]) < AMBIGUITY_SAME_POSE_DEG
    rvec, tvec = cv2.solvePnPRefineLM(obj, imgp, K, D, r0.copy(), t0.copy())
    if n > 1 and not same_pose and \
            not (_angle_deg(rvec, r0) < _angle_deg(rvec, rvecs[order[1]])):
        rvec, tvec = r0, t0  # refinement drifted towards the alternative: keep the IPPE winner
    rms = _rms(obj, imgp, rvec, tvec, K, D)
    ratio = e2 / max(e1, 1e-9)
    det.ambiguity_ratio = float(ratio) if math.isfinite(ratio) else float("nan")
    det.rms_px, det.n_points, det.rvec, det.tvec = rms, len(obj), rvec, tvec
    T = _T(rvec, tvec)
    if not (T[2, 3] > 0 and T[2, 2] <= 0):
        det.reason = "pose behind the camera or target seen from the back"
        return det
    if not (rms <= cfg.max_reprojection_px):
        det.reason = f"reprojection RMS {rms:.2f} px > {cfg.max_reprojection_px} px"
        return det
    if not same_pose and not (ratio >= cfg.min_ambiguity_ratio and e2 >= cfg.ambiguity_min_px):
        det.reason = (f"pose ambiguous: the alternative (mirrored) pose reprojects within {e2:.2f} px "
                      f"(best {e1:.2f} px; need ratio >= {cfg.min_ambiguity_ratio} and >= {cfg.ambiguity_min_px} px); "
                      + ("tilt the board more or move closer" if board else "tilt the marker more or use a board"))
        return det
    det.ok, det.T = True, T
    return det


def _charuco_corners(gray, cfg: TargetConfig, used) -> Tuple[np.ndarray, np.ndarray]:
    """Chessboard corners next to each detected marker, predicted by the marker's homography
    and refined with cornerSubPix (no dependence on OpenCV's CharucoBoard layout)."""
    layout = cfg.marker_layout()
    board = cfg.chessboard_corners()
    q = cfg.square_size
    obj, imgp = [], []
    taken = set()
    for mid, c in used:
        mo = layout[mid]
        H, _ = cv2.findHomography(mo[:, :2], c)
        if H is None:
            continue
        centre = mo.mean(axis=0)
        for k, p in enumerate(board):
            if k in taken or abs(p[0] - centre[0]) > q * 0.51 or abs(p[1] - centre[1]) > q * 0.51:
                continue
            v = H @ np.array([p[0], p[1], 1.0])
            obj.append(p)
            imgp.append(v[:2] / v[2])
            taken.add(k)
    if not obj:
        return np.zeros((0, 3)), np.zeros((0, 2))
    imgp = np.array(imgp, np.float32).reshape(-1, 1, 2)
    # The refinement window must stay inside the white gap between the chessboard corner and the
    # markers in the neighbouring white squares, otherwise marker edges pull the corner.
    px_per_m = min(np.linalg.norm(c[0] - c[1]) for _, c in used) / cfg.marker_size
    gap_px = 0.5 * (q - cfg.marker_size) * px_per_m
    win = int(max(2, min(11, 0.8 * gap_px)))
    cv2.cornerSubPix(gray, imgp, (win, win), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 0.01))
    return np.array(obj, np.float64), imgp.reshape(-1, 2).astype(np.float64)


def draw(img: np.ndarray, det: Detection, K, D, axis_len: float) -> np.ndarray:
    """Debug image (BGR) with marker outlines, ids and the target axes."""
    out = img.copy()
    if out.ndim == 2:
        out = cv2.cvtColor(out, cv2.COLOR_GRAY2BGR)
    elif out.shape[2] == 4:
        out = cv2.cvtColor(out, cv2.COLOR_BGRA2BGR)
    col = (0, 200, 0) if det.ok else (0, 0, 255)
    for mid, c in zip(det.ids, det.corners):
        cv2.polylines(out, [np.round(c).astype(np.int32)], True, col, 2)
        cv2.putText(out, str(mid), tuple(int(v) for v in c[0]), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
    if det.rvec is not None:
        cv2.drawFrameAxes(out, np.asarray(K, np.float64).reshape(3, 3), np.asarray(D, np.float64),
                          det.rvec, det.tvec, axis_len, 3)
    txt = f"{'OK' if det.ok else 'REJECT'} markers {det.n_markers} rms {det.rms_px:.2f}px {det.reason}"
    cv2.putText(out, txt[:120], (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
    return out


class ViewSimulator:
    """Render what a pinhole camera (K, D incl. rational_polynomial) sees of a flat target at a
    known pose camera_T_target.  For tests and simulation only (not used by detection)."""

    def __init__(self, cfg: TargetConfig, K, D, width: int, height: int, px_per_m: float = 8000.0,
                 background: int = 180):
        self.cfg, self.K, self.D = cfg, np.asarray(K, np.float64), np.asarray(D, np.float64)
        self.W, self.H, self.ppm, self.bg = width, height, px_per_m, background
        self.margin = default_margin(cfg)
        self.board = render(cfg, px_per_m).astype(np.float32)
        u, v = np.meshgrid(np.arange(width, dtype=np.float32), np.arange(height, dtype=np.float32))
        pts = np.stack([u.ravel(), v.ravel()], axis=1).reshape(-1, 1, 2)
        n = cv2.undistortPoints(pts, self.K, self.D).reshape(-1, 2)
        self.rays = np.concatenate([n, np.ones((len(n), 1))], axis=1)

    def view(self, T: np.ndarray, noise: float = 2.0, seed: Optional[int] = 0) -> np.ndarray:
        w, h = self.cfg.physical_size()
        R, t = T[:3, :3], T[:3, 3]
        nrm = R[:, 2]
        den = self.rays @ nrm
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (nrm @ t) / den
        P = self.rays * s[:, None]
        local = (P - t) @ R
        bx = (local[:, 0] + w / 2 + self.margin) * self.ppm
        by = (h / 2 + self.margin - local[:, 1]) * self.ppm
        bad = ~(s > 0)
        bx[bad], by[bad] = -1, -1
        board = self.board
        scale = max(1, int(self.ppm * t[2] / self.K[0, 0] / 2))
        if scale > 1:
            board = cv2.blur(board, (scale, scale))
        img = cv2.remap(board, bx.reshape(self.H, self.W).astype(np.float32), by.reshape(self.H, self.W).astype(np.float32),
                        cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=self.bg)
        if noise:
            img = img + np.random.default_rng(seed).normal(0, noise, img.shape)
        return np.clip(img, 0, 255).astype(np.uint8)


def camera_info_distortion(model: str, d) -> np.ndarray:
    """ROS CameraInfo distortion -> OpenCV vector. plumb_bob (5) and rational_polynomial (8) only."""
    d = np.asarray(d, dtype=np.float64).reshape(-1)
    if model in CAMERA_INFO_DISTORTION:
        if len(d) != CAMERA_INFO_DISTORTION[model]:
            raise ValueError(f"distortion model '{model}' needs {CAMERA_INFO_DISTORTION[model]} coefficients, "
                             f"camera_info has {len(d)}")
        return d
    if model == "":
        if len(d) not in DISTORTION_LENGTHS:
            raise ValueError(f"camera_info without distortion model has {len(d)} coefficients; OpenCV accepts "
                             f"{', '.join(str(n) for n in DISTORTION_LENGTHS)}")
        return d
    raise ValueError(f"distortion model '{model}' not supported (plumb_bob / rational_polynomial only)")


def rotation_error_deg(A: np.ndarray, B: np.ndarray) -> float:
    R = A[:3, :3].T @ B[:3, :3]
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
