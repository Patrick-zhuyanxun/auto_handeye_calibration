# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Robot/camera profile files (pure, no ROS).

The profile keeps detection and control separate.  It never contains ``execute_motion``:
motion is only enabled on the command line of the launch / CLI that starts the tool.

    format: auto_handeye_calibration/profile
    version: 2
    detection:                 # camera, target, TF source, detection and sample gates
      tracking_base_frame: camera_color_optical_frame
      ...
      target: {type: grid, dictionary: DICT_APRILTAG_36h11, ...}
    control:                   # MoveIt connection, motion limits, advanced sampling
      move_group_name: manipulator
      ...
      sampling: {mode: random, seed: 0, grid_levels: 2, translation_frame: base, pivot: [0, 0, 0], order: true}
    general:                   # solver and interface
      setup: eye_on_base
      solver_method: park
      language: en

Version 1 files (a flat ``parameters:`` section) are still accepted.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Optional

import yaml

FORMAT = "auto_handeye_calibration/profile"
FORBIDDEN = ("execute_motion",)

DETECTION_KEYS = (
    "tracking_base_frame", "tracking_marker_frame", "tf_source", "image_topic", "camera_info_topic",
    "preview_image_topic", "detector_status_topic", "detector_min_markers", "detector_max_rms_px",
    "detector_max_rate", "tf_max_age", "stable_window", "stable_translation_mm", "stable_rotation_deg",
)
GENERAL_KEYS = ("setup", "solver_method", "quality_good_mm", "quality_good_deg", "quality_marginal_mm",
                "quality_marginal_deg", "language")
SAMPLING_KEYS = ("mode", "seed", "grid_levels", "translation_frame", "pivot", "order", "rotation_weight", "sweep_axis")


def section_of(key: str) -> str:
    if key in DETECTION_KEYS or key.startswith("target_"):
        return "detection"
    if key in GENERAL_KEYS:
        return "general"
    return "control"


def check_target(params: Dict, source: str):
    """Strict check (fiducial.TargetConfig.from_dict, as generate_board) of the ``target_*`` values a profile
    gives.  None at all is fine unless ``tf_source`` is builtin: the detector must not guess the board."""
    tgt = {k[len("target_"):]: v for k, v in params.items() if k.startswith("target_")}
    if not tgt:
        if params.get("tf_source") == "builtin":
            raise ValueError(f"{source}: tf_source is builtin but there is no 'detection.target' section")
        return
    from auto_handeye_calibration.fiducial import TargetConfig  # lazy: needs OpenCV

    try:
        TargetConfig.from_dict(tgt)
    except ValueError as exc:
        raise ValueError(f"{source}: detection.target: {exc}") from None


@dataclass
class Profile:
    params: Dict = field(default_factory=dict)  # flat node parameters (all sections)
    target: Optional[Dict] = None  # detection.target
    sampling: Optional[Dict] = None  # control.sampling (GUI / CLI pose generation)


def load_profile(path: str, known: Optional[Dict] = None) -> Profile:
    """``known``: valid parameter names -> default values (types are checked against them)."""
    with open(path, "r", encoding="utf-8") as f:
        d = yaml.safe_load(f) or {}
    if d.get("format") != FORMAT:
        raise ValueError(f"{path}: not an auto_handeye_calibration profile")
    ver = int(d.get("version", 0))
    prof = Profile()
    if ver == 1:
        prof.params = dict(d.get("parameters") or {})
        prof.target = d.get("target")
    elif ver == 2:
        for sec in ("detection", "control", "general"):
            body = dict(d.get(sec) or {})
            if sec == "detection" and "target" in body:
                prof.target = body.pop("target")
            if sec == "control" and "sampling" in body:
                prof.sampling = body.pop("sampling")
            for k, v in body.items():
                if section_of(k) != sec:
                    raise ValueError(f"{path}: '{k}' belongs in the '{section_of(k)}' section, not '{sec}'")
                prof.params[k] = v
    else:
        raise ValueError(f"{path}: unsupported profile version {ver}")
    if prof.target is not None and not isinstance(prof.target, dict):
        raise ValueError(f"{path}: detection.target must be a mapping")
    if prof.target:  # detection.target <-> target_* node parameters
        for k, v in prof.target.items():
            prof.params.setdefault("target_" + k, v)
    check_target(prof.params, path)
    for k in FORBIDDEN:
        if k in prof.params:
            raise ValueError(f"{path}: '{k}' is not allowed in a profile (set it on the command line)")
    if known is not None:
        for k, v in list(prof.params.items()):
            if k not in known:
                raise ValueError(f"{path}: unknown parameter '{k}'")
            prof.params[k] = coerce(k, v, known[k])
    if prof.sampling:
        bad = set(prof.sampling) - set(SAMPLING_KEYS)
        if bad:
            raise ValueError(f"{path}: unknown sampling keys {sorted(bad)}")
    return prof


def coerce(name: str, value, default):
    """Check / convert a profile value against the type of the parameter's default.

    A YAML ``null`` (``None``) means "empty" for text-like parameters: string -> ``""``,
    list -> ``[""]`` (the ROS empty string-array placeholder).  For bool / numeric
    parameters there is no sensible empty value, so ``null`` is an error naming the parameter.
    """
    if value is None:
        if isinstance(default, list):
            return [""]
        if isinstance(default, (bool, int, float)):
            raise ValueError(f"parameter '{name}' must not be empty (null); give a value")
        return ""
    if isinstance(default, bool):
        if not isinstance(value, bool):
            raise ValueError(f"parameter '{name}' must be true/false")
        return value
    if isinstance(default, float):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"parameter '{name}' must be a number")
        return float(value)
    if isinstance(default, int):
        if isinstance(value, bool) or not isinstance(value, int):
            raise ValueError(f"parameter '{name}' must be an integer")
        return value
    if isinstance(default, list) and isinstance(value, dict):
        # joint maps may be written as YAML mappings: {J6: [-90, 90]} / {J6: 3.0} -> ["J6:-90:90"] / ["J6:3.0"]
        out = []
        for k, v in value.items():
            vals = v if isinstance(v, (list, tuple)) else [v]
            if not all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in vals):
                raise ValueError(f"parameter '{name}': values for '{k}' must be numbers")
            out.append(":".join([str(k)] + [repr(float(x)) for x in vals]))
        return out or [""]
    if isinstance(default, list):
        if not isinstance(value, list):
            raise ValueError(f"parameter '{name}' must be a list")
        return ["" if x is None else str(x) for x in value] or [""]
    return str(value)


def save_profile(path: str, params: Dict, target: Optional[Dict] = None, sampling: Optional[Dict] = None):
    d = {"format": FORMAT, "version": 2, "detection": {}, "control": {}, "general": {}}
    tgt = dict(target or {})
    for k, v in params.items():
        if k in FORBIDDEN:
            continue
        if k.startswith("target_"):
            tgt.setdefault(k[len("target_"):], v)
            continue
        d[section_of(k)][k] = v
    if tgt:
        d["detection"]["target"] = tgt
    if sampling:
        d["control"]["sampling"] = dict(sampling)
    with open(path, "w", encoding="utf-8") as f:
        yaml.safe_dump(d, f, sort_keys=False, allow_unicode=True)
