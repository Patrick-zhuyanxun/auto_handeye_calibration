# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
import re

import pytest
import yaml

from auto_handeye_calibration import profile as pr

KNOWN = {"base_frame": "base_link", "velocity_scaling": 0.1, "joint_names": [""], "avoid_collisions": True,
         "ik_attempts": 3, "tracking_base_frame": "", "setup": "eye_on_base", "target_type": "grid",
         "target_dictionary": "", "target_marker_size": 0.04, "target_rows": 4, "target_cols": 6,
         "target_separation": 0.01}
TARGET = {"type": "grid", "dictionary": "DICT_4X4_50", "marker_size": 0.03, "rows": 3, "cols": 2, "separation": 0.01}
TARGET_PARAMS = {"target_" + k: v for k, v in TARGET.items()}


def test_profile_round_trip_sections(tmp_path):
    p = tmp_path / "p.yaml"
    pr.save_profile(str(p), {"base_frame": "world", "velocity_scaling": 0.2, "joint_names": ["a", "b"],
                             "tracking_base_frame": "cam", "setup": "eye_in_hand", **TARGET_PARAMS},
                    sampling={"mode": "grid", "seed": 3})
    d = yaml.safe_load(p.read_text())
    assert d["version"] == 2
    assert d["control"] == {"base_frame": "world", "velocity_scaling": 0.2, "joint_names": ["a", "b"],
                            "sampling": {"mode": "grid", "seed": 3}}
    assert d["detection"] == {"tracking_base_frame": "cam", "target": TARGET}
    assert d["general"] == {"setup": "eye_in_hand"}
    prof = pr.load_profile(str(p), KNOWN)
    assert prof.params == {"base_frame": "world", "velocity_scaling": 0.2, "joint_names": ["a", "b"],
                           "tracking_base_frame": "cam", "setup": "eye_in_hand", **TARGET_PARAMS}
    assert prof.target == TARGET and prof.sampling == {"mode": "grid", "seed": 3}


def test_profile_key_in_wrong_section(tmp_path):
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump({"format": pr.FORMAT, "version": 2, "control": {"tracking_base_frame": "cam"}}))
    with pytest.raises(ValueError, match="detection"):
        pr.load_profile(str(p), KNOWN)


def test_profile_v1_still_loads(tmp_path):
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump({"format": pr.FORMAT, "version": 1, "parameters": {"base_frame": "w"},
                                 "target": TARGET}))
    prof = pr.load_profile(str(p), KNOWN)
    assert prof.params == {"base_frame": "w", **TARGET_PARAMS}


def test_profile_never_contains_execute_motion(tmp_path):
    p = tmp_path / "p.yaml"
    pr.save_profile(str(p), {"base_frame": "x", "execute_motion": True})
    assert "execute_motion" not in p.read_text()
    for body in ({"version": 2, "control": {"execute_motion": True}}, {"version": 1, "parameters": {"execute_motion": True}}):
        p.write_text(yaml.safe_dump({"format": pr.FORMAT, **body}))
        with pytest.raises(ValueError):
            pr.load_profile(str(p), {**KNOWN, "execute_motion": False})


@pytest.mark.parametrize("params", [{"nope": 1}, {"velocity_scaling": "fast"}, {"avoid_collisions": "yes"},
                                    {"ik_attempts": 2.5}])
def test_profile_rejects_bad_values(tmp_path, params):
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump({"format": pr.FORMAT, "version": 2, "control": params}))
    with pytest.raises(ValueError):
        pr.load_profile(str(p), KNOWN)


def test_profile_int_to_float(tmp_path):
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump({"format": pr.FORMAT, "version": 2, "control": {"velocity_scaling": 1}}))
    assert pr.load_profile(str(p), KNOWN).params["velocity_scaling"] == 1.0


def _load_control(tmp_path, control):
    p = tmp_path / "p.yaml"
    p.write_text(yaml.safe_dump({"format": pr.FORMAT, "version": 2, "control": control}))
    return pr.load_profile(str(p), KNOWN)


def test_profile_null_string_is_empty(tmp_path):
    prof = _load_control(tmp_path, {"base_frame": None})
    assert prof.params["base_frame"] == ""
    assert pr.coerce("base_frame", None, "base_link") == ""


def test_profile_null_list_is_empty(tmp_path):
    assert _load_control(tmp_path, {"joint_names": None}).params["joint_names"] == [""]
    assert _load_control(tmp_path, {"joint_names": ["a", None]}).params["joint_names"] == ["a", ""]


@pytest.mark.parametrize("key", ["velocity_scaling", "ik_attempts", "avoid_collisions"])
def test_profile_null_number_or_bool_rejected(tmp_path, key):
    with pytest.raises(ValueError, match=key):
        _load_control(tmp_path, {key: None})


def test_board_generator_physical_size(tmp_path):
    pytest.importorskip("cv2")
    PIL = pytest.importorskip("PIL.Image")
    from auto_handeye_calibration import board_generator

    out = str(tmp_path / "b")
    board_generator.main(["--type", "charuco", "--dictionary", "DICT_5X5_100", "--rows", "5", "--cols", "7",
                          "--square-size", "0.03", "--marker-size", "0.022", "--dpi", "300", "-o", out])
    im = PIL.open(out + ".png")
    margin = max(0.01, 0.25 * 0.03)
    assert im.size == (round((0.21 + 2 * margin) / 0.0254 * 300), round((0.15 + 2 * margin) / 0.0254 * 300))
    box = re.findall(rb"MediaBox\s*\[([^\]]*)\]", open(out + ".pdf", "rb").read())[0].split()
    w_mm, h_mm = (float(v) / 72 * 25.4 for v in box[2:])
    assert w_mm == pytest.approx((0.21 + 2 * margin) * 1000, abs=0.2)
    assert h_mm == pytest.approx((0.15 + 2 * margin) * 1000, abs=0.2)
    t = yaml.safe_load(open(out + "_target.yaml"))["target"]
    assert t["type"] == "charuco" and t["square_size"] == 0.03
