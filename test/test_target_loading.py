# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Target files: one strict loader for profiles (v2 detection.target, v1 target), generate_board
output and bare target dicts (review item 2)."""
import os

import pytest
import yaml

pytest.importorskip("cv2")
from auto_handeye_calibration import fiducial as fd  # noqa: E402
from auto_handeye_calibration import profile as pr  # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CHARUCO = {"type": "charuco", "dictionary": "DICT_5X5_100", "rows": 5, "cols": 7, "square_size": 0.035,
           "marker_size": 0.026}


def write(tmp_path, data, name="t.yaml"):
    p = tmp_path / name
    p.write_text(yaml.safe_dump(data))
    return str(p)


def test_v2_profile_charuco_is_not_the_default_grid(tmp_path):
    p = write(tmp_path, {"format": pr.FORMAT, "version": 2, "detection": {"target": CHARUCO}})
    c = fd.load_target_file(p)
    assert (c.type, c.rows, c.cols, c.square_size, c.marker_size) == ("charuco", 5, 7, 0.035, 0.026)


def test_example_profile_loads_its_target():
    c = fd.load_target_file(os.path.join(PKG, "config", "example_profile_fanuc_crx30ia.yaml"))
    assert (c.type, c.rows, c.cols, c.marker_size, c.separation, c.min_markers) == ("grid", 4, 6, 0.04, 0.01, 4)


def test_v1_profile(tmp_path):
    p = write(tmp_path, {"format": pr.FORMAT, "version": 1, "parameters": {}, "target": CHARUCO})
    assert fd.load_target_file(p).type == "charuco"


def test_profile_saved_by_save_profile(tmp_path):
    p = str(tmp_path / "p.yaml")
    pr.save_profile(p, {"base_frame": "b"}, target=CHARUCO)
    assert fd.load_target_file(p).square_size == 0.035


def test_target_wrapper_and_bare_dict(tmp_path):
    assert fd.load_target_file(write(tmp_path, {"target": CHARUCO}, "a.yaml")).cols == 7
    assert fd.load_target_file(write(tmp_path, CHARUCO, "b.yaml")).cols == 7


def test_generate_board_output_round_trips(tmp_path):
    pytest.importorskip("PIL.Image")
    from auto_handeye_calibration import board_generator

    prof = write(tmp_path, {"format": pr.FORMAT, "version": 2, "detection": {"target": CHARUCO}}, "prof.yaml")
    out = str(tmp_path / "b")
    board_generator.main(["--target", prof, "--dpi", "100", "-o", out])
    t = yaml.safe_load(open(out + "_target.yaml"))["target"]
    assert (t["type"], t["rows"], t["cols"]) == ("charuco", 5, 7)  # not the default 4x6 grid
    assert fd.load_target_file(out + "_target.yaml") == fd.TargetConfig.from_dict(CHARUCO)


@pytest.mark.parametrize("data,match", [
    ({**CHARUCO, "marker_sise": 0.03}, "marker_sise.*marker_size"),  # typo named, with suggestion
    ({k: v for k, v in CHARUCO.items() if k != "square_size"}, "'square_size' is required for type charuco"),
    ({"type": "grid", "dictionary": "DICT_4X4_50", "marker_size": 0.04, "rows": 2, "cols": 3},
     "'separation' is required for type grid"),
    ({"type": "aruco", "dictionary": "DICT_4X4_50", "marker_size": 0.04}, "'marker_id' is required for type aruco"),
    ({"dictionary": "DICT_4X4_50", "marker_size": 0.04}, "'type' is required"),
    ({**CHARUCO, "rows": 5.5}, "'rows' must be an integer"),
    ({**CHARUCO, "marker_size": "big"}, "'marker_size' must be a finite number"),
])
def test_from_dict_strict(data, match):
    with pytest.raises(ValueError, match=match):
        fd.TargetConfig.from_dict(data)


def test_loader_errors_name_file_and_key(tmp_path):
    p = write(tmp_path, {"format": pr.FORMAT, "version": 2, "detection": {"target": {**CHARUCO, "marker_sise": 1}}})
    with pytest.raises(ValueError, match=r"t\.yaml.*marker_sise"):
        fd.load_target_file(p)
    p = write(tmp_path, {"format": pr.FORMAT, "version": 2, "detection": {"tf_source": "builtin"}}, "n.yaml")
    with pytest.raises(ValueError, match="no 'detection.target'"):
        fd.load_target_file(p)
    p = write(tmp_path, {"detection": {"target": CHARUCO}}, "nf.yaml")  # profile without format header
    with pytest.raises(ValueError, match="not one"):
        fd.load_target_file(p)
    p = write(tmp_path, {"target": CHARUCO, "rows": 3}, "x.yaml")
    with pytest.raises(ValueError, match="unexpected top-level"):
        fd.load_target_file(p)


def test_load_profile_is_as_strict_as_generate_board(tmp_path):
    """GUI / launch / CLI path: a missing target key must not fall back to the default board."""
    def prof(**detection):
        return write(tmp_path, {"format": pr.FORMAT, "version": 2, "detection": detection})

    no_size = {k: v for k, v in CHARUCO.items() if k != "marker_size"}
    with pytest.raises(ValueError, match=r"t\.yaml.*'marker_size' is required"):
        pr.load_profile(prof(tf_source="builtin", target=no_size))
    with pytest.raises(ValueError, match="marker_sise"):
        pr.load_profile(prof(target={**CHARUCO, "marker_sise": 0.02}))
    with pytest.raises(ValueError, match="is required"):
        pr.load_profile(prof(target_rows=3))  # flat form
    for empty in ({}, {"target": None}, {"target": {}}):
        with pytest.raises(ValueError, match="no 'detection.target'"):
            pr.load_profile(prof(tf_source="builtin", **empty))
    pr.load_profile(prof(tf_source="external"))  # no target needed
    assert pr.load_profile(prof(tf_source="builtin", target=CHARUCO)).params["target_square_size"] == 0.035


def test_cli_refuses_incomplete_target(tmp_path):
    pytest.importorskip("moveit_msgs")
    import subprocess
    import sys

    bad = {k: v for k, v in CHARUCO.items() if k != "marker_size"}
    for det, extra, text in (({"tf_source": "builtin", "target": bad}, [], "'marker_size' is required"),
                             ({}, ["--tf-source", "builtin"], "no 'detection.target'")):
        p = write(tmp_path, {"format": pr.FORMAT, "version": 2, "detection": det})
        r = subprocess.run([sys.executable, "-m", "auto_handeye_calibration.cli", "--profile", p, "--poses", "x.yaml"]
                           + extra, capture_output=True, text=True, timeout=60,
                           env=dict(os.environ, PYTHONPATH=PKG + os.pathsep + os.environ.get("PYTHONPATH", "")))
        assert r.returncode == 2 and text in r.stdout, r.stdout + r.stderr


def test_board_generator_cli_errors_name_the_flag(tmp_path, capsys):
    pytest.importorskip("PIL.Image")
    from auto_handeye_calibration import board_generator

    with pytest.raises(SystemExit):
        board_generator.main(["--type", "aruco", "--dictionary", "DICT_4X4_50", "--marker-size", "0.05",
                              "-o", str(tmp_path / "b")])
    err = capsys.readouterr().err
    assert "'marker_id' is required" in err and "--marker-id" in err
    bad = write(tmp_path, {"target": {**CHARUCO, "marker_sise": 0.02}})
    with pytest.raises(SystemExit):
        board_generator.main(["--target", bad, "-o", str(tmp_path / "c")])
    assert "marker_sise" in capsys.readouterr().err


def test_node_target_params_are_a_complete_definition():
    """The detector node builds its target from all target_* parameters: must stay valid."""
    names = fd.TargetConfig.__dataclass_fields__
    fd.TargetConfig.from_dict({k: getattr(fd.TargetConfig(), k) for k in names})
