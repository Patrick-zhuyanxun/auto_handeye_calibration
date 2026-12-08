# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Write a printable calibration target (PNG + PDF at true physical size) and its definition.

    ros2 run auto_handeye_calibration generate_board --type grid --dictionary DICT_APRILTAG_36h11 \\
        --rows 4 --cols 6 --marker-size 0.04 --separation 0.01 -o board
    ros2 run auto_handeye_calibration generate_board --target profile.yaml -o board

Writes board.png (with DPI metadata), board.pdf (page = target + margin, 1:1 scale) and
board_target.yaml.  ``--target`` accepts a profile (v2 ``detection.target`` / v1 ``target``), a
``*_target.yaml`` written here or a bare target definition; command-line options override it.
Unknown keys and keys missing for the target type are errors (see fiducial.TargetConfig.from_dict).
Print at 100 % / "actual size" and MEASURE the printed marker edge: the
marker_size in the configuration must be the measured value.
"""
from __future__ import annotations

import argparse
import sys

import yaml

from auto_handeye_calibration import fiducial as fd


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--target", help="profile (detection.target), *_target.yaml or a plain target definition")
    ap.add_argument("--type", choices=fd.TYPES)
    ap.add_argument("--dictionary")
    ap.add_argument("--marker-id", type=int)
    ap.add_argument("--marker-size", type=float, help="m")
    ap.add_argument("--rows", type=int)
    ap.add_argument("--cols", type=int)
    ap.add_argument("--separation", type=float, help="m (grid)")
    ap.add_argument("--square-size", type=float, help="m (charuco)")
    ap.add_argument("--first-id", type=int)
    ap.add_argument("--dpi", type=float, default=600.0)
    ap.add_argument("--margin", type=float, default=None, help="m (default: max(10 mm, marker/4))")
    ap.add_argument("-o", "--output", default="board", help="output path without extension")
    a = ap.parse_args(argv)
    d = {}
    try:
        if a.target:
            d = fd.read_target_dict(a.target)
        for k in ("type", "dictionary", "marker_id", "marker_size", "rows", "cols", "separation", "square_size",
                  "first_id"):
            v = getattr(a, k)
            if v is not None:
                d[k] = v
        cfg = fd.TargetConfig.from_dict(d)
    except fd.TargetKeyError as exc:
        flag = "--" + exc.key.replace("_", "-")
        hint = f" (command line: {flag})" if exc.key != "target" and hasattr(a, exc.key) else ""
        ap.error(f"{exc}{hint}")
    except (OSError, ValueError) as exc:
        ap.error(str(exc))
    margin = fd.default_margin(cfg) if a.margin is None else a.margin
    px_per_m = a.dpi / 0.0254
    img = fd.render(cfg, px_per_m, margin)
    from PIL import Image

    im = Image.fromarray(img)
    im.save(a.output + ".png", dpi=(a.dpi, a.dpi))
    im.convert("RGB").save(a.output + ".pdf", resolution=a.dpi)
    with open(a.output + "_target.yaml", "w") as f:
        yaml.safe_dump({"target": cfg.to_dict()}, f, sort_keys=False)
    w, h = cfg.physical_size()
    print(f"target {cfg.type} {cfg.dictionary}: area {w * 1000:.1f} x {h * 1000:.1f} mm, "
          f"page {(w + 2 * margin) * 1000:.1f} x {(h + 2 * margin) * 1000:.1f} mm, marker edge {cfg.marker_size * 1000:.1f} mm")
    print(f"wrote {a.output}.png ({img.shape[1]}x{img.shape[0]} px @ {a.dpi:.0f} dpi), {a.output}.pdf, {a.output}_target.yaml")
    print("Print at 100 % (actual size) and measure the printed marker edge; put the measured value in marker_size.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
