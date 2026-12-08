# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Translated result report and plain-language verdict (pure, no ROS)."""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple

from auto_handeye_calibration.handeye_solver import MIN_GOOD_SAMPLES, Result, quat_from_R
from auto_handeye_calibration.i18n import tr

@dataclass
class Thresholds:
    good_mm: float = 1.0
    good_deg: float = 0.2
    marginal_mm: float = 3.0
    marginal_deg: float = 0.5
    min_good_samples: int = MIN_GOOD_SAMPLES


def verdict(r: Result, th: Thresholds) -> Tuple[str, List[str]]:
    """('good' | 'marginal' | 'poor', translated reasons).

    Uses the worse of residual RMS and leave-one-out max (translation and rotation separately).
    'good' additionally needs no outliers, a non-marginal rotation diversity, at least
    ``th.min_good_samples`` samples and a leave-one-out that was computed for every subset;
    otherwise the verdict is capped at 'marginal' (never raised)."""
    n = len(r.residuals)
    mm = max(r.rms_mm, r.loo_max_mm)
    deg = max(r.rms_deg, r.loo_max_deg)
    outliers = sum(x.outlier for x in r.residuals)
    keys = {w[0] for w in r.warning_items}
    marginal_div = "r.w.marginal_diversity" in keys or (
        not r.warning_items and any("diversity" in w for w in r.warnings))
    reasons = []
    if r.rms_mm > th.good_mm or r.rms_deg > th.good_deg:
        reasons.append(tr("r.verdict.why_resid", mm=r.rms_mm, deg=r.rms_deg))
    if r.loo_computed and (r.loo_max_mm > th.good_mm or r.loo_max_deg > th.good_deg):
        reasons.append(tr("r.verdict.why_loo", mm=r.loo_max_mm, deg=r.loo_max_deg))
    if outliers:
        reasons.append(tr("r.verdict.why_outliers", n=outliers))
    if marginal_div:
        reasons.append(tr("r.verdict.why_diversity"))
    capped = False
    if not r.loo_computed:
        reasons.append(tr("r.verdict.why_loo_none"))
        capped = True
    elif r.loo_failed:
        reasons.append(tr("r.verdict.why_loo_partial", failed=r.loo_failed, total=r.loo_failed + r.loo_subsets))
        capped = True
    if n < th.min_good_samples:
        reasons.append(tr("r.verdict.why_few", n=n, min=th.min_good_samples))
        capped = True
    if mm <= th.good_mm and deg <= th.good_deg and not outliers and not marginal_div and not capped:
        return "good", [tr("r.verdict.why_ok")]
    if mm <= th.marginal_mm and deg <= th.marginal_deg:
        return "marginal", reasons
    return "poor", reasons


def lines(r: Result, th: Thresholds, per_sample: bool = True) -> List[str]:
    t = r.transform[:3, 3]
    q = quat_from_R(r.transform[:3, :3])
    out = [
        tr("r.header", setup=tr(f"r.setup.{r.setup}"), method=r.method, n=len(r.residuals)),
        tr("r.transform", name=tr(f"r.transform.{r.setup}"), tx=t[0], ty=t[1], tz=t[2], qx=q[0], qy=q[1], qz=q[2],
           qw=q[3]),
        tr("r.residual", rms_mm=r.rms_mm, rms_deg=r.rms_deg, max_mm=r.max_mm, max_deg=r.max_deg,
           outliers=sum(x.outlier for x in r.residuals)),
        tr("r.loo", rms_mm=r.loo_rms_mm, rms_deg=r.loo_rms_deg, max_mm=r.loo_max_mm, max_deg=r.loo_max_deg)
        if r.loo_computed else tr("r.loo_none"),
        tr("r.diversity", second=r.diversity["second_axis_deg"], maxpair=r.diversity["max_pair_deg"]),
    ]
    for w in r.warning_items:
        out.append(tr("r.warning", text=tr(w[0], **w[1])))
    v, why = verdict(r, th)
    out.append(tr("r.verdict.line", verdict=tr(f"r.verdict.{v}"), why="; ".join(why)))
    if per_sample:
        for i, x in enumerate(r.residuals):
            out.append(tr("r.sample_line", i=i, mm=x.translation_mm, deg=x.rotation_deg,
                          flag=tr("r.outlier_flag") if x.outlier else ""))
    return out
