# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
import math

import numpy as np
import pytest

hs = pytest.importorskip("auto_handeye_calibration.handeye_solver")
report = pytest.importorskip("auto_handeye_calibration.report")
from auto_handeye_calibration import i18n  # noqa: E402

TH = report.Thresholds()  # good 1.0 mm / 0.2 deg, marginal 3.0 mm / 0.5 deg, min_good_samples 8


@pytest.fixture
def lang():
    old = i18n.get_language()
    yield i18n.set_language
    i18n.set_language(old)


@pytest.fixture(autouse=True)
def english(lang):
    lang("en")


def make(n=10, rms_mm=0.5, rms_deg=0.1, loo_mm=0.5, loo_deg=0.1, outliers=(), loo_subsets=None, loo_failed=0,
         marginal_div=False):
    res = [hs.Residual(rms_mm, rms_deg, i in outliers) for i in range(n)]
    items = [("r.w.marginal_diversity", {"deg": 4.0})] if marginal_div else []
    warnings = ["rotation diversity is marginal (4.0 deg on the 2nd axis)"] if marginal_div else []
    if outliers:
        lst = ", ".join(str(i) for i in outliers)
        items.append(("r.w.outliers", {"list": lst}))
        warnings.append("outlier samples: " + lst)
    if loo_subsets is None:
        loo_subsets = n - loo_failed
    if loo_subsets == 0:
        loo_mm = loo_deg = 0.0
    div = {"singular_values_deg": [20.0, 10.0, 5.0], "second_axis_deg": 10.0, "max_pair_deg": 40.0}
    return hs.Result("eye_on_base", "park", np.eye(4), np.eye(4), res, rms_mm, rms_deg, rms_mm, rms_deg,
                     loo_mm, loo_deg, loo_mm, loo_deg, div, warnings, items, loo_subsets, loo_failed)


def v(r, th=TH):
    return report.verdict(r, th)[0]


def test_good():
    verdict, why = report.verdict(make(), TH)
    assert verdict == "good" and why == [i18n.tr("r.verdict.why_ok")]


@pytest.mark.parametrize("kw, expected", [
    (dict(rms_mm=1.0, loo_mm=1.0, rms_deg=0.2, loo_deg=0.2), "good"),  # boundaries are inclusive
    (dict(rms_mm=1.01), "marginal"),
    (dict(loo_mm=1.01), "marginal"),
    (dict(rms_deg=0.21), "marginal"),
    (dict(loo_deg=0.21), "marginal"),
    (dict(rms_mm=3.0, loo_mm=3.0, rms_deg=0.5, loo_deg=0.5), "marginal"),
    (dict(rms_mm=3.01), "poor"),
    (dict(loo_mm=3.01), "poor"),
    (dict(rms_deg=0.51), "poor"),
    (dict(loo_deg=0.51), "poor"),
])
def test_threshold_boundaries(kw, expected):
    assert v(make(**kw)) == expected


def test_outliers_and_marginal_diversity_prevent_good():
    verdict, why = report.verdict(make(outliers=(3,)), TH)
    assert verdict == "marginal" and i18n.tr("r.verdict.why_outliers", n=1) in why
    verdict, why = report.verdict(make(marginal_div=True), TH)
    assert verdict == "marginal" and i18n.tr("r.verdict.why_diversity") in why


def test_loo_not_computed_caps_at_marginal():
    r = make(n=10, loo_subsets=0)
    assert not r.loo_computed
    verdict, why = report.verdict(r, TH)
    assert verdict == "marginal" and why == [i18n.tr("r.verdict.why_loo_none")]
    assert v(make(n=10, loo_subsets=0, rms_mm=5.0)) == "poor"  # the cap never raises a verdict


def test_loo_partially_failed_caps_at_marginal():
    verdict, why = report.verdict(make(n=10, loo_failed=2), TH)
    assert verdict == "marginal"
    assert i18n.tr("r.verdict.why_loo_partial", failed=2, total=10) in why


@pytest.mark.parametrize("n, expected", [(7, "marginal"), (8, "good"), (12, "good")])
def test_min_samples_for_good(n, expected):
    verdict, why = report.verdict(make(n=n), TH)
    assert verdict == expected
    if expected == "marginal":
        assert i18n.tr("r.verdict.why_few", n=n, min=8) in why
    assert v(make(n=n), report.Thresholds(min_good_samples=5)) == "good"


def test_three_noisy_samples_never_good():
    """Reviewer case: 3 samples (leave-one-out impossible) used to read as 'good'."""
    goods = 0
    for seed in range(30):
        X, F, samples = _synth3(seed)
        try:
            r = hs.solve(samples, "eye_on_base")
        except hs.DegenerateSamples:
            continue
        assert not r.loo_computed
        goods += v(r) == "good"
    assert goods == 0


def synth(setup, n, seed, noise_mm, noise_deg):
    """Same generator as test_handeye_solver.synth (kept local: no cross-test import)."""
    rng = np.random.default_rng(seed)
    X = hs.make_T(hs.from_rotvec([0.3, -0.5, 1.2]), [0.12, -0.05, 0.31])
    F = hs.make_T(hs.from_rotvec([0.1, 0.2, -0.3]), [0.02, 0.01, 0.15])
    home = hs.make_T(hs.from_rotvec([math.pi, 0, 0]), [0.8, 0.0, 0.6])
    samples = []
    for i in range(n):
        w = rng.normal(size=3)
        w = w / np.linalg.norm(w) * math.radians(rng.uniform(0, 25.0))
        bTe = home @ hs.make_T(hs.from_rotvec(w), rng.uniform(-0.08, 0.08, 3))
        cTm = hs.inv_T(X) @ bTe @ F if setup == "eye_on_base" else hs.inv_T(X) @ hs.inv_T(bTe) @ F
        w = rng.normal(size=3) * math.radians(noise_deg)
        cTm = cTm @ hs.make_T(hs.from_rotvec(w), rng.normal(size=3) * noise_mm / 1000.0)
        samples.append(hs.Sample(bTe, cTm, stamp=float(i)))
    return X, F, samples


def _synth3(seed):
    return synth("eye_on_base", n=3, seed=seed, noise_mm=0.1, noise_deg=0.02)


@pytest.mark.parametrize("language", ["en", "zh_TW"])
@pytest.mark.parametrize("case", [dict(), dict(loo_subsets=0, n=3), dict(loo_failed=1, outliers=(1,)),
                                  dict(rms_mm=5.0, marginal_div=True)])
def test_lines_both_languages(lang, language, case):
    lang(language)
    r = make(**case)
    out = report.lines(r, TH)
    verdict = report.verdict(r, TH)[0]
    assert any(i18n.tr(f"r.verdict.{verdict}") in line for line in out)
    assert len(out) >= 6 + len(r.residuals)
    if not r.loo_computed:
        assert i18n.tr("r.loo_none") in out


def test_lines_real_result_both_languages(lang):
    _, _, samples = synth("eye_in_hand", n=10, seed=1, noise_mm=0.2, noise_deg=0.05)
    r = hs.solve(samples, "eye_in_hand")
    for language in ("en", "zh_TW"):
        lang(language)
        out = report.lines(r, TH)
        verdict, why = report.verdict(r, TH)
        assert i18n.tr("r.verdict.line", verdict=i18n.tr(f"r.verdict.{verdict}"), why="; ".join(why)) in out
