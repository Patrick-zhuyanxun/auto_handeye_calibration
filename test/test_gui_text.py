# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""GUI string catalogue checks (pure: no ROS, no Qt).

Tests that need the main-window / settings text modules skip while those modules are absent.
"""
import importlib
import itertools
import pathlib
import re
import string

import pytest

from auto_handeye_calibration import gui_text, i18n

PKG = pathlib.Path(__file__).resolve().parents[1] / "auto_handeye_calibration"
OTHER = {"auto_handeye_calibration.gui_text_main": "ui.main.",
         "auto_handeye_calibration.gui_text_settings": "ui.settings."}
RAW_KEY = re.compile(r"^(ui|m|r|status)\.[a-z0-9_.]+$")
CJK = re.compile("[　-〿㐀-鿿豈-﫿＀-￯]")
# Simplified-only characters (their Traditional forms differ); characters shared by both scripts are left out.
SIMPLIFIED = set(
    "设显时间机标确认执计选择状态错误应关闭载储档视帮网络编辑开启动输数样跃节轨检规线连实际败过页项预览读写码测试验证"
    "无为这个们发对从与结侦钮号单务达续进运转长门槛优级区围图层轴约误览缩宽钟别称识让给经"
)
# Language names are shown in their own script in both catalogues (e.g. "繁體中文").
LANGUAGE_NAMES = set(i18n.LANG_NAMES.values())


def _module(name):
    try:
        return importlib.import_module(name)
    except ImportError:
        return None


def _modules():
    """[(name, EN, ZH)] of every GUI text module present."""
    out = [(gui_text.__name__, gui_text.EN, gui_text.ZH)]
    for name in OTHER:
        m = _module(name)
        if m is not None:
            out.append((name, m.EN, m.ZH))
    return out


def _gui_keys():
    return set().union(*(set(e) for _n, e, _z in _modules()))


def _full():
    """(EN, ZH): backend catalogue (keys no GUI module defines) + all GUI modules."""
    gui = _gui_keys()
    en = {k: v for k, v in i18n.EN.items() if k not in gui}
    zh = {k: v for k, v in i18n.ZH.items() if k not in gui}
    for _n, e, z in _modules():
        en.update(e)
        zh.update(z)
    return en, zh


def _fields(text):
    return {f[1] for f in string.Formatter().parse(text) if f[1] is not None}


def _require(name):
    return pytest.importorskip(name, reason=f"{name} not written yet")


# ---------------------------------------------------------------- common keys (always run)

CONTRACT_COMMON = {
    "ui.common.apply": ("Apply", "套用"), "ui.common.close": ("Close", "關閉"), "ui.common.cancel": ("Cancel", "取消"),
    "ui.common.ok": ("OK", "確定"), "ui.common.yes": ("Yes", "是"), "ui.common.no": ("No", "否"),
    "ui.common.browse": ("Browse…", "瀏覽…"), "ui.common.discover": ("Refresh lists", "重新整理清單"),
    "ui.common.error": ("Error", "錯誤"), "ui.common.warning": ("Warning", "警告"),
    "ui.common.info": ("Information", "資訊"), "ui.common.lang_en": ("English", "English"),
    "ui.common.lang_zh": ("繁體中文", "繁體中文"), "ui.common.mm": ("mm", "mm"), "ui.common.deg": ("°", "°"),
    "ui.common.seconds": ("s", "秒"), "ui.common.none": ("(none)", "（無）"),
}


def test_common_keys_match_the_contract():
    assert set(gui_text.EN) == set(CONTRACT_COMMON) == set(gui_text.ZH)
    for k, (en, zh) in CONTRACT_COMMON.items():
        assert gui_text.EN[k] == en and gui_text.ZH[k] == zh, k


def test_install_is_idempotent_and_registers_everything():
    old = i18n.get_language()
    try:
        gui_text.install()
        n_en, n_zh = len(i18n.EN), len(i18n.ZH)
        gui_text.install()
        assert (len(i18n.EN), len(i18n.ZH)) == (n_en, n_zh)
        en, zh = gui_text.all_catalogues()
        assert set(en) == _gui_keys() == set(zh)
        for k in en:
            assert i18n.EN[k] == en[k] and i18n.ZH[k] == zh[k]
        i18n.set_language("zh_TW")
        assert i18n.tr("ui.common.apply") == "套用"
        i18n.set_language("en")
        assert i18n.tr("ui.common.apply") == "Apply"
    finally:
        i18n.set_language(old)


# ---------------------------------------------------------------- every module present (A / B when written)

def test_each_module_has_identical_keys_and_placeholders():
    for name, en, zh in _modules():
        assert set(en) == set(zh), f"{name}: EN-only {sorted(set(en) - set(zh))}, ZH-only {sorted(set(zh) - set(en))}"
        for k in en:
            assert _fields(en[k]) == _fields(zh[k]), f"{name} {k}: {_fields(en[k])} != {_fields(zh[k])}"


def test_full_catalogue_same_keys_and_placeholders():
    en, zh = _full()
    assert set(en) == set(zh)
    bad = [k for k in en if _fields(en[k]) != _fields(zh[k])]
    assert not bad, bad


def test_keys_live_in_their_own_namespace():
    prefix = {gui_text.__name__: "ui.common.", **OTHER}
    for name, en, _zh in _modules():
        wrong = [k for k in en if not k.startswith(prefix[name])]
        assert not wrong, f"{name} defines keys outside {prefix[name]}: {wrong}"
        assert all(RAW_KEY.match(k) for k in en), [k for k in en if not RAW_KEY.match(k)]


def test_no_conflicting_duplicates_between_modules():
    mods = _modules()
    for (n1, e1, z1), (n2, e2, z2) in itertools.combinations(mods, 2):
        for k in set(e1) & set(e2):
            assert e1[k] == e2[k] and z1[k] == z2[k], f"{k} defined differently in {n1} and {n2}"


def test_en_has_no_cjk():
    en, _zh = _full()
    bad = {k: v for k, v in en.items() if CJK.search(v) and v not in LANGUAGE_NAMES}
    assert not bad, bad


def test_zh_is_traditional():
    _en, zh = _full()
    bad = {k: sorted(set(v) & SIMPLIFIED) for k, v in zh.items() if set(v) & SIMPLIFIED}
    assert not bad, bad


def test_every_literal_tr_key_in_the_source_exists():
    """tr("key") literal calls in the package (f-strings and computed keys are not checked)."""
    pat = re.compile(r"""(?:(?<![\w.])|(?<=i18n\.))tr\(\s*(["'])((?:ui|m|r|status)\.[a-z0-9_.]+)\1""")
    en, _zh = _full()
    absent = {p for n, p in OTHER.items() if _module(n) is None}
    missing = {}
    for f in sorted(PKG.glob("*.py")):
        for m in pat.finditer(f.read_text(encoding="utf-8")):
            key = m.group(2)
            if key not in en and not any(key.startswith(p) for p in absent):
                missing.setdefault(f.name, []).append(key)
    assert not missing, missing


# ---------------------------------------------------------------- A's / B's modules explicitly

@pytest.mark.parametrize("name", sorted(OTHER))
def test_gui_text_module_is_complete(name):
    m = _require(name)
    assert isinstance(m.EN, dict) and isinstance(m.ZH, dict) and m.EN, f"{name} must define non-empty EN / ZH"
    en, zh = gui_text.all_catalogues()
    assert set(m.EN) <= set(en) and set(m.ZH) <= set(zh), f"{name} not picked up by gui_text.all_catalogues()"
