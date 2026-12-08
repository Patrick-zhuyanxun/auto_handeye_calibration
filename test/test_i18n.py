# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
import pathlib
import re
import string

import pytest

from auto_handeye_calibration import i18n

PKG = pathlib.Path(__file__).resolve().parents[1] / "auto_handeye_calibration"


def test_catalogues_have_the_same_keys():
    assert set(i18n.EN) == set(i18n.ZH)


@pytest.mark.parametrize("key", sorted(i18n.EN))
def test_same_placeholders(key):
    def fields(t):
        return {f[1] for f in string.Formatter().parse(t) if f[1]}

    assert fields(i18n.EN[key]) == fields(i18n.ZH[key])


def test_every_backend_key_exists():
    used = set()
    for f in PKG.glob("*.py"):
        used |= set(re.findall(r'Msg\(\s*"([a-z_.]+)"', f.read_text()))
        used |= set(re.findall(r'Msg\(\s*"([a-z_.]+)" if', f.read_text()))
    assert used, "no Msg keys found"
    missing = sorted(k for k in used if k not in i18n.EN)
    assert not missing


def test_msg_is_english_str_and_translates():
    m = i18n.Msg("m.js_stale", joint="J1", age=1.234, max=0.5)
    assert isinstance(m, str) and "stale" in m and i18n.key_of(m) == "m.js_stale"
    i18n.set_language("zh_TW")
    try:
        assert "過舊" in i18n.tr_msg(m)
        nested = i18n.Msg("m.sample_failed", why=i18n.Msg("m.stopped"))
        assert i18n.tr_msg(nested) == "取樣失敗：已停止"
        assert i18n.tr_msg(RuntimeError(m)).startswith("/joint_states 過舊")
    finally:
        i18n.set_language("en")
    assert str(nested) == "sample failed: Stopped"
    with pytest.raises(KeyError):
        i18n.Msg("m.does_not_exist")


def test_default_language(monkeypatch):
    assert i18n.default_language("zh_TW") == "zh_TW"
    monkeypatch.setenv("LC_ALL", "zh_TW.UTF-8")
    assert i18n.default_language("") == "zh_TW"
    monkeypatch.setenv("LC_ALL", "de_DE.UTF-8")
    assert i18n.default_language("") == "en"
