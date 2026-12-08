# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""GUI string catalogue: common keys and registration of every GUI text module (pure, no ROS, no Qt).

Key namespaces: ``ui.common.*`` (this module), ``ui.main.*`` (``gui_text_main``, main window) and
``ui.settings.*`` (``gui_text_settings``, settings dialogs).  Each module defines ``EN`` and ``ZH``
dicts with identical keys and identical ``{placeholders}``; ZH is Traditional Chinese (Taiwan).

Call ``install()`` once before building widgets; it is idempotent.
"""
from __future__ import annotations

import importlib
import logging
from typing import Dict, List, Tuple

from auto_handeye_calibration import i18n

EN: Dict[str, str] = {
    "ui.common.apply": "Apply",
    "ui.common.close": "Close",
    "ui.common.cancel": "Cancel",
    "ui.common.ok": "OK",
    "ui.common.yes": "Yes",
    "ui.common.no": "No",
    "ui.common.browse": "Browse…",
    "ui.common.discover": "Refresh lists",
    "ui.common.error": "Error",
    "ui.common.warning": "Warning",
    "ui.common.info": "Information",
    "ui.common.lang_en": "English",
    "ui.common.lang_zh": "繁體中文",  # a language's own name is shown in that language
    "ui.common.mm": "mm",
    "ui.common.deg": "°",
    "ui.common.seconds": "s",
    "ui.common.none": "(none)",
}

ZH: Dict[str, str] = {
    "ui.common.apply": "套用",
    "ui.common.close": "關閉",
    "ui.common.cancel": "取消",
    "ui.common.ok": "確定",
    "ui.common.yes": "是",
    "ui.common.no": "否",
    "ui.common.browse": "瀏覽…",
    "ui.common.discover": "重新整理清單",
    "ui.common.error": "錯誤",
    "ui.common.warning": "警告",
    "ui.common.info": "資訊",
    "ui.common.lang_en": "English",
    "ui.common.lang_zh": "繁體中文",
    "ui.common.mm": "mm",
    "ui.common.deg": "°",
    "ui.common.seconds": "秒",
    "ui.common.none": "（無）",
}

# Other GUI text modules (each with EN / ZH dicts), registered by install().
GUI_TEXT_MODULES = ("auto_handeye_calibration.gui_text_main", "auto_handeye_calibration.gui_text_settings")

_log = logging.getLogger(__name__)


def text_modules() -> List[Tuple[str, Dict[str, str], Dict[str, str]]]:
    """[(module name, EN, ZH)] for this module and every GUI text module (all are required)."""
    out = [(__name__, EN, ZH)]
    for name in GUI_TEXT_MODULES:
        mod = importlib.import_module(name)
        out.append((name, mod.EN, mod.ZH))
    return out


def all_catalogues() -> Tuple[Dict[str, str], Dict[str, str]]:
    """(EN, ZH): the GUI strings of all text modules merged (no backend keys)."""
    en: Dict[str, str] = {}
    zh: Dict[str, str] = {}
    for _name, e, z in text_modules():
        en.update(e)
        zh.update(z)
    return en, zh


def install():
    """Register all GUI strings in the i18n catalogue.  Safe to call any number of times."""
    en, zh = all_catalogues()
    i18n.register(en, zh)
