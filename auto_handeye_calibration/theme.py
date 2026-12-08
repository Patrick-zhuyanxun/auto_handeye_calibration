# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""The only place with colours, fonts, spacing and button styles ("A, light workbench").

Widget code refers to object names and dynamic properties only:
  QFrame#card (property current=true|false), QFrame#header, QFrame#runBar, QLabel#cardTitle,
  QLabel#stepNumber, QLabel#bigNumber, QLabel#bigNumberCaption, QLabel#secondary, QLabel#cameraPanel,
  QPushButton[kind=primary|secondary|danger|preset|link], QLabel[pill=ok|warn|bad|neutral|primary].
Swap TOKENS (or stylesheet()) to restyle without touching widget code.
"""
from __future__ import annotations

TOKENS = {
    "bg": "#f3f5f8",
    "card": "#ffffff",
    "border": "#d9dee6",
    "radius": 10,
    "pad": 16,
    "gap": 16,
    "text": "#16202e",
    "text2": "#4a5668",
    "primary": "#1d4ed8",
    "primary_hover": "#1e40af",
    "primary_pressed": "#1e3a8a",
    "sel_bg": "#e6edfd",
    "sel_text": "#1e3a8a",
    "input_border": "#c3cad5",
    "input_radius": 6,
    "ok_bg": "#e3f4ea",
    "ok_text": "#14532d",
    "warn_bg": "#fdecc8",
    "warn_text": "#7a4a00",
    "bad_bg": "#fdebe5",
    "bad_text": "#9a3412",
    "neutral_bg": "#eef1f5",
    "neutral_text": "#4a5668",
    "stop": "#b91c1c",
    "stop_hover": "#991b1b",
    "camera": "#1b2430",
    "camera_text": "#c9d2df",
    "disabled_bg": "#e7eaef",
    "disabled_text": "#8a94a3",
    "font_size": 14,
    "title_size": 15,
    "number_size": 22,
    "btn_h": 44,
    "run_h": 48,
    "small_btn_h": 32,
    "step_d": 24,
    # system UI font first, CJK fallbacks (no bundled fonts)
    "font_family": '"Noto Sans", "Segoe UI", "Helvetica Neue", Arial, "Noto Sans CJK TC", "Noto Sans TC", '
                   '"Microsoft JhengHei", "PingFang TC", sans-serif',
}

# status (table / chips): always shown as text + colour
STATUS_PILL = {"unchecked": "neutral", "reachable": "ok", "planned": "primary", "done": "ok", "unreachable": "bad",
               "failed": "bad", "sample_failed": "warn", "skipped": "neutral"}


def pill_colors(kind: str, t=TOKENS):
    return {
        "ok": (t["ok_bg"], t["ok_text"]),
        "warn": (t["warn_bg"], t["warn_text"]),
        "bad": (t["bad_bg"], t["bad_text"]),
        "primary": (t["sel_bg"], t["sel_text"]),
        "neutral": (t["neutral_bg"], t["neutral_text"]),
    }[kind]


def _arrow_icons(t) -> dict:
    """Small SVG arrows generated from the tokens (no bundled image files), cached in the temp dir.
    Returns {name: path} or {} if they cannot be written."""
    import hashlib
    import os
    import tempfile

    shapes = {"up": "M1 6 L5 2 L9 6 Z", "down": "M1 2 L5 6 L9 2 Z"}
    colours = {"": t["text2"], "_disabled": t["disabled_text"]}
    out = {}
    try:
        uid = os.getuid() if hasattr(os, "getuid") else 0
        d = os.path.join(tempfile.gettempdir(), f"auto_handeye_calibration_theme_{uid}")
        os.makedirs(d, exist_ok=True)
        for name, path_d in shapes.items():
            for suffix, colour in colours.items():
                svg = (f'<svg xmlns="http://www.w3.org/2000/svg" width="10" height="8" viewBox="0 0 10 8">'
                       f'<path d="{path_d}" fill="{colour}"/></svg>')
                fn = os.path.join(d, f"{name}{suffix}_{hashlib.sha1(svg.encode()).hexdigest()[:10]}.svg")
                if not os.path.exists(fn):
                    tmp = fn + f".{os.getpid()}.tmp"
                    with open(tmp, "w", encoding="utf-8") as f:
                        f.write(svg)
                    os.replace(tmp, fn)
                out[name + suffix] = fn.replace(os.sep, "/")
    except OSError:
        return {}
    return out


def _arrow_rules(t) -> str:
    a = _arrow_icons(t)
    if not a:
        return ""
    return f"""
QSpinBox::up-arrow, QDoubleSpinBox::up-arrow {{ image: url({a['up']}); width: 10px; height: 8px; }}
QSpinBox::down-arrow, QDoubleSpinBox::down-arrow {{ image: url({a['down']}); width: 10px; height: 8px; }}
QSpinBox::up-arrow:disabled, QDoubleSpinBox::up-arrow:disabled {{ image: url({a['up_disabled']}); }}
QSpinBox::down-arrow:disabled, QDoubleSpinBox::down-arrow:disabled {{ image: url({a['down_disabled']}); }}
QComboBox::down-arrow {{ image: url({a['down']}); width: 10px; height: 8px; }}
QComboBox::down-arrow:disabled {{ image: url({a['down_disabled']}); }}
"""


def stylesheet(t=TOKENS) -> str:
    arrows = _arrow_rules(t)
    pills = "\n".join(
        f'QLabel[pill="{k}"] {{ background: {pill_colors(k, t)[0]}; color: {pill_colors(k, t)[1]}; '
        f'border-radius: 11px; padding: 2px 10px; font-weight: 600; }}'
        for k in ("ok", "warn", "bad", "primary", "neutral"))
    return f"""
QWidget {{ font-family: {t['font_family']}; font-size: {t['font_size']}px; color: {t['text']}; }}
QWidget#root, QScrollArea, QScrollArea > QWidget > QWidget#content {{ background: {t['bg']}; }}
QDialog {{ background: {t['bg']}; }}
QFrame#header, QFrame#runBar {{ background: {t['card']}; border: 1px solid {t['border']}; border-radius: {t['radius']}px; }}
QFrame#card {{ background: {t['card']}; border: 1px solid {t['border']}; border-radius: {t['radius']}px; }}
QFrame#card[current="true"] {{ border: 2px solid {t['primary']}; }}
QGroupBox {{ background: {t['card']}; border: 1px solid {t['border']}; border-radius: {t['radius']}px;
            margin-top: 22px; padding: 12px; font-weight: 600; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 12px; padding: 0 4px; color: {t['text']}; }}
QLabel#cardTitle {{ font-size: {t['title_size']}px; font-weight: 700; }}
QLabel#appTitle {{ font-size: {t['title_size'] + 2}px; font-weight: 700; }}
QLabel#secondary {{ color: {t['text2']}; }}
QLabel#stepNumber {{ background: {t['primary']}; color: white; font-weight: 700; border-radius: {t['step_d'] // 2}px;
                    min-width: {t['step_d']}px; max-width: {t['step_d']}px; min-height: {t['step_d']}px;
                    max-height: {t['step_d']}px; qproperty-alignment: AlignCenter; }}
QLabel#stepNumber:disabled {{ background: {t['disabled_text']}; }}
QLabel#bigNumber {{ font-size: {t['number_size']}px; font-weight: 700; }}
QLabel#bigNumberCaption {{ color: {t['text2']}; font-size: {t['font_size'] - 1}px; }}
QLabel#cameraPanel {{ background: {t['camera']}; color: {t['camera_text']}; border-radius: 8px; }}
QLabel:disabled {{ color: {t['disabled_text']}; }}
{pills}
QPushButton {{ border-radius: 8px; padding: 0 14px; min-height: {t['small_btn_h']}px; background: {t['card']};
              border: 1px solid {t['input_border']}; color: {t['text']}; }}
QPushButton:hover {{ background: {t['sel_bg']}; }}
QPushButton:disabled {{ background: {t['disabled_bg']}; color: {t['disabled_text']}; border-color: {t['disabled_bg']}; }}
QPushButton[kind="primary"] {{ background: {t['primary']}; color: white; border: none; font-weight: 700;
                              min-height: {t['btn_h']}px; }}
QPushButton[kind="primary"]:hover {{ background: {t['primary_hover']}; }}
QPushButton[kind="primary"]:pressed {{ background: {t['primary_pressed']}; }}
QPushButton[kind="primary"]:disabled {{ background: {t['disabled_bg']}; color: {t['disabled_text']}; }}
QPushButton[kind="run"] {{ background: {t['primary']}; color: white; border: none; font-weight: 700;
                          min-height: {t['run_h']}px; min-width: 150px; font-size: {t['title_size']}px; }}
QPushButton[kind="run"]:hover {{ background: {t['primary_hover']}; }}
QPushButton[kind="run"]:disabled {{ background: {t['disabled_bg']}; color: {t['disabled_text']}; }}
QPushButton[kind="danger"] {{ background: {t['stop']}; color: white; border: none; font-weight: 800;
                             min-height: {t['run_h']}px; min-width: 130px; font-size: {t['title_size'] + 1}px; }}
QPushButton[kind="danger"]:hover {{ background: {t['stop_hover']}; }}
QPushButton[kind="preset"] {{ min-height: 30px; }}
QPushButton[kind="preset"]:checked {{ background: {t['sel_bg']}; color: {t['sel_text']}; border-color: {t['primary']};
                                    font-weight: 700; }}
QPushButton[kind="link"] {{ border: none; background: transparent; color: {t['primary']}; padding: 0 4px;
                           min-height: 24px; text-decoration: underline; }}
QPushButton[kind="link"]:disabled {{ color: {t['disabled_text']}; background: transparent; }}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {{ border: 1px solid {t['input_border']}; border-radius: {t['input_radius']}px;
              padding: 3px 6px; background: white; min-height: 26px; }}
QLineEdit:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled, QComboBox:disabled {{ background: {t['disabled_bg']};
              color: {t['disabled_text']}; }}
QTableWidget {{ border: 1px solid {t['border']}; border-radius: 6px; gridline-color: {t['border']}; background: white;
               selection-background-color: {t['sel_bg']}; selection-color: {t['sel_text']}; }}
QHeaderView::section {{ background: {t['bg']}; border: none; border-bottom: 1px solid {t['border']}; padding: 4px 6px;
                       font-weight: 600; color: {t['text2']}; }}
QProgressBar {{ border: 1px solid {t['input_border']}; border-radius: 6px; background: {t['bg']}; text-align: center;
               min-height: 22px; }}
QProgressBar::chunk {{ background: {t['primary']}; border-radius: 5px; }}
QSpinBox, QDoubleSpinBox {{ padding-right: 22px; }}
QSpinBox::up-button, QDoubleSpinBox::up-button, QSpinBox::down-button, QDoubleSpinBox::down-button {{
    subcontrol-origin: border; width: 20px; background: {t['bg']}; border-left: 1px solid {t['input_border']}; }}
QSpinBox::up-button, QDoubleSpinBox::up-button {{ subcontrol-position: top right;
    border-top-right-radius: {t['input_radius']}px; }}
QSpinBox::down-button, QDoubleSpinBox::down-button {{ subcontrol-position: bottom right;
    border-bottom-right-radius: {t['input_radius']}px; border-top: 1px solid {t['input_border']}; }}
QSpinBox::up-button:hover, QDoubleSpinBox::up-button:hover, QSpinBox::down-button:hover,
QDoubleSpinBox::down-button:hover {{ background: {t['sel_bg']}; }}
{arrows}
QComboBox::drop-down {{ subcontrol-origin: padding; subcontrol-position: center right; width: 22px; border: none; }}
QLineEdit {{ selection-background-color: {t['sel_bg']}; selection-color: {t['sel_text']}; }}
QFrame#runBar[current="true"] {{ border: 2px solid {t['primary']}; }}
QLabel#motionBadge {{ border-radius: 8px; padding: 4px 14px; font-weight: 800; font-size: {t['title_size']}px; }}
QLabel#motionBadge[motion="disabled"] {{ background: {t['neutral_bg']}; color: {t['sel_text']};
                                        border: 2px solid {t['input_border']}; }}
QLabel#motionBadge[motion="enabled"] {{ background: {t['warn_bg']}; color: {t['warn_text']};
                                       border: 2px solid {t['stop']}; }}
QLabel#runPrompt {{ color: {t['warn_text']}; font-weight: 700; }}
QCheckBox {{ spacing: 6px; }}
QPlainTextEdit {{ border: 1px solid {t['border']}; border-radius: 6px; background: white; }}
QTabWidget::pane {{ border: 1px solid {t['border']}; border-radius: 6px; background: {t['card']}; }}
"""
