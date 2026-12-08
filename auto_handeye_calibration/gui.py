# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""PyQt5 main window for auto_handeye_calibration ("A, light workbench").

All five steps are visible at once: header (health chips, motion badge, language, settings),
a scroll area with the cards 1 Centre / 2 Range (left) and 3 Check / 5 Result (right) plus a
collapsible log, and a fixed bottom bar = step 4 Run with STOP at the far right.

ROS is spun by a MultiThreadedExecutor in a background thread (``SamplerBackend.start_spinning``);
every potentially slow operation (TF wait, generation, IK, planning, execution, services) runs in
one worker thread and reaches the Qt thread only through Qt signals.  Widgets are never touched
from ROS callbacks or the worker thread.

All visible text comes from the i18n catalogue (``ui.main.*`` in ``gui_text_main``); colours,
fonts and spacing only from ``theme`` (object names + dynamic properties).
"""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
import traceback
from typing import Callable, Dict, List, Optional

from PyQt5 import QtCore, QtGui, QtWidgets

from auto_handeye_calibration import i18n
from auto_handeye_calibration import ros_interface as ri
from auto_handeye_calibration import sampling
from auto_handeye_calibration import theme
from auto_handeye_calibration.angles import wrap_deg
from auto_handeye_calibration.i18n import tr, tr_msg
from auto_handeye_calibration.report import Thresholds, lines as report_lines, verdict as report_verdict

AXES = sampling.AXES
TRANSLATION_AXES = ("x", "y", "z")
# preset name -> (translation +-mm for x/y, +-mm for z, rotation +-deg, pose count)
PRESETS = {
    "small": (20.0, 10.0, 10.0, 10),
    "medium": (50.0, 25.0, 20.0, 15),
    "large": (100.0, 50.0, 30.0, 25),
}
DEFAULT_PRESET = "medium"
# parameters applied without rebuilding the ROS backend
RUNTIME_KEYS = ("velocity_scaling", "acceleration_scaling", "settle_time", "sample_mode")
# GUI-only parameters (read by the window when used): also live, no rebuild
LIVE_KEYS = ("language", "solver_method", "quality_good_mm", "quality_good_deg", "quality_marginal_mm",
             "quality_marginal_deg")
VERDICT_PILL = {"good": "ok", "marginal": "warn", "poor": "bad"}
COL_INDEX, COL_STATUS, COL_JUMP, COL_REASON = 0, 1, 8, 9
DETAIL_COLS = range(2, 8)
LOG_LIMIT = 3000

# task names (also i18n keys "ui.main.task.<name>")
T_CENTRE, T_CHECK, T_RECHECK, T_PLAN, T_EXEC = "centre", "check", "recheck", "plan", "exec"
T_RUN, T_PLAN_CENTRE, T_EXEC_CENTRE = "run", "plan_centre", "exec_centre"
T_COMPUTE, T_SAVE_RESULT, T_LOAD_SAMPLES, T_CAPTURE = "compute", "save_result", "load_samples", "capture"


def install_text():
    """Register the GUI strings (idempotent).  Falls back to this window's own strings if the
    common catalogue module cannot be imported."""
    try:
        from auto_handeye_calibration import gui_text

        gui_text.install()
    except ImportError:  # pragma: no cover - development fallback only
        from auto_handeye_calibration import gui_text_main

        i18n.register(gui_text_main.EN, gui_text_main.ZH)


def _polish(w: QtWidgets.QWidget):
    st = w.style()
    st.unpolish(w)
    st.polish(w)
    w.update()


def _set_prop(w: QtWidgets.QWidget, name: str, value):
    if w.property(name) != value:
        w.setProperty(name, value)
        _polish(w)


def numpy_to_qimage(a) -> Optional[QtGui.QImage]:
    """BGR / BGRA / grey (8 or 16 bit) numpy image -> QImage owning its buffer."""
    import numpy as np

    if a is None:
        return None
    a = np.asarray(a)
    if a.dtype != np.uint8:
        hi = float(a.max()) if a.size else 0.0
        a = (a.astype(np.float32) * (255.0 / hi if hi > 0 else 0.0)).clip(0, 255).astype(np.uint8)
    a = np.ascontiguousarray(a)
    if a.ndim == 2:
        h, w = a.shape
        img = QtGui.QImage(a.data, w, h, a.strides[0], QtGui.QImage.Format_Grayscale8)
    elif a.ndim == 3 and a.shape[2] == 3:
        h, w, _ = a.shape
        img = QtGui.QImage(a.data, w, h, a.strides[0], QtGui.QImage.Format_BGR888)
    elif a.ndim == 3 and a.shape[2] == 4:  # BGRA bytes == ARGB32 on little-endian
        h, w, _ = a.shape
        img = QtGui.QImage(a.data, w, h, a.strides[0], QtGui.QImage.Format_ARGB32)
    else:
        return None
    return img.copy()


class Bridge(QtCore.QObject):
    log = QtCore.pyqtSignal(object)
    records_changed = QtCore.pyqtSignal()
    task_done = QtCore.pyqtSignal(str, object)
    waiting_operator = QtCore.pyqtSignal(int, str)
    run_index = QtCore.pyqtSignal(int)


class MainWindow(QtWidgets.QWidget):
    def __init__(self, backend: ri.SamplerBackend, profile_name: str = "", parent=None):
        super().__init__(parent)
        install_text()
        app = QtWidgets.QApplication.instance()
        if app is not None and not app.styleSheet():
            app.setStyleSheet(theme.stylesheet())
        self.setObjectName("root")
        self.backend = backend
        self.profile_name = profile_name or ""
        self.result_file = ""  # set: every computed result is saved here, and Save opens here
        self.profile_target: Optional[dict] = None
        d = sampling.SamplerSettings()
        self.advanced: Dict = {"mode": d.mode, "seed": d.seed, "grid_levels": d.grid_levels,
                               "translation_frame": d.translation_frame, "pivot": tuple(d.pivot),
                               "order": d.order, "rotation_weight": d.rotation_weight, "sweep_axis": d.sweep_axis}
        self.bridge = Bridge()
        self._busy = False
        self._running = False  # Run all in progress
        self._worker: Optional[threading.Thread] = None
        self._waiting: Optional[tuple] = None  # (index, phase) while the run waits for the operator
        self._run_ordinals: Dict[int, int] = {}
        self._run_total = 0
        self._run_pos: Optional[int] = None
        self._run_result: Optional[dict] = None
        self._log_entries: List[tuple] = []
        self._bindings: List[tuple] = []  # (widget, setter, key, params)
        self.dialogs: Dict[str, QtWidgets.QDialog] = {}
        self.active_box: Optional[QtWidgets.QMessageBox] = None
        self.notice_box: Optional[QtWidgets.QMessageBox] = None
        self._last_health: Optional[dict] = None

        self._size_window()
        self._build_ui()
        self.bridge.log.connect(self._append_log)
        self.bridge.records_changed.connect(self._on_records_changed)
        self.bridge.task_done.connect(self._on_task_done)
        self.bridge.waiting_operator.connect(self._on_waiting_operator)
        self.bridge.run_index.connect(self._on_run_index)
        self.retranslate()
        self._apply_preset(DEFAULT_PRESET)

        self.health_timer = QtCore.QTimer(self)
        self.health_timer.timeout.connect(self.refresh_health)
        self.health_timer.start(1000)
        self.preview_timer = QtCore.QTimer(self)
        self.preview_timer.timeout.connect(self.refresh_preview)
        self.preview_timer.start(200)
        self.refresh_health()
        self.refresh_preview()

    # ================================================================== layout
    def _size_window(self):
        scr = self.screen() if hasattr(self, "screen") and self.screen() is not None \
            else QtWidgets.QApplication.primaryScreen()
        avail = scr.availableGeometry() if scr is not None else QtCore.QRect(0, 0, 1280, 720)
        self.setMinimumSize(min(1024, avail.width()), min(640, avail.height()))
        w = min(avail.width(), max(self.minimumWidth(), min(1680, int(avail.width() * 0.94))))
        h = min(avail.height(), max(self.minimumHeight(), min(1050, int(avail.height() * 0.94))))
        self.resize(w, h)

    def _bind(self, widget, key: str, setter: str = "setText", **params):
        """Register a translated text; retranslate() re-applies every binding."""
        self._bindings.append((widget, setter, key, params))
        return widget

    def _label(self, key: Optional[str] = None, name: Optional[str] = None, wrap=False, **params):
        w = QtWidgets.QLabel()
        if name:
            w.setObjectName(name)
        w.setWordWrap(wrap)
        if key:
            self._bind(w, key, **params)
        return w

    def _button(self, key: Optional[str], kind: str = "secondary", tip: Optional[str] = None, **params):
        b = QtWidgets.QPushButton()
        b.setProperty("kind", kind)
        if key:
            self._bind(b, key, **params)
        if tip:
            self._bind(b, tip, "setToolTip")
        return b

    def _card(self, step: int, key: str):
        frame = QtWidgets.QFrame()
        frame.setObjectName("card")
        frame.setProperty("current", False)
        lay = QtWidgets.QVBoxLayout(frame)
        pad = theme.TOKENS["pad"]
        lay.setContentsMargins(pad, pad, pad, pad)
        lay.setSpacing(10)
        head = QtWidgets.QHBoxLayout()
        head.setSpacing(8)
        num = QtWidgets.QLabel(str(step))
        num.setObjectName("stepNumber")
        title = self._label(key, "cardTitle")
        head.addWidget(num)
        head.addWidget(title)
        head.addStretch(1)
        lay.addLayout(head)
        self.step_numbers[step] = num
        return frame, lay, head

    def _build_ui(self):
        self.step_numbers: Dict[int, QtWidgets.QLabel] = {}
        gap = theme.TOKENS["gap"]
        root = QtWidgets.QVBoxLayout(self)
        root.setContentsMargins(12, 12, 12, 12)
        root.setSpacing(10)
        root.addWidget(self._build_header())

        self.scroll = QtWidgets.QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        content = QtWidgets.QWidget()
        content.setObjectName("content")
        cl = QtWidgets.QVBoxLayout(content)
        cl.setContentsMargins(0, 0, 0, 0)
        cl.setSpacing(gap)
        cols = QtWidgets.QHBoxLayout()
        cols.setSpacing(gap)
        left = QtWidgets.QWidget()
        left.setFixedWidth(400)
        ll = QtWidgets.QVBoxLayout(left)
        ll.setContentsMargins(0, 0, 0, 0)
        ll.setSpacing(gap)
        right = QtWidgets.QVBoxLayout()
        right.setSpacing(gap)
        self.cards: Dict[int, QtWidgets.QFrame] = {}
        self.cards[1] = self._build_centre_card()
        self.cards[2] = self._build_range_card()
        self.cards[3] = self._build_check_card()
        self.cards[5] = self._build_result_card()
        ll.addWidget(self.cards[1])
        ll.addWidget(self.cards[2])
        ll.addStretch(1)
        right.addWidget(self.cards[3], 1)
        right.addWidget(self.cards[5], 0)
        cols.addWidget(left, 0)
        cols.addLayout(right, 1)
        cl.addLayout(cols, 1)
        cl.addWidget(self._build_log_panel())
        self.scroll.setWidget(content)
        root.addWidget(self.scroll, 1)
        root.addWidget(self._build_run_bar())

    # ------------------------------------------------------------------ header
    def _build_header(self):
        self.header = QtWidgets.QFrame()
        self.header.setObjectName("header")
        lay = QtWidgets.QVBoxLayout(self.header)
        lay.setContentsMargins(14, 8, 14, 8)
        lay.setSpacing(6)
        row1 = QtWidgets.QHBoxLayout()
        row1.setSpacing(8)
        self.app_title = self._label("ui.main.title", "appTitle")
        self.motion_badge = QtWidgets.QLabel()
        self.motion_badge.setObjectName("motionBadge")
        self.motion_badge.setAlignment(QtCore.Qt.AlignCenter)
        self.lang_combo = QtWidgets.QComboBox()
        self.lang_combo.addItem("", "en")
        self.lang_combo.addItem("", "zh_TW")
        self._bind(self.lang_combo, "ui.main.tip.language", "setToolTip")
        self.btn_detection_settings = self._button("ui.main.btn.detection", tip="ui.main.tip.detection")
        self.btn_control_settings = self._button("ui.main.btn.control", tip="ui.main.tip.control")
        self.btn_general_settings = self._button("ui.main.btn.general", tip="ui.main.tip.general")
        row1.addWidget(self.app_title)
        row1.addSpacing(8)
        row1.addWidget(self.motion_badge)
        row1.addStretch(1)
        row1.addWidget(self.lang_combo)
        for b in (self.btn_detection_settings, self.btn_control_settings, self.btn_general_settings):
            row1.addWidget(b)
        row2 = QtWidgets.QHBoxLayout()
        row2.setSpacing(8)
        self.chips: Dict[str, QtWidgets.QLabel] = {}
        for k in ("moveit", "joints", "marker", "profile"):
            c = QtWidgets.QLabel()
            c.setObjectName("chip")
            c.setProperty("pill", "neutral")
            c.setMinimumWidth(60)  # text may be clipped at the minimum window size; full text in the tooltip
            c.setSizePolicy(QtWidgets.QSizePolicy.Maximum, QtWidgets.QSizePolicy.Fixed)
            self.chips[k] = c
            row2.addWidget(c)
        row2.addStretch(1)
        lay.addLayout(row1)
        lay.addLayout(row2)
        self.lang_combo.currentIndexChanged.connect(
            lambda _i: self.set_language(self.lang_combo.currentData()))
        self.btn_detection_settings.clicked.connect(self.open_detection_settings)
        self.btn_control_settings.clicked.connect(self.open_control_settings)
        self.btn_general_settings.clicked.connect(self.open_general_settings)
        return self.header

    # ------------------------------------------------------------- card 1
    def _build_centre_card(self):
        frame, lay, _head = self._card(1, "ui.main.step.centre")
        self.preview_label = QtWidgets.QLabel()
        self.preview_label.setObjectName("cameraPanel")
        self.preview_label.setAlignment(QtCore.Qt.AlignCenter)
        self.preview_label.setWordWrap(True)
        self.preview_label.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Fixed)
        self.preview_label.setFixedHeight(170)
        self.preview_label.setMinimumWidth(200)
        self._preview_has_image = False
        lay.addWidget(self.preview_label)
        self.btn_centre = self._button("ui.main.btn.centre", "primary", "ui.main.tip.centre")
        lay.addWidget(self.btn_centre)
        self.centre_readout = self._label(None, "secondary", wrap=True)
        self.centre_readout.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        lay.addWidget(self.centre_readout)
        links = QtWidgets.QHBoxLayout()
        self.btn_detection_shortcut = self._button("ui.main.link.detection", "link")
        self.btn_load_poses_centre = self._button("ui.main.link.load_poses", "link", "ui.main.tip.load_poses")
        links.addWidget(self.btn_detection_shortcut)
        links.addStretch(1)
        links.addWidget(self.btn_load_poses_centre)
        lay.addLayout(links)
        self.btn_centre.clicked.connect(self.on_use_current_centre)
        self.btn_detection_shortcut.clicked.connect(self.open_detection_settings)
        self.btn_load_poses_centre.clicked.connect(self.on_load)
        return frame

    # ------------------------------------------------------------- card 2
    def _dspin(self, lo, hi, dec, step):
        w = QtWidgets.QDoubleSpinBox()
        w.setRange(lo, hi)
        w.setDecimals(dec)
        w.setSingleStep(step)
        w.setKeyboardTracking(False)
        w.setAlignment(QtCore.Qt.AlignRight)
        return w

    def _build_range_card(self):
        frame, lay, head = self._card(2, "ui.main.step.range")
        head.addWidget(self._label("ui.main.range.hint", "secondary"))
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        grid.addWidget(self._label("ui.main.range.axis", "secondary"), 0, 0)
        grid.addWidget(self._label("ui.main.range.min", "secondary"), 0, 1)
        grid.addWidget(self._label("ui.main.range.max", "secondary"), 0, 2)
        self.range_spins: Dict[str, tuple] = {}
        for r, ax in enumerate(AXES, start=1):
            if ax in TRANSLATION_AXES:
                smin, smax = self._dspin(-2000.0, 2000.0, 1, 5.0), self._dspin(-2000.0, 2000.0, 1, 5.0)
                lab = self._label("ui.main.range.axis_mm", axis=ax)
            else:
                smin, smax = self._dspin(-180.0, 180.0, 1, 1.0), self._dspin(-180.0, 180.0, 1, 1.0)
                lab = self._label("ui.main.range.axis_deg", axis=ax)
            self.range_spins[ax] = (smin, smax)
            grid.addWidget(lab, r, 0)
            grid.addWidget(smin, r, 1)
            grid.addWidget(smax, r, 2)
            smin.valueChanged.connect(self._on_range_edited)
            smax.valueChanged.connect(self._on_range_edited)
        r = len(AXES) + 1
        self.count_spin = QtWidgets.QSpinBox()
        self.count_spin.setRange(1, 2000)
        self.count_spin.setKeyboardTracking(False)
        self.count_spin.setAlignment(QtCore.Qt.AlignRight)
        self.count_spin.valueChanged.connect(self._on_range_edited)
        grid.addWidget(self._label("ui.main.range.count"), r, 0)
        grid.addWidget(self.count_spin, r, 1, 1, 2)
        grid.setColumnStretch(1, 1)
        grid.setColumnStretch(2, 1)
        lay.addLayout(grid)
        pre = QtWidgets.QHBoxLayout()
        pre.setSpacing(6)
        pre.addWidget(self._label("ui.main.range.presets", "secondary"))
        self.preset_buttons: Dict[str, QtWidgets.QPushButton] = {}
        self._preset_group = QtWidgets.QButtonGroup(self)
        self._preset_group.setExclusive(False)  # exclusivity handled by _sync_presets (allows "none")
        for name in PRESETS:
            t, tz, rdeg, n = PRESETS[name]
            b = self._button(f"ui.main.preset.{name}", "preset")
            self._bind(b, "ui.main.tip.preset", "setToolTip", mm=t, zmm=tz, deg=rdeg, n=n)
            b.setCheckable(True)
            b.clicked.connect(lambda _c=False, nm=name: self._apply_preset(nm))
            self.preset_buttons[name] = b
            pre.addWidget(b, 1)
        lay.addLayout(pre)
        self.advanced_summary = self._label(None, "secondary", wrap=True)
        lay.addWidget(self.advanced_summary)
        adv = QtWidgets.QHBoxLayout()
        adv.addStretch(1)
        self.btn_advanced_settings = self._button("ui.main.link.advanced", "link", "ui.main.tip.advanced")
        self.btn_advanced_settings.clicked.connect(self.open_control_settings)
        adv.addWidget(self.btn_advanced_settings)
        lay.addLayout(adv)
        return frame

    # ------------------------------------------------------------- card 3
    def _build_check_card(self):
        frame, lay, head = self._card(3, "ui.main.step.check")
        self.chk_details = QtWidgets.QCheckBox()
        self._bind(self.chk_details, "ui.main.chk.details")
        self._bind(self.chk_details, "ui.main.tip.details", "setToolTip")
        head.addWidget(self.chk_details)
        top = QtWidgets.QHBoxLayout()
        top.setSpacing(10)
        self.btn_check = self._button("ui.main.btn.check", "primary", "ui.main.tip.check")
        self.btn_recheck = self._button("ui.main.btn.recheck", "secondary", "ui.main.tip.recheck")
        self.check_summary = self._label(None, None, wrap=True)
        top.addWidget(self.btn_check)
        top.addWidget(self.check_summary, 1)
        top.addWidget(self.btn_recheck)
        lay.addLayout(top)
        self.table = QtWidgets.QTableWidget(0, 10)
        self.table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        hh = self.table.horizontalHeader()
        hh.setStretchLastSection(True)
        hh.setSectionResizeMode(QtWidgets.QHeaderView.Interactive)
        self.table.setMinimumHeight(230)
        self.table.setWordWrap(False)
        self.table.setTextElideMode(QtCore.Qt.ElideRight)
        lay.addWidget(self.table, 1)
        btns = QtWidgets.QHBoxLayout()
        btns.setSpacing(8)
        self.btn_plan = self._button("ui.main.btn.plan", tip="ui.main.tip.plan")
        self.btn_exec = self._button("ui.main.btn.exec")
        self.btn_return_centre = self._button("ui.main.btn.return_centre", tip="ui.main.tip.return_centre")
        self.btn_save_poses = self._button("ui.main.btn.save_poses", tip="ui.main.tip.save_poses")
        self.btn_load_poses = self._button("ui.main.btn.load_poses", tip="ui.main.tip.load_poses")
        for b in (self.btn_plan, self.btn_exec, self.btn_return_centre):
            btns.addWidget(b)
        btns.addStretch(1)
        btns.addWidget(self.btn_save_poses)
        btns.addWidget(self.btn_load_poses)
        lay.addLayout(btns)
        self.btn_check.clicked.connect(self.on_generate_and_check)
        self.btn_recheck.clicked.connect(self.on_check)
        self.chk_details.toggled.connect(self._apply_detail_columns)
        self.btn_plan.clicked.connect(self.on_plan)
        self.btn_exec.clicked.connect(self.on_execute)
        self.btn_return_centre.clicked.connect(self.on_return_centre)
        self.btn_save_poses.clicked.connect(self.on_save)
        self.btn_load_poses.clicked.connect(self.on_load)
        self.table.itemSelectionChanged.connect(self.on_selection)
        self._apply_detail_columns(False)
        return frame

    # ------------------------------------------------------------- card 5
    def _build_result_card(self):
        frame, lay, head = self._card(5, "ui.main.step.result")
        self.verdict_pill = QtWidgets.QLabel()
        self.verdict_pill.setProperty("pill", "neutral")
        self.verdict_pill.setSizePolicy(QtWidgets.QSizePolicy.Maximum, QtWidgets.QSizePolicy.Fixed)
        self.btn_samples_toggle = self._button(None, "link")
        self.btn_samples_toggle.setCheckable(True)
        head.addWidget(self.btn_samples_toggle)
        head.addWidget(self.verdict_pill)
        self.verdict_reason = self._label(None, "secondary", wrap=True)
        lay.addWidget(self.verdict_reason)
        nums = QtWidgets.QGridLayout()
        nums.setHorizontalSpacing(16)
        self.result_numbers: Dict[str, QtWidgets.QLabel] = {}
        for c, (k, key) in enumerate((("samples", "ui.main.num.samples"), ("rms", "ui.main.num.rms"),
                                      ("max", "ui.main.num.max"), ("rot_rms", "ui.main.num.rot_rms"))):
            n = QtWidgets.QLabel("–")
            n.setObjectName("bigNumber")
            self.result_numbers[k] = n
            nums.addWidget(n, 0, c)
            nums.addWidget(self._label(key, "bigNumberCaption", wrap=True), 1, c)
            nums.setColumnStretch(c, 1)
        lay.addLayout(nums)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.btn_compute = self._button(None, tip="ui.main.tip.compute")
        self.btn_save_result = self._button("ui.main.btn.save_result", tip="ui.main.tip.save_result")
        self.btn_load_samples = self._button("ui.main.btn.load_samples", tip="ui.main.tip.load_samples")
        for b in (self.btn_compute, self.btn_save_result, self.btn_load_samples):
            row.addWidget(b)
        row.addStretch(1)
        lay.addLayout(row)
        row = QtWidgets.QHBoxLayout()
        row.setSpacing(8)
        self.btn_capture = self._button("ui.main.btn.capture", tip="ui.main.tip.capture")
        self.btn_remove_sample = self._button("ui.main.btn.remove_sample", tip="ui.main.tip.remove_sample")
        self.chk_auto_compute = QtWidgets.QCheckBox()
        self._bind(self.chk_auto_compute, "ui.main.chk.auto_compute")
        self._bind(self.chk_auto_compute, "ui.main.tip.auto_compute", "setToolTip")
        self.chk_auto_compute.setChecked(True)
        row.addWidget(self.btn_capture)
        row.addWidget(self.btn_remove_sample)
        row.addStretch(1)
        row.addWidget(self.chk_auto_compute)
        lay.addLayout(row)
        self.samples_panel = QtWidgets.QWidget()
        sp = QtWidgets.QVBoxLayout(self.samples_panel)
        sp.setContentsMargins(0, 0, 0, 0)
        self.sample_table = QtWidgets.QTableWidget(0, 7)
        self.sample_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.sample_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.sample_table.verticalHeader().setVisible(False)
        self.sample_table.horizontalHeader().setStretchLastSection(True)
        self.sample_table.setMinimumHeight(180)
        self.result_detail = QtWidgets.QPlainTextEdit()
        self.result_detail.setReadOnly(True)
        self.result_detail.setMinimumHeight(120)
        sp.addWidget(self.sample_table)
        sp.addWidget(self.result_detail)
        self.samples_panel.setVisible(False)
        lay.addWidget(self.samples_panel)
        self.btn_compute.clicked.connect(self.on_compute)
        self.btn_save_result.clicked.connect(self.on_save_result)
        self.btn_load_samples.clicked.connect(self.on_load_samples)
        self.btn_capture.clicked.connect(self.on_capture)
        self.btn_remove_sample.clicked.connect(self.on_remove_sample)
        self.btn_samples_toggle.toggled.connect(self._on_samples_toggle)
        self.sample_table.itemSelectionChanged.connect(self._update_enabled)
        return frame

    # ------------------------------------------------------------- log
    def _build_log_panel(self):
        self.log_panel = QtWidgets.QFrame()
        self.log_panel.setObjectName("card")
        lay = QtWidgets.QVBoxLayout(self.log_panel)
        lay.setContentsMargins(12, 6, 12, 8)
        self.btn_log_toggle = self._button(None, "link")
        self.btn_log_toggle.setCheckable(True)
        hl = QtWidgets.QHBoxLayout()
        hl.addWidget(self.btn_log_toggle)
        hl.addStretch(1)
        lay.addLayout(hl)
        self.log_view = QtWidgets.QPlainTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.setMaximumBlockCount(LOG_LIMIT)
        self.log_view.setMinimumHeight(160)
        self.log_view.setVisible(False)
        lay.addWidget(self.log_view)
        self.btn_log_toggle.toggled.connect(self._on_log_toggle)
        return self.log_panel

    # ------------------------------------------------------------- run bar (step 4)
    def _build_run_bar(self):
        self.run_bar = QtWidgets.QFrame()
        self.run_bar.setObjectName("runBar")
        self.run_bar.setProperty("current", False)
        lay = QtWidgets.QVBoxLayout(self.run_bar)
        lay.setContentsMargins(14, 8, 14, 8)
        lay.setSpacing(6)
        row1 = QtWidgets.QHBoxLayout()
        row1.setSpacing(10)
        num = QtWidgets.QLabel("4")
        num.setObjectName("stepNumber")
        self.step_numbers[4] = num
        row1.addWidget(num)
        row1.addWidget(self._label("ui.main.step.run", "cardTitle"))
        self.run_label = QtWidgets.QLabel()
        self.run_label.setMinimumWidth(60)
        self.run_label.setSizePolicy(QtWidgets.QSizePolicy.Maximum, QtWidgets.QSizePolicy.Preferred)
        row1.addWidget(self.run_label)
        self.progress = QtWidgets.QProgressBar()
        self.progress.setRange(0, 1)
        self.progress.setValue(0)
        self.progress.setFormat("%v / %m")
        self.progress.setMinimumWidth(80)
        row1.addWidget(self.progress, 1)
        self.chk_step = QtWidgets.QCheckBox()
        self._bind(self.chk_step, "ui.main.chk.step")
        self._bind(self.chk_step, "ui.main.tip.step", "setToolTip")
        self.chk_before = QtWidgets.QCheckBox()
        self._bind(self.chk_before, "ui.main.chk.before")
        self._bind(self.chk_before, "ui.main.tip.before", "setToolTip")
        self.chk_before.setEnabled(False)
        row1.addWidget(self.chk_step)
        row1.addWidget(self.chk_before)
        self.chk_home = QtWidgets.QCheckBox()
        self._bind(self.chk_home, "ui.main.chk.home")
        self._bind(self.chk_home, "ui.main.tip.home", "setToolTip")
        self.chk_home.setChecked(True)
        row1.addWidget(self.chk_home)
        row2 = QtWidgets.QHBoxLayout()
        row2.setSpacing(8)
        self.run_prompt = QtWidgets.QLabel()
        self.run_prompt.setObjectName("runPrompt")
        self.run_prompt.setMinimumWidth(40)
        self.run_prompt.setSizePolicy(QtWidgets.QSizePolicy.Ignored, QtWidgets.QSizePolicy.Preferred)
        self.btn_op_go = self._button("ui.main.op.go", "primary", "ui.main.tip.op_go")
        self.btn_op_sample = self._button(None, "primary")
        self.btn_op_skip = self._button("ui.main.op.skip", tip="ui.main.tip.op_skip")
        self.btn_control_shortcut = self._button("ui.main.link.control", "link", "ui.main.tip.control")
        self.btn_run = self._button("ui.main.btn.run", "run")
        self.btn_stop = self._button("ui.main.btn.stop", "danger", "ui.main.tip.stop")
        self.btn_stop.setFocusPolicy(QtCore.Qt.StrongFocus)
        row2.addWidget(self.run_prompt, 1)
        row2.addWidget(self.btn_op_go)
        row2.addWidget(self.btn_op_sample)
        row2.addWidget(self.btn_op_skip)
        row2.addWidget(self.btn_control_shortcut)
        row2.addWidget(self.btn_run)
        row2.addWidget(self.btn_stop)
        lay.addLayout(row1)
        lay.addLayout(row2)
        for b in (self.btn_op_go, self.btn_op_sample, self.btn_op_skip):
            b.setVisible(False)
        self.chk_step.toggled.connect(lambda _c: self._update_enabled())
        self.btn_op_go.clicked.connect(lambda: self._operator("go"))
        self.btn_op_sample.clicked.connect(lambda: self._operator("sample" if self._sampling() else "continue"))
        self.btn_op_skip.clicked.connect(lambda: self._operator("skip"))
        self.btn_control_shortcut.clicked.connect(self.open_control_settings)
        self.btn_run.clicked.connect(self.on_run_all)
        self.btn_stop.clicked.connect(self.on_stop)
        return self.run_bar

    # ================================================================== i18n
    def set_language(self, lang: str):
        if lang not in i18n.LANGS:
            return
        i18n.set_language(lang)
        self.retranslate()
        for dlg in self.open_dialogs():
            try:
                dlg.retranslate()
            except RuntimeError:  # C++ object already deleted
                pass

    def open_dialogs(self) -> List[QtWidgets.QDialog]:
        """Every settings dialog of this window (tracked ones plus any other _SettingsDialog child)."""
        out = list(self.dialogs.values())
        try:
            from auto_handeye_calibration import gui_settings

            for d in self.findChildren(gui_settings._SettingsDialog):
                if d not in out:
                    out.append(d)
        except (ImportError, AttributeError):
            pass
        return out

    def retranslate(self):
        lang = i18n.get_language()
        self.setWindowTitle(tr("ui.main.window_title"))
        self.lang_combo.blockSignals(True)
        self.lang_combo.setItemText(0, tr("ui.common.lang_en"))
        self.lang_combo.setItemText(1, tr("ui.common.lang_zh"))
        self.lang_combo.setCurrentIndex(max(0, self.lang_combo.findData(lang)))
        self.lang_combo.blockSignals(False)
        for w, setter, key, params in self._bindings:
            getattr(w, setter)(tr(key, **params))
        hdr = [tr("ui.main.col.index"), tr("ui.main.col.status"), tr("ui.main.col.dx"), tr("ui.main.col.dy"),
               tr("ui.main.col.dz"), tr("ui.main.col.rx"), tr("ui.main.col.ry"), tr("ui.main.col.rz"),
               tr("ui.main.col.jump"), tr("ui.main.col.reason")]
        self.table.setHorizontalHeaderLabels(hdr)
        self.sample_table.setHorizontalHeaderLabels(
            [tr("ui.main.scol.index"), tr("ui.main.scol.pose"), tr("ui.main.scol.mm"), tr("ui.main.scol.deg"),
             tr("ui.main.scol.outlier"), tr("ui.main.scol.markers"), tr("ui.main.scol.reproj")])
        self.motion_badge.setText(tr("ui.main.motion.enabled" if self.backend.execute_motion
                                     else "ui.main.motion.disabled"))
        self.motion_badge.setToolTip(tr("ui.main.tip.motion_enabled" if self.backend.execute_motion
                                        else "ui.main.tip.motion_disabled"))
        _set_prop(self.motion_badge, "motion", "enabled" if self.backend.execute_motion else "disabled")
        self._on_log_toggle(self.btn_log_toggle.isChecked())
        self._on_samples_toggle(self.btn_samples_toggle.isChecked())
        self._render_log()
        self.refresh_all()
        self.refresh_health()
        self.refresh_preview(force=True)

    # ================================================================== logging
    def log(self, msg, task: Optional[str] = None):
        """Append to the log (any thread).  ``msg``: str, Msg / exception carrying a Msg, or (key, params)."""
        self.bridge.log.emit((time.strftime("%H:%M:%S"), task, msg))

    def _render_entry(self, entry) -> str:
        ts, task, msg = entry
        if isinstance(msg, tuple) and len(msg) == 2 and isinstance(msg[0], str) and isinstance(msg[1], dict):
            text = tr(msg[0], **msg[1])
        else:
            text = tr_msg(msg)
        if task:
            return tr("ui.main.log.line_task", time=ts, task=tr(f"ui.main.task.{task}"), text=text)
        return tr("ui.main.log.line", time=ts, text=text)

    def _append_log(self, entry):
        self._log_entries.append(entry)
        if len(self._log_entries) > LOG_LIMIT:
            del self._log_entries[: len(self._log_entries) - LOG_LIMIT]
        self.log_view.appendPlainText(self._render_entry(entry))
        self._on_log_toggle(self.btn_log_toggle.isChecked())  # keep the "(N)" count current

    def _render_log(self):
        self.log_view.setPlainText("\n".join(self._render_entry(e) for e in self._log_entries))
        self.log_view.moveCursor(QtGui.QTextCursor.End)

    def _on_log_toggle(self, on: bool):
        self.log_view.setVisible(on)
        self.btn_log_toggle.setText(tr("ui.main.log.hide" if on else "ui.main.log.show", n=len(self._log_entries)))

    def _on_samples_toggle(self, on: bool):
        self.samples_panel.setVisible(on)
        self.btn_samples_toggle.setText(tr("ui.main.samples.hide" if on else "ui.main.samples.show"))

    # ================================================================== dialogs
    def confirm(self, title: str, text: str) -> bool:
        box = QtWidgets.QMessageBox(QtWidgets.QMessageBox.Question, title, text,
                                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, self)
        box.button(QtWidgets.QMessageBox.Yes).setText(tr("ui.common.yes"))
        box.button(QtWidgets.QMessageBox.No).setText(tr("ui.common.no"))
        box.setDefaultButton(QtWidgets.QMessageBox.No)
        self.active_box = box
        try:
            ans = box.exec_()
        finally:
            self.active_box = None
        return ans == QtWidgets.QMessageBox.Yes

    def notice(self, text: str, level: str = "warning"):
        """Non-modal message (never blocks STOP); also logged by the caller."""
        if self.notice_box is not None:
            try:
                self.notice_box.close()
            except RuntimeError:
                pass
        icon = {"warning": QtWidgets.QMessageBox.Warning, "error": QtWidgets.QMessageBox.Critical}.get(
            level, QtWidgets.QMessageBox.Information)
        box = QtWidgets.QMessageBox(icon, tr(f"ui.common.{level}"), text,
                                    QtWidgets.QMessageBox.Ok, self)
        box.button(QtWidgets.QMessageBox.Ok).setText(tr("ui.common.ok"))
        box.setModal(False)
        box.setWindowModality(QtCore.Qt.NonModal)
        box.setAttribute(QtCore.Qt.WA_DeleteOnClose)
        box.show()
        self.notice_box = box

    def _open_dialog(self, name: str, cls_name: str):
        dlg = self.dialogs.get(name)
        if dlg is not None:
            try:
                dlg.show()
                dlg.raise_()
                dlg.activateWindow()
                return dlg
            except RuntimeError:
                self.dialogs.pop(name, None)
        try:
            from auto_handeye_calibration import gui_settings
            cls = getattr(gui_settings, cls_name)
        except (ImportError, AttributeError) as exc:
            self.log(("ui.main.log.settings_unavailable", {"error": str(exc)}))
            self.notice(tr("ui.main.log.settings_unavailable", error=str(exc)), "info")
            return None
        dlg = cls(self)
        dlg.setModal(False)
        dlg.setWindowModality(QtCore.Qt.NonModal)
        dlg.destroyed.connect(lambda _o=None, n=name: self.dialogs.pop(n, None))
        self.dialogs[name] = dlg
        dlg.show()
        return dlg

    def open_detection_settings(self):
        return self._open_dialog("detection", "DetectionSettingsDialog")

    def open_control_settings(self):
        return self._open_dialog("control", "ControlSettingsDialog")

    def open_general_settings(self):
        return self._open_dialog("general", "GeneralSettingsDialog")

    # ================================================================== state helpers
    def _sampling(self) -> bool:
        return self.backend.sample_mode != "none"

    def has_work(self) -> bool:
        b = self.backend
        return bool(b.records) or bool(b.hand_samples) or b.hand_result is not None or b.centre is not None

    def _thresholds(self) -> Thresholds:
        P = self.backend.P
        return Thresholds(float(P["quality_good_mm"]), float(P["quality_good_deg"]),
                          float(P["quality_marginal_mm"]), float(P["quality_marginal_deg"]))

    def _checked_count(self) -> int:
        return sum(1 for r in self.backend.snapshot() if r.ik_ok)

    def current_step(self) -> int:
        b = self.backend
        if b.centre is None:
            return 1
        recs = b.snapshot()
        if not recs:
            return 2
        if not any(r.ik_ok for r in recs):
            return 3
        if self._running:
            return 4
        if b.hand_samples or b.hand_result is not None or (
                self._run_result is not None and b.sample_mode == "easy_handeye2"):
            return 5
        return 4

    def selected_index(self) -> Optional[int]:
        rows = self.table.selectionModel().selectedRows()
        return rows[0].row() if rows else None

    def row_statuses(self) -> List[str]:
        return [self.table.item(i, COL_STATUS).text() for i in range(self.table.rowCount())]

    def set_advanced(self, adv: dict):
        for k, v in adv.items():
            if k in self.advanced:
                self.advanced[k] = tuple(float(x) for x in v) if k == "pivot" else v
        self.refresh_advanced_summary()

    def settings(self) -> sampling.SamplerSettings:
        kw = {}
        for ax, (smin, smax) in self.range_spins.items():
            k = 1000.0 if ax in TRANSLATION_AXES else 1.0
            kw[ax] = (smin.value() / k, smax.value() / k)
        a = self.advanced
        return sampling.SamplerSettings(
            count=self.count_spin.value(), mode=str(a["mode"]), seed=int(a["seed"]),
            grid_levels=int(a["grid_levels"]), translation_frame=str(a["translation_frame"]),
            pivot=tuple(float(x) for x in a["pivot"]), order=bool(a["order"]),
            rotation_weight=float(a["rotation_weight"]), sweep_axis=str(a.get("sweep_axis", "travel")), **kw)

    def apply_settings(self, st: sampling.SamplerSettings):
        """Show the settings of a loaded pose set in the range card and the advanced values."""
        for ax, (smin, smax) in self.range_spins.items():
            k = 1000.0 if ax in TRANSLATION_AXES else 1.0
            lo, hi = getattr(st, ax)
            for w, v in ((smin, lo * k), (smax, hi * k)):
                w.blockSignals(True)
                w.setValue(v)
                w.blockSignals(False)
        self.count_spin.blockSignals(True)
        self.count_spin.setValue(st.count)
        self.count_spin.blockSignals(False)
        self.set_advanced({"mode": st.mode, "seed": st.seed, "grid_levels": st.grid_levels,
                           "translation_frame": st.translation_frame, "pivot": st.pivot, "order": st.order,
                           "rotation_weight": st.rotation_weight, "sweep_axis": st.sweep_axis})
        self._sync_presets()

    # ------------------------------------------------------------- presets
    def _preset_values(self, name):
        t, tz, rdeg, n = PRESETS[name]
        vals = {"x": t, "y": t, "z": tz, "rx": rdeg, "ry": rdeg, "rz": rdeg}
        return vals, n

    def _apply_preset(self, name: str):
        vals, n = self._preset_values(name)
        for ax, (smin, smax) in self.range_spins.items():
            for w, v in ((smin, -vals[ax]), (smax, vals[ax])):
                w.blockSignals(True)
                w.setValue(v)
                w.blockSignals(False)
        self.count_spin.blockSignals(True)
        self.count_spin.setValue(n)
        self.count_spin.blockSignals(False)
        self._sync_presets()
        self.refresh_advanced_summary()

    def _sync_presets(self):
        match = None
        for name in PRESETS:
            vals, n = self._preset_values(name)
            if self.count_spin.value() == n and all(
                    abs(self.range_spins[ax][0].value() + vals[ax]) < 1e-6
                    and abs(self.range_spins[ax][1].value() - vals[ax]) < 1e-6 for ax in AXES):
                match = name
        for name, b in self.preset_buttons.items():
            b.blockSignals(True)
            b.setChecked(name == match)
            b.blockSignals(False)

    def _on_range_edited(self, *_a):
        self._sync_presets()
        self.refresh_advanced_summary()

    def refresh_advanced_summary(self):
        a = self.advanced
        b = self.backend
        if a["mode"] == "grid":
            try:
                n = sampling.grid_pose_count(self.settings())
            except Exception:  # noqa: BLE001
                n = 0
            mode = tr("ui.main.adv.mode_grid", levels=int(a["grid_levels"]), n=n)
        elif a["mode"] == "halton":
            mode = tr("ui.main.adv.mode_halton")
        else:
            mode = tr("ui.main.adv.mode_random", seed=int(a["seed"]))
        frame = tr("ui.main.adv.frame_tool", frame=b.tool_frame) if a["translation_frame"] == "tool" \
            else tr("ui.main.adv.frame_base", frame=b.base_frame)
        px, py, pz = (float(x) * 1000.0 for x in a["pivot"])
        sweep = str(a.get("sweep_axis", "travel"))
        if a["order"] and sweep != "travel":
            order = tr("ui.main.adv.order_sweep", axis=tr(f"ui.settings.c.adv_sweep_axis.{sweep.replace('-', 'neg_')}"))
        else:
            order = tr("ui.main.adv.order_on" if a["order"] else "ui.main.adv.order_off")
        text = tr("ui.main.adv.summary", mode=mode, frame=frame, px=px, py=py, pz=pz, order=order)
        ov = b.override_summary()  # user joint ranges / weights are never silently in force
        if ov:
            text += "  •  " + tr_msg(ov)
        self.advanced_summary.setText(text)
        self.count_spin.setEnabled(a["mode"] != "grid")

    # ================================================================== refresh
    def refresh_all(self):
        self.show_centre()
        self.refresh_advanced_summary()
        self.refresh_table()
        self.refresh_samples()
        self._update_run_label()

    def _on_records_changed(self):
        self.refresh_table()
        self.refresh_samples()

    def show_centre(self):
        b = self.backend
        pose = b.centre
        if pose is None:
            self.centre_readout.setText(tr("ui.main.centre.none"))
            self.centre_readout.setToolTip("")
            return
        p, q = pose.position, pose.quaternion
        r, pt, y = sampling.matrix_to_rpy_deg(pose.matrix()[:3, :3])
        self.centre_readout.setText(tr("ui.main.centre.readout", x=p[0] * 1000, y=p[1] * 1000, z=p[2] * 1000,
                                       r=r, p=pt, yaw=y))
        joints = tr("ui.main.centre.joints_unknown") if b.centre_joints is None else ", ".join(
            f"{n} {math.degrees(v):.1f}°" for n, v in b.centre_joints.items())
        self.centre_readout.setToolTip(tr("ui.main.centre.tip", base=b.base_frame, tool=b.tool_frame,
                                          qx=q[0], qy=q[1], qz=q[2], qw=q[3], joints=joints))

    def refresh_table(self):
        recs = self.backend.snapshot()
        sel = self.selected_index()
        self.table.blockSignals(True)
        self.table.setRowCount(len(recs))
        for i, rec in enumerate(recs):
            o = rec.sample.offset
            jump = "" if rec.max_jump_deg is None else tr("ui.main.table.jump", deg=rec.max_jump_deg)
            # a passed check's reason only repeats the max joint change column
            reason = "" if not rec.reason or (rec.ik_ok and i18n.key_of(rec.reason) == "m.max_joint_change") \
                else tr_msg(rec.reason)
            vals = [tr("ui.main.table.centre_row", i=i) if rec.sample.is_centre else str(i),
                    tr(f"status.{rec.status}"),
                    f"{o[0] * 1000:.1f}", f"{o[1] * 1000:.1f}", f"{o[2] * 1000:.1f}",
                    f"{wrap_deg(o[3]):.1f}", f"{wrap_deg(o[4]):.1f}", f"{wrap_deg(o[5]):.1f}", jump, reason]
            bg, fg = theme.pill_colors(theme.STATUS_PILL.get(rec.status, "neutral"))
            for c, v in enumerate(vals):
                item = self.table.item(i, c)
                if item is None:
                    item = QtWidgets.QTableWidgetItem()
                    self.table.setItem(i, c, item)
                item.setText(v)
                if c == COL_STATUS:
                    item.setBackground(QtGui.QColor(bg))
                    item.setForeground(QtGui.QColor(fg))
                    item.setTextAlignment(QtCore.Qt.AlignCenter)
                elif c == COL_REASON:
                    item.setToolTip(v)
                elif c != COL_INDEX:
                    item.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
        for c in range(self.table.columnCount() - 1):
            if not self.table.isColumnHidden(c):
                self.table.resizeColumnToContents(c)
        if sel is not None and sel < len(recs):
            self.table.selectRow(sel)
        self.table.blockSignals(False)
        self._refresh_check_summary(recs)
        self._update_enabled()

    def _apply_detail_columns(self, on: bool):
        for c in DETAIL_COLS:
            self.table.setColumnHidden(c, not on)
        if on:
            for c in DETAIL_COLS:
                self.table.resizeColumnToContents(c)

    def _reason_label(self, msg) -> str:
        key = i18n.key_of(msg)
        if key in ("m.joint_jump", "m.out_of_limits", "m.ik_timeout", "m.check_stopped"):
            return tr(f"ui.main.reason.{key[2:]}")
        return tr_msg(msg)

    def _refresh_check_summary(self, recs):
        if not recs:
            self.check_summary.setText(tr("ui.main.check.none"))
            return
        ok = sum(1 for r in recs if r.ik_ok)
        bad = sum(1 for r in recs if r.status == ri.UNREACHABLE)
        unchecked = sum(1 for r in recs if r.status == ri.UNCHECKED)
        if unchecked == len(recs):
            text = tr("ui.main.check.unchecked", n=len(recs))
        elif unchecked:
            text = tr("ui.main.check.partial", ok=ok, bad=bad, n=unchecked)
        else:
            text = tr("ui.main.check.summary", ok=ok, bad=bad)
        counts: Dict[str, list] = {}
        for r in recs:
            if r.status == ri.UNREACHABLE and r.reason:
                lab = self._reason_label(r.reason)
                counts.setdefault(lab, [0])[0] += 1
        if counts:
            top = sorted(counts.items(), key=lambda kv: -kv[1][0])[:3]
            text += "\n" + tr("ui.main.check.reasons", list="; ".join(
                tr("ui.main.check.reason_n", text=t, n=c[0]) for t, c in top))
        self.check_summary.setText(text)

    def refresh_samples(self):
        b = self.backend
        with b.lock:
            samples = list(b.hand_samples)
            res = b.hand_result
        self.sample_table.setRowCount(len(samples))
        bad_bg, bad_fg = theme.pill_colors("bad")
        for i, smp in enumerate(samples):
            r = res.residuals[i] if res is not None and i < len(res.residuals) else None
            vals = [str(i), str(smp.info.get("pose_index", "")),
                    "" if r is None else f"{r.translation_mm:.2f}", "" if r is None else f"{r.rotation_deg:.3f}",
                    "" if r is None else (tr("ui.main.samples.outlier") if r.outlier else ""),
                    str(smp.info.get("marker_count", "")),
                    "" if "reprojection_rms_px" not in smp.info else f"{smp.info['reprojection_rms_px']:.2f}"]
            for c, v in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(v)
                if r is not None and r.outlier:
                    it.setBackground(QtGui.QColor(bad_bg))
                    it.setForeground(QtGui.QColor(bad_fg))
                self.sample_table.setItem(i, c, it)
        self.sample_table.resizeColumnsToContents()
        nums = self.result_numbers
        nums["samples"].setText(str(len(samples)))
        if res is not None:
            v, why = report_verdict(res, self._thresholds())
            self.verdict_pill.setText(tr(f"r.verdict.{v}"))
            _set_prop(self.verdict_pill, "pill", VERDICT_PILL[v])
            self.verdict_reason.setText("; ".join(why))
            nums["rms"].setText(f"{res.rms_mm:.2f}")
            nums["max"].setText(f"{res.max_mm:.2f}")
            nums["rot_rms"].setText(f"{res.rms_deg:.3f}")
            self.result_detail.setPlainText("\n".join(report_lines(res, self._thresholds())))
        else:
            self.verdict_pill.setText(tr("ui.main.verdict.none"))
            _set_prop(self.verdict_pill, "pill", "neutral")
            if b.sample_mode == "easy_handeye2":
                self.verdict_reason.setText(tr("ui.main.result.eh_mode"))
            elif samples:
                self.verdict_reason.setText(tr("ui.main.result.not_computed", n=len(samples)))
            else:
                self.verdict_reason.setText(tr("ui.main.result.empty"))
            for k in ("rms", "max", "rot_rms"):
                nums[k].setText("–")
            self.result_detail.setPlainText(self.verdict_reason.text())
        self.btn_compute.setText(tr("ui.main.btn.compute", method=str(b.P.get("solver_method", "park")))
                                 if b.sample_mode != "easy_handeye2" else tr("ui.main.btn.compute_eh"))
        self._update_enabled()

    def refresh_health(self):
        b = self.backend
        try:
            h = b.health()
        except Exception:  # noqa: BLE001 - never let the timer die
            h = {"moveit": False, "js_age": None, "js_ok": False, "marker_age": None, "marker_ok": False,
                 "detector": None}
        self._last_health = h
        c = self.chips
        self._chip(c["moveit"], "ok" if h["moveit"] else "bad",
                   tr("ui.main.chip.moveit_ok" if h["moveit"] else "ui.main.chip.moveit_bad"),
                   tr("ui.main.tip.chip_moveit", group=b.group))
        age = h.get("js_age")
        if age is None:
            self._chip(c["joints"], "bad", tr("ui.main.chip.joints_none"), tr("ui.main.tip.chip_joints"))
        elif h.get("js_ok"):
            self._chip(c["joints"], "ok", tr("ui.main.chip.joints_ok", age=age), tr("ui.main.tip.chip_joints"))
        else:
            self._chip(c["joints"], "warn", tr("ui.main.chip.joints_stale", age=age), tr("ui.main.tip.chip_joints"))
        cam, marker = b.P.get("tracking_base_frame", ""), b.P.get("tracking_marker_frame", "")
        mtip = tr("ui.main.tip.chip_marker", cam=cam or "?", marker=marker or "?")
        mage = h.get("marker_age")
        det = h.get("detector") or {}
        if not cam or not marker:
            self._chip(c["marker"], "neutral", tr("ui.main.chip.marker_unset"), mtip)
        elif mage is None:
            self._chip(c["marker"], "bad", tr("ui.main.chip.marker_none"), mtip)
        else:
            kind = "ok" if h.get("marker_ok") else "warn"
            key = "ui.main.chip.marker_ok" if h.get("marker_ok") else "ui.main.chip.marker_stale"
            text = tr(key, age=mage)
            if "markers" in det:
                try:
                    text += tr("ui.main.chip.marker_det", n=int(float(det["markers"])),
                               rms=float(det.get("reprojection_rms_px", "nan")))
                except (TypeError, ValueError):
                    pass
            self._chip(c["marker"], kind, text, mtip)
        name = self.profile_name or tr("ui.common.none")
        self._chip(c["profile"], "primary" if self.profile_name else "neutral",
                   tr("ui.main.chip.profile", name=name), tr("ui.main.tip.chip_profile", name=name))

    @staticmethod
    def _chip(label: QtWidgets.QLabel, kind: str, text: str, tip: str):
        label.setText(text)
        label.setToolTip(text + "\n" + tip)
        _set_prop(label, "pill", kind)

    def refresh_preview(self, force: bool = False):
        img = None
        try:
            img = self.backend.preview_image()
        except Exception:  # noqa: BLE001
            img = None
        lab = self.preview_label
        qimg = numpy_to_qimage(img) if img is not None else None
        if qimg is None or qimg.isNull():
            if self._preview_has_image or force or not lab.text():
                lab.clear()
                topic = self.backend.P.get("preview_image_topic", "")
                lab.setText(tr("ui.main.preview.none") + "\n" + (
                    tr("ui.main.preview.waiting", topic=topic) if topic else tr("ui.main.preview.unset")))
                self._preview_has_image = False
            return
        pm = QtGui.QPixmap.fromImage(qimg).scaled(lab.width(), lab.height(), QtCore.Qt.KeepAspectRatio,
                                                   QtCore.Qt.SmoothTransformation)
        lab.setPixmap(pm)
        self._preview_has_image = True

    def _update_run_label(self):
        if self._running and self._run_pos is not None:
            k = self._run_ordinals.get(self._run_pos, 0)
            self.progress.setRange(0, max(1, self._run_total))
            self.progress.setValue(k)
            self.run_label.setText(tr("ui.main.run.pose", i=self._run_pos, k=k, n=self._run_total))
        elif self._running:
            self.run_label.setText(tr("ui.main.run.starting"))
        elif self._run_result is not None:
            self.run_label.setText(self._run_summary_text(self._run_result))
        else:
            n = self._checked_count()
            self.progress.setRange(0, max(1, n))
            self.progress.setValue(0)
            self.run_label.setText(tr("ui.main.run.ready", n=n) if n else tr("ui.main.run.none"))
        self.run_label.setToolTip(self.run_label.text())
        self._update_prompt()

    def _run_summary_text(self, s: dict) -> str:
        key = "ui.main.run.summary_stopped" if s.get("stopped") else "ui.main.run.summary"
        return tr(key, done=s.get("done", 0), failed=s.get("failed", 0), skipped=s.get("skipped", 0),
                  sample_failed=s.get("sample_failed", 0))

    def _update_prompt(self):
        w = self._waiting
        if w is None:
            self.run_prompt.setText("")
            self.run_prompt.setToolTip("")
        else:
            i, phase = w
            key = "ui.main.run.wait_before" if phase == "before" else (
                "ui.main.run.wait_after" if self._sampling() else "ui.main.run.wait_after_nosample")
            self.run_prompt.setText(tr(key, i=i))
            self.run_prompt.setToolTip(self.run_prompt.text())
        self.btn_op_sample.setText(tr("ui.main.op.sample" if self._sampling() else "ui.main.op.continue"))
        self.btn_op_sample.setToolTip(tr("ui.main.tip.op_sample"))

    def _update_enabled(self):
        if not hasattr(self, "run_bar"):
            return
        b = self.backend
        busy = self._busy
        recs = b.snapshot()
        has_centre = b.centre is not None
        n_ok = sum(1 for r in recs if r.ik_ok)
        ex = b.execute_motion
        mode = b.sample_mode
        with b.lock:
            n_samples = len(b.hand_samples)
            has_result = b.hand_result is not None
        self.cards[1].setEnabled(True)
        self.cards[2].setEnabled(has_centre)
        self.cards[3].setEnabled(has_centre)
        # deviation from the literal contract: in builtin mode the card stays usable so that samples can be
        # captured manually / loaded from a file before any exist
        self.cards[5].setEnabled(bool(n_samples) or has_result or mode in ("builtin", "easy_handeye2"))
        self.btn_centre.setEnabled(not busy)
        self.btn_load_poses_centre.setEnabled(not busy)
        for w in list(self.preset_buttons.values()) + [self.count_spin] + [s for p in self.range_spins.values()
                                                                             for s in p]:
            w.setEnabled(not busy)
        self.count_spin.setEnabled(not busy and self.advanced["mode"] != "grid")
        self.btn_check.setEnabled(not busy and has_centre)
        self.btn_recheck.setEnabled(not busy and bool(recs))
        self.btn_save_poses.setEnabled(not busy and bool(recs))
        self.btn_load_poses.setEnabled(not busy)
        self.btn_plan.setEnabled(not busy and n_ok > 0)
        self.btn_exec.setEnabled(ex and not busy and n_ok > 0)
        self.btn_exec.setToolTip(tr("ui.main.tip.exec") if ex else tr("ui.main.tip.motion_disabled_short"))
        self.btn_return_centre.setEnabled(not busy and b.centre_joints is not None)
        builtin = mode == "builtin"
        cal = mode in ("builtin", "easy_handeye2")
        self.btn_compute.setEnabled(not busy and cal and (n_samples > 0 or mode == "easy_handeye2"))
        self.btn_save_result.setEnabled(not busy and cal and (n_samples > 0 or mode == "easy_handeye2"))
        self.btn_load_samples.setEnabled(not busy and builtin)
        self.btn_capture.setEnabled(not busy and builtin)
        self.btn_remove_sample.setEnabled(not busy and builtin and bool(self.sample_table.selectionModel()
                                                                        .selectedRows()))
        self.chk_auto_compute.setEnabled(cal and not self._running)
        self.chk_step.setEnabled(not self._running)
        self.chk_before.setEnabled(not self._running and self.chk_step.isChecked())
        self.chk_home.setEnabled(not self._running)
        self.btn_run.setEnabled(ex and not busy and n_ok > 0)
        self.btn_run.setToolTip(tr("ui.main.tip.run") if ex and n_ok else (
            tr("ui.main.tip.motion_disabled_short") if not ex else tr("ui.main.tip.run_need_check")))
        self.step_numbers[4].setEnabled(ex and n_ok > 0)
        self.btn_stop.setEnabled(True)  # never disabled
        w = self._waiting
        self.btn_op_go.setVisible(w is not None and w[1] == "before")
        self.btn_op_sample.setVisible(w is not None and w[1] == "after")
        self.btn_op_skip.setVisible(w is not None)
        step = self.current_step()
        for k, card in self.cards.items():
            _set_prop(card, "current", k == step)
        _set_prop(self.run_bar, "current", step == 4)

    # ================================================================== worker
    def _run_task(self, name: str, fn: Callable[[], object]) -> bool:
        if self._busy:
            self.log(("ui.main.log.busy", {}))
            self.notice(tr("ui.main.log.busy"), "info")
            return False
        self._busy = True
        # cleared here, at the operator's request on the Qt thread (never in the worker): a STOP pressed
        # after the request always counts
        self.backend.reset_stop()
        self._update_enabled()

        def work():
            try:
                result = fn()
            except Exception as exc:  # noqa: BLE001  (ExecutionRefused included)
                if not isinstance(exc, (ri.ExecutionRefused, RuntimeError, ValueError)):
                    traceback.print_exc()
                result = exc
            self.bridge.records_changed.emit()
            self.bridge.task_done.emit(name, result)

        self._worker = threading.Thread(target=work, daemon=True, name=f"task-{name}")
        self._worker.start()
        return True

    def _on_task_done(self, name: str, result):
        self._busy = False
        if name == T_RUN:
            self._running = False
            self._run_pos = None
        self._waiting = None
        if isinstance(result, Exception):
            self.log(("ui.main.log.error", {"text": result.args[0] if result.args else str(result)}), name)
            if name in (T_RUN, T_CENTRE, T_EXEC_CENTRE, T_CHECK, T_RECHECK, T_EXEC):
                self.notice(tr("ui.main.notice.task_failed", task=tr(f"ui.main.task.{name}"), text=tr_msg(result)))
            self.refresh_all()
            return
        if name == T_PLAN_CENTRE:
            ok, why = result
            self.log(("ui.main.log.ok" if ok else "ui.main.log.failed", {"text": why}), name)
            self.refresh_all()
            if ok and self.backend.stopping():
                self.log(("ui.main.log.failed", {"text": i18n.Msg("m.stopped")}), name)
            elif ok and self.backend.execute_motion:
                text = tr("ui.main.confirm.centre_text", why=tr_msg(why), vel=self.backend.velocity_scaling)
                if self.confirm(tr("ui.main.confirm.centre_title"), text):
                    self._run_task(T_EXEC_CENTRE, self._task_exec_centre)
            elif ok:
                self.log(("ui.main.log.preview_only", {}), name)
            return
        if name == T_RUN and isinstance(result, dict):
            self._run_result = dict(result)
            self.log(("ui.main.run.summary_stopped" if result.get("stopped") else "ui.main.run.summary",
                      {k: result.get(k, 0) for k in ("done", "failed", "skipped", "sample_failed")}), name)
            if "calibration" in result:
                self.log(result["calibration"], T_COMPUTE)
            if "home" in result:
                ok, why = result["home"]
                self.log(("ui.main.log.home_ok", {}) if ok else ("ui.main.log.home_failed", {"text": why}), T_EXEC_CENTRE)
                if not ok and not self.backend.stopping():
                    self.notice(tr("ui.main.log.home_failed", text=tr_msg(why)))
            self.refresh_all()
            if result.get("home_ask") and not self.backend.stopping():
                self.on_return_centre()
            return
        if isinstance(result, tuple) and len(result) == 2 and isinstance(result[0], str) \
                and isinstance(result[1], dict):
            self.log(result, name)  # (i18n key, params) from a GUI task
        elif isinstance(result, tuple) and len(result) == 2:
            ok, why = result
            self.log(("ui.main.log.ok" if ok else "ui.main.log.failed", {"text": why}), name)
        elif result is not None:
            self.log(result, name)
        self.refresh_all()

    # ================================================================== actions
    def on_use_current_centre(self):
        def fn():
            self.backend.capture_centre()
            if self.backend.centre_warning is not None:  # parked outside a user joint range
                return self.backend.centre_warning
            return ("ui.main.log.centre_ok", {})

        self._run_task(T_CENTRE, fn)

    def _validated_settings(self) -> Optional[sampling.SamplerSettings]:
        for ax, (smin, smax) in self.range_spins.items():
            if smin.value() > smax.value():
                self.log(("ui.main.log.bad_range", {"axis": ax}))
                self.notice(tr("ui.main.log.bad_range", axis=ax))
                return None
        st = self.settings()
        try:
            st.validate()
        except ValueError as exc:
            self.log(("ui.main.log.bad_settings", {"error": str(exc)}))
            self.notice(tr("ui.main.log.bad_settings", error=str(exc)))
            return None
        return st

    def on_generate_and_check(self):
        """Generate the poses from the range card, then check them (one worker task)."""
        b = self.backend
        if b.centre is None:
            self.log(("ui.main.log.need_centre", {}))
            return
        st = self._validated_settings()
        if st is None:
            return
        centre = b.centre

        def fn():  # ordering is O(n^2): keep it off the Qt thread
            c = b.generate_reachable(centre, st, progress=lambda i, r: self.bridge.records_changed.emit())
            self.bridge.records_changed.emit()
            key = "stopped" if c["stopped"] else "found" if c["ok"] >= c["wanted"] else "short"
            return (f"ui.main.log.gen_{key}", {"ok": c["ok"], "wanted": c["wanted"], "dropped": c["dropped"],
                                               "reason": tr_msg(c["reason"]) if c["reason"] else "-"})

        self._run_result = None
        self._run_task(T_CHECK, fn)

    def _check(self, b):
        c = b.check_reachability(progress=lambda i, r: self.bridge.records_changed.emit())
        key = "ui.main.log.checked_stopped" if c.get("stopped") else "ui.main.log.checked"
        return (key, {"ok": c.get(ri.REACHABLE, 0), "bad": c.get(ri.UNREACHABLE, 0)})

    def on_generate(self):  # kept for scripts: same as Generate and check
        self.on_generate_and_check()

    def on_check(self):
        """Check the current poses again (e.g. a loaded pose set) without regenerating them."""
        b = self.backend
        self._run_result = None
        self._run_task(T_RECHECK, lambda: self._check(b))

    def on_selection(self):
        self.backend.select(self.selected_index())

    def _need_selection(self) -> Optional[int]:
        i = self.selected_index()
        if i is None:
            self.log(("ui.main.log.need_selection", {}))
            self.notice(tr("ui.main.log.need_selection"), "info")
        return i

    def on_plan(self):
        i = self._need_selection()
        if i is None:
            return
        b = self.backend

        def fn():
            return b.plan(i)

        self._run_task(T_PLAN, fn)

    def on_execute(self):
        i = self._need_selection()
        if i is None:
            return
        b = self.backend

        def fn():
            return b.execute(i)

        self._run_task(T_EXEC, fn)

    def on_run_all(self):
        b = self.backend
        recs = b.snapshot()
        idx = [i for i, r in enumerate(recs) if r.ik_ok]
        if not idx:
            self.log(("ui.main.log.no_checked", {}))
            self.notice(tr("ui.main.log.no_checked"), "info")
            return
        if self._busy:
            self.log(("ui.main.log.busy", {}))
            return
        step = self.chk_step.isChecked()
        before = step and self.chk_before.isChecked()
        auto_cal = self.chk_auto_compute.isEnabled() and self.chk_auto_compute.isChecked()
        mode = tr("ui.main.runmode.auto") if not step else tr(
            "ui.main.runmode.step_before" if before else "ui.main.runmode.step")
        text = tr("ui.main.confirm.run_text", n=len(idx), vel=b.velocity_scaling, acc=b.acceleration_scaling,
                  mode=mode, sample=tr(f"ui.main.sample_mode.{b.sample_mode}"))
        home = self.chk_home.isChecked()
        if home:
            text += "\n" + tr("ui.main.confirm.run_home_ask" if before else "ui.main.confirm.run_home")
        if not self.confirm(tr("ui.main.confirm.run_title"), text):
            self.log(("ui.main.log.run_cancelled", {}), T_RUN)
            return
        self._run_ordinals = {i: k + 1 for k, i in enumerate(idx)}
        self._run_total = len(idx)
        self._run_pos = None
        self._run_result = None

        def fn():
            summary = b.run_all(
                step_confirm=step,
                confirm_before_move=before,
                progress=lambda i, r: (self.bridge.run_index.emit(i), self.bridge.records_changed.emit()),
                waiting=lambda i, phase: self.bridge.waiting_operator.emit(i, phase),
            )
            if auto_cal and not summary.get("stopped"):
                if b.sample_mode == "builtin":
                    summary["calibration"] = self._compute_and_keep(b, str(b.P.get("solver_method", "park")))[1]
                else:
                    summary["calibration"] = b.compute_calibration()[1]
            # Only after a run that ended normally: after a Stop or a failed move the arm stays where it is.
            if home and not summary.get("stopped") and not b.stopping():
                if before:
                    summary["home_ask"] = True  # preview + confirmation dialog, like every other move
                else:
                    summary["home"] = b.return_to_centre()
            return summary

        if self._run_task(T_RUN, fn):
            self._running = True
            self.progress.setRange(0, self._run_total)
            self.progress.setValue(0)
            self._update_run_label()
            self._update_enabled()

    def _on_run_index(self, i: int):
        if self._running:
            self._run_pos = i
            self._update_run_label()

    def _on_waiting_operator(self, index: int, phase: str):
        if not self._running:
            return
        self.table.blockSignals(True)
        self.table.selectRow(index)
        self.table.blockSignals(False)
        self._run_pos = index
        self._waiting = (index, phase)
        self._update_run_label()
        self._update_enabled()

    def _operator(self, decision: str):
        self._waiting = None
        self._update_run_label()
        self._update_enabled()
        self.backend.operator_respond(decision)

    def on_return_centre(self):
        b = self.backend

        def fn():
            return b.plan_centre()

        self._run_task(T_PLAN_CENTRE, fn)

    def _task_exec_centre(self):
        return self.backend.execute_centre()

    def on_stop(self):
        self.backend.stop()
        self._waiting = None
        self._update_run_label()
        self._update_enabled()
        self.log(("ui.main.log.stop", {}), "stop")

    # ------------------------------------------------------------- result
    def _compute_and_keep(self, b, method: str):
        """Compute; with ``result_file`` set also save.  A poor result never replaces the kept file, and the
        file it does replace is kept once as *_previous."""
        ok, why = b.compute_builtin(method)
        if not ok or not self.result_file:
            return ok, why
        root, ext = os.path.splitext(self.result_file)
        poor = report_verdict(b.hand_result, self._thresholds())[0] == "poor"
        path = root + "_poor" + ext if poor else self.result_file
        os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
        if not poor and os.path.exists(path):
            os.replace(path, root + "_previous" + ext)
        saved, msg = b.save_builtin(path)
        self.log(("ui.main.log.autosaved_poor" if poor else "ui.main.log.autosaved", {"path": path}) if saved
                 else ("ui.main.log.failed", {"text": msg}), T_SAVE_RESULT)
        return ok, why

    def on_compute(self):
        b = self.backend
        if b.sample_mode == "builtin":
            method = str(b.P.get("solver_method", "park"))
            self._run_task(T_COMPUTE, lambda: self._compute_and_keep(b, method))
        else:
            self._run_task(T_COMPUTE, b.compute_calibration)

    def on_save_result(self):
        b = self.backend
        if b.sample_mode == "builtin":
            path, _ = QtWidgets.QFileDialog.getSaveFileName(self, tr("ui.main.file.save_result"),
                                                            self.result_file or "handeye_calibration.yaml",
                                                            "YAML (*.yaml *.yml)")
            if path:
                self.save_result_to(path)
        else:
            self._run_task(T_SAVE_RESULT, b.save_calibration)

    def save_result_to(self, path: str):
        b = self.backend
        self._run_task(T_SAVE_RESULT, lambda: b.save_builtin(path))

    def on_load_samples(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, tr("ui.main.file.load_samples"), "",
                                                        "YAML (*.yaml *.yml)")
        if path:
            self.load_samples_from(path)

    def load_samples_from(self, path: str):
        b = self.backend
        self._run_task(T_LOAD_SAMPLES, lambda: b.load_builtin(path))

    def on_capture(self):
        b = self.backend
        i = self.selected_index()

        def fn():
            return b.capture_sample(i)

        self._run_task(T_CAPTURE, fn)

    def on_remove_sample(self):
        if self._busy:
            return
        rows = sorted({i.row() for i in self.sample_table.selectionModel().selectedRows()}, reverse=True)
        for r in rows:
            self.backend.remove_sample(r)
            self.log(("ui.main.log.removed_sample", {"i": r}))
        self.refresh_samples()
        self._update_enabled()

    # ------------------------------------------------------------- pose sets
    def on_save(self):
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, tr("ui.main.file.save_poses"), "handeye_poses.yaml",
                                                        "YAML (*.yaml *.yml)")
        if path:
            self.save_to(path)

    def save_to(self, path: str):
        b = self.backend
        recs = b.snapshot()
        st = b.settings or self.settings()  # the settings that produced the poses, not the current fields
        try:
            sampling.save_pose_set(path, sampling.PoseSet(
                b.centre, st, [r.sample for r in recs], b.base_frame, b.tool_frame, b.centre_joints))
        except Exception as exc:  # noqa: BLE001
            self.log(("ui.main.log.save_failed", {"path": path, "error": str(exc)}), "poses")
            self.notice(tr("ui.main.log.save_failed", path=path, error=str(exc)))
            return False
        key = "ui.main.log.saved_poses" if b.centre_joints else "ui.main.log.saved_poses_nojoints"
        self.log((key, {"n": len(recs), "path": path}), "poses")
        return True

    def on_load(self):
        path, _ = QtWidgets.QFileDialog.getOpenFileName(self, tr("ui.main.file.load_poses"), "",
                                                        "YAML (*.yaml *.yml)")
        if path:
            self.load_from(path)

    def load_from(self, path: str) -> bool:
        if self._busy:
            self.log(("ui.main.log.busy", {}))
            return False
        b = self.backend
        try:
            ps = sampling.load_pose_set(path)
        except Exception as exc:  # noqa: BLE001
            self.log(("ui.main.log.load_failed", {"path": path, "error": str(exc)}), "poses")
            self.notice(tr("ui.main.log.load_failed", path=path, error=str(exc)))
            return False
        if (ps.base_frame and ps.base_frame != b.base_frame) or (ps.tool_frame and ps.tool_frame != b.tool_frame):
            params = {"fb": ps.base_frame, "ft": ps.tool_frame, "cb": b.base_frame, "ct": b.tool_frame}
            self.log(("ui.main.log.frames_mismatch", params), "poses")
            self.notice(tr("ui.main.log.frames_mismatch", **params))
            return False
        self.apply_settings(ps.settings)
        b.set_samples(ps.centre, ps.samples, ps.settings, ps.centre_joints)
        self._run_result = None
        key = "ui.main.log.loaded_poses" if ps.centre_joints else "ui.main.log.loaded_poses_nojoints"
        self.log((key, {"n": len(ps.samples), "path": path}), "poses")
        self.refresh_all()
        return True

    # ================================================================== settings
    def apply_params(self, params: dict) -> bool:
        """Apply settings from a dialog.  Runtime keys are applied live; any other changed key rebuilds
        the ROS backend (poses and samples are cleared).  Returns True if the backend was rebuilt."""
        b = self.backend
        params = {k: v for k, v in params.items() if k != "execute_motion"}
        live = {}
        rebuild = {}
        for k, v in params.items():
            if k in RUNTIME_KEYS or k in LIVE_KEYS:
                live[k] = v
            elif k in b.P and b.P[k] != v:
                rebuild[k] = v
            elif k not in b.P:
                rebuild[k] = v
        if rebuild:
            if self._busy:
                raise RuntimeError(tr("ui.main.log.busy"))
            merged = dict(live)
            merged.update(rebuild)
            self.rebuild_backend(merged)
            return True
        b = self.backend
        if "velocity_scaling" in live or "acceleration_scaling" in live:
            b.set_scaling(float(live.get("velocity_scaling", b.velocity_scaling)),
                          float(live.get("acceleration_scaling", b.acceleration_scaling)))
            b.P["velocity_scaling"], b.P["acceleration_scaling"] = b.velocity_scaling, b.acceleration_scaling
        if "settle_time" in live:
            b.settle_time = float(live["settle_time"])
            b.P["settle_time"] = b.settle_time
        if "sample_mode" in live and live["sample_mode"] != b.sample_mode:
            if self._running:
                raise RuntimeError(tr("ui.main.log.busy"))
            b.set_sample_mode(str(live["sample_mode"]))
            b.P["sample_mode"] = b.sample_mode
        for k in LIVE_KEYS:
            if k in live:
                b.P[k] = live[k]
        changed = sorted(live)
        if changed:
            self.log(("ui.main.log.applied", {"keys": ", ".join(changed)}), "settings")
        lang = live.get("language")
        if lang in i18n.LANGS and lang != i18n.get_language():
            self.set_language(lang)
        else:
            self.refresh_all()
        return False

    def rebuild_backend(self, params: dict):
        """Recreate the ROS backend with new settings (poses and samples are cleared)."""
        if self._busy:
            raise RuntimeError(tr("ui.main.log.busy"))
        from rclpy.parameter import Parameter

        old = self.backend
        merged = {k: v for k, v in old.P.items() if k != "execute_motion"}
        # live runtime values (changed without a rebuild) survive a rebuild unless overridden
        merged.update({"velocity_scaling": old.velocity_scaling, "acceleration_scaling": old.acceleration_scaling,
                       "settle_time": old.settle_time, "sample_mode": old.sample_mode})
        merged.update({k: v for k, v in params.items() if k != "execute_motion"})
        merged["execute_motion"] = old.execute_motion  # launch-only, never changed here
        overrides = []
        for k, v in merged.items():
            default = ri.DEFAULT_PARAMS.get(k)
            if isinstance(default, float) and isinstance(v, int) and not isinstance(v, bool):
                v = float(v)
            if isinstance(default, list) and not v:
                v = [""]
            overrides.append(Parameter(k, value=v))
        name = old.get_name()
        old.shutdown()
        try:
            old.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        nb = ri.SamplerBackend(node_name=name, parameter_overrides=overrides)
        nb.start_spinning()
        self.backend = nb
        self._run_result = None
        self._waiting = None
        lang = nb.P.get("language")
        if lang in i18n.LANGS and lang != i18n.get_language():
            self.set_language(lang)
        else:
            self.retranslate()
        self.log(("ui.main.log.rebuilt", {}), "settings")

    def closeEvent(self, event):  # noqa: N802
        try:
            self.backend.stop()
        finally:
            for dlg in list(self.dialogs.values()):
                try:
                    dlg.close()
                except RuntimeError:
                    pass
        super().closeEvent(event)


SamplerWindow = MainWindow


def _pop_option(argv: List[str], name: str) -> Optional[str]:
    """Remove ``--name VALUE`` / ``--name=VALUE`` from argv and return VALUE."""
    val = None
    out = []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == name and i + 1 < len(argv):
            val = argv[i + 1]
            i += 2
            continue
        if a.startswith(name + "="):
            val = a.split("=", 1)[1]
            i += 1
            continue
        out.append(a)
        i += 1
    argv[:] = out
    return val


def main(args=None):
    import signal

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import remove_ros_args

    argv = list(args if args is not None else sys.argv)
    # rclpy's default SIGTERM handler only shuts the ROS context down: Qt keeps running and "stop" can no
    # longer be published.  Without it SIGTERM simply ends the process until on_signal is installed below.
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    install_text()
    qt_argv = remove_ros_args(argv)
    profile_name = _pop_option(qt_argv, "--profile-name") or ""
    sampling_json = _pop_option(qt_argv, "--sampling")
    result_file = _pop_option(qt_argv, "--result-file") or ""
    backend = ri.SamplerBackend()
    i18n.set_language(i18n.default_language(str(backend.P.get("language", ""))))
    backend.start_spinning()
    app = QtWidgets.QApplication(qt_argv)
    app.setStyleSheet(theme.stylesheet())
    win = MainWindow(backend, profile_name=profile_name)
    win.result_file = result_file
    if sampling_json:  # the profile's control.sampling section
        win.set_advanced(json.loads(sampling_json))
    win.show()

    def on_signal(*_):  # software stop, then leave; latched: nothing moves afterwards
        win.backend.request_shutdown()
        app.quit()

    timer = QtCore.QTimer()  # lets Python run on_signal; repeats quit() in case it came before exec_()
    timer.timeout.connect(lambda: app.quit() if ri.SamplerBackend.process_shutdown else None)
    timer.start(100)
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    rc = app.exec_()
    win.backend.shutdown()  # waits until a running motion is confirmed halted
    if rclpy.ok():
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
