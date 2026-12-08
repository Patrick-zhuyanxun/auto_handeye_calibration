# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""The three settings dialogs of the GUI: detection, control and general (kept separate on purpose).

Each dialog edits a subset of the ``SamplerBackend`` parameters (``ros_interface.DEFAULT_PARAMS``)
and talks to the main window only through its public API (``backend``, ``apply_params``,
``set_advanced``, ``has_work``, ``confirm``, ``set_language``, ``log``, ``advanced``,
``profile_name``, ``profile_target``, ``_busy``).  ``execute_motion`` is never editable here.

Test seams (no modal dialog needed): ``apply()``, ``discover()``, ``generate_board(path)``,
``load_profile(path)``, ``save_profile(path)``, ``reload()``; the status line is ``status``.
"""
from __future__ import annotations

import contextlib
import io
import math
import os
import re
import weakref
from typing import Dict, List, Optional, Tuple

from PyQt5 import QtCore, QtGui, QtWidgets

from auto_handeye_calibration import fiducial as fd
from auto_handeye_calibration import profile as prof_mod
from auto_handeye_calibration import ros_interface as ri
from auto_handeye_calibration import sampling
from auto_handeye_calibration.i18n import LANGS, get_language, tr, tr_msg

# applied live by the main window; every other key rebuilds the backend (clears poses / samples)
RUNTIME_KEYS = ("velocity_scaling", "acceleration_scaling", "settle_time", "sample_mode")
# parameters the backend fills in itself when tf_source=builtin: shown / compared / saved as ""
DERIVED = {
    "preview_image_topic": f"/{ri.DETECTOR_NODE}/debug_image",
    "detector_status_topic": f"/{ri.DETECTOR_NODE}/status",
}
def _solver_methods():
    """Methods offered in the GUI: only those reliable with the running OpenCV (handeye_solver)."""
    from auto_handeye_calibration.handeye_solver import available_methods

    return tuple(available_methods())


SOLVER_METHODS = _solver_methods()
SETUPS = ("eye_on_base", "eye_in_hand")

# Which target fields apply to which target type (others are disabled).
TARGET_APPLIES = {
    "target_marker_id": ("aruco", "apriltag"),
    "target_rows": ("grid", "charuco"),
    "target_cols": ("grid", "charuco"),
    "target_separation": ("grid",),
    "target_square_size": ("charuco",),
    "target_first_id": ("grid", "charuco"),
    # the two-pose (mirror) ambiguity test applies to every planar target, boards included
    "target_min_ambiguity_ratio": ("aruco", "apriltag", "grid", "charuco"),
    "target_ambiguity_min_px": ("aruco", "apriltag", "grid", "charuco"),
    "target_min_charuco_corners": ("charuco",),
}

_OPEN = weakref.WeakSet()  # open settings dialogs (profile load refreshes all of them)


def aruco_dictionaries() -> List[str]:
    """cv2.aruco DICT_* names of this OpenCV build, one name per dictionary (``36h11`` spelling preferred)."""
    names = [n for n in dir(fd.cv2.aruco) if n.startswith("DICT_")]
    by_upper: Dict[str, str] = {}
    for n in names:
        u = n.upper()
        if u not in by_upper or re.search(r"\d+h\d+", n):
            by_upper[u] = n

    def sort_key(n):
        return [int(p) if p.isdigit() else p for p in re.split(r"(\d+)", n.upper())]

    aruco = sorted((n for n in by_upper.values() if "APRILTAG" not in n), key=sort_key)
    april = sorted((n for n in by_upper.values() if "APRILTAG" in n), key=sort_key)
    return aruco + april


def _same(a, b) -> bool:
    if isinstance(a, float) or isinstance(b, float):
        try:
            return math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-9)
        except (TypeError, ValueError):
            return False
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(_same(x, y) for x, y in zip(a, b))
    return a == b


class _WheelGuard(QtCore.QObject):
    """Ignore mouse-wheel on unfocused spin boxes / combos so scrolling the dialog never edits values."""

    def eventFilter(self, obj, ev):  # noqa: N802 (Qt API)
        if ev.type() == QtCore.QEvent.Wheel and not obj.hasFocus():
            ev.ignore()
            return True
        return False


# Field spec: (key, kind, options).  Kinds: bool, float, int, choice, combo (editable, discoverable), list.
#   float/int: lo, hi, dec, step, scale (UI value = param * scale), unit (i18n key)
#   choice: items (values), text (i18n prefix; None -> value itself)
#   combo: disc (discover() keys), ph (placeholder i18n key)
DETECTION_GROUPS: List[Tuple[str, Optional[str], List[Tuple[str, str, dict]]]] = [
    ("source", None, [
        ("tf_source", "choice", dict(items=ri.TF_SOURCES)),
        ("tracking_base_frame", "combo", dict(disc=("frames",))),
        ("tracking_marker_frame", "combo", dict(disc=("frames",))),
    ]),
    ("camera", "ui.settings.hint.camera", [
        ("image_topic", "combo", dict(disc=("image_topics",))),
        ("camera_info_topic", "combo", dict(disc=("camera_info_topics",))),
        ("preview_image_topic", "combo", dict(disc=("image_topics",), ph="ui.settings.ph.preview")),
        ("detector_max_rate", "float", dict(lo=0.1, hi=60.0, dec=1, step=1.0, unit="ui.settings.u.hz")),
    ]),
    ("target", "ui.settings.hint.target", [
        ("target_type", "choice", dict(items=fd.TYPES)),
        ("target_dictionary", "choice", dict(items=(), text=None)),
        ("target_marker_id", "int", dict(lo=0, hi=99999)),
        ("target_marker_size", "float", dict(lo=1.0, hi=2000.0, dec=2, step=1.0, scale=1000.0, unit="ui.common.mm")),
        ("target_rows", "int", dict(lo=1, hi=100)),
        ("target_cols", "int", dict(lo=1, hi=100)),
        ("target_separation", "float", dict(lo=0.0, hi=500.0, dec=2, step=1.0, scale=1000.0, unit="ui.common.mm")),
        ("target_square_size", "float", dict(lo=1.0, hi=2000.0, dec=2, step=1.0, scale=1000.0, unit="ui.common.mm")),
        ("target_first_id", "int", dict(lo=0, hi=99999)),
    ]),
    ("acceptance", None, [
        ("target_min_markers", "int", dict(lo=1, hi=10000)),
        ("target_max_reprojection_px", "float", dict(lo=0.01, hi=50.0, dec=2, step=0.1, unit="ui.settings.u.px")),
        ("target_min_ambiguity_ratio", "float", dict(lo=1.0, hi=100.0, dec=2, step=0.1)),
        ("target_ambiguity_min_px", "float", dict(lo=0.0, hi=50.0, dec=2, step=0.1, unit="ui.settings.u.px")),
        ("target_min_charuco_corners", "int", dict(lo=4, hi=10000)),
    ]),
    ("gate", "ui.settings.hint.gate", [
        ("tf_max_age", "float", dict(lo=0.01, hi=60.0, dec=2, step=0.1, unit="ui.common.seconds")),
        ("stable_window", "float", dict(lo=0.0, hi=60.0, dec=2, step=0.1, unit="ui.common.seconds")),
        ("stable_translation_mm", "float", dict(lo=0.0, hi=100.0, dec=3, step=0.1, unit="ui.common.mm")),
        ("stable_rotation_deg", "float", dict(lo=0.0, hi=45.0, dec=3, step=0.05, unit="ui.common.deg")),
        ("detector_status_topic", "combo", dict(disc=("diagnostic_topics",), ph="ui.settings.ph.optional")),
        ("detector_min_markers", "int", dict(lo=0, hi=10000)),
        ("detector_max_rms_px", "float", dict(lo=0.01, hi=50.0, dec=2, step=0.1, unit="ui.settings.u.px")),
    ]),
]

CONTROL_GROUPS = [
    ("moveit", None, [
        ("move_group_name", "combo", dict(disc=("groups",))),
        ("joint_names", "list", dict(ph="ui.settings.ph.auto_joints")),
        ("base_frame", "combo", dict(disc=("frames",))),
        ("tool_frame", "combo", dict(disc=("frames",))),
        ("joint_states_topic", "combo", dict(disc=("joint_state_topics",))),
        ("ik_service", "combo", dict(disc=("ik_services",))),
        ("move_group_action", "combo", dict(disc=("move_group_actions",))),
        ("execute_action", "combo", dict(disc=("execute_actions",))),
        ("execution_event_topic", "combo", dict(disc=("string_topics",))),
    ]),
    ("speed", None, [
        ("velocity_scaling", "float", dict(lo=0.01, hi=1.0, dec=2, step=0.01, unit="ui.settings.u.fraction")),
        ("acceleration_scaling", "float", dict(lo=0.01, hi=1.0, dec=2, step=0.01, unit="ui.settings.u.fraction")),
        ("settle_time", "float", dict(lo=0.0, hi=30.0, dec=2, step=0.05, unit="ui.common.seconds")),
        ("joint_jump_threshold_deg", "float", dict(lo=1.0, hi=360.0, dec=1, step=5.0, unit="ui.common.deg")),
        ("plan_max_age", "float", dict(lo=1.0, hi=3600.0, dec=0, step=10.0, unit="ui.common.seconds")),
        ("joint_state_max_age", "float", dict(lo=0.05, hi=10.0, dec=2, step=0.1, unit="ui.common.seconds")),
    ]),
    ("joints", "ui.settings.hint.joints", [
        ("joint_limits_override", "list", dict(ph="ui.settings.ph.joint_limits")),
        ("joint_weights", "list", dict(ph="ui.settings.ph.joint_weights")),
        ("ik_extra_seeds", "int", dict(lo=0, hi=12)),
    ]),
    ("capture", "ui.settings.hint.capture", [
        ("sample_mode", "choice", dict(items=ri.SAMPLE_MODES)),
        ("trigger_service", "combo", dict(disc=("trigger_services",))),
        ("handeye_namespace", "combo", dict(disc=())),
        ("robot_base_frame", "combo", dict(disc=("frames",), ph="ui.settings.ph.robot_base")),
        ("robot_effector_frame", "combo", dict(disc=("frames",), ph="ui.settings.ph.robot_effector")),
    ]),
]

GENERAL_GROUPS = [
    ("solver", None, [
        ("setup", "choice", dict(items=SETUPS)),
        ("solver_method", "choice", dict(items=SOLVER_METHODS)),
    ]),
    ("quality", "ui.settings.hint.quality", [
        ("quality_good_mm", "float", dict(lo=0.01, hi=100.0, dec=2, step=0.1, unit="ui.common.mm")),
        ("quality_good_deg", "float", dict(lo=0.01, hi=45.0, dec=2, step=0.05, unit="ui.common.deg")),
        ("quality_marginal_mm", "float", dict(lo=0.01, hi=100.0, dec=2, step=0.1, unit="ui.common.mm")),
        ("quality_marginal_deg", "float", dict(lo=0.01, hi=45.0, dec=2, step=0.05, unit="ui.common.deg")),
    ]),
    ("interface", None, [
        ("language", "choice", dict(items=LANGS, text="lang")),
    ]),
]


def _suffix(unit_key: str) -> str:
    u = tr(unit_key)
    return u if u.startswith("°") else " " + u


def _dim_placeholder(le: QtWidgets.QLineEdit):
    """Placeholder in the palette's disabled-text colour (the app stylesheet sets one text colour for all)."""
    pal = le.palette()
    pal.setColor(QtGui.QPalette.PlaceholderText, pal.color(QtGui.QPalette.Disabled, QtGui.QPalette.Text))
    le.setPalette(pal)


def _repolish(w):
    w.style().unpolish(w)
    w.style().polish(w)


class _SettingsDialog(QtWidgets.QDialog):
    TITLE = ""
    INTRO = ""
    GROUPS: list = []

    def __init__(self, window, kind: str):
        super().__init__(window)
        self.win = window
        self.setObjectName(f"{kind}Settings")
        self.setModal(False)
        self._guard = _WheelGuard(self)
        self.fields: Dict[str, QtWidgets.QWidget] = {}
        self._spec: Dict[str, Tuple[str, dict]] = {}
        self._labels: Dict[str, QtWidgets.QLabel] = {}
        self._groups: Dict[str, QtWidgets.QGroupBox] = {}
        self._hints: Dict[str, QtWidgets.QLabel] = {}
        self._status: Optional[Tuple[str, dict, str]] = None
        self._initial: Dict = {}

        outer = QtWidgets.QVBoxLayout(self)
        self.intro = QtWidgets.QLabel()
        self.intro.setObjectName("secondary")
        self.intro.setWordWrap(True)
        outer.addWidget(self.intro)
        self.scroll = QtWidgets.QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        content = QtWidgets.QWidget()
        content.setObjectName("content")
        self.content_layout = QtWidgets.QVBoxLayout(content)
        self.content_layout.setSpacing(8)
        self._build_top()
        for gkey, hint, specs in self.GROUPS:
            self._add_group(gkey, hint, specs)
        self._build_extra()
        self.content_layout.addStretch(1)
        self.scroll.setWidget(content)
        outer.addWidget(self.scroll, 1)

        self.status = QtWidgets.QLabel()
        self.status.setWordWrap(True)
        self.status.setVisible(False)
        outer.addWidget(self.status)
        bar = QtWidgets.QHBoxLayout()
        self._build_buttons(bar)
        bar.addStretch(1)
        self.btn_apply = QtWidgets.QPushButton()
        self.btn_apply.setProperty("kind", "primary")
        self.btn_apply.setDefault(True)
        self.btn_close = QtWidgets.QPushButton()
        bar.addWidget(self.btn_apply)
        bar.addWidget(self.btn_close)
        outer.addLayout(bar)
        self.btn_apply.clicked.connect(self.apply)
        self.btn_close.clicked.connect(self.close)

        self._size_to_screen()
        self.reload()
        self.retranslate()
        _OPEN.add(self)

    # ------------------------------------------------------------------ construction
    def _build_top(self):
        pass

    def _build_extra(self):
        pass

    def _build_buttons(self, bar: QtWidgets.QHBoxLayout):
        pass

    def _size_to_screen(self):
        scr = None
        try:
            scr = self.win.screen() if self.win is not None and hasattr(self.win, "screen") else None
        except Exception:  # noqa: BLE001
            scr = None
        scr = scr or QtWidgets.QApplication.primaryScreen()
        ag = scr.availableGeometry() if scr is not None else QtCore.QRect(0, 0, 1280, 720)
        w = min(820, int(ag.width() * 0.92))
        h = min(920, int(ag.height() * 0.92))
        self.setMinimumSize(min(520, w), min(360, h))
        self.resize(w, h)

    def _new_group(self, gkey: str, hint: Optional[str]) -> QtWidgets.QFormLayout:
        box = QtWidgets.QGroupBox()
        self._groups[gkey] = box
        form = QtWidgets.QFormLayout(box)
        form.setFieldGrowthPolicy(QtWidgets.QFormLayout.AllNonFixedFieldsGrow)
        form.setLabelAlignment(QtCore.Qt.AlignLeft | QtCore.Qt.AlignVCenter)
        if hint:
            lab = QtWidgets.QLabel()
            lab.setObjectName("secondary")
            lab.setWordWrap(True)
            lab.setProperty("i18n", hint)
            self._hints[gkey] = lab
            form.addRow(lab)
        self.content_layout.addWidget(box)
        return form

    def _add_group(self, gkey, hint, specs):
        form = self._new_group(gkey, hint)
        for key, kind, opt in specs:
            self._add_field(form, key, kind, opt)
        return form

    def _guarded(self, w):
        w.setFocusPolicy(QtCore.Qt.StrongFocus)
        w.installEventFilter(self._guard)
        return w

    def _make_editor(self, kind: str, opt: dict) -> QtWidgets.QWidget:
        if kind == "bool":
            return QtWidgets.QCheckBox()
        if kind == "float":
            w = QtWidgets.QDoubleSpinBox()
            w.setDecimals(opt.get("dec", 2))
            w.setRange(opt.get("lo", 0.0), opt.get("hi", 1e6))
            w.setSingleStep(opt.get("step", 0.1))
            w.setKeyboardTracking(False)
            return self._guarded(w)
        if kind == "int":
            w = QtWidgets.QSpinBox()
            w.setRange(opt.get("lo", 0), opt.get("hi", 1_000_000))
            w.setKeyboardTracking(False)
            return self._guarded(w)
        if kind == "choice":
            w = QtWidgets.QComboBox()
            for v in opt.get("items", ()):
                w.addItem(v, v)
            return self._guarded(w)
        if kind == "combo":
            w = QtWidgets.QComboBox()
            w.setEditable(True)
            w.setInsertPolicy(QtWidgets.QComboBox.NoInsert)
            return self._guarded(w)
        if kind == "list":
            return QtWidgets.QLineEdit()
        raise ValueError(kind)

    def _add_field(self, form: QtWidgets.QFormLayout, key: str, kind: str, opt: dict, label_key: str = ""):
        w = self._make_editor(kind, opt)
        w.setObjectName(key)
        lab = QtWidgets.QLabel()
        lab.setWordWrap(True)
        lab.setBuddy(w)
        self.fields[key] = w
        self._spec[key] = (kind, opt)
        self._labels[key] = lab
        form.addRow(lab, w)
        return w

    # ------------------------------------------------------------------ values
    def _params(self) -> Dict:
        """Current backend parameters, live-applied values taken from the backend attributes."""
        b = self.win.backend
        P = dict(b.P)
        for k in RUNTIME_KEYS:
            if hasattr(b, k):
                P[k] = getattr(b, k)
        for k, derived in DERIVED.items():
            if P.get(k) == derived:
                P[k] = ""
        P["language"] = get_language()
        return P

    def _set_value(self, key: str, v):
        kind, opt = self._spec[key]
        w = self.fields[key]
        if kind == "bool":
            w.setChecked(bool(v))
        elif kind in ("float", "int"):
            x = float(v) * opt.get("scale", 1.0)
            w.setValue(x if kind == "float" else int(round(x)))
        elif kind == "choice":
            i = w.findData(v)
            if i < 0 and v not in (None, ""):
                w.addItem(str(v), v)
                i = w.findData(v)
            w.setCurrentIndex(max(0, i))
        elif kind == "combo":
            w.setEditText("" if v is None else str(v))
        elif kind == "list":
            w.setText(", ".join(str(x) for x in (v or []) if x))

    def _get_value(self, key: str):
        kind, opt = self._spec[key]
        w = self.fields[key]
        if kind == "bool":
            return bool(w.isChecked())
        if kind == "float":
            return float(w.value()) / opt.get("scale", 1.0)
        if kind == "int":
            return int(round(w.value() / opt.get("scale", 1.0)))
        if kind == "choice":
            return w.currentData()
        if kind == "combo":
            t = w.currentText().strip()
            return "" if DERIVED.get(key) == t else t
        if kind == "list":
            return [x.strip() for x in w.text().split(",") if x.strip()] or [""]
        raise ValueError(kind)

    def values(self) -> Dict:
        """Dialog values, typed like ``ros_interface.DEFAULT_PARAMS`` (metres, seconds, degrees)."""
        return {k: self._get_value(k) for k in self.fields}

    def changed(self) -> Dict:
        cur = self.values()
        return {k: v for k, v in cur.items() if not _same(v, self._initial.get(k))}

    def reload(self):
        """Refill the editors from the (possibly rebuilt) backend; forget unapplied edits."""
        P = self._params()
        self._before_reload()
        for k in self.fields:
            if k in P:
                self._set_value(k, P[k])
        self._after_reload()
        self._initial = self.values()
        self._update_enabled()

    def _before_reload(self):
        pass

    def _after_reload(self):
        pass

    def _update_enabled(self):
        pass

    def _enable(self, key: str, on: bool):
        self.fields[key].setEnabled(on)
        self._labels[key].setEnabled(on)

    # ------------------------------------------------------------------ status line
    def set_status(self, key: str, kind: str = "neutral", **params):
        self._status = (key, params, kind)
        self._show_status()

    def _show_status(self):
        if not self._status:
            self.status.setVisible(False)
            return
        key, params, kind = self._status
        self.status.setText(tr(key, **params))
        self.status.setProperty("pill", kind)
        _repolish(self.status)
        self.status.setVisible(True)

    def status_text(self) -> str:
        return "" if self.status.isHidden() else self.status.text()

    # ------------------------------------------------------------------ apply
    def validate(self, vals: Dict) -> Optional[str]:
        """Return an i18n status key (+ params via self._err_params) when the values are invalid."""
        return None

    def _apply_extra(self) -> bool:
        """Subclass hook after the parameters were applied; returns True if something changed."""
        return False

    def _confirm_rebuild(self, keys: List[str], text_key: str) -> bool:
        if not self.win.has_work():
            return True
        return bool(self.win.confirm(tr("ui.settings.confirm.title"), tr(text_key, keys=", ".join(sorted(keys)))))

    def apply(self) -> bool:
        """Apply the changed values. Returns True if everything requested was applied."""
        ch = self.changed()
        lang = ch.pop("language", None)
        err = self.validate(self.values())
        if err:
            self.set_status(err[0], "bad", **err[1])
            return False
        rebuild = [k for k in ch if k not in RUNTIME_KEYS]
        if rebuild and getattr(self.win, "_busy", False):
            self.set_status("ui.settings.st.busy", "bad")
            return False
        if rebuild and not self._confirm_rebuild(rebuild, "ui.settings.confirm.text"):
            self.set_status("ui.settings.st.cancelled", "warn")
            return False
        if rebuild:  # carry live values into the rebuilt backend (its P may hold older ones)
            vals = self.values()
            ch.update({k: vals[k] for k in RUNTIME_KEYS if k in vals})
        try:
            if ch:
                self.win.apply_params(ch)
        except Exception as exc:  # noqa: BLE001 (backend errors carry a Msg)
            self.set_status("ui.settings.st.failed", "bad", detail=tr_msg(exc))
            return False
        extra = self._apply_extra()
        if lang and lang != get_language():
            self.win.set_language(lang)  # retranslates this dialog too
        self.reload()
        if rebuild:
            self.set_status("ui.settings.st.applied_rebuild", "ok")
        elif ch or extra or lang:
            self.set_status("ui.settings.st.applied_live", "ok")
        else:
            self.set_status("ui.settings.st.nothing", "neutral")
        return True

    # ------------------------------------------------------------------ discovery
    def discover(self) -> Dict[str, List[str]]:
        b = self.win.backend
        try:
            d = dict(b.discover())
        except Exception as exc:  # noqa: BLE001
            self.set_status("ui.settings.st.discover_failed", "bad", detail=tr_msg(exc))
            return {}
        if "image_topics" not in d or "camera_info_topics" not in d:
            try:  # discover() has no image topics: ask the ROS graph directly
                topics = b.get_topic_names_and_types()
                d.setdefault("image_topics", sorted(n for n, t in topics if "sensor_msgs/msg/Image" in t))
                d.setdefault("camera_info_topics", sorted(n for n, t in topics if "sensor_msgs/msg/CameraInfo" in t))
            except Exception:  # noqa: BLE001
                pass
        for key, (kind, opt) in self._spec.items():
            if kind != "combo" or not opt.get("disc"):
                continue
            items: List[str] = []
            for dk in opt["disc"]:
                items += [x for x in d.get(dk, []) if x not in items]
            w = self.fields[key]
            cur = w.currentText()
            w.blockSignals(True)
            w.clear()
            w.addItems(items)
            w.setEditText(cur)
            w.blockSignals(False)
        n_actions = len(d.get("move_group_actions", [])) + len(d.get("execute_actions", []))
        n_services = len(d.get("ik_services", [])) + len(d.get("trigger_services", []))
        n_topics = len(set(d.get("joint_state_topics", []) + d.get("string_topics", []) + d.get("diagnostic_topics", [])
                           + d.get("image_topics", []) + d.get("camera_info_topics", [])))
        self.set_status("ui.settings.st.discovered", "neutral", frames=len(d.get("frames", [])),
                        groups=len(d.get("groups", [])), actions=n_actions, services=n_services, topics=n_topics)
        return d

    # ------------------------------------------------------------------ language
    def _choice_text(self, key: str, value: str) -> str:
        kind, opt = self._spec.get(key, ("choice", {}))
        prefix = opt.get("text", key)
        if prefix is None:
            return value
        if prefix == "lang":
            return tr("ui.common.lang_zh") if value == "zh_TW" else tr("ui.common.lang_en")
        return tr(f"ui.settings.c.{prefix}.{value}")

    def _retranslate_combo(self, key: str, w: QtWidgets.QComboBox):
        w.blockSignals(True)
        for i in range(w.count()):
            v = w.itemData(i)
            try:
                w.setItemText(i, self._choice_text(key, v))
            except KeyError:
                w.setItemText(i, str(v))
        w.blockSignals(False)

    def retranslate(self):
        self.setWindowTitle(tr(self.TITLE))
        self.intro.setText(tr(self.INTRO))
        for gkey, box in self._groups.items():
            box.setTitle(tr(f"ui.settings.g.{gkey}"))
        for gkey, lab in self._hints.items():
            lab.setText(tr(lab.property("i18n")))
        for key, lab in self._labels.items():
            lab.setText(tr(f"ui.settings.f.{key}"))
            tip = tr(f"ui.settings.tip.{key}")
            lab.setToolTip(tip)
            self.fields[key].setToolTip(tip)
        for key, (kind, opt) in self._spec.items():
            w = self.fields[key]
            if kind in ("float", "int") and opt.get("unit"):
                w.setSuffix(_suffix(opt["unit"]))
            if kind == "choice":
                self._retranslate_combo(key, w)
            if kind in ("combo", "list") and opt.get("ph"):
                le = w if kind == "list" else w.lineEdit()
                le.setPlaceholderText(tr(opt["ph"]))
                _dim_placeholder(le)
        self.btn_apply.setText(tr("ui.common.apply"))
        self.btn_close.setText(tr("ui.common.close"))
        self._retranslate_extra()
        self._show_status()

    def _retranslate_extra(self):
        pass

    def closeEvent(self, ev):  # noqa: N802 (Qt API)
        _OPEN.discard(self)
        super().closeEvent(ev)

    def showEvent(self, ev):  # noqa: N802 (Qt API)
        _OPEN.add(self)
        super().showEvent(ev)
        # Fill the drop-downs from the running ROS graph every time the dialog opens.
        QtCore.QTimer.singleShot(0, self.discover)

    def _ask_path(self, save: bool, title_key: str, default: str, filter_key: str) -> str:
        fn = QtWidgets.QFileDialog.getSaveFileName if save else QtWidgets.QFileDialog.getOpenFileName
        path, _ = fn(self, tr(title_key), default, tr(filter_key))
        return path or ""


# ============================================================================ detection
class DetectionSettingsDialog(_SettingsDialog):
    TITLE = "ui.settings.title.detection"
    INTRO = "ui.settings.intro.detection"
    GROUPS = DETECTION_GROUPS

    def __init__(self, window):
        self._dicts = aruco_dictionaries()
        super().__init__(window, "detection")
        self.fields["target_type"].currentIndexChanged.connect(self._on_target_type)

    def _build_buttons(self, bar):
        self.btn_discover = QtWidgets.QPushButton()
        self.btn_discover.clicked.connect(self.discover)
        bar.addWidget(self.btn_discover)

    def _build_extra(self):
        # board generator button at the end of the target group
        form = self._groups["target"].layout()
        self.btn_generate_board = QtWidgets.QPushButton()
        self.btn_generate_board.clicked.connect(lambda: self.generate_board())
        form.addRow(self.btn_generate_board)

    def _fill_dictionaries(self, ttype: str, keep: str):
        w = self.fields["target_dictionary"]
        names = [n for n in self._dicts if "APRILTAG" in n] if ttype == "apriltag" else list(self._dicts)
        if keep and keep not in names and (ttype != "apriltag" or "APRILTAG" in keep):
            names.append(keep)
        if ttype == "apriltag" and "APRILTAG" not in (keep or ""):
            keep = "DICT_APRILTAG_36h11" if "DICT_APRILTAG_36h11" in names else (names[0] if names else "")
        w.blockSignals(True)
        w.clear()
        for n in names:
            w.addItem(n, n)
        w.setCurrentIndex(max(0, w.findData(keep)))
        w.blockSignals(False)

    def _before_reload(self):
        P = self._params()
        self._set_value("target_type", P.get("target_type", "grid"))
        self._fill_dictionaries(P.get("target_type", "grid"), P.get("target_dictionary", ""))

    def _on_target_type(self, *_):
        f = self.fields
        self._fill_dictionaries(f["target_type"].currentData(), f["target_dictionary"].currentData())
        self._update_enabled()

    def _update_enabled(self):
        t = self.fields["target_type"].currentData()
        for key, types in TARGET_APPLIES.items():
            self._enable(key, t in types)

    def target_dict(self, vals: Optional[Dict] = None) -> Dict:
        vals = vals or self.values()
        names = set(fd.TargetConfig.__dataclass_fields__)
        n = len("target_")
        return {k[n:]: v for k, v in vals.items() if k.startswith("target_") and k[n:] in names}

    def validate(self, vals):
        t = self.target_dict(vals)
        if t.get("type") == "charuco" and not t.get("marker_size", 0) < t.get("square_size", 0):
            return "ui.settings.err.charuco_sizes", {}
        if t.get("type") == "apriltag" and "APRILTAG" not in str(t.get("dictionary", "")):
            return "ui.settings.err.apriltag_dict", {}
        try:
            fd.TargetConfig.from_dict(t)
        except ValueError as exc:
            return "ui.settings.st.failed", {"detail": tr("ui.settings.err.target", detail=str(exc))}
        return None

    def generate_board(self, path: Optional[str] = None) -> bool:
        """Write a printable board for the dialog's current target values (PNG + PDF + _target.yaml)."""
        err = self.validate(self.values())
        if err:
            self.set_status(err[0] if err[0] != "ui.settings.st.failed" else "ui.settings.st.board_failed", "bad",
                            **err[1])
            return False
        if path is None:
            path = self._ask_path(True, "ui.settings.dlg.board", "board.pdf", "ui.settings.dlg.board_filter")
        if not path:
            return False
        base, ext = os.path.splitext(path)
        if ext.lower() not in (".pdf", ".png"):
            base = path
        t = self.target_dict()
        argv = ["--type", t["type"], "--dictionary", t["dictionary"], "--marker-id", str(t["marker_id"]),
                "--marker-size", repr(float(t["marker_size"])), "--rows", str(t["rows"]), "--cols", str(t["cols"]),
                "--separation", repr(float(t["separation"])), "--square-size", repr(float(t["square_size"])),
                "--first-id", str(t["first_id"]), "-o", base]
        from auto_handeye_calibration import board_generator

        QtWidgets.QApplication.setOverrideCursor(QtCore.Qt.WaitCursor)
        out = io.StringIO()
        try:
            with contextlib.redirect_stdout(out):
                board_generator.main(argv)
        except SystemExit as exc:
            self.set_status("ui.settings.st.board_failed", "bad", detail=str(exc))
            return False
        except Exception as exc:  # noqa: BLE001 (ValueError, OSError, ImportError of PIL)
            self.set_status("ui.settings.st.board_failed", "bad", detail=str(exc))
            return False
        finally:
            QtWidgets.QApplication.restoreOverrideCursor()
        cfg = fd.TargetConfig.from_dict(t)
        w, h = cfg.physical_size()
        m = fd.default_margin(cfg)
        self.set_status("ui.settings.st.board_written", "ok", path=base, w=w * 1000, h=h * 1000,
                        pw=(w + 2 * m) * 1000, ph=(h + 2 * m) * 1000, m=cfg.marker_size * 1000)
        log = getattr(self.win, "log", None)
        if log:
            log(self.status.text())
        return True

    def _retranslate_extra(self):
        self.btn_discover.setText(tr("ui.common.discover"))
        self.btn_generate_board.setText(tr("ui.settings.btn.generate_board"))


# ============================================================================ control
ADV_DEFAULTS = sampling.SamplerSettings()


class ControlSettingsDialog(_SettingsDialog):
    TITLE = "ui.settings.title.control"
    INTRO = "ui.settings.intro.control"
    GROUPS = CONTROL_GROUPS

    def __init__(self, window):
        self.adv_fields: Dict[str, QtWidgets.QWidget] = {}
        self._adv_labels: Dict[str, QtWidgets.QLabel] = {}
        self._initial_adv: Dict = {}
        super().__init__(window, "control")
        self.fields["sample_mode"].currentIndexChanged.connect(lambda *_: self._update_enabled())
        self.adv_fields["mode"].currentIndexChanged.connect(lambda *_: self._update_enabled())
        self._update_enabled()

    def _build_top(self):
        form = self._new_group("motion", None)
        self.motion_state = QtWidgets.QLabel()
        self.motion_info = QtWidgets.QLabel()
        self.motion_info.setObjectName("secondary")
        self.motion_info.setWordWrap(True)
        self.motion_info.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        row = QtWidgets.QHBoxLayout()
        row.addWidget(self.motion_state)
        row.addStretch(1)
        form.addRow(row)
        form.addRow(self.motion_info)

    def _build_buttons(self, bar):
        self.btn_discover = QtWidgets.QPushButton()
        self.btn_discover.clicked.connect(self.discover)
        bar.addWidget(self.btn_discover)

    def _adv_row(self, form, key, w):
        lab = QtWidgets.QLabel()
        lab.setWordWrap(True)
        self._adv_labels[key] = lab
        form.addRow(lab, w)

    def _build_extra(self):
        form = self._new_group("advanced", "ui.settings.hint.advanced")
        mode = self._guarded(QtWidgets.QComboBox())
        for m in sampling.MODES:
            mode.addItem(m, m)
        seed = self._guarded(QtWidgets.QSpinBox())
        seed.setRange(0, 1_000_000)
        levels = self._guarded(QtWidgets.QSpinBox())
        levels.setRange(1, 10)
        frame = self._guarded(QtWidgets.QComboBox())
        for m in sampling.TRANSLATION_FRAMES:
            frame.addItem(m, m)
        pivots = []
        for ax in "xyz":
            s = self._guarded(QtWidgets.QDoubleSpinBox())
            s.setRange(-2000.0, 2000.0)
            s.setDecimals(1)
            s.setSingleStep(5.0)
            s.setKeyboardTracking(False)
            s.setPrefix(f"{ax}  ")
            pivots.append(s)
            self.adv_fields[f"pivot_{ax}"] = s
        order = QtWidgets.QCheckBox()
        sweep = self._guarded(QtWidgets.QComboBox())
        for v in sampling.SWEEP_AXES:
            sweep.addItem(v, v)
        weight = self._guarded(QtWidgets.QDoubleSpinBox())
        weight.setRange(0.0, 10.0)
        weight.setDecimals(3)
        weight.setSingleStep(0.05)
        self.adv_fields.update(mode=mode, seed=seed, grid_levels=levels, translation_frame=frame, order=order,
                               rotation_weight=weight, sweep_axis=sweep)
        for k, w in self.adv_fields.items():
            w.setObjectName("adv_" + k)
        self._adv_row(form, "mode", mode)
        self._adv_row(form, "seed", seed)
        self._adv_row(form, "grid_levels", levels)
        self._adv_row(form, "translation_frame", frame)
        piv = QtWidgets.QWidget()
        pl = QtWidgets.QHBoxLayout(piv)
        pl.setContentsMargins(0, 0, 0, 0)
        for s in pivots:
            pl.addWidget(s)
        self._adv_row(form, "pivot", piv)
        self._adv_row(form, "order", order)
        self._adv_row(form, "sweep_axis", sweep)
        self._adv_row(form, "rotation_weight", weight)

    # -- advanced sampling values (window.advanced; pivot in metres there, mm here)
    def adv_values(self) -> Dict:
        f = self.adv_fields
        return {
            "mode": f["mode"].currentData(),
            "seed": int(f["seed"].value()),
            "grid_levels": int(f["grid_levels"].value()),
            "translation_frame": f["translation_frame"].currentData(),
            "pivot": tuple(float(f[f"pivot_{ax}"].value()) / 1000.0 for ax in "xyz"),
            "order": bool(f["order"].isChecked()),
            "rotation_weight": float(f["rotation_weight"].value()),
            "sweep_axis": f["sweep_axis"].currentData(),
        }

    def set_adv_values(self, adv: Dict):
        d = ADV_DEFAULTS
        f = self.adv_fields
        f["mode"].setCurrentIndex(max(0, f["mode"].findData(adv.get("mode", d.mode))))
        f["seed"].setValue(int(adv.get("seed", d.seed)))
        f["grid_levels"].setValue(int(adv.get("grid_levels", d.grid_levels)))
        f["translation_frame"].setCurrentIndex(
            max(0, f["translation_frame"].findData(adv.get("translation_frame", d.translation_frame))))
        piv = tuple(adv.get("pivot", d.pivot) or (0.0, 0.0, 0.0))
        for ax, v in zip("xyz", piv):
            f[f"pivot_{ax}"].setValue(float(v) * 1000.0)
        f["order"].setChecked(bool(adv.get("order", d.order)))
        f["rotation_weight"].setValue(float(adv.get("rotation_weight", d.rotation_weight)))
        f["sweep_axis"].setCurrentIndex(max(0, f["sweep_axis"].findData(adv.get("sweep_axis", d.sweep_axis))))

    def _before_reload(self):
        b = self.win.backend
        self.fields["velocity_scaling"].setMaximum(float(getattr(b, "max_velocity_scaling", 1.0)))
        self.fields["acceleration_scaling"].setMaximum(float(getattr(b, "max_acceleration_scaling", 1.0)))

    def _after_reload(self):
        self.set_adv_values(dict(getattr(self.win, "advanced", {}) or {}))
        self._initial_adv = self.adv_values()
        self._update_motion()

    def _update_enabled(self):
        if "mode" not in self.adv_fields:
            return
        sm = self.fields["sample_mode"].currentData()
        self._enable("trigger_service", sm == "trigger")
        self._enable("handeye_namespace", sm == "easy_handeye2")
        for k in ("robot_base_frame", "robot_effector_frame"):
            self._enable(k, sm == "builtin")
        mode = self.adv_fields["mode"].currentData()
        for k, on in (("seed", mode == "random"), ("grid_levels", mode == "grid")):
            self.adv_fields[k].setEnabled(on)
            self._adv_labels[k].setEnabled(on)

    def _update_motion(self):
        on = bool(getattr(self.win.backend, "execute_motion", False))
        self.motion_state.setText(tr("ui.settings.motion.on" if on else "ui.settings.motion.off"))
        self.motion_state.setProperty("pill", "warn" if on else "neutral")
        _repolish(self.motion_state)
        self.motion_info.setText(tr("ui.settings.motion.how", value="true" if on else "false"))

    def changed_adv(self) -> bool:
        a, b = self.adv_values(), self._initial_adv
        return any(not _same(a[k], b.get(k)) for k in a)

    def apply(self) -> bool:
        if not self.changed() and self.changed_adv():  # advanced only: nothing to rebuild
            self._apply_extra()
            self.reload()
            self.set_status("ui.settings.st.applied_live", "ok")
            return True
        return super().apply()

    def _apply_extra(self) -> bool:
        if not self.changed_adv():
            return False
        self.win.set_advanced(self.adv_values())
        return True

    def _retranslate_extra(self):
        self.btn_discover.setText(tr("ui.common.discover"))
        for k, lab in self._adv_labels.items():
            lab.setText(tr(f"ui.settings.f.adv_{k}"))
            tip = tr(f"ui.settings.tip.adv_{k}")
            lab.setToolTip(tip)
            for fk, w in self.adv_fields.items():
                if fk == k or (k == "pivot" and fk.startswith("pivot_")):
                    w.setToolTip(tip)
        for ax in "xyz":
            self.adv_fields[f"pivot_{ax}"].setSuffix(_suffix("ui.common.mm"))
        self.adv_fields["rotation_weight"].setSuffix(_suffix("ui.settings.u.m_per_rad"))
        for k in ("mode", "translation_frame", "sweep_axis"):
            w = self.adv_fields[k]
            w.blockSignals(True)
            for i in range(w.count()):
                w.setItemText(i, tr(f"ui.settings.c.adv_{k}." + str(w.itemData(i)).replace("-", "neg_")))
            w.blockSignals(False)
        self._update_motion()


# ============================================================================ general
class GeneralSettingsDialog(_SettingsDialog):
    TITLE = "ui.settings.title.general"
    INTRO = "ui.settings.intro.general"
    GROUPS = GENERAL_GROUPS

    def __init__(self, window):
        super().__init__(window, "general")
        self.lang_combo = self.fields["language"]

    def _build_extra(self):
        form = self._new_group("profile", "ui.settings.hint.profile")
        self.profile_label = QtWidgets.QLabel()
        self.profile_label.setWordWrap(True)
        form.addRow(self.profile_label)
        row = QtWidgets.QHBoxLayout()
        self.btn_load_profile = QtWidgets.QPushButton()
        self.btn_save_profile = QtWidgets.QPushButton()
        self.btn_load_profile.clicked.connect(lambda: self.load_profile())
        self.btn_save_profile.clicked.connect(lambda: self.save_profile())
        row.addWidget(self.btn_load_profile)
        row.addWidget(self.btn_save_profile)
        row.addStretch(1)
        form.addRow(row)

    def validate(self, vals):
        if vals["quality_marginal_mm"] < vals["quality_good_mm"] or \
                vals["quality_marginal_deg"] < vals["quality_good_deg"]:
            return "ui.settings.err.quality_order", {}
        return None

    def _after_reload(self):
        self._update_profile_label()

    def _update_profile_label(self):
        name = getattr(self.win, "profile_name", "") or tr("ui.common.none")
        self.profile_label.setText(tr("ui.settings.profile_current", name=name))

    # -- profiles
    def save_profile(self, path: Optional[str] = None) -> bool:
        if path is None:
            default = getattr(self.win, "profile_name", "") or "robot_profile.yaml"
            path = self._ask_path(True, "ui.settings.dlg.save_profile", default, "ui.settings.dlg.yaml_filter")
        if not path:
            return False
        params = {k: v for k, v in self._params().items() if k not in prof_mod.FORBIDDEN}
        adv = dict(getattr(self.win, "advanced", {}) or {})
        samp = {k: v for k, v in adv.items() if k in prof_mod.SAMPLING_KEYS}
        if "pivot" in samp:
            samp["pivot"] = [float(x) for x in samp["pivot"]]
        try:
            prof_mod.save_profile(path, params, None, samp or None)
        except Exception as exc:  # noqa: BLE001
            self.set_status("ui.settings.st.profile_save_failed", "bad", detail=str(exc))
            return False
        self.set_status("ui.settings.st.profile_saved", "ok", path=path)
        return True

    def load_profile(self, path: Optional[str] = None) -> bool:
        if path is None:
            path = self._ask_path(False, "ui.settings.dlg.load_profile", "", "ui.settings.dlg.yaml_filter")
        if not path:
            return False
        try:
            prof = prof_mod.load_profile(path, ri.DEFAULT_PARAMS)
        except Exception as exc:  # noqa: BLE001 (ValueError / OSError / YAML error)
            self.set_status("ui.settings.st.profile_failed", "bad", detail=str(exc))
            return False
        params = dict(prof.params)
        lang = params.pop("language", "")
        cur = self._params()
        diff = {k: v for k, v in params.items()
                if not _same("" if DERIVED.get(k) == v else v, cur.get(k))}
        rebuild = [k for k in diff if k not in RUNTIME_KEYS]
        if rebuild and getattr(self.win, "_busy", False):
            self.set_status("ui.settings.st.busy", "bad")
            return False
        if rebuild:  # carry live values into the rebuilt backend (its P may hold older ones)
            diff.update({k: params.get(k, cur[k]) for k in RUNTIME_KEYS if k in params or k in cur})
        if rebuild and not self._confirm_rebuild(rebuild, "ui.settings.confirm.profile_text"):
            self.set_status("ui.settings.st.cancelled", "warn")
            return False
        try:
            if diff:
                self.win.apply_params(diff)
        except Exception as exc:  # noqa: BLE001
            self.set_status("ui.settings.st.profile_failed", "bad", detail=tr_msg(exc))
            return False
        if prof.sampling:
            adv = dict(getattr(self.win, "advanced", {}) or {})
            adv.update(prof.sampling)
            if "pivot" in adv:
                adv["pivot"] = tuple(float(x) for x in adv["pivot"])
            self.win.set_advanced(adv)
        self.win.profile_name = os.path.basename(path)
        self.win.profile_target = prof.target
        if lang in LANGS and lang != get_language():
            self.win.set_language(lang)
        for d in list(_OPEN):
            d.reload()
        self.set_status("ui.settings.st.profile_loaded", "ok", name=os.path.basename(path))
        return True

    def _retranslate_extra(self):
        # the language may have been switched elsewhere (main window): show and remember it
        lang = get_language()
        w = self.fields["language"]
        w.blockSignals(True)
        w.setCurrentIndex(max(0, w.findData(lang)))
        w.blockSignals(False)
        self._initial["language"] = lang
        self.btn_load_profile.setText(tr("ui.settings.btn.load_profile"))
        self.btn_save_profile.setText(tr("ui.settings.btn.save_profile"))
        self._update_profile_label()
