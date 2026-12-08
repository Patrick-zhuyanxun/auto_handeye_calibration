#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""TEST ONLY - offscreen GUI smoke test of the phase-2 main window + settings dialogs against a MOCK MoveIt.

execute_motion=false: nothing moves.  Checks layout (fits the screen, STOP always visible / enabled /
inside the window), step enabling, the motion badge, language switching (no raw keys, no English left in
zh_TW), the three settings dialogs (open from the header, Discover), and the pose-set save/load round trip.
Writes screenshots of the main window and of every settings dialog in both languages at 1280x720 and
1920x1080 into OUT_DIR.

    QT_QPA_PLATFORM=offscreen python3 gui_smoke.py OUT_DIR

Note: Qt's offscreen platform reports an 800x600 screen; "fits the screen" is checked as "not larger than
the available geometry, or exactly the minimum size when the minimum exceeds the screen".
"""
import os
import re
import sys
import tempfile
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, PKG)  # test the source tree, not an installed copy
sys.path.insert(0, HERE)

import rclpy  # noqa: E402
from PyQt5 import QtCore, QtWidgets  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from auto_handeye_calibration import i18n  # noqa: E402
from auto_handeye_calibration import ros_interface as ri  # noqa: E402
from auto_handeye_calibration import sampling  # noqa: E402

FAILS = []
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
RAW_KEY = re.compile(r"^(ui|m|r|status)\.[a-z0-9_.]+$")
RAW_KEY_INSIDE = re.compile(r"\bui\.(main|settings|common)\.[a-z0-9_.]+")
CJK = re.compile(r"[㐀-鿿豈-﫿　-〿＀-￯]")
SIZES = ((1280, 720), (1920, 1080))
DIALOGS = (("detection", "btn_detection_settings", "DetectionSettingsDialog"),
           ("control", "btn_control_settings", "ControlSettingsDialog"),
           ("general", "btn_general_settings", "GeneralSettingsDialog"))


# --------------------------------------------------------------------------- shared helpers (also used by gui_run_e2e)
def check(cond, text):
    print(("PASS " if cond else "FAIL ") + text, flush=True)
    if not cond:
        FAILS.append(text)
    return bool(cond)


def info(text):
    print("INFO " + text, flush=True)


def app_instance():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv[:1])


def pump(sec):
    app = app_instance()
    t = time.time() + sec
    while True:
        app.processEvents()
        if time.time() >= t:
            break
        time.sleep(0.02)


def wait_until(pred, timeout, step=0.05):
    t = time.time() + timeout
    while time.time() < t:
        try:
            if pred():
                return True
        except Exception:  # noqa: BLE001
            pass
        pump(step)
    try:
        return bool(pred())
    except Exception:  # noqa: BLE001
        return False


def wait_idle(w, timeout=60.0):
    pump(0.1)
    ok = wait_until(lambda: not w._busy, timeout)
    pump(0.3)
    return ok and not w._busy


def yes_button(box):
    """The Yes / accept button of a QMessageBox (custom translated buttons included)."""
    b = box.button(QtWidgets.QMessageBox.Yes)
    if b is not None:
        return b
    for b in box.buttons():
        if box.buttonRole(b) in (QtWidgets.QMessageBox.YesRole, QtWidgets.QMessageBox.AcceptRole):
            return b
    yes = i18n.tr("ui.common.yes") if "ui.common.yes" in i18n.EN else None
    for b in box.buttons():
        if yes and b.text().replace("&", "") == yes:
            return b
    return None


class ModalWatch(QtCore.QObject):
    """Answers / records modal boxes while the Qt loop runs (also inside a nested exec_()).

    ``expect`` is the number of confirmations to answer Yes; any other modal widget (warning box, file
    dialog, extra confirmation) is recorded as unexpected and closed (No / reject)."""

    def __init__(self, window):
        super().__init__()
        self.w = window
        self.expect = 0
        self.answered = []  # texts of boxes answered Yes
        self.unexpected = []  # (class, title, text) of other modal widgets and of non-modal notices
        self._notices = set()
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.poll)
        self.timer.start(100)

    def poll(self):
        nb = getattr(self.w, "notice_box", None)
        try:
            if nb is not None and nb.isVisible() and id(nb) not in self._notices:
                self._notices.add(id(nb))
                self.unexpected.append(("notice", nb.windowTitle(), nb.text()))
                info(f"notice shown: [{nb.windowTitle()}] {nb.text()!r} -> closed")
                nb.close()
        except RuntimeError:  # deleted on close
            pass
        box = getattr(self.w, "active_box", None)
        if box is None or not box.isVisible():
            box = QtWidgets.QApplication.activeModalWidget()
        if box is None or not box.isVisible():
            return
        text = box.text() if isinstance(box, QtWidgets.QMessageBox) else ""
        title = box.windowTitle()
        if isinstance(box, QtWidgets.QMessageBox) and self.expect > 0:
            b = yes_button(box)
            if b is not None:
                self.expect -= 1
                self.answered.append(text)
                info(f"confirmation answered Yes: [{title}] {text!r}")
                b.click()
                return
        self.unexpected.append((type(box).__name__, title, text))
        info(f"UNEXPECTED modal {type(box).__name__}: [{title}] {text!r} -> closed")
        if isinstance(box, QtWidgets.QMessageBox):
            for b in box.buttons():
                if box.buttonRole(b) in (QtWidgets.QMessageBox.NoRole, QtWidgets.QMessageBox.RejectRole):
                    b.click()
                    return
            esc = box.escapeButton()
            if esc is not None:
                esc.click()
                return
        box.reject() if isinstance(box, QtWidgets.QDialog) else box.close()

    def stop(self):
        self.timer.stop()


def stop_ok(w, where):
    s = w.btn_stop
    return check(s.isVisible() and s.isEnabled(), f"STOP visible and enabled ({where})")


def inside(widget, top):
    tl = widget.mapTo(top, QtCore.QPoint(0, 0))
    return (tl.x() >= 0 and tl.y() >= 0 and tl.x() + widget.width() <= top.width()
            and tl.y() + widget.height() <= top.height()), tl


def grab(widget, out_dir, name):
    path = os.path.join(out_dir, name)
    ok = widget.grab().save(path)
    check(ok, f"screenshot {path}")
    return path


def widget_texts(root):
    """(description, text) of every user-visible text source under root (hidden widgets included)."""
    out = []
    ws = [root] + root.findChildren(QtWidgets.QWidget)
    for x in ws:
        name = f"{type(x).__name__}#{x.objectName() or hex(id(x))[-5:]}"
        if x.isWindow() and x.windowTitle():
            out.append((name + ".windowTitle", x.windowTitle()))
        if x.toolTip():
            out.append((name + ".toolTip", x.toolTip()))
        if isinstance(x, QtWidgets.QAbstractButton):
            out.append((name + ".text", x.text()))
        elif isinstance(x, QtWidgets.QLabel):
            out.append((name + ".text", x.text()))
        elif isinstance(x, QtWidgets.QGroupBox):
            out.append((name + ".title", x.title()))
        elif isinstance(x, QtWidgets.QComboBox):
            for i in range(x.count()):
                out.append((name + f".item[{i}]", x.itemText(i)))
            if x.isEditable() and x.lineEdit() is not None:
                out.append((name + ".placeholder", x.lineEdit().placeholderText()))
        elif isinstance(x, QtWidgets.QLineEdit):
            out.append((name + ".placeholder", x.placeholderText()))
            out.append((name + ".text", x.text()))
        elif isinstance(x, QtWidgets.QTabWidget):
            for i in range(x.count()):
                out.append((name + f".tab[{i}]", x.tabText(i)))
        elif isinstance(x, QtWidgets.QProgressBar):
            out.append((name + ".text", x.text()))
        elif isinstance(x, (QtWidgets.QPlainTextEdit, QtWidgets.QTextEdit)):
            for ln in x.toPlainText().splitlines():
                out.append((name + ".line", ln))
        elif isinstance(x, QtWidgets.QAbstractSpinBox):
            if isinstance(x, (QtWidgets.QSpinBox, QtWidgets.QDoubleSpinBox)):
                out.append((name + ".suffix", x.suffix()))
                out.append((name + ".prefix", x.prefix()))
            out.append((name + ".special", x.specialValueText()))
        if isinstance(x, QtWidgets.QTableWidget):
            for c in range(x.columnCount()):
                it = x.horizontalHeaderItem(c)
                if it is not None:
                    out.append((name + f".hheader[{c}]", it.text()))
            for r in range(x.rowCount()):
                for c in range(x.columnCount()):
                    it = x.item(r, c)
                    if it is not None:
                        out.append((name + f".cell[{r},{c}]", it.text()))
                        if it.toolTip():
                            out.append((name + f".cell[{r},{c}].toolTip", it.toolTip()))
        elif isinstance(x, QtWidgets.QTableView) and x.model() is not None:
            m = x.model()
            for c in range(m.columnCount()):
                out.append((name + f".hheader[{c}]", str(m.headerData(c, QtCore.Qt.Horizontal) or "")))
    return [(d, t) for d, t in out if t]


def raw_keys(texts):
    bad = []
    for d, t in texts:
        for ln in [t] + t.splitlines():
            s = ln.strip()
            if RAW_KEY.match(s) or RAW_KEY_INSIDE.search(s):
                bad.append((d, s))
                break
    return bad


def english_only_catalogue():
    """English texts of GUI keys whose Traditional Chinese text differs (exact-match leftovers in zh_TW)."""
    s = set()
    for k, en in i18n.EN.items():
        zh = i18n.ZH.get(k)
        if not (k.startswith(("ui.", "status.", "r.verdict.")) and zh and zh != en):
            continue
        if "{" in en or not re.search(r"[A-Za-z]{2,}", en):
            continue
        s.add(norm(en))
    return s


def norm(t):
    return t.replace("&", "").strip().rstrip(":：").strip()


def english_leftovers(texts, catalogue):
    return [(d, t) for d, t in texts if norm(t) in catalogue or any(norm(ln) in catalogue for ln in t.splitlines())]


def suspicious_english(texts):
    """Heuristic (INFO only): two or more English words and no CJK."""
    out = []
    for d, t in texts:
        if d.endswith((".line", ".placeholder")) or ".cell[" in d or ".item[" in d or d.endswith(".text") and "LineEdit" in d:
            continue
        if not CJK.search(t) and re.search(r"[A-Za-z]{3,}\s+[A-Za-z]{3,}", t):
            out.append((d, t))
    return out


def set_lang(w, lang):
    """Switch language through the header combo, as an operator would."""
    c = w.lang_combo
    idx = c.findData(lang)
    if idx < 0:
        check(False, f"lang_combo has an item with data {lang!r} (items: {[c.itemData(i) for i in range(c.count())]})")
        return False
    if c.currentIndex() == idx:
        c.setCurrentIndex((idx + 1) % c.count())
        pump(0.3)
    c.setCurrentIndex(idx)
    pump(0.3)
    if i18n.get_language() != lang:  # combo wired to activated (user-only signal): simulate the user
        info("lang_combo.setCurrentIndex did not switch the language; emitting activated(index)")
        c.activated.emit(idx)
        pump(0.3)
    pump(0.5)
    return check(i18n.get_language() == lang, f"lang_combo switched the language to {lang}")


def open_dialog(w, btn_name, cls_name):
    """Click the header button and return the (non-modal) dialog it shows."""
    from auto_handeye_calibration import gui_settings

    cls = getattr(gui_settings, cls_name)
    before = {id(d) for d in QtWidgets.QApplication.topLevelWidgets() if isinstance(d, cls) and d.isVisible()}
    getattr(w, btn_name).click()
    found = []

    def look():
        found[:] = [d for d in QtWidgets.QApplication.topLevelWidgets() if isinstance(d, cls) and d.isVisible()]
        return bool(found)

    wait_until(look, 5.0)
    new = [d for d in found if id(d) not in before] or found
    return new[0] if new else None


def combo_items(x):
    if isinstance(x, QtWidgets.QComboBox):
        return [x.itemText(i) for i in range(x.count())] + [str(x.itemData(i)) for i in range(x.count())]
    return []


def status_cells(w):
    """Per pose row: texts of all cells."""
    t = w.table
    return [[(t.item(r, c).text() if t.item(r, c) else "") for c in range(t.columnCount())] for r in range(t.rowCount())]


def statuses_shown(w, b):
    rows = status_cells(w)
    recs = b.snapshot()
    ok = len(rows) == len(recs) and all(i18n.tr("status." + r.status) in cells for r, cells in zip(recs, rows))
    return ok, [r.status for r in recs]


def text_of(x):
    if isinstance(x, QtWidgets.QGroupBox):
        return x.title()
    t = x.text() if hasattr(x, "text") else ""
    return t or x.toolTip()


def sample_widgets(w):
    names = ["btn_detection_settings", "btn_control_settings", "btn_general_settings", "motion_badge", "btn_centre",
             "btn_detection_shortcut", "btn_check", "chk_details", "btn_plan", "btn_exec", "btn_return_centre",
             "btn_compute", "btn_save_result", "btn_load_samples", "btn_capture", "btn_remove_sample",
             "btn_log_toggle", "chk_step", "chk_before", "btn_op_go", "btn_op_sample", "btn_op_skip", "btn_run",
             "btn_stop", "btn_control_shortcut"]
    out = [(n, getattr(w, n)) for n in names if hasattr(w, n)]
    out += [(f"preset_buttons[{k}]", v) for k, v in w.preset_buttons.items()]
    missing = [n for n in names if not hasattr(w, n)]
    check(not missing, f"main window has all sampled widget attributes (missing: {missing})")
    return out


def header_texts(table):
    return [table.horizontalHeaderItem(c).text() if table.horizontalHeaderItem(c) else ""
            for c in range(table.columnCount())]


# --------------------------------------------------------------------------- main
def main():
    out = sys.argv[1] if len(sys.argv) > 1 else tempfile.mkdtemp(prefix="gui_smoke_")
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    from auto_handeye_calibration import gui, gui_settings, gui_text

    info(f"gui from {gui.__file__}; gui_settings from {gui_settings.__file__}; screenshots -> {out}")
    gui_text.install()
    params = {"joint_names": JOINTS, "language": "en", "execute_motion": False,
              "velocity_scaling": 1.0, "acceleration_scaling": 1.0, "max_velocity_scaling": 1.0,
              "max_acceleration_scaling": 1.0, "settle_time": 0.05}
    b = ri.SamplerBackend(node_name="ahc_gui_smoke", parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    b.start_spinning()
    app = app_instance()
    i18n.set_language(i18n.default_language(b.P["language"]))
    w = gui.MainWindow(b)
    watch = ModalWatch(w)
    w.show()
    pump(1.0)
    check(wait_until(lambda: b.current_joint_state() is not None, 15.0), "joint_states received from the mock")
    check(gui.SamplerWindow is gui.MainWindow, "SamplerWindow alias kept")

    # ---------------------------------------------------------------- layout / screen fit
    avail = app.primaryScreen().availableGeometry()
    mw, mh = w.minimumWidth(), w.minimumHeight()
    info(f"available screen {avail.width()}x{avail.height()} (offscreen platform), window {w.width()}x{w.height()}, "
         f"minimum {mw}x{mh}")
    check(mw <= 1280 and mh <= 720, f"minimum size {mw}x{mh} <= 1280x720")
    fw = w.width() <= max(avail.width(), mw) and w.height() <= max(avail.height(), mh)
    check(fw, f"window {w.width()}x{w.height()} fits the available screen {avail.width()}x{avail.height()} "
          f"(or equals the minimum when the screen is smaller)")
    scroll_parents = []
    p = w.btn_stop.parentWidget()
    while p is not None and p is not w:
        if isinstance(p, QtWidgets.QAbstractScrollArea):
            scroll_parents.append(p)
        p = p.parentWidget()
    check(not scroll_parents and w.run_bar.isAncestorOf(w.btn_stop), "STOP is in the run bar, outside the scroll area")
    check(any(isinstance(p, QtWidgets.QScrollArea) for p in [w.cards[1].parentWidget(), *_ancestors(w.cards[1], w)]),
          "cards live inside a QScrollArea")
    for size in ((mw, mh),) + SIZES:
        w.resize(*size)
        pump(0.4)
        ok, tl = inside(w.btn_stop, w)
        rb_tl = w.btn_stop.mapTo(w.run_bar, QtCore.QPoint(0, 0))
        far_right = w.run_bar.width() - (rb_tl.x() + w.btn_stop.width()) <= 48
        check(ok and w.btn_stop.isVisible() and w.btn_stop.isEnabled() and far_right,
              f"STOP visible+enabled inside the window, far right of the run bar at {w.width()}x{w.height()} "
              f"(STOP at {tl.x()},{tl.y()} {w.btn_stop.width()}x{w.btn_stop.height()}, "
              f"{w.run_bar.width() - (rb_tl.x() + w.btn_stop.width())} px from the run bar's right edge)")
    w.resize(1280, 720)
    pump(0.4)

    # ---------------------------------------------------------------- step enabling: before centre
    check(not b.execute_motion, "backend started with execute_motion=false")
    badge_off = _badge_text(False)
    check(badge_off is None or w.motion_badge.text() == badge_off,
          f"motion badge says motion disabled: {w.motion_badge.text()!r} (expected {badge_off!r})")
    check(w.cards[1].isEnabled() and not w.cards[2].isEnabled() and not w.cards[3].isEnabled(),
          "before centre: card 1 enabled, cards 2/3 disabled")
    check(not w.btn_run.isEnabled(), "before centre: Run disabled")
    check(not w.btn_compute.isEnabled() and not w.btn_save_result.isEnabled(),
          "before centre: Compute / Save result disabled (no samples)")
    # agreed deviation: with sample_mode builtin the result card stays enabled so samples can be captured /
    # loaded by hand; compute and save stay disabled until samples exist
    check(w.cards[5].isEnabled() == (w.backend.sample_mode in ("builtin", "easy_handeye2")) and
          not w.btn_compute.isEnabled() and not w.btn_save_result.isEnabled(),
          "before centre: result card usable for capture/load only (compute/save disabled, no samples)")
    step_prop(w, 1)
    stop_ok(w, "before centre")

    # ---------------------------------------------------------------- centre
    w.btn_centre.click()
    check(wait_idle(w, 30) and b.centre is not None and b.centre_joints is not None,
          f"btn_centre captured centre + centre joints: {w.centre_readout.text()!r}")
    check(w.cards[2].isEnabled() and w.cards[3].isEnabled(), "after centre: cards 2/3 enabled")
    check(not w.btn_run.isEnabled(), "after centre: Run still disabled (nothing checked, execute_motion=false)")
    check(bool(w.centre_readout.text().strip()), "centre readout filled")
    step_prop(w, 2)
    stop_ok(w, "after centre")

    # ---------------------------------------------------------------- presets / generate and check
    seen = []
    for k in ("small", "medium", "large"):
        w.preset_buttons[k].click()
        pump(0.2)
        after = {a: (s[0].value(), s[1].value()) for a, s in w.range_spins.items()}
        info(f"preset {k}: {after}")
        check(all(lo <= hi for lo, hi in after.values()), f"preset {k} gives valid ranges")
        seen.append(after)
    check(seen[0] != seen[1] != seen[2], "the three presets set different ranges")
    w.preset_buttons["small"].click()
    w.count_spin.setValue(8)
    pump(0.2)
    w.btn_check.click()
    check(wait_idle(w, 120), "generate-and-check finished")
    n = 8
    recs = b.snapshot()
    check(w.table.rowCount() == n == len(recs), f"generate-and-check fills the table ({w.table.rowCount()} rows, "
          f"{len(recs)} records)")
    ok, sts = statuses_shown(w, b)
    check(ok and ri.UNCHECKED not in sts, f"statuses checked and shown translated in the table: {sts}")
    check(sum(1 for r in recs if r.ik_ok) >= n - 2, f"most poses reachable ({sum(1 for r in recs if r.ik_ok)}/{n})")
    check(bool(w.check_summary.text().strip()), f"check summary filled: {w.check_summary.text()!r}")
    check(not w.btn_run.isEnabled(), "after check: Run disabled because execute_motion=false")
    check(not w.btn_exec.isEnabled(), "after check: Execute disabled because execute_motion=false")
    check(not w.btn_compute.isEnabled(), "after check: Compute disabled (no samples yet)")
    check(not w.btn_compute.isEnabled() and not w.btn_save_result.isEnabled(),
          "after check: compute/save disabled (no samples yet)")
    info(f"current_step after check: {w.current_step()}")
    step_prop(w, w.current_step())
    stop_ok(w, "after generate-and-check")
    reach = [i for i, r in enumerate(recs) if r.ik_ok and not r.sample.is_centre]
    if reach:
        w.table.selectRow(reach[0])
        pump(0.3)
        check(w.btn_plan.isEnabled(), "Plan (preview) enabled with a checked row selected")
        w.btn_plan.click()
        wait_idle(w, 60)
        check(b.snapshot()[reach[0]].status == ri.PLANNED and statuses_shown(w, b)[0],
              f"plan preview of row {reach[0]} -> {i18n.tr('status.planned')}")
        check(not w.btn_exec.isEnabled(), "Execute still disabled after a plan (execute_motion=false)")
        stop_ok(w, "after plan preview")

    # ---------------------------------------------------------------- pose-set save / load round trip
    pose_set_round_trip(w, b, n)

    # ---------------------------------------------------------------- English screenshots + language switch
    sampled = sample_widgets(w)
    en_texts = {name: text_of(x) for name, x in sampled}
    en_headers = header_texts(w.table) + header_texts(w.sample_table)
    en_title = w.windowTitle()
    for W, H in SIZES:
        w.resize(W, H)
        pump(0.4)
        grab(w, out, f"main_en_{W}x{H}.png")
    w.resize(1280, 720)
    dialogs = {}
    for key, btn, cls in DIALOGS:
        d = open_dialog(w, btn, cls)
        check(d is not None, f"{btn} opens a {cls}")
        if d is not None:
            dialogs[key] = d
            stop_ok(w, f"{key} settings dialog open")
    catalogue = english_only_catalogue()
    check(len(catalogue) > 50, f"catalogue has {len(catalogue)} translated English GUI strings (gui_text.install ran)")
    en_dlg = {k: dialog_sample(d) for k, d in dialogs.items()}
    for k, d in dialogs.items():
        dialog_checks(w, b, k, d)
        dialog_shots(d, out, k, "en")

    for lang in ("zh_TW", "en", "zh_TW"):
        set_lang(w, lang)
        texts = widget_texts(w) + [t for d in dialogs.values() for t in widget_texts(d)]
        bad = raw_keys(texts)
        check(not bad, f"[{lang}] no raw catalogue key shown anywhere ({len(texts)} texts): {bad[:8]}")
        stop_ok(w, f"after switching to {lang}")
        if lang == "en":
            now = {name: text_of(x) for name, x in sampled}
            digits = re.compile(r"\d+")  # counters (e.g. log entries) may have grown meanwhile
            now = {k: digits.sub("#", v) for k, v in now.items()}
            en_texts = {k: digits.sub("#", v) for k, v in en_texts.items()}
            check(now == en_texts, f"[en] switching back restores the English texts "
                  f"{[(k, en_texts[k], v) for k, v in now.items() if v != en_texts[k]][:5]}")
            continue
        left = english_leftovers(texts, catalogue)
        check(not left, f"[zh_TW] no English catalogue text left anywhere: {left[:8]}")
        sus = suspicious_english(texts)
        if sus:
            info(f"[zh_TW] English-looking texts (heuristic, not failed; check they are names/values): {sus[:20]}")
        now = {name: text_of(x) for name, x in sampled}
        unchanged = [(k, v) for k, v in now.items() if v == en_texts[k] or not CJK.search(v)]
        check(not unchanged, f"[zh_TW] every sampled main-window text changed to Chinese "
              f"({len(now)} widgets; not translated: {unchanged})")
        check(w.windowTitle() != en_title or not re.search("[A-Za-z]{4,}", en_title.replace("MoveIt", "")),
              f"[zh_TW] window title {w.windowTitle()!r}")
        zh_headers = header_texts(w.table) + header_texts(w.sample_table)
        same = [h for h, e in zip(zh_headers, en_headers) if h == e and re.search("[A-Za-z]{2,}", h)
                and not re.fullmatch(r"Δ?(x|y|z|rx|ry|rz)\s*(mm|°)?|IK|RMS", h.strip("# "))]
        check(not same, f"[zh_TW] table headers translated {zh_headers} (unchanged English: {same})")
        ok, sts = statuses_shown(w, b)
        check(ok, f"[zh_TW] pose statuses re-rendered in Chinese: {[c for row in status_cells(w) for c in row if CJK.search(c)][:6]}")
        for k, d in dialogs.items():
            now_d = dialog_sample(d)
            same = [(n, v) for n, v in now_d.items() if v == en_dlg[k].get(n) or not CJK.search(v)]
            check(not same, f"[zh_TW] {k} dialog texts translated (title, buttons, group titles; not translated: {same})")
    for W, H in SIZES:
        w.resize(W, H)
        pump(0.4)
        grab(w, out, f"main_zh_TW_{W}x{H}.png")
    w.resize(1280, 720)
    for k, d in dialogs.items():
        dialog_shots(d, out, k, "zh_TW")
    set_lang(w, "en")
    for d in dialogs.values():
        d.close()
    pump(0.3)

    check(not watch.unexpected, f"no unexpected modal dialogs: {watch.unexpected}")
    watch.stop()
    w.close()
    pump(0.3)
    w.backend.shutdown()
    rclpy.shutdown()
    print("RESULT:", "ALL PASS" if not FAILS else f"{len(FAILS)} FAILED: {FAILS}", flush=True)
    sys.exit(1 if FAILS else 0)


def _ancestors(x, top):
    out = []
    p = x.parentWidget()
    while p is not None and p is not top:
        out.append(p)
        p = p.parentWidget()
    return out


def _badge_text(enabled):
    """Expected motion badge text (A's catalogue keys ui.main.motion.enabled / .disabled)."""
    key = "ui.main.motion." + ("enabled" if enabled else "disabled")
    return i18n.tr(key) if key in i18n.EN else None


def step_prop(w, step):
    cur = w.current_step()
    props = {k: bool(c.property("current")) for k, c in w.cards.items()}
    rb = bool(w.run_bar.property("current"))
    check(cur == step and props.get(step, step not in w.cards) and sum(props.values()) + rb == 1
          and rb == (step == 4), f"current step {cur} (expected {step}); card property current: {props}, run bar {rb}")


def pose_set_round_trip(w, b, n):
    save = next((getattr(w, m) for m in ("save_pose_set", "save_poses", "save_to") if hasattr(w, m)), None)
    load = next((getattr(w, m) for m in ("load_pose_set", "load_poses", "load_from") if hasattr(w, m)), None)
    if save is None or load is None:
        check(False, "MainWindow has a programmatic pose-set save/load (save_pose_set/save_to + load_pose_set/load_from)")
        return
    path = os.path.join(tempfile.mkdtemp(), "set.yaml")
    seed = b.settings.seed if b.settings else None
    cj = dict(b.centre_joints)
    save(path)
    pump(0.3)
    ps = sampling.load_pose_set(path)
    check(len(ps.samples) == n and ps.centre_joints == cj and (seed is None or ps.settings.seed == seed),
          f"pose set saved: {len(ps.samples)} poses, settings (seed {ps.settings.seed}) and centre joints")
    w.count_spin.setValue(n + 3)
    r = load(path)
    wait_idle(w, 30)
    ok, sts = statuses_shown(w, b)
    check(r is not False and w.table.rowCount() == n and ok and set(sts) == {ri.UNCHECKED},
          f"pose set loaded: {w.table.rowCount()} rows, all {i18n.tr('status.unchecked')}")
    check(w.count_spin.value() == n, f"load applies the stored settings to the GUI (count {w.count_spin.value()})")


def dialog_sample(d):
    out = {"windowTitle": d.windowTitle()}
    for n in ("btn_apply", "btn_close", "btn_discover", "btn_generate_board", "btn_load_profile", "btn_save_profile"):
        if hasattr(d, n):
            out[n] = getattr(d, n).text() or getattr(d, n).toolTip()
    for i, g in enumerate(d.findChildren(QtWidgets.QGroupBox)):
        if g.title():
            out[f"group[{i}]"] = g.title()
    return out


SPLIT = {
    "detection": ["tf_source", "image_topic", "camera_info_topic", "tracking_base_frame", "tracking_marker_frame",
                  "preview_image_topic", "detector_status_topic", "detector_max_rate", "target_type",
                  "target_dictionary", "target_marker_id", "target_marker_size", "target_rows", "target_cols",
                  "target_separation", "target_square_size", "target_first_id", "target_min_markers",
                  "target_max_reprojection_px", "target_min_ambiguity_ratio", "target_ambiguity_min_px",
                  "target_min_charuco_corners", "detector_min_markers", "detector_max_rms_px", "tf_max_age",
                  "stable_window", "stable_translation_mm", "stable_rotation_deg"],
    "control": ["move_group_name", "base_frame", "tool_frame", "joint_names", "robot_base_frame",
                "robot_effector_frame", "joint_states_topic", "ik_service", "move_group_action", "execute_action",
                "execution_event_topic", "velocity_scaling", "acceleration_scaling", "settle_time",
                "joint_jump_threshold_deg", "plan_max_age", "joint_state_max_age", "sample_mode", "trigger_service",
                "handeye_namespace"],
    "general": ["setup", "solver_method", "quality_good_mm", "quality_good_deg", "quality_marginal_mm",
                "quality_marginal_deg", "language"],
}


def dialog_checks(w, b, key, d):
    missing = [k for k in SPLIT[key] if k not in d.fields]
    check(not missing, f"{key} dialog has fields for all its parameters (missing: {missing})")
    req = ["btn_apply", "btn_close"] + {"detection": ["btn_discover", "btn_generate_board"],
                                        "control": ["btn_discover", "motion_info", "adv_fields"],
                                        "general": ["lang_combo", "btn_load_profile", "btn_save_profile"]}[key]
    check(all(hasattr(d, a) for a in req), f"{key} dialog has {req}")
    vals = d.values()
    wrong = []
    for k, v in vals.items():
        dflt = ri.DEFAULT_PARAMS.get(k)
        if dflt is None:
            continue
        if isinstance(dflt, bool):
            good = isinstance(v, bool)
        elif isinstance(dflt, float):
            good = isinstance(v, float) and not isinstance(v, bool)
        elif isinstance(dflt, int):
            good = isinstance(v, int) and not isinstance(v, bool)
        else:
            good = isinstance(v, type(dflt))
        cur = b.P.get(k)
        if good and isinstance(cur, float):
            good = abs(v - cur) <= 1e-6 + 0.01 * abs(cur)
        elif good and k == "joint_names":
            good = [j for j in v if j] == [j for j in cur if j]
        elif good:
            good = v == cur
        if not good:
            wrong.append((k, v, cur))
    check(not wrong, f"{key} dialog values() typed like DEFAULT_PARAMS and equal to the current backend values: {wrong[:6]}")
    if key == "control":
        check(not hasattr(d, "fields") or "execute_motion" not in d.fields or not d.fields["execute_motion"].isEnabled(),
              "execute_motion is not editable in the Control dialog")
        check(bool(d.motion_info.text().strip()), f"motion_info explains execute_motion: {d.motion_info.text()[:80]!r}")
    if key in ("detection", "control"):
        d.btn_discover.click()
        fld = "tracking_base_frame" if key == "detection" else "base_frame"
        got = wait_until(lambda: "base_link" in combo_items(d.fields[fld]), 15.0)
        check(got, f"{key} Discover fills {fld} from the mock TF frames ({combo_items(d.fields[fld])[:6]})")
        if key == "control":
            check(wait_until(lambda: "manipulator" in combo_items(d.fields["move_group_name"]), 5.0),
                  f"control Discover fills the planning groups ({combo_items(d.fields['move_group_name'])})")
            check("/move_action" in combo_items(d.fields["move_group_action"]),
                  f"control Discover fills MoveGroup actions ({combo_items(d.fields['move_group_action'])})")
        vals2 = d.values()
        check(all(vals2[k] == vals[k] for k in vals if k in vals2 and not isinstance(vals[k], list)),
              f"{key} Discover does not change the current values")


def dialog_shots(d, out, key, lang):
    for W, H in SIZES:
        sh = d.sizeHint()
        d.resize(min(W, max(sh.width(), int(W * 0.6))), min(H - 40, max(sh.height(), int(H * 0.85))))
        pump(0.4)
        fits = d.width() <= W and d.height() <= H
        a_ok, _ = inside(d.btn_apply, d)
        c_ok, _ = inside(d.btn_close, d)
        check(fits and a_ok and c_ok and d.btn_apply.isVisible() and d.btn_close.isVisible(),
              f"{key} dialog fits {W}x{H} ({d.width()}x{d.height()}, minimum {d.minimumWidth()}x{d.minimumHeight()}), "
              f"Apply/Close visible inside")
        grab(d, out, f"settings_{key}_{lang}_{W}x{H}.png")


if __name__ == "__main__":
    main()
