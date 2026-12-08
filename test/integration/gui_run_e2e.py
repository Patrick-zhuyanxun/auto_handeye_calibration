#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""TEST ONLY (MOCK robot, execute_motion=true): drives the real GUI widgets through a full run.

Never run this against a real robot: it clicks Run and answers every confirmation with Yes.

    QT_QPA_PLATFORM=offscreen python3 gui_run_e2e.py OUT_DIR

Requires test/integration/crx30ia_mock_moveit.launch.py (or the vendored FANUC mock) on the same ROS domain.
Cases:
  1. automatic run, sample_mode builtin, tf_source builtin (in-GUI detector) with builtin_e2e's simulated
     camera (eye_on_base, known ground truth) -> Compute -> verdict + numbers, result vs ground truth
  3. Return to centre (preview -> confirm -> execute)  [run before case 2: Run requires the centre configuration]
  2. step-confirm + confirm-before-move: go, sample, skip on the next pose, STOP while waiting
  3. Return to centre again.
Screenshots: progress bar mid-run, operator buttons, result card.
"""
import math
import os
import sys
import tempfile
import threading
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, PKG)  # test the source tree, not an installed copy
sys.path.insert(0, HERE)

import rclpy  # noqa: E402
from PyQt5 import QtWidgets  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

import builtin_e2e as be  # noqa: E402  SimCamera, TARGET, HOME, backend(), move_joints()
import gui_smoke as gs  # noqa: E402  check(), pump(), wait helpers, ModalWatch, grab()
from auto_handeye_calibration import handeye_solver as hs  # noqa: E402
from auto_handeye_calibration import i18n  # noqa: E402
from auto_handeye_calibration import ros_interface as ri  # noqa: E402

check, info, pump, wait_until, wait_idle, grab = gs.check, gs.info, gs.pump, gs.wait_until, gs.wait_idle, gs.grab
JOINTS = be.JOINTS


def dist_deg(a, c):
    return max(abs(math.degrees(a[n] - c[n])) for n in JOINTS)


class RunSpy:
    """Wraps backend.run_all to record the GUI's arguments, the summary and the operator waits."""

    def __init__(self, b):
        self.b, self.calls, self.waits = b, [], []
        orig = b.run_all

        def run_all(step_confirm=False, confirm_before_move=False, progress=None, waiting=None):
            def wait_cb(i, phase):
                self.waits.append((i, phase))
                if waiting:
                    waiting(i, phase)

            call = {"step_confirm": step_confirm, "confirm_before_move": confirm_before_move, "summary": None}
            self.calls.append(call)
            r = orig(step_confirm=step_confirm, confirm_before_move=confirm_before_move, progress=progress,
                     waiting=wait_cb)
            call["summary"] = r
            return r

        b.run_all = run_all


def setup_ground_truth(cam):
    """Exactly builtin_e2e.run_setup('eye_on_base'): board on the flange, camera fixed in the base frame."""
    bTe0, _ = cam.robot()
    T_cb = be.T_of([math.pi + 0.15, -0.1, 0.2], [0.02, -0.01, 0.55])  # camera_T_board at the centre pose
    eff_T_board = be.T_of([0.0, 0.0, 0.17], [0.01, -0.02, 0.03])
    base_T_cam = bTe0 @ eff_T_board @ hs.inv_T(T_cb)
    if isinstance(cam, be.SimCamera):
        cam.eff_T_board, cam.base_T_cam, cam.setup = eff_T_board, base_T_cam, "eye_on_base"
    else:  # builtin_e2e.CameraProcess
        cam.configure("eye_on_base", eff_T_board=eff_T_board, base_T_cam=base_T_cam)
    return base_T_cam


def set_ranges(w):
    """builtin_e2e's validated pose set: +-30 mm, rx/ry +-15 deg, rz +-20 deg, 12 halton poses, seed 4,
    pivot 30 mm along the tool z axis (the bound 5 mm / 0.3 deg was validated with exactly these)."""
    w.preset_buttons["small"].click()
    pump(0.2)
    rng = {"x": (-30, 30), "y": (-30, 30), "z": (-30, 30), "rx": (-15, 15), "ry": (-15, 15), "rz": (-20, 20)}
    for ax, (lo, hi) in rng.items():
        mn, mx = w.range_spins[ax]
        mx.setValue(max(hi, mx.value()))  # avoid a transient lo > hi
        mn.setValue(lo)
        mx.setValue(hi)
    w.count_spin.setValue(12)
    adv = dict(w.advanced)
    adv.update(mode="halton", seed=4, pivot=(0.0, 0.0, 0.03), translation_frame="base", order=True)
    w.set_advanced(adv)
    pump(0.3)


def make_backend():
    """builtin_e2e.backend('eye_on_base') with tf_source=builtin (the in-GUI detector), MOCK ONLY.

    Same parameters as builtin_e2e --inprocess-detector except the stability window / marker age gates
    (2 s instead of 1 s): the detector shares the GUI process (GIL with Qt + preview) and on a loaded
    machine it delivers < 2 detections per second, which the 1 s gates reject as 'too few' / 'stale'."""
    from rclpy.parameter import Parameter

    params = {"execute_motion": True, "velocity_scaling": 1.0, "acceleration_scaling": 1.0, "settle_time": 1.0,
              "max_velocity_scaling": 1.0, "max_acceleration_scaling": 1.0,
              "joint_names": JOINTS, "sample_mode": "builtin", "setup": "eye_on_base",
              "tracking_base_frame": "sim_camera_optical", "tracking_marker_frame": "calibration_target",
              "stable_window": 2.0, "stable_translation_mm": 0.5, "stable_rotation_deg": 0.1, "tf_max_age": 2.0,
              "tf_source": "builtin", "image_topic": "/sim_camera/image_raw",
              "camera_info_topic": "/sim_camera/camera_info", "detector_max_rate": 0.0, "language": "en"}
    params.update({"target_" + k: v for k, v in be.TARGET.items()})
    b = ri.SamplerBackend(node_name="ahc_gui_run_e2e",
                          parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    b.start_spinning()
    return b


def click_with_confirm(watch, button, n_confirm=1):
    """Click a button whose handler asks confirm(); the ModalWatch timer answers Yes inside exec_()."""
    before = len(watch.answered)
    watch.expect += n_confirm
    button.click()
    pump(0.2)
    return before


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    inproc_cam = "--inprocess-camera" in sys.argv
    out = args[0] if args else tempfile.mkdtemp(prefix="gui_run_e2e_")
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    from auto_handeye_calibration import gui, gui_text

    info(f"gui from {gui.__file__}; screenshots -> {out}")
    gui_text.install()
    # simulated camera: by default builtin_e2e.CameraProcess (own process / GIL: rendering in the GUI
    # process starves the in-GUI detector); --inprocess-camera keeps SimCamera in this process
    ex = MultiThreadedExecutor(num_threads=4)
    if inproc_cam:
        cam = be.SimCamera("base_link", "flange")
        ex.add_node(cam)
    else:
        # cap the renderer's math-library threads (it otherwise takes > 2 cores and starves the detector)
        saved = {k: os.environ.get(k) for k in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OPENCV_FOR_THREADS_NUM")}
        os.environ.update({k: "1" for k in saved})
        cam = be.CameraProcess("base_link", "flange", os.path.join(tempfile.mkdtemp(), "sim_camera.yaml"))
        for k, v in saved.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v
        ex.add_node(cam.tfnode)
    threading.Thread(target=ex.spin, daemon=True).start()

    # backend as builtin_e2e --inprocess-detector (execute_motion=true, MOCK ONLY; speed 1.0; settle 1.0 s so
    # the simulated camera shows the settled arm), see make_backend()
    b = make_backend()
    check(b.execute_motion and b.P["tf_source"] == "builtin" and b.velocity_scaling == 1.0,
          f"backend: execute_motion={b.execute_motion}, tf_source={b.P['tf_source']}, "
          f"velocity {b.velocity_scaling}, settle {b.settle_time} s (MOCK ONLY)")
    ok = wait_until(lambda: b.fresh_positions(JOINTS) is not None and b.tool_pose_from_tf() is not None, 20.0, 0.2)
    check(ok, "joint states + robot TF available")
    ok, why = be.move_joints(b, be.HOME)
    check(ok, f"park at HOME (test setup, backend.plan_to_joints + execute_trajectory): {why}")
    check(wait_until(lambda: cam.robot() is not None, 20.0, 0.2), "simulated camera sees the robot TF")
    gt = setup_ground_truth(cam)
    info(f"simulated camera {'in process' if inproc_cam else 'in a child process (builtin_e2e.CameraProcess)'}; "
         f"ground truth base->camera t = {[round(v, 4) for v in gt[:3, 3]]}")
    time.sleep(2.0)

    app = gs.app_instance()
    i18n.set_language("en")
    w = gui.MainWindow(b)
    watch = gs.ModalWatch(w)
    spy = RunSpy(b)
    w.resize(1280, 720)
    w.show()
    pump(1.5)
    info(f"motion badge: {w.motion_badge.text()!r}")
    on = gs._badge_text(True)
    check(on is not None and w.motion_badge.text() == on, f"motion badge says motion enabled (expected {on!r})")
    gs.stop_ok(w, "start")

    # ------------------------------------------------------------ case 1: automatic, built-in detector
    print("===== case 1: automatic run, built-in sampling with the in-GUI detector =====", flush=True)
    w.btn_centre.click()
    check(wait_idle(w, 30) and b.centre_joints is not None and dist_deg(b.centre_joints, be.HOME) < 0.5,
          f"centre captured at HOME: {w.centre_readout.text()!r}")
    set_ranges(w)
    if hasattr(w, "chk_auto_compute"):
        w.chk_auto_compute.setChecked(False)  # exercise btn_compute
    w.btn_check.click()
    check(wait_idle(w, 180), "generate-and-check finished")
    st = b.settings
    check(st is not None and st.count == 12 and st.mode == "halton" and st.seed == 4
          and all(abs(a - c) < 1e-6 for a, c in zip(st.x + st.rx + st.rz + tuple(st.pivot), (-0.03, 0.03, -15, 15, -20, 20, 0, 0, 0.03))),
          f"GUI produced the poses with the requested settings: {st}")
    recs = b.snapshot()
    reach = [i for i, r in enumerate(recs) if r.ik_ok]
    check(len(reach) >= 10, f"{len(reach)}/{len(recs)} poses reachable")
    check(w.btn_run.isEnabled(), "Run enabled (poses checked, execute_motion=true)")
    gs.stop_ok(w, "before run")
    n0 = len(b.hand_samples)
    click_with_confirm(watch, w.btn_run)
    check(len(watch.answered) >= 1, f"Run asked for confirmation: {watch.answered[-1:]!r}")
    if watch.answered:
        t = watch.answered[-1]
        check(str(len(reach)) in t or str(len(recs)) in t, f"confirmation states the pose count ({len(reach)})")
        check(any(s in t for s in ("1.0", "100", "1.00")), "confirmation states the velocity scaling (1.0 / 100 %)")
    shot_mid = False
    t_end = time.time() + 400
    while w._busy and time.time() < t_end:
        pump(0.1)
        pb = w.progress
        if not shot_mid and pb.maximum() > 0 and 0 < pb.value() < pb.maximum():
            check(w.btn_stop.isEnabled() and w.btn_stop.isVisible() and not w.btn_run.isEnabled(),
                  f"mid-run: STOP enabled, Run disabled (progress {pb.value()}/{pb.maximum()})")
            grab(w, out, "run_progress_mid_en_1280x720.png")
            shot_mid = True
    check(not w._busy, "automatic run finished")
    pump(0.5)
    check(shot_mid, "progress bar observed mid-run")
    summ = spy.calls[-1]["summary"] if spy.calls else None
    check(spy.calls and not spy.calls[-1]["step_confirm"], f"GUI ran automatic mode: {spy.calls[-1:]}")
    recs = b.snapshot()
    not_done = [(i, r.status, str(r.reason)) for i, r in enumerate(recs) if r.ik_ok and r.status != ri.DONE]
    check(not not_done, f"all reachable poses done (summary {summ}; not done: {not_done})")
    n1 = len(b.hand_samples) - n0
    check(n1 == len(reach) and summ and summ["sample_failed"] == 0 and summ["stopped"] == 0,
          f"{n1} samples collected for {len(reach)} reachable poses")
    smp = b.hand_samples
    check(all("marker_count" in s.info and s.info["reprojection_rms_px"] < 1.0 for s in smp),
          f"detector marker count / RMS recorded with every sample "
          f"({[(s.info.get('marker_count'), round(s.info.get('reprojection_rms_px', 99), 2)) for s in smp]})")
    ok_st, _ = gs.statuses_shown(w, b)
    check(ok_st, "table shows the translated final statuses")
    check(w.cards[5].isEnabled() and w.sample_table.rowCount() == len(smp),
          f"result card enabled, sample table {w.sample_table.rowCount()} rows")
    check(bool(w.run_label.text().strip()), f"run label: {w.run_label.text()!r}")
    w.btn_compute.click()
    check(wait_idle(w, 60) and b.hand_result is not None, "Compute finished with a result")
    pump(0.3)
    verdicts = [i18n.tr(f"r.verdict.{v}") for v in ("good", "marginal", "poor")]
    check(any(v in w.verdict_pill.text() for v in verdicts), f"verdict pill: {w.verdict_pill.text()!r}")
    nums = {k: lab.text() for k, lab in w.result_numbers.items()}
    check(set(nums) == {"samples", "rms", "max", "rot_rms"} and all(any(ch.isdigit() for ch in v) for v in nums.values())
          and str(len(smp)) in nums.get("samples", ""), f"result numbers filled: {nums}")
    if b.hand_result is not None:
        e_mm, e_deg = hs.T_diff(b.hand_result.transform, gt)
        check(e_mm < 5.0 and e_deg < 0.3, f"GUI result vs ground truth: {e_mm:.3f} mm / {e_deg:.4f} deg "
              f"(residual RMS {b.hand_result.rms_mm:.3f} mm)")
    w.resize(1280, 720)
    pump(0.2)
    sa = next((p for p in gs._ancestors(w.cards[5], w) if isinstance(p, QtWidgets.QScrollArea)), None)
    if sa is not None:
        sa.ensureWidgetVisible(w.cards[5])
        pump(0.3)
    grab(w, out, "result_window_en_1280x720.png")
    grab(w.cards[5], out, "result_card_en.png")
    gs.stop_ok(w, "after compute")

    # ------------------------------------------------------------ case 3: return to centre
    return_to_centre(w, b, watch, "after the automatic run")

    # ------------------------------------------------------------ case 2: step-confirm
    print("===== case 2: step-confirm + confirm before each move =====", flush=True)
    w.chk_step.setChecked(False)
    pump(0.1)
    check(not w.chk_before.isEnabled(), "confirm-before-move disabled without step-confirm")
    w.chk_step.setChecked(True)
    pump(0.1)
    check(w.chk_before.isEnabled(), "confirm-before-move enabled with step-confirm")
    w.chk_before.setChecked(True)
    w.btn_check.click()  # fresh statuses for this case
    check(wait_idle(w, 180), "generate-and-check again")
    reach = [i for i, r in enumerate(b.snapshot()) if r.ik_ok]
    n0 = len(b.hand_samples)
    nw0 = len(spy.waits)
    calls0 = len(spy.calls)
    click_with_confirm(watch, w.btn_run)
    ops = (w.btn_op_go, w.btn_op_sample, w.btn_op_skip)

    def waiting_for(k, phase):
        return len(spy.waits) >= nw0 + k and spy.waits[nw0 + k - 1][1] == phase

    # 1st pose: before -> go
    ok = wait_until(lambda: waiting_for(1, "before") and w.btn_op_go.isVisible(), 60)
    check(ok, f"waiting before pose {spy.waits[nw0:nw0 + 1]}: Go button shown")
    check(w.btn_op_skip.isVisible() and not w.btn_op_sample.isVisible(), "before a move: Go + Skip shown, Sample hidden")
    gs.stop_ok(w, "waiting before move")
    grab(w, out, "operator_before_move_en_1280x720.png")
    w.btn_op_go.click()
    # 1st pose: after -> sample
    ok = wait_until(lambda: waiting_for(2, "after") and w.btn_op_sample.isVisible(), 60)
    check(ok, f"waiting after arrival {spy.waits[nw0 + 1:nw0 + 2]}: Sample button shown")
    check(not w.btn_op_go.isVisible() and w.btn_op_skip.isVisible(), "after arrival: Sample + Skip shown, Go hidden")
    grab(w, out, "operator_after_arrival_en_1280x720.png")
    gs.stop_ok(w, "waiting after arrival")
    w.btn_op_sample.click()
    # 2nd pose: before -> skip
    ok = wait_until(lambda: waiting_for(3, "before") and w.btn_op_skip.isVisible(), 60)
    check(ok, f"waiting before the next pose {spy.waits[nw0 + 2:nw0 + 3]}: Skip shown")
    first, second = spy.waits[nw0][0], spy.waits[nw0 + 2][0] if len(spy.waits) > nw0 + 2 else None
    w.btn_op_skip.click()
    # 3rd pose: before -> STOP
    ok = wait_until(lambda: waiting_for(4, "before") and w.btn_op_go.isVisible(), 60)
    check(ok, f"waiting before the third pose {spy.waits[nw0 + 3:nw0 + 4]}")
    gs.stop_ok(w, "waiting before the third move")
    t_stop = time.time()
    w.btn_stop.click()
    check(wait_idle(w, 15), f"STOP while waiting ended the run ({time.time() - t_stop:.1f} s)")
    summ = spy.calls[-1]["summary"] if len(spy.calls) > calls0 else None
    call = spy.calls[-1] if len(spy.calls) > calls0 else {}
    check(call.get("step_confirm") and call.get("confirm_before_move"),
          f"GUI passed step_confirm / confirm_before_move: {call}")
    check(summ is not None and summ["done"] == 1 and summ["skipped"] >= 1 and summ["stopped"] == 1
          and summ["sample_failed"] == 0, f"step-confirm summary: {summ}")
    recs = b.snapshot()
    check(first is not None and recs[first].status == ri.DONE, f"first pose #{first} done ({recs[first].status if first is not None else None})")
    check(second is not None and recs[second].status == ri.SKIPPED,
          f"second pose #{second} skipped ({recs[second].status if second is not None else None})")
    check(len(b.hand_samples) - n0 == 1, f"exactly one new sample ({len(b.hand_samples) - n0})")
    check(not any(x.isVisible() for x in ops), "operator buttons hidden after the run")
    gs.stop_ok(w, "after STOP")
    check(bool(w.run_label.text().strip()), f"run label after STOP: {w.run_label.text()!r}")

    # ------------------------------------------------------------ case 3 again: return to centre after STOP
    return_to_centre(w, b, watch, "after STOP")

    check(not watch.unexpected, f"no unexpected modal dialogs: {watch.unexpected}")
    watch.stop()
    if inproc_cam:
        cam.setup = None
    else:
        cam.close()
    ok, why = be.move_joints(w.backend, be.HOME)
    info(f"cleanup: back to HOME: {ok} {why}")
    w.close()
    pump(0.3)
    w.backend.shutdown()
    ex.shutdown()
    rclpy.shutdown()
    del app
    print("RESULT:", "ALL PASS" if not gs.FAILS else f"{len(gs.FAILS)} FAILED: {gs.FAILS}", flush=True)
    sys.exit(1 if gs.FAILS else 0)


def return_to_centre(w, b, watch, where):
    print(f"===== case 3: return to centre ({where}) =====", flush=True)
    check(w.btn_return_centre.isEnabled(), f"Return to centre enabled ({where})")
    n = len(watch.answered)
    click_with_confirm(watch, w.btn_return_centre)
    ok = wait_until(lambda: len(watch.answered) > n and not w._busy
                    and dist_deg(b.current_positions(JOINTS), b.centre_joints) < 0.5, 90)
    check(len(watch.answered) > n, f"Return to centre asked for confirmation after the preview: {watch.answered[n:]!r}")
    check(ok, f"arm back at the centre configuration ({where}; "
          f"{dist_deg(b.current_positions(JOINTS), b.centre_joints):.3f} deg)")
    gs.stop_ok(w, f"after return to centre ({where})")


if __name__ == "__main__":
    main()
