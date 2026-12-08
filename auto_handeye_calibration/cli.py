# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Headless runner: run a saved pose set with a profile, or recompute a saved calibration.

    # check reachability only (no motion)
    ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml
    # plan-only dry run of every reachable pose from the current state (no motion)
    ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml --dry-run
    # MOVE THE ROBOT: execute, sample, compute and save (only with --execute)
    ros2 run auto_handeye_calibration calibration_cli --profile robot.yaml --poses poses.yaml --execute -o cal.yaml
    # recompute from a saved sample file (no ROS needed)
    ros2 run auto_handeye_calibration calibration_cli --recompute cal.yaml [--method horaud]

The arm must already be in the pose set's centre configuration (as for the GUI) before --execute.
"""
from __future__ import annotations

import argparse
import sys


def _th(P=None):
    from auto_handeye_calibration.report import Thresholds

    if P is None:
        return Thresholds()
    return Thresholds(P["quality_good_mm"], P["quality_good_deg"], P["quality_marginal_mm"], P["quality_marginal_deg"])


def recompute(path: str, method: str, out: str, allow_unreliable: bool = False) -> int:
    from auto_handeye_calibration import handeye_solver as hs
    from auto_handeye_calibration.i18n import tr_msg
    from auto_handeye_calibration.report import lines
    from auto_handeye_calibration.ros_interface import SamplerBackend

    try:
        d = hs.load(path)
        r = hs.solve(d["samples"], d["setup"], method or d.get("method") or hs.DEFAULT_METHOD,
                     allow_unreliable=allow_unreliable)
    except (ValueError, OSError) as exc:  # incl. DegenerateSamples, TooFewSamples, UnreliableMethod
        print("error: " + tr_msg(SamplerBackend._solver_error(exc)))
        return 1
    print("\n".join(lines(r, _th())))
    if out:
        hs.save(out, d["samples"], d["frames"], d["setup"], r, r.method, d.get("created", ""))
        print(f"saved {out}")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    run = ap.add_argument_group("run")
    run.add_argument("--profile", help="robot/camera profile YAML (detection / control / general sections)")
    run.add_argument("--poses", help="pose set YAML saved from the GUI")
    run.add_argument("--dry-run", action="store_true", help="plan every reachable pose from the current state")
    run.add_argument("--execute", action="store_true", help="MOVE THE ROBOT through the pose set")
    run.add_argument("--recompute", help="calibration YAML with samples: recompute and print quality (no ROS)")
    run.add_argument("-o", "--output", default="", help="calibration YAML to write")
    det = ap.add_argument_group("detection (override the profile)")
    det.add_argument("--tf-source", choices=("external", "builtin"))
    det.add_argument("--image-topic")
    det.add_argument("--camera-info-topic")
    det.add_argument("--camera-frame", dest="tracking_base_frame")
    det.add_argument("--marker-frame", dest="tracking_marker_frame")
    ctl = ap.add_argument_group("control (override the profile)")
    ctl.add_argument("--group", dest="move_group_name")
    ctl.add_argument("--base-frame")
    ctl.add_argument("--tool-frame")
    ctl.add_argument("--sample-mode", choices=("builtin", "none", "easy_handeye2", "trigger"))
    ctl.add_argument("--velocity-scaling", type=float, default=None)
    gen = ap.add_argument_group("general")
    gen.add_argument("--setup", choices=("eye_on_base", "eye_in_hand"))
    gen.add_argument("--method", default="", help="solver method (park, horaud, andreff; daniilidis on OpenCV >= 4.7)")
    gen.add_argument("--allow-unreliable", action="store_true",
                     help="(--recompute) also allow methods marked unreliable for this OpenCV version")
    gen.add_argument("--lang", default="en", choices=("en", "zh_TW"), help="output language")
    a, ros_args = ap.parse_known_args(argv)
    from auto_handeye_calibration.i18n import Msg, set_language, tr_msg

    set_language(a.lang)
    if a.recompute:
        return recompute(a.recompute, a.method, a.output, a.allow_unreliable)
    if not a.poses:
        ap.error("--poses is required (or use --recompute)")

    import os
    import signal
    import threading

    # SIGINT / SIGTERM: software stop, wait for MoveIt to report the halt, exit 130.  Installed before
    # anything ROS.  The backend latches the request: no goal is sent after it.  NOT a safety stop.
    b = None
    interrupted = {"sig": None}

    def say(text):
        try:
            os.write(1, ("\n" + text + "\n").encode())  # print() is not re-entrant in a signal handler
        except OSError:
            pass

    def on_signal(signum, _frame):
        if b is None:  # nothing was sent yet
            os._exit(130)
        b.request_shutdown()  # first, before any output
        name = signal.Signals(signum).name
        if interrupted["sig"] is None:
            interrupted["sig"] = name
            say(tr_msg(Msg("m.cli_interrupted", signal=name)))
        elif b.goal_in_flight():  # leaving now could leave the arm moving
            say(tr_msg(Msg("m.cli_still_stopping", signal=name)))
        else:
            say(f"{name} again: exiting without waiting")
            os._exit(130)

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    import rclpy
    from rclpy.parameter import Parameter

    from auto_handeye_calibration import ros_interface as ri
    from auto_handeye_calibration import sampling
    from auto_handeye_calibration.profile import check_target, load_profile

    params = {}
    if a.profile:
        try:
            params = load_profile(a.profile, ri.DEFAULT_PARAMS).params
            check_target({**params, "tf_source": a.tf_source or params.get("tf_source")}, a.profile)
        except (OSError, ValueError) as exc:
            print(f"error: {exc}")
            return 2
    for k in ("tf_source", "image_topic", "camera_info_topic", "tracking_base_frame", "tracking_marker_frame",
              "move_group_name", "base_frame", "tool_frame", "sample_mode", "setup"):
        v = getattr(a, k, None)
        if v:
            params[k] = v
    if a.method:
        params["solver_method"] = a.method
    if a.velocity_scaling is not None:
        params["velocity_scaling"] = a.velocity_scaling
    params["execute_motion"] = bool(a.execute)
    from rclpy.signals import SignalHandlerOptions

    # rclpy's own signal handlers would invalidate the context before we can publish "stop"
    rclpy.init(args=["--ros-args"] + ros_args if ros_args else None,
               signal_handler_options=SignalHandlerOptions.NO)
    b = ri.SamplerBackend(node_name="auto_handeye_calibration_cli",
                          parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    b.start_spinning()
    rc = 0
    try:
        import time

        time.sleep(1.0)  # TF / joint_states
        ps = sampling.load_pose_set(a.poses)
        if (ps.base_frame and ps.base_frame != b.base_frame) or (ps.tool_frame and ps.tool_frame != b.tool_frame):
            print(f"pose set frames {ps.base_frame}->{ps.tool_frame} do not match {b.base_frame}->{b.tool_frame}")
            return 2
        b.set_samples(ps.centre, ps.samples, ps.settings, ps.centre_joints)
        c = b.check_reachability()
        print(f"reachability: {c.get(ri.REACHABLE, 0)} reachable, {c.get(ri.UNREACHABLE, 0)} unreachable")
        for i, r in enumerate(b.snapshot()):
            print(f"  #{i:2d} {r.status:11s} {tr_msg(r.reason)}")
        if a.dry_run:
            for i, r in enumerate(b.snapshot()):
                if r.ik_ok and interrupted["sig"] is None:
                    ok, why = b.plan(i)
                    print(f"  plan #{i:2d}: {'ok ' if ok else 'FAIL'} {tr_msg(why)}")
        if interrupted["sig"] is not None:
            return 130
        if a.execute:
            print(f"EXECUTING {sum(r.ik_ok for r in b.snapshot())} poses, velocity scaling {b.velocity_scaling:.2f}")
            # in its own thread, so a signal handled here in the main thread cannot fall between the
            # backend's last stop check and the send (they share a lock)
            box = {}

            def work():
                try:
                    box["summary"] = b.run_all()
                except Exception as exc:  # noqa: BLE001  re-raised in the main thread
                    box["error"] = exc

            t = threading.Thread(target=work, daemon=True)
            t.start()
            while t.is_alive():
                t.join(0.1)
            if "error" in box:
                raise box["error"]
            summary = box["summary"]
            print("run summary:", summary, flush=True)
            if interrupted["sig"] is not None:
                for i, r in enumerate(b.snapshot()):
                    print(f"  #{i:2d} {r.status:13s} {tr_msg(r.reason)}")
                return 130
            for i, r in enumerate(b.snapshot()):
                print(f"  #{i:2d} {r.status:13s} {tr_msg(r.reason)}")
            if b.sample_mode == "builtin":
                from auto_handeye_calibration.report import lines

                ok, text = b.compute_builtin()
                print("\n".join(lines(b.hand_result, _th(b.P))) if ok else tr_msg(text))
                if a.output:
                    print(tr_msg(b.save_builtin(a.output)[1]))
                rc = 0 if ok else 1
            elif b.sample_mode == "easy_handeye2":
                print(tr_msg(b.compute_calibration()[1]))
    except ri.ExecutionRefused as exc:
        print(f"refused: {tr_msg(exc)}")
        rc = 2
    except RuntimeError as exc:
        print(f"error: {tr_msg(exc)}")
        rc = 1
    finally:
        b.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
    if interrupted["sig"] is not None:
        return 130
    return rc


if __name__ == "__main__":
    sys.exit(main())
