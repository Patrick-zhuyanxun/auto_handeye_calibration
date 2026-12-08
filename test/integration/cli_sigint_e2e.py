#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""TEST ONLY (MOCK robot): Ctrl-C / SIGTERM to `calibration_cli --execute` and `calibration_gui`.

* mid-motion: the arm must stop (CLI: SIGINT and SIGTERM; GUI: SIGTERM);
* any earlier moment (start-up, IK check, dry run, right before run_all / before the goal is sent): no
  ExecuteTrajectory goal may ever be sent and the arm must not move;
* GUI: STOP pressed right after Run all / Execute, before the worker starts, must not be cleared.

Each early case runs this file as a child (``--child MODE``) that slows one step, prints MARK there and then
runs the real program; the parent sends the signal on MARK.  Goals are counted on the action status topic.

Run against a mock MoveIt (test/integration/crx30ia_mock_moveit.launch.py or the vendor mock).
Never against a real robot.
"""
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from auto_handeye_calibration import ros_interface as ri
from auto_handeye_calibration import sampling
from auto_handeye_calibration.profile import save_profile

FAILS = []
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
HOME = {"J1": 0.0, "J2": 0.3, "J3": -0.3, "J4": 0.0, "J5": -1.2, "J6": 0.0}


def check(cond, text):
    print(("PASS " if cond else "FAIL ") + text, flush=True)
    if not cond:
        FAILS.append(text)
    return cond


def dist_deg(a, b):
    return max(abs(math.degrees(a[n] - b[n])) for n in JOINTS)


def mark():
    os.write(1, b"MARK\n")


def slow(cls, name, secs):
    """Make ``cls.name`` print MARK and wait before doing its work."""
    orig = getattr(cls, name)

    def f(*a, **k):
        mark()
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            time.sleep(0.02)
        return orig(*a, **k)

    setattr(cls, name, f)


# mode -> (backend method slowed, seconds, extra CLI arguments)
CLI_MODES = {
    "construct": ("__init__", 1.0, []),
    "startup": ("set_samples", 1.0, []),
    "centre_ik": ("compute_ik", 0.5, []),
    "ik_check": ("best_ik", 0.3, []),
    "dry_run": ("plan_to_joints", 0.5, ["--dry-run"]),
    "before_run_all": ("run_all", 1.0, []),
    "planning": ("_plan", 1.0, []),
    "before_send": ("_start_matches_current", 1.0, []),
}


def child_gui(mode, prof, poses):
    from PyQt5 import QtCore

    from auto_handeye_calibration import gui
    from auto_handeye_calibration.profile import load_profile

    params = load_profile(prof, ri.DEFAULT_PARAMS).params
    W = gui.MainWindow
    W.confirm = lambda self, *_a: True
    show = W.show

    def drive(w):
        b = w.backend
        st = {"step": 0}

        def tick():
            if w._busy:
                return
            if st["step"] == 0:
                w.load_from(poses)
                w.on_check()
            elif mode == "gui_move":
                timer.stop()
                w.on_run_all()
            elif st["step"] == 1:
                w.table.selectRow(1)
                w.on_plan()
            elif st["step"] == 2:
                # STOP lands after the click but before the worker gets going
                reset, run_all, execute = b.reset_stop, b.run_all, b.execute

                def late_reset():
                    if threading.current_thread() is not threading.main_thread():
                        time.sleep(0.3)
                    reset()

                b.reset_stop = late_reset
                b.execute = lambda i: (time.sleep(0.3), execute(i))[1]
                b.run_all = lambda **k: (time.sleep(0.3), run_all(**k))[1]
                w.on_execute()
                w.on_stop()
            elif st["step"] == 3:
                w.on_run_all()
                w.on_stop()
            else:
                timer.stop()
                mark()
            st["step"] += 1

        timer = QtCore.QTimer(w)
        timer.timeout.connect(tick)
        timer.start(100)

    def shown(self):
        show(self)
        if mode == "gui_idle":
            QtCore.QTimer.singleShot(500, mark)
        else:
            QtCore.QTimer.singleShot(2000, lambda: drive(self))

    W.show = shown
    argv = ["calibration_gui", "--ros-args", "-r", "__node:=sigint_gui", "-p", "execute_motion:=true"]
    params["velocity_scaling"] = 0.05
    for k, v in params.items():
        argv += ["-p", f"{k}:={json.dumps(v)}"]
    gui.main(argv)


def child(mode, prof, poses):
    if mode.startswith("gui"):
        return child_gui(mode, prof, poses)
    name, secs, extra = CLI_MODES[mode]
    slow(ri.SamplerBackend, name, secs)
    from auto_handeye_calibration import cli

    return cli.main(["--profile", prof, "--poses", poses, "--execute", "--velocity-scaling", "0.05"] + extra)


def start_child(mode, prof, poses):
    """(process, Event set on the first MARK, output lines)"""
    proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--child", mode, prof, poses], text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            env=dict(os.environ, PYTHONUNBUFFERED="1", QT_QPA_PLATFORM="offscreen"))
    marked, lines = threading.Event(), []

    def read():
        for ln in proc.stdout:
            lines.append(ln)
            if "MARK" in ln:
                marked.set()

    threading.Thread(target=read, daemon=True).start()
    return proc, marked, lines


def finish(proc, timeout=25):
    try:
        return proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
        return "killed (did not exit)"


def early_cases(b, goals, prof, poses, park):
    for mode, sigs in [(m, (signal.SIGINT,)) for m in CLI_MODES] + [
            ("ik_check", (signal.SIGTERM,)), ("before_run_all", (signal.SIGTERM,)), ("gui_idle", (signal.SIGTERM,)),
            ("gui_stop", (signal.SIGTERM,))]:
        for sig in sigs:
            start, n0 = b.fresh_positions(JOINTS), len(goals)
            proc, marked, lines = start_child(mode, prof, poses)
            ok = marked.wait(40)
            time.sleep(0.1)
            proc.send_signal(sig)
            rc = finish(proc)
            time.sleep(1.0)
            moved, n = dist_deg(b.fresh_positions(JOINTS), start), len(goals) - n0
            if not check(ok and n == 0 and moved < 0.01 and rc == (0 if mode.startswith("gui") else 130),
                         f"[{mode} {sig.name}] reached={ok}, ExecuteTrajectory goals sent={n}, moved {moved:.3f} deg, "
                         f"exit {rc}"):
                print("".join(lines)[-1200:], flush=True)
                park()


def gui_mid_motion(b, goals, prof, poses, goal):
    start, n0 = b.fresh_positions(JOINTS), len(goals)
    proc, _, lines = start_child("gui_move", prof, poses)
    t_end = time.time() + 60
    while time.time() < t_end and proc.poll() is None and dist_deg(b.fresh_positions(JOINTS), start) < 2.0:
        time.sleep(0.05)
    check(len(goals) > n0 and dist_deg(b.fresh_positions(JOINTS), start) >= 2.0, "[GUI SIGTERM] GUI started the long move")
    time.sleep(0.5)
    proc.send_signal(signal.SIGTERM)
    rc = finish(proc)
    p_exit = b.fresh_positions(JOINTS)
    time.sleep(1.5)
    p = b.fresh_positions(JOINTS)
    if not check(rc == 0 and dist_deg(p, p_exit) < 0.1 and dist_deg(p, goal) > 5.0,
                 f"[GUI SIGTERM] exit {rc}; arm halted {dist_deg(p, goal):.1f} deg short of the goal, "
                 f"{dist_deg(p, p_exit):.3f} deg in the 1.5 s after exit"):
        print("".join(lines)[-1200:], flush=True)


def main():
    rclpy.init()
    events = {"stop": 0}
    probe = Node("sigint_probe")
    probe.create_subscription(String, "/trajectory_execution_event",
                              lambda m: events.__setitem__("stop", events["stop"] + (m.data == "stop")), 50)
    goals = set()  # goal ids seen by the ExecuteTrajectory server
    probe.create_subscription(GoalStatusArray, "/execute_trajectory/_action/status",
                              lambda m: goals.update(bytes(x.goal_info.goal_id.uuid) for x in m.status_list),
                              QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    ex = SingleThreadedExecutor()
    ex.add_node(probe)
    threading.Thread(target=ex.spin, daemon=True).start()
    # helper backend for set-up moves and joint monitoring (mock only, fast)
    b = ri.SamplerBackend(node_name="sigint_helper", parameter_overrides=[
        Parameter("execute_motion", value=True), Parameter("joint_names", value=JOINTS),
        Parameter("velocity_scaling", value=1.0), Parameter("acceleration_scaling", value=1.0),
        Parameter("max_velocity_scaling", value=1.0), Parameter("max_acceleration_scaling", value=1.0),
        Parameter("settle_time", value=0.05), Parameter("sample_mode", value="none")])
    b.start_spinning()
    t_end = time.time() + 15
    while time.time() < t_end:
        try:
            b.fresh_positions(JOINTS)
            break
        except RuntimeError:
            time.sleep(0.2)
    tmp = tempfile.mkdtemp()
    prof = os.path.join(tmp, "profile.yaml")
    save_profile(prof, {"move_group_name": "manipulator", "base_frame": "base_link", "tool_frame": "flange",
                        "joint_names": JOINTS, "sample_mode": "none", "settle_time": 0.05})

    def park():
        b.reset_stop()
        traj, why = b.plan_to_joints(HOME)
        return b.execute_trajectory(traj) if traj is not None else (False, why)

    for sig in (signal.SIGINT, signal.SIGTERM):
        ok, why = park()
        check(ok, f"[{sig.name}] setup: park at HOME {why}")
        centre = b.capture_centre()
        # one long move: a pose rotated 30 deg about the tool z axis (J6 travels ~30 deg)
        poses = [sampling.SamplePose(centre, (0,) * 6, True),
                 sampling.SamplePose(sampling.apply_offset(centre, (0, 0, 0, 0, 0, 30)), (0, 0, 0, 0, 0, 30))]
        st = sampling.SamplerSettings(count=2)
        b.set_samples(centre, poses, st, b.centre_joints)
        b.check_reachability()
        goal = dict(zip(b.records[1].solution.name, b.records[1].solution.position))
        path = os.path.join(tmp, "poses.yaml")
        sampling.save_pose_set(path, sampling.PoseSet(centre, st, poses, b.base_frame, b.tool_frame, b.centre_joints))
        start = b.fresh_positions(JOINTS)
        n0, g0 = events["stop"], len(goals)
        cmd = [sys.executable, "-m", "auto_handeye_calibration.cli", "--profile", prof, "--poses", path, "--execute",
               "--velocity-scaling", "0.05", "--ros-args", "-r", "__node:=sigint_cli"]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        moving, t_end = False, time.time() + 60
        while time.time() < t_end and proc.poll() is None:
            if dist_deg(b.fresh_positions(JOINTS), start) > 2.0:
                moving = True
                break
            time.sleep(0.05)
        check(moving and len(goals) > g0, f"[{sig.name}] CLI started the long move ({len(goals) - g0} goals counted)")
        time.sleep(0.5)
        p_sig = b.fresh_positions(JOINTS)
        proc.send_signal(sig)
        try:
            out, _ = proc.communicate(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
            out, _ = proc.communicate()
        p_exit = b.fresh_positions(JOINTS)
        time.sleep(1.5)
        p_after = b.fresh_positions(JOINTS)
        print(out[-800:])
        check(proc.returncode == 130, f"[{sig.name}] CLI exit code {proc.returncode} (expected 130)")
        check("software stop" in out and "not a safety stop" in out, f"[{sig.name}] CLI says it was a software stop")
        check(events["stop"] > n0, f"[{sig.name}] 'stop' published on /trajectory_execution_event ({events['stop'] - n0}x)")
        check(dist_deg(p_after, p_exit) < 0.1, f"[{sig.name}] arm stays still after the CLI exits "
              f"({dist_deg(p_after, p_exit):.3f} deg in 1.5 s)")
        short = dist_deg(p_after, goal)
        check(short > 5.0, f"[{sig.name}] arm halted {short:.1f} deg short of the goal "
              f"(moved {dist_deg(p_after, start):.1f} deg; {dist_deg(p_after, p_sig):.1f} deg after the signal)")
    park()
    gui_mid_motion(b, goals, prof, path, goal)
    park()
    early_cases(b, goals, prof, path, park)
    b.shutdown()
    print("RESULT:", "ALL PASS" if not FAILS else f"{len(FAILS)} FAILED: {FAILS}", flush=True)
    os._exit(1 if FAILS else 0)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--child"]:
        sys.exit(child(*sys.argv[2:5]))
    main()
