#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""TEST ONLY - headless end-to-end checks against a MOCK MoveIt.

Works with test/integration/crx30ia_mock_moveit.launch.py and with the vendored
``fanuc_moveit.launch.py robot_model:=crx30ia use_mock:=true``.  Drives the same
SamplerBackend the GUI uses.  Never run this against a real robot.

    python3 headless_e2e.py             # execute_motion=false: every motion path must be refused
    python3 headless_e2e.py --execute   # MOCK ONLY: plans and executes
"""
import argparse
import math
import os
import sys
import tempfile
import threading
import time

import rclpy
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import RobotTrajectory
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration as DurationMsg

from auto_handeye_calibration import ros_interface as ri
from auto_handeye_calibration.i18n import key_of, tr_msg
from auto_handeye_calibration import sampling

FAILS = []
SLOW = False
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
HOME = {"J1": 0.0, "J2": 0.3, "J3": -0.3, "J4": 0.0, "J5": -1.2, "J6": 0.0}  # non-singular parking config
THR_DEG = 90.0


def check(cond, text):
    print(("PASS " if cond else "FAIL ") + text, flush=True)
    if not cond:
        FAILS.append(text)
    return cond


def deg(x):
    return math.degrees(x)


# --------------------------------------------------------------------------- fakes
class Fakes(Node):
    """Trigger sample service, optional easy_handeye2 services, never-finishing action servers,
    a 'stale' joint_states publisher and a listener on /trajectory_execution_event."""

    def __init__(self):
        super().__init__("e2e_fakes")
        cb = ReentrantCallbackGroup()
        self.calls, self.fail_on, self.delay = 0, set(), 0.0
        self.create_service(Trigger, "/fake_take_sample", self.trigger_cb, callback_group=cb)
        self.stop_events = 0
        self.create_subscription(String, "/trajectory_execution_event", self._ev, 10, callback_group=cb)
        self.stale_pub = self.create_publisher(JointState, "/stale_joint_states", 10)
        self.move_srv = ActionServer(self, MoveGroup, "/fake_move_action", self._never, callback_group=cb,
                                     cancel_callback=lambda _g: CancelResponse.ACCEPT)
        self.exec_srv = None
        self.eh_samples = 0
        self.eh = False
        try:
            import easy_handeye2_msgs.srv as ehs

            ns = "/easy_handeye2/calibration/"
            self.create_service(ehs.TakeSample, ns + "take_sample", self.eh_take, callback_group=cb)
            self.create_service(ehs.TakeSample, ns + "get_sample_list", self.eh_list, callback_group=cb)
            self.create_service(ehs.ComputeCalibration, ns + "compute_calibration", self.eh_compute, callback_group=cb)
            self.create_service(ehs.SaveCalibration, ns + "save_calibration", self.eh_save, callback_group=cb)
            self.eh = True
        except ImportError:
            pass

    def _ev(self, msg):
        if msg.data == "stop":
            self.stop_events += 1

    def trigger_cb(self, req, res):
        self.calls += 1
        if self.delay:
            time.sleep(self.delay)
        res.success = self.calls not in self.fail_on
        res.message = f"call {self.calls}" + ("" if res.success else " (simulated failure)")
        return res

    def _never(self, goal_handle):  # accepts, ignores cancel, never finishes on its own
        while rclpy.ok() and not getattr(self, "_release", False):
            time.sleep(0.05)
        goal_handle.abort()
        return MoveGroup.Result()

    def start_exec_server(self):
        self._release = False
        self.exec_srv = ActionServer(self, ExecuteTrajectory, "/fake_execute_trajectory", self._never_exec,
                                     callback_group=ReentrantCallbackGroup(),
                                     cancel_callback=lambda _g: CancelResponse.REJECT)

    def _never_exec(self, gh):
        while rclpy.ok() and not self._release:
            time.sleep(0.05)
        gh.abort()
        return ExecuteTrajectory.Result()

    def kill_exec_server(self):
        self.exec_srv.destroy()
        self.exec_srv = None

    def eh_take(self, req, res):
        from easy_handeye2_msgs.msg import Sample

        self.eh_samples += 1
        res.samples.samples = [Sample() for _ in range(self.eh_samples)]
        return res

    def eh_list(self, req, res):
        from easy_handeye2_msgs.msg import Sample

        res.samples.samples = [Sample() for _ in range(self.eh_samples)]
        return res

    def eh_compute(self, req, res):
        res.valid = self.eh_samples >= 3
        t = res.calibration.transform
        t.translation.x, t.translation.y, t.translation.z = 0.01, -0.02, 0.15
        t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w = 0.0, 0.0, 0.7071068, 0.7071068
        res.calibration.parameters.name = "fake"
        res.calibration.parameters.calibration_type = "eye_on_base"
        return res

    def eh_save(self, req, res):
        res.success = True
        res.filepath.data = "/tmp/fake_calibration.calib"
        return res


# --------------------------------------------------------------------------- helpers
def backend(name, execute, **extra):
    # mock only: speed does not matter, so move fast (the shipped defaults stay low)
    params = {"execute_motion": execute, "velocity_scaling": 1.0, "acceleration_scaling": 1.0,
              "max_velocity_scaling": 1.0, "max_acceleration_scaling": 1.0,
              "settle_time": 0.05, "trigger_service": "/fake_take_sample"}
    params.update(extra)
    b = ri.SamplerBackend(node_name=name, parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    b.start_spinning()
    return b


def wait_js(b, timeout=5.0):
    t = time.time() + timeout
    while time.time() < t:
        if b.current_joint_state() is not None:
            return True
        time.sleep(0.05)
    return False


def rtc(b):
    """Return to centre as an operator would: new operation (clears a previous Stop), preview, execute."""
    b.reset_stop()
    return b.return_to_centre()


def move_joints(b, target):
    """Test setup motion (mock only)."""
    b.reset_stop()
    traj, why = b.plan_to_joints(target)
    if traj is None:
        return False, why
    return b.execute_trajectory(traj)


def plan_travel_deg(traj):
    """Max |q(t) - q(0)| over the path, per joint (deg; revolute)."""
    jt = traj.joint_trajectory
    p0 = jt.points[0].positions
    worst = 0.0
    for p in jt.points:
        for a, b0 in zip(p.positions, p0):
            worst = max(worst, abs(deg(a - b0)))
    return worst


def goal_err_deg(b, sol):
    tgt = dict(zip(sol.name, sol.position))
    cur = b.current_positions(b.group_joints)
    return max(abs(deg(cur[n] - tgt[n])) for n in b.group_joints)


def dist_deg(b, a, c):
    return max(abs(deg(a[n] - c[n])) for n in b.group_joints)


def gen(b, centre, n, seed, **ranges):
    st = sampling.SamplerSettings(count=n, mode="halton", seed=seed, **ranges)
    b.set_samples(centre, sampling.generate(centre, st), st)


SMALL = dict(x=(-0.04, 0.04), y=(-0.04, 0.04), z=(0.0, 0.04), rx=(-8, 8), ry=(-8, 8), rz=(-10, 10))
MED = dict(x=(-0.08, 0.05), y=(-0.06, 0.06), z=(-0.05, 0.08), rx=(-15, 15), ry=(-10, 20), rz=(-25, 25))


def fake_traj(b, seconds=5.0):
    cur = b.current_positions(b.group_joints)
    jt = JointTrajectory(joint_names=list(b.group_joints))
    jt.points = [JointTrajectoryPoint(positions=[cur[n] for n in b.group_joints], time_from_start=DurationMsg()),
                 JointTrajectoryPoint(positions=[cur[n] + 0.01 for n in b.group_joints],
                                      time_from_start=DurationMsg(sec=int(seconds)))]
    return RobotTrajectory(joint_trajectory=jt)


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--execute", action="store_true")
    ap.add_argument("--slow", action="store_true",
                    help="also run the slow cases (stale-state waits, stop mid-motion, 12-trial Stop race, "
                         "stop during settle/sample, server death / stop-ack timeouts)")
    args = ap.parse_args()
    global SLOW
    SLOW = args.slow
    print("test set:", "fast + slow" if SLOW else "fast (use --slow for the slow cases)")
    rclpy.init()
    fakes = Fakes()
    fx = MultiThreadedExecutor(num_threads=6)
    fx.add_node(fakes)
    threading.Thread(target=fx.spin, daemon=True).start()

    b = backend("hps_main", args.execute)  # joint_names empty -> derived from MoveIt
    check(wait_js(b), "joint_states received")
    time.sleep(1.0)
    # group joints derived from a plan_only request (joint_names left empty)
    try:
        names = b.ensure_group_joints()
        check(sorted(names) == JOINTS, f"group joints derived from MoveIt: {names}")
    except RuntimeError as exc:
        check(False, f"group joint derivation: {exc}")
    check(set(JOINTS) <= set(b.joint_types), f"joint limits read from robot_description ({len(b.joint_types)} joints)")

    if args.execute:
        ok, why = move_joints(b, HOME)
        check(ok, f"setup: park arm at non-singular HOME config: {why}")

    plans = []
    orig_plan = b.plan

    def plan_rec(i):
        r = orig_plan(i)
        t = b.records[i].trajectory
        if t is not None:
            plans.append((i, t))
        return r

    b.plan = plan_rec

    # ---------------------------------------------------------------- centre + reachability
    centre = b.capture_centre()
    cj = dict(b.centre_joints)
    print("centre:", [round(v, 4) for v in centre.position], "joints deg:", {k: round(deg(v), 1) for k, v in cj.items()})
    gen(b, centre, 10, 1, **MED)
    c = b.check_reachability()
    print("reachability", c)
    for i, r in enumerate(b.snapshot()):
        print(f"  #{i:2d} {r.status:11s} {r.reason}")
    reach = [i for i, r in enumerate(b.snapshot()) if r.ik_ok]
    check(len(reach) >= 4, f"precondition: >= 4 reachable poses ({len(reach)})")
    check(b.snapshot()[0].sample.is_centre and b.snapshot()[0].ik_ok, "centre first and reachable")
    check(dist_deg(b, dict(zip(b.centre_solution.name, b.centre_solution.position)), cj) < 2.0,
          "centre IK solution equals recorded centre configuration")

    # stopped reachability check resets the remaining rows (B6)
    def stop_at_3(i, _r):
        if i == 3:
            b.stop()
    c = b.check_reachability(progress=stop_at_3)
    recs = b.snapshot()
    check(c.get("stopped") == 1 and all(r.status == ri.UNCHECKED and r.solution is None and not r.ik_ok
                                         for r in recs[4:]) and recs[3].ik_ok,
          "Stop during reachability check resets the unchecked rows")
    b.reset_stop()
    b.check_reachability()

    far = sampling.apply_offset(centre, (3.0, 0, 0, 0, 0, 0))
    sol, why = b.compute_ik(far, cj)
    check(sol is None and "IK" in why, f"far pose rejected: {why}")

    targets = [i for i in reach if i != 0][:3]
    ok, why = b.plan(targets[0])
    check(ok, f"plan #{targets[0]} (preview): {why}")

    if SLOW:
        # stale joint states (B9): separate backend fed by a topic that stops publishing
        bs = backend("hps_stale", True, joint_states_topic="/stale_joint_states", joint_names=JOINTS,
                     joint_state_max_age=0.5)
        cur = b.current_positions(JOINTS)
        fakes.stale_pub.publish(JointState(name=JOINTS, position=[cur[n] for n in JOINTS]))
        time.sleep(1.2)
        traj, why = bs.plan_to_joints(cur)
        check(traj is None and key_of(why) == "m.js_stale", f"stale /joint_states: plan refused: {why}")
        ok, why = bs.execute_trajectory(b.records[targets[0]].trajectory)
        check(not ok and key_of(why) == "m.js_stale", f"stale /joint_states: execute refused: {why}")
        bs.shutdown()

    round2_checks(b, centre, cj)

    if not args.execute:
        run_noexec(b, fakes, targets)
    else:
        run_exec(b, fakes, centre, cj, targets, plans)

    # all pose plans: no joint travels more than the jump threshold (no needless wraps)
    worst = max((plan_travel_deg(t) for _, t in plans), default=0.0)
    check(len(plans) > 0 and worst <= THR_DEG, f"{len(plans)} pose plans, max joint travel {worst:.1f} deg <= {THR_DEG}")

    b.shutdown()
    fx.shutdown()
    rclpy.shutdown()
    print("RESULT:", "ALL PASS" if not FAILS else f"{len(FAILS)} FAILED: {FAILS}")
    sys.exit(1 if FAILS else 0)


def set_box(b, add, pos=(0.55, 0.45, 0.75), size=(0.25, 0.25, 0.6)):
    """Add / remove a collision box in the planning scene (mock only)."""
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene
    from geometry_msgs.msg import Pose as PoseMsg
    from shape_msgs.msg import SolidPrimitive

    cli = b.create_client(ApplyPlanningScene, "/apply_planning_scene")
    if not cli.wait_for_service(timeout_sec=5.0):
        return False
    co = CollisionObject(id="e2e_box", operation=CollisionObject.ADD if add else CollisionObject.REMOVE)
    co.header.frame_id = b.base_frame
    if add:
        co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        pm = PoseMsg()
        pm.position.x, pm.position.y, pm.position.z = pos
        pm.orientation.w = 1.0
        co.primitive_poses = [pm]
    sc = PlanningScene(is_diff=True)
    sc.world.collision_objects = [co]
    res = b._wait(cli.call_async(ApplyPlanningScene.Request(scene=sc)), 10.0, stoppable=False)
    return res is not None and res.success


def excursion_deg(traj, start, goal, names):
    """Independent recomputation: worst excursion (deg) of any joint beyond its [start, goal] span."""
    jt = traj.joint_trajectory
    worst = 0.0
    for n in names:
        k = jt.joint_names.index(n)
        lo, hi = min(start[n], goal[n]), max(start[n], goal[n])
        for p in jt.points:
            v = p.positions[k]
            worst = max(worst, math.degrees(max(lo - v, v - hi, 0.0)))
    return worst


def user_range_cases(centre, cj):
    """User joint ranges and weighted IK; plus a J6 +-90 deg range on the CRX-30iA."""
    bu = backend("hps_r2_user", False, joint_names=JOINTS, joint_limits_override=["J6:-15:15"],
                 joint_weights=["J6:4", "J1:0.5"], ik_extra_seeds=2)
    wait_js(bu)
    time.sleep(1.0)
    check(key_of(bu.override_summary()) == "m.overrides" and "J6 [-15, 15]" in bu.override_summary(),
          f"user range / weights summary for the GUI: {bu.override_summary()}")
    c_u = bu.capture_centre()
    j6c = math.degrees(bu.centre_joints["J6"])
    st = sampling.SamplerSettings(x=(0, 0), y=(0, 0), z=(0, 0), rx=(0, 0), ry=(0, 0), rz=(-40, 40), mode="grid",
                                  grid_levels=9)
    bu.set_samples(c_u, sampling.generate(c_u, st), st)
    bu.check_reachability()
    sols1 = [None if r.solution is None else tuple(round(v, 9) for v in r.solution.position) for r in bu.snapshot()]
    rows = bu.snapshot()
    ok_rows = [r for r in rows if r.ik_ok]
    j6 = [math.degrees(dict(zip(r.solution.name, r.solution.position))["J6"]) for r in ok_rows]
    rejected = [r for r in rows if r.status == ri.UNREACHABLE]
    print(f"  user range J6 [-15, 15] (centre J6 {j6c:.1f}): accepted J6 {[round(v, 1) for v in j6]}, "
          f"rejected {[tr_msg(r.reason)[:80] for r in rejected][:3]}")
    check(ok_rows and all(-15.001 <= v <= 15.001 for v in j6), "user range: every accepted IK solution keeps J6 in [-15, 15]")
    check(any("user range" in str(r.reason) for r in rejected),
          "user range: poses that need J6 outside the range are rejected naming the user range")
    check(all(key_of(r.reason) == "m.ik_choice" for r in ok_rows if not r.sample.is_centre),
          f"weighted IK: chosen solution and weighted cost reported ({tr_msg(ok_rows[-1].reason)})")
    bu.check_reachability()
    sols2 = [None if r.solution is None else tuple(round(v, 9) for v in r.solution.position) for r in bu.snapshot()]
    check(sols1 == sols2, "weighted IK: deterministic (same solutions on a second check)")
    k = next(i for i, r in enumerate(bu.snapshot()) if r.ik_ok and not r.sample.is_centre)
    okp, whyp = bu.plan(k)
    if okp:
        t = bu.records[k].trajectory
        jj = t.joint_trajectory.joint_names.index("J6")
        check(all(-15.001 <= math.degrees(p.positions[jj]) <= 15.001 for p in t.joint_trajectory.points),
              "user range: every point of the stored plan keeps J6 in [-15, 15]")
    bu.shutdown()
    bw = backend("hps_r2_warn", False, joint_names=JOINTS, joint_limits_override=[f"J6:{j6c + 10:.1f}:{j6c + 20:.1f}"])
    wait_js(bw)
    time.sleep(1.0)
    bw.capture_centre()
    check(key_of(bw.centre_warning) == "m.centre_outside_user_limit",
          f"centre capture warns when the parked configuration is outside a user range: {bw.centre_warning}")
    bw.shutdown()

    # FANUC example profile: J6 limited to +-90 deg
    b9 = backend("hps_r2_j6_90", False, joint_names=JOINTS, joint_limits_override=["J6:-90:90"])
    wait_js(b9)
    time.sleep(1.0)
    c9 = b9.capture_centre()
    st = sampling.SamplerSettings(x=(0, 0), y=(0, 0), z=(0, 0), rx=(0, 0), ry=(0, 0), rz=(-170, 170), mode="grid",
                                  grid_levels=9)
    b9.set_samples(c9, sampling.generate(c9, st), st)
    b9.check_reachability()
    rows = b9.snapshot()
    acc = [r for r in rows if r.ik_ok]
    rej = [r for r in rows if r.status == ri.UNREACHABLE]
    j6 = [math.degrees(dict(zip(r.solution.name, r.solution.position))["J6"]) for r in acc]
    print(f"  J6 +-90 (centre J6 {math.degrees(b9.centre_joints['J6']):.1f}): accepted rz "
          f"{[round(r.sample.offset[5]) for r in acc]} J6 {[round(v, 1) for v in j6]}; rejected "
          f"{[(round(r.sample.offset[5]), tr_msg(r.reason)[:70]) for r in rej]}")
    check(acc and all(-90.001 <= v <= 90.001 for v in j6), "J6 +-90: every accepted IK solution keeps J6 in [-90, 90]")
    check(any("J6" in str(r.reason) and "user range [-90.0, 90.0]" in str(r.reason) for r in rej) and
          all("user range" in str(r.reason) or key_of(r.reason) != "m.joint_jump" or abs(r.sample.offset[5]) < 90
              for r in rej),
          "J6 +-90: poses that need J6 beyond +-90 are rejected with the joint-limit reason")
    planned = 0
    for i, r in enumerate(b9.snapshot()):
        if r.ik_ok and not r.sample.is_centre:
            okp, _ = b9.plan(i)
            t = b9.records[i].trajectory
            if okp and t is not None:
                jj = t.joint_trajectory.joint_names.index("J6")
                planned += 1
                if not all(-90.001 <= math.degrees(p.positions[jj]) <= 90.001 for p in t.joint_trajectory.points):
                    check(False, f"J6 +-90: stored plan #{i} leaves the range")
    check(planned > 0, f"J6 +-90: no accepted plan leaves [-90, 90] ({planned} plans checked point by point)")
    b9.shutdown()


def round2_checks(b, centre, cj):
    """Review round 2: items 3 (path checks), 4 (centre joints), 11 (new centre resets rows), 12 (joint names)."""
    # 11: capturing a new centre invalidates all rows
    b.check_reachability()
    check(any(r.ik_ok for r in b.snapshot()), "item 11 precondition: rows checked")
    b.capture_centre()
    recs = b.snapshot()
    check(all(r.status == ri.UNCHECKED and r.solution is None and r.trajectory is None and not r.ik_ok for r in recs),
          "item 11: capture_centre resets every pose row (no stale IK solution stays executable)")
    # 4: centre joints must name exactly the group joints
    samples = [r.sample for r in recs]
    for label, bad in (("other robot's names", {f"joint_{i}": 0.0 for i in range(1, 7)}),
                       ("J6 missing", {k: v for k, v in cj.items() if k != "J6"})):
        try:
            b.set_samples(centre, samples, b.settings, bad)
            check(False, f"item 4: centre joints with {label} rejected")
        except RuntimeError as exc:
            check(key_of(exc) == "m.centre_joints_mismatch", f"item 4: centre joints with {label} rejected: {exc}")
    b.centre_joints = {k: v for k, v in cj.items() if k != "J6"}  # bypassing set_samples is caught before use
    try:
        b.check_reachability()
        check(False, "item 4: check refuses a centre configuration without J6")
    except RuntimeError as exc:
        check(key_of(exc) == "m.centre_joints_mismatch", "item 4: check refuses a centre configuration without J6")
    ok, why = b.plan_centre()
    check(not ok and key_of(why) == "m.centre_joints_mismatch", "item 4: return-to-centre preview refuses it too")
    b.set_samples(centre, samples, b.settings, cj)
    b.check_reachability()
    # 12: joint_names override must match the SRDF group; unknown group fails closed
    bj = backend("hps_r2_names", False, joint_names=JOINTS[:5])
    try:
        bj.ensure_group_joints()
        check(False, "item 12: joint_names override missing J6 rejected")
    except RuntimeError as exc:
        check(key_of(exc) == "m.joint_names_mismatch", f"item 12: joint_names override missing J6 rejected: {exc}")
    bj.shutdown()
    bg = backend("hps_r2_group", False, move_group_name="no_such_group")
    time.sleep(1.0)
    try:
        bg.fresh_positions()
        check(False, "item 12: no group joints -> fail closed")
    except RuntimeError as exc:
        check(key_of(exc) == "m.no_group_joints", "item 12: no group joints -> staleness / near-centre checks fail closed")
    traj, why = bg.plan_to_joints({n: 0.0 for n in JOINTS})
    check(traj is None and key_of(why) == "m.no_group_joints", "item 12: no group joints -> no (empty) joint goal is sent")
    bg.shutdown()
    # 3: every plan is validated; compare the validator with an independent excursion computation on real
    # MoveIt plans around an obstacle
    added = set_box(b, True)
    check(added, "item 3: obstacle added to the planning scene")
    start = b.fresh_positions(JOINTS)
    seen = {"ok": 0, "rejected": 0, "consistent": 0, "n": 0}
    for dj1 in (60, -60, 60, -60, 45, -45):
        goal = dict(start)
        goal["J1"] = start["J1"] + math.radians(dj1)
        traj, why = b.plan_to_joints(goal)
        if traj is None:
            continue
        seen["n"] += 1
        bad = b.check_trajectory(traj, goal, near_centre=False, check_move=False)
        exc = excursion_deg(traj, dict(zip(traj.joint_trajectory.joint_names, traj.joint_trajectory.points[0].positions)),
                            goal, JOINTS)
        seen["rejected" if bad is not None else "ok"] += 1
        if (exc > b.thr.excursion_deg) == (bad is not None and key_of(bad) in ("m.path_excursion", "m.path_limit")) \
                or (bad is not None and exc <= b.thr.excursion_deg):
            seen["consistent"] += 1
        print(f"  J1 {dj1:+d} deg: max excursion {exc:.1f} deg -> {bad or 'accepted'}")
    set_box(b, False)
    check(seen["n"] >= 3 and seen["consistent"] == seen["n"],
          f"item 3: path validator agrees with an independent excursion check on {seen['n']} real plans "
          f"around an obstacle ({seen['ok']} accepted, {seen['rejected']} rejected)")
    # user joint ranges + weighted IK preference (control settings). Needs a non-singular centre: near the
    # wrist singularity (J5 ~ 0, the vendor mock's start pose in no-exec runs) KDL falls back to random
    # restarts, so IK results are not reproducible there.
    if abs(math.degrees(cj["J5"])) < 10.0:
        print(f"SKIP user range / weighted IK cases: centre J5 = {math.degrees(cj['J5']):.1f} deg (wrist singularity)")
    else:
        user_range_cases(centre, cj)

    # plans stored by plan() always pass the validator
    k = next((i for i, r in enumerate(b.snapshot()) if r.ik_ok and not r.sample.is_centre), None)
    if k is None:
        print("SKIP item 3 plan() check: no reachable non-centre pose from this centre")
        return
    ok, why = b.plan(k)
    t = b.records[k].trajectory
    check((ok and t is not None and b.check_trajectory(t, dict(zip(b.records[k].solution.name,
                                                                       b.records[k].solution.position))) is None)
          or (not ok and t is None), f"item 3: plan() stores only validated trajectories ({why})")


def run_noexec(b, fakes, targets):
    sent = []
    orig = b._exec.send_goal_async
    b._exec.send_goal_async = lambda *x, **k: sent.append(1) or orig(*x, **k)
    js0 = b.current_positions(JOINTS)
    traj = b.records[targets[0]].trajectory
    for fn, name in ((lambda: b.execute(targets[0]), "execute"),
                     (lambda: b.execute_trajectory(traj), "execute_trajectory"),
                     (b.run_all, "run_all"), (b.return_to_centre, "return_to_centre"),
                     (b.execute_centre, "execute_centre")):
        try:
            fn()
            check(False, f"{name} refused with execute_motion=false")
        except ri.ExecutionRefused:
            check(True, f"{name} refused with execute_motion=false")
    ok, why = b.plan_centre()
    check(ok, f"return-to-centre preview allowed with execute_motion=false: {why}")
    check(not sent, "no ExecuteTrajectory goal was sent")
    n0 = fakes.stop_events
    b.stop()
    time.sleep(0.5)
    check(fakes.stop_events == n0, "Stop with no goal in flight publishes no 'stop' event")
    b.reset_stop()
    js1 = b.current_positions(JOINTS)
    moved = max(abs(js1[n] - js0[n]) for n in JOINTS)
    check(moved < 1e-6, f"/joint_states unchanged (max diff {moved:.2e} rad)")


def run_exec(b, fakes, centre, cj, targets, plans):
    # ---- single executions
    for i in targets:
        if i != targets[0]:
            ok, why = b.plan(i)
            check(ok, f"plan #{i}: {why}")
        ok, why = b.execute(i)
        err = goal_err_deg(b, b.snapshot()[i].solution)
        check(ok and err < 0.5, f"execute #{i}: {why}; /joint_states vs IK max err {err:.4f} deg")
    i, j = targets[0], targets[1]
    b.plan(i)
    b.plan(j)
    b.execute(j)
    ok, why = b.execute(i)
    check(not ok and key_of(why) == "m.start_mismatch", f"stale previewed plan refused: {why}")
    ok, why = b.execute(i)
    check(not ok and key_of(why) == "m.no_plan", f"unplanned pose refused: {why}")
    b.plan(i)
    b.records[i].plan_time -= 1000.0
    ok, why = b.execute(i)
    check(not ok and key_of(why) == "m.plan_expired", f"plan older than plan_max_age refused: {why}")

    # ---- unreachable pose refused
    far = sampling.SamplePose(sampling.apply_offset(centre, (3.0, 0, 0, 0, 0, 0)), (3.0, 0, 0, 0, 0, 0))
    samples = sampling.generate(centre, sampling.SamplerSettings(count=3, mode="halton", seed=3, **SMALL)) + [far]
    b.set_samples(centre, samples)
    b.check_reachability()
    k = len(samples) - 1
    sent = []
    orig = b._exec.send_goal_async
    b._exec.send_goal_async = lambda *x, **kw: sent.append(1) or orig(*x, **kw)
    okp, whyp = b.plan(k)
    ok, why = b.execute(k)
    b._exec.send_goal_async = orig
    check(b.records[k].status == ri.UNREACHABLE and not okp and not ok and not sent,
          f"unreachable pose: plan refused ({whyp}), execute refused ({why}), no goal sent")

    # ---- return to centre: preview then execute
    ok, why = b.plan_centre()
    check(ok and b.centre_plan is not None, f"return-to-centre preview: {why}")
    ok, why = b.execute_centre()
    check(ok and dist_deg(b, b.current_positions(JOINTS), cj) < 0.5, f"return-to-centre execute: {why}")
    ok, why = b.execute_centre()
    check(not ok and key_of(why) == "m.preview_centre_first", f"return-to-centre without a fresh preview refused: {why}")

    # ---- run all, automatic, sample failure on call 2 continues
    b.set_sample_mode("trigger")
    fakes.calls, fakes.fail_on = 0, {2}
    gen(b, centre, 5, 5, **SMALL)
    b.check_reachability()
    n_exec = sum(1 for r in b.snapshot() if r.ik_ok)
    check(n_exec >= 3, f"precondition: >= 3 reachable poses for run_all ({n_exec})")
    summary = b.run_all()
    print("run_all auto summary:", summary)
    for k2, r in enumerate(b.snapshot()):
        print(f"  #{k2} {r.status:13s} {r.reason}")
    check(summary == {"done": n_exec - 1, "failed": 0, "skipped": 5 - n_exec, "sample_failed": 1, "stopped": 0}
          and fakes.calls == n_exec, f"auto run continues after a sample failure (service calls={fakes.calls})")

    # ---- step-confirm with confirm-before-move
    rtc(b)
    b.check_reachability()
    script = iter([("before", "go"), ("after", "sample"), ("before", "skip"), ("before", "go"), ("after", "skip"),
                   ("before", "go"), ("after", "stop")])
    seen, stored = [], []

    def waiting(i, phase):
        exp_phase, decision = next(script)
        seen.append((i, phase, exp_phase))
        if phase == "before":  # the plan Execute will run is the one stored on the record
            stored.append(b.records[i].trajectory is not None)
        threading.Timer(0.2, lambda: b.operator_respond(decision)).start()

    fakes.calls, fakes.fail_on = 0, set()
    summary = b.run_all(step_confirm=True, confirm_before_move=True, waiting=waiting)
    print("run_all step summary:", summary, "seen:", seen)
    check(all(p == e for _, p, e in seen) and len(seen) == 7 and all(stored)
          and summary["done"] == 1 and summary["skipped"] >= 2 and summary["stopped"] == 1 and fakes.calls == 1,
          "step-confirm before/after: go/sample/skip/stop honoured, stop while waiting ends the run")

    if SLOW:
        # ---- stop during motion: long joint move, Stop at 30 % of its duration
        rtc(b)
        b.check_reachability()
        far_i = max((k2 for k2, r in enumerate(b.snapshot()) if r.ik_ok), key=lambda k2: b.snapshot()[k2].max_jump_deg or 0)
        b.set_scaling(0.05, 0.05)
        start = b.current_positions(JOINTS)
        goal = dict(start)
        goal["J1"] = start["J1"] + math.radians(40)
        traj, why = b.plan_to_joints(goal)
        dur = traj.joint_trajectory.points[-1].time_from_start.sec if traj else 0
        check(traj is not None and dur >= 3, f"stop-test plan: J1 +40 deg, {dur} s {why}")
        if traj is not None:
            threading.Timer(0.3 * dur, b.stop).start()
            ok, why = b.execute_trajectory(traj)
            time.sleep(0.3)
            cur = b.current_positions(JOINTS)
            moved, short = deg(cur["J1"] - start["J1"]), deg(goal["J1"] - cur["J1"])
            time.sleep(1.0)
            moved2 = deg(b.current_positions(JOINTS)["J1"] - start["J1"])
            check(not ok and key_of(why) == "m.exec_failed" and "PREEMPTED" in why and moved > 1.0 and short > 5.0 and abs(moved2 - moved) < 0.3,
                  f"stop during motion: {why}; J1 moved {moved:.2f} deg, {short:.2f} deg short of goal, "
                  f"{moved2 - moved:+.2f} deg in the next 1 s")
        b.reset_stop()
        b.set_scaling(1.0, 1.0)

        # ---- lost-Stop race: stop injected right before / right after the goal is sent
        rtc(b)
        races = {"before_send": [0, 0], "after_send": [0, 0]}
        for trial in range(12):
            variant = "before_send" if trial % 2 == 0 else "after_send"
            b.reset_stop()
            b.check_reachability() if trial == 0 else None
            k2 = targets[trial % 2] if trial % 4 < 2 else far_i
            okp, _ = b.plan(k2)
            if not okp:
                continue
            orig = b._exec.send_goal_async

            def send(*x, _o=orig, _v=variant, **kw):
                if _v == "before_send":
                    b.stop()
                    return _o(*x, **kw)
                fut = _o(*x, **kw)
                fut.add_done_callback(lambda _f: b.stop())
                return fut

            b._exec.send_goal_async = send
            sol = b.snapshot()[k2].solution
            ok, why = b.execute(k2)
            b._exec.send_goal_async = orig
            time.sleep(0.4)
            reached = goal_err_deg(b, sol) < 0.5
            races[variant][0] += 1
            races[variant][1] += 0 if (not ok and not reached) else 1
            b.reset_stop()
            rtc(b)
        print("race trials [n, bad]:", races)
        check(all(v[0] >= 4 and v[1] == 0 for v in races.values()),
              f"lost-Stop race: no trial reached its goal after Stop ({races})")
        b.set_scaling(1.0, 1.0)

        # ---- stop during settle and during sample
        b.reset_stop()
        rtc(b)
        b.check_reachability()
        b.settle_time = 3.0
        orig_exec = b.execute

        def exec_then_stop(i):
            r = orig_exec(i)
            threading.Timer(0.5, b.stop).start()
            return r

        b.execute = exec_then_stop
        t0 = time.time()
        summary = b.run_all()
        dt = time.time() - t0
        b.execute = orig_exec
        check(summary["stopped"] == 1 and dt < 0.5 + 3.0, f"stop during settle returns promptly ({dt:.1f} s, {summary})")
        b.settle_time = 0.05
        rtc(b)
        b.check_reachability()
        fakes.delay = 5.0
        orig_take = b.take_sample

        def take_then_stop():
            threading.Timer(0.5, b.stop).start()
            return orig_take()

        b.take_sample = take_then_stop
        t0 = time.time()
        summary = b.run_all()
        t_stop = time.time() - t0
        b.take_sample = orig_take
        fakes.delay = 0.0
        check(summary["stopped"] == 1 and summary["sample_failed"] == 0, f"stop during sample ends the run ({summary})")
        check(t_stop < 5.0, f"stop during sample returns before the 5 s service delay ({t_stop:.1f} s total)")
        b.reset_stop()

        # ---- stop during planning, server disappearing, server ignoring stop (fake action servers)
        fakes.start_exec_server()
        bf = backend("hps_fake", True, joint_names=JOINTS, move_group_action="/fake_move_action",
                     execute_action="/fake_execute_trajectory", stop_ack_timeout=2.0)
        wait_js(bf)
        threading.Timer(0.5, bf.stop).start()
        t0 = time.time()
        traj, why = bf.plan_to_joints(b.current_positions(JOINTS))
        check(traj is None and key_of(why) == "m.stopped" and time.time() - t0 < 1.5, f"stop during planning: {why} ({time.time()-t0:.1f} s)")
        bf.reset_stop()
        threading.Timer(1.0, fakes.kill_exec_server).start()
        t0 = time.time()
        ok, why = bf.execute_trajectory(fake_traj(bf))
        dt = time.time() - t0
        check(not ok and key_of(why) == "m.exec_server_gone" and "E-stop" in why and dt < 4.0, f"execute server vanished mid-run: {why} ({dt:.1f} s)")
        fakes.start_exec_server()
        time.sleep(0.5)
        threading.Timer(1.0, bf.stop).start()
        t0 = time.time()
        ok, why = bf.execute_trajectory(fake_traj(bf))
        dt = time.time() - t0
        check(not ok and key_of(why) == "m.stop_no_ack" and "E-stop" in why and dt < 1.0 + 2.0 + 1.0,
              f"server ignores stop: Stop returns after stop_ack_timeout: {why} ({dt:.1f} s)")
        fakes._release = True
        bf.shutdown()

    # ---- centre flip (B1): arm moved to another configuration, centre configuration is kept
    b.reset_stop()
    rtc(b)
    yaml_path = os.path.join(tempfile.mkdtemp(), "set.yaml")
    sampling.save_pose_set(yaml_path, sampling.PoseSet(centre, b.settings, [r.sample for r in b.snapshot()],
                                                       b.base_frame, b.tool_frame, b.centre_joints))
    flipped = dict(cj)
    flipped["J1"] = cj["J1"] + math.radians(150)
    flipped["J6"] = cj["J6"] + math.radians(150)
    ok, why = move_joints(b, flipped)
    check(ok, f"setup: move arm to a different configuration (J1/J6 +150 deg): {why}")
    ps = sampling.load_pose_set(yaml_path)
    b.set_samples(ps.centre, ps.samples, ps.settings, ps.centre_joints)
    check(ps.centre_joints is not None and dist_deg(b, ps.centre_joints, cj) < 1e-9, "centre joints round-trip via YAML")
    b.check_reachability()
    csol = dict(zip(b.centre_solution.name, b.centre_solution.position))
    check(dist_deg(b, csol, cj) < 2.0, f"centre IK seeded from the recorded configuration, not the current one "
          f"(diff {dist_deg(b, csol, cj):.2f} deg; current differs by {dist_deg(b, b.current_positions(JOINTS), cj):.0f} deg)")
    try:
        b.run_all()
        check(False, "run_all refused when the arm is far from the centre configuration")
    except ri.ExecutionRefused as exc:
        check(key_of(exc) == "m.far_from_centre", f"run_all refused away from centre configuration: {exc}")
    k2 = next(k3 for k3, r in enumerate(b.snapshot()) if r.ik_ok and not r.sample.is_centre)
    n_plans = len(plans)
    okp, whyp = b.plan(k2)  # the long path from the far configuration fails the path checks (item 3)
    del plans[n_plans:]
    check(not okp and key_of(whyp) in ("m.path_far_from_centre", "m.move_too_long"),
          f"plan from a far configuration is not stored as executable: {whyp}")
    ok, why = b.execute(k2)
    check(not ok and key_of(why) in ("m.far_from_centre", "m.no_plan"),
          f"single execute refused away from centre configuration: {why}")
    # even with a plan injected, execute() itself refuses away from the centre configuration
    traj, _ = b.plan_to_joints(dict(zip(b.records[k2].solution.name, b.records[k2].solution.position)))
    if traj is not None:
        b.records[k2].trajectory, b.records[k2].plan_time = traj, time.monotonic()
        ok, why = b.execute(k2)
        check(not ok and key_of(why) == "m.far_from_centre", f"execute() refuses away from the centre: {why}")
    ps1 = sampling.pose_set_from_dict({**sampling.pose_set_to_dict(ps.centre, ps.settings, ps.samples), "version": 1})
    b.set_samples(ps1.centre, ps1.samples, ps1.settings, None)
    b.centre_joints = None
    try:
        b.check_reachability()
        check(False, "v1 set without centre joints refused while arm is away from centre")
    except RuntimeError as exc:
        check(key_of(exc) == "m.centre_joints_unknown_away", f"v1 set without centre joints, arm away: {exc}")
    b.centre_joints = dict(cj)
    ok, why = rtc(b)
    check(ok and dist_deg(b, b.current_positions(JOINTS), cj) < 0.5, f"return to centre from flipped config: {why}")

    # ---- easy_handeye2 hook + compute / save calibration (fake server)
    if fakes.eh:
        b.set_sample_mode("easy_handeye2")
        b.set_samples(centre, sampling.generate(centre, sampling.SamplerSettings(count=4, mode="halton", seed=7, **SMALL)), None, cj)
        b.check_reachability()
        summary = b.run_all()
        ok, text = b.compute_calibration()
        print(text)
        check(summary["done"] >= 3 and ok and key_of(text) == "m.eh_result" and text.params["n"] == fakes.eh_samples and "0.1500" in text,
              f"easy_handeye2: {summary['done']} samples taken, compute_calibration reports transform + count")
        ok, text = b.save_calibration()
        check(ok and key_of(text) == "m.eh_saved" and "fake_calibration" in text, f"easy_handeye2 save_calibration: {text}")
        b.set_sample_mode("none")
    else:
        print("SKIP easy_handeye2 checks (easy_handeye2_msgs not importable)")

    # ---- wrap: wrist joint J6 near the +-180 boundary, then near its +225 limit
    rtc(b)
    wrap_case(b, plans, "J6 near +180", math.radians(178.0), expect_cross=True)
    wrap_case(b, plans, "J6 near +225 limit", math.radians(220.0), expect_cross=False, rz_max=25.0)
    ok, why = move_joints(b, HOME)
    check(ok, f"cleanup: back to HOME: {why}")


def wrap_case(b, plans, label, j6, expect_cross, rz_max=15.0):
    target = dict(HOME)
    target["J6"] = j6
    ok, why = move_joints(b, target)
    if not check(ok, f"[{label}] setup move: {why}"):
        return
    centre = b.capture_centre()
    cj = dict(b.centre_joints)
    rz = dict(SMALL)
    rz.update(x=(0, 0), y=(0, 0), z=(0, 0), rx=(0, 0), ry=(0, 0), rz=(-rz_max, rz_max))
    st = sampling.SamplerSettings(count=9, mode="grid", grid_levels=9, **rz)
    b.set_samples(centre, sampling.generate(centre, st), st)
    b.check_reachability()
    recs = b.snapshot()
    j6v = []
    bad = []
    for r in recs:
        if r.solution is None:
            continue
        v = dict(zip(r.solution.name, r.solution.position))["J6"]
        j6v.append((r.sample.offset[5], deg(v), r.status, r.reason))
        if r.ik_ok and abs(deg(v - cj["J6"])) > rz_max + 1.0:
            bad.append((r.sample.offset[5], deg(v)))
    print(f"[{label}] centre J6 {deg(cj['J6']):.1f}; (rz, J6, status):",
          [(round(a, 1), round(v, 1), s) for a, v, s, _ in j6v])
    check(not bad, f"[{label}] every accepted IK solution keeps J6 within 16 deg of the centre (no 360 deg flips): {bad}")
    over = [x for x in j6v if x[1] > 225.0 + 1e-6 or x[1] < -225.0 - 1e-6]
    check(not over, f"[{label}] no IK solution outside the J6 limits")
    if expect_cross:
        check(any(v > 180.0 for _, v, s, _ in j6v if s == ri.REACHABLE),
              f"[{label}] solutions past +180 kept as >180 (not wrapped to -180)")
    else:
        rej = [r for r in recs if r.status == ri.UNREACHABLE]
        acc = [r for r in recs if r.ik_ok]
        # with J6 at 220 deg and limit 225 deg, offsets that need J6 > 225 must be rejected (IK finds no
        # in-limit solution, or the only in-limit equivalent is a ~360 deg turn -> joint-jump rejection)
        check(len(acc) >= 3 and len(rej) >= 1 and all(x[1] <= 225.0 for x in j6v if x[2] == ri.REACHABLE),
              f"[{label}] {len(acc)} poses accepted inside the limit, {len(rej)} rejected "
              f"(rz {[round(r.sample.offset[5], 1) for r in rej]}: {sorted(set(r.reason.split(':')[0] for r in rej))})")
    for i in [k for k, r in enumerate(recs) if r.ik_ok][-2:]:
        ok, why = b.plan(i)
        if ok:
            t = b.records[i].trajectory
            check(plan_travel_deg(t) <= rz_max + 5.0, f"[{label}] plan #{i} max joint travel {plan_travel_deg(t):.1f} deg")
            ok, why = b.execute(i)
            check(ok, f"[{label}] execute #{i}: {why}")
            rtc(b)


if __name__ == "__main__":
    main()
