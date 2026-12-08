#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""TEST ONLY (MOCK robot): full built-in pipeline against a mock MoveIt.

simulated camera (renders the board from the live robot TF, known ground truth)
  -> fiducial_detector node (this package) -> TF camera->marker + status
  -> SamplerBackend (sample_mode=builtin): run all poses, sample, solve
  -> compare with ground truth; save; calibration_publisher -> static TF; CLI dry-run / recompute.

Runs eye_on_base and eye_in_hand.  Never run against a real robot.
"""
import math
import os
import subprocess
import sys
import tempfile
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from auto_handeye_calibration import fiducial as fd
from auto_handeye_calibration import handeye_solver as hs
from auto_handeye_calibration import ros_interface as ri
from auto_handeye_calibration.i18n import key_of
from auto_handeye_calibration import sampling
from auto_handeye_calibration.calibration_publisher import CalibrationPublisher
from auto_handeye_calibration.fiducial_node import FiducialNode

FAILS = []
INPROCESS = False
JOINTS = ["J1", "J2", "J3", "J4", "J5", "J6"]
HOME = {"J1": 0.0, "J2": 0.3, "J3": -0.3, "J4": 0.0, "J5": -1.2, "J6": 0.0}
W, H = 1280, 960
K = np.array([[1000.0, 0, 640.5], [0, 1000.0, 479.5], [0, 0, 1]])
D = np.array([0.08, -0.05, 0.0005, -0.0003, 0.01, 0.06, -0.04, 0.008])
TARGET = dict(type="grid", dictionary="DICT_APRILTAG_36h11", rows=4, cols=5, marker_size=0.03, separation=0.008,
              min_markers=4, max_reprojection_px=1.0)


def check(cond, text):
    print(("PASS " if cond else "FAIL ") + text, flush=True)
    if not cond:
        FAILS.append(text)
    return cond


def T_of(rv, t):
    return hs.make_T(hs.from_rotvec(rv), t)


class SimCamera(Node):
    """Publishes bgra8 images + rational_polynomial CameraInfo of the target, rendered at the robot's TF."""

    def __init__(self, base, eff):
        super().__init__("sim_camera")
        self.base, self.eff = base, eff
        self.sim = fd.ViewSimulator(fd.TargetConfig(**TARGET), K, D, W, H, px_per_m=6000.0)
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self, spin_thread=False)
        self.img_pub = self.create_publisher(Image, "/sim_camera/image_raw", 5)
        self.info_pub = self.create_publisher(CameraInfo, "/sim_camera/camera_info", 5)
        self.setup = None
        self.paused = False
        self.k = 0
        self.create_timer(0.2, self.tick)

    def robot(self):
        tr = self.buf.lookup_transform(self.base, self.eff, Time())
        q, p = tr.transform.rotation, tr.transform.translation
        return hs.make_T(hs.R_from_quat((q.x, q.y, q.z, q.w)), (p.x, p.y, p.z)), tr.header.stamp

    def tick(self):
        if self.setup is None or self.paused:
            return
        try:
            bTe, stamp = self.robot()
        except Exception:  # noqa: BLE001
            return
        if self.setup == "eye_on_base":
            cTm = hs.inv_T(self.base_T_cam) @ bTe @ self.eff_T_board
        else:
            cTm = hs.inv_T(bTe @ self.eff_T_cam) @ self.base_T_board
        self.k += 1
        g = self.sim.view(cTm, noise=2.0, seed=self.k)
        img = cv2.cvtColor(g, cv2.COLOR_GRAY2BGRA)
        m = Image(height=H, width=W, encoding="bgra8", is_bigendian=0, step=W * 4, data=img.tobytes())
        m.header.stamp, m.header.frame_id = stamp, "sim_camera_optical"
        info = CameraInfo(height=H, width=W, distortion_model="rational_polynomial", d=list(D), k=list(K.ravel()))
        info.header = m.header
        self.info_pub.publish(info)
        self.img_pub.publish(m)


def _die_with_parent():
    """Linux: the camera subprocess gets SIGTERM when the test process dies (even on abort / kill)."""
    import ctypes
    import signal

    ctypes.CDLL("libc.so.6", use_errno=True).prctl(1, signal.SIGTERM)  # PR_SET_PDEATHSIG


class CameraProcess:
    """SimCamera in its own Python process (own GIL), so rendering never starves the detector / backend.
    Ground truth and pause state are passed through a YAML file the server polls."""

    def __init__(self, base, eff, cfg_path):
        self.cfg = cfg_path
        self.state = {"setup": None, "paused": False}
        self._write()
        self.tfnode = Node("sim_camera_tf_probe")
        self.buf = Buffer()
        self.tl = TransformListener(self.buf, self.tfnode, spin_thread=False)
        self.base, self.eff = base, eff
        # one thread per numeric library: uncapped, the renderer used > 2.5 cores and starved the detector
        env = dict(os.environ, OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1",
                   OPENCV_FOR_THREADS_NUM="1")
        self.proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--camera-server", cfg_path],
                                     preexec_fn=_die_with_parent, env=env)

    def _write(self):
        import yaml

        tmp = self.cfg + ".tmp"
        with open(tmp, "w") as f:
            yaml.safe_dump({k: (v.tolist() if hasattr(v, "tolist") else v) for k, v in self.state.items()}, f)
        os.replace(tmp, self.cfg)

    def robot(self):
        tr = self.buf.lookup_transform(self.base, self.eff, Time())
        q, p = tr.transform.rotation, tr.transform.translation
        return hs.make_T(hs.R_from_quat((q.x, q.y, q.z, q.w)), (p.x, p.y, p.z)), tr.header.stamp

    def configure(self, setup, **transforms):
        self.state.update(transforms)
        self.state["setup"] = setup
        self._write()

    def set_paused(self, paused):
        self.state["paused"] = bool(paused)
        self._write()

    def close(self):
        self.proc.terminate()
        try:
            self.proc.wait(5)
        except Exception:  # noqa: BLE001
            self.proc.kill()
        self.tfnode.destroy_node()


def camera_server(cfg_path):
    """Entry for the camera subprocess: run SimCamera, follow the YAML config file."""
    import yaml

    rclpy.init()
    cam = SimCamera("base_link", "flange")
    state = {"mtime": 0.0}

    def poll():
        try:
            m = os.path.getmtime(cfg_path)
        except OSError:
            return
        if m == state["mtime"]:
            return
        state["mtime"] = m
        with open(cfg_path) as f:
            c = yaml.safe_load(f) or {}
        for k in ("base_T_cam", "eff_T_board", "eff_T_cam", "base_T_board"):
            if c.get(k) is not None:
                setattr(cam, k, np.array(c[k]))
        cam.paused = bool(c.get("paused"))
        cam.setup = c.get("setup")

    cam.create_timer(0.1, poll)
    try:
        rclpy.spin(cam)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001
        pass


def backend(name, setup):
    # mock only: move fast (shipped defaults stay low); 0.3 s settle lets the simulated camera catch up
    params = {"execute_motion": True, "velocity_scaling": 1.0, "acceleration_scaling": 1.0, "settle_time": 0.3,
              "max_velocity_scaling": 1.0, "max_acceleration_scaling": 1.0,
              "joint_names": JOINTS, "sample_mode": "builtin", "setup": setup,
              "tracking_base_frame": "sim_camera_optical", "tracking_marker_frame": "calibration_target",
              "detector_status_topic": "/fiducial_detector/status", "stable_window": 1.0,
              "stable_translation_mm": 0.5, "stable_rotation_deg": 0.1,
              # the simulated camera + detector share this Python process; render+detect latency can
              # approach the 0.5 s default, so the test rig uses 1.0 s (the gate itself is tested below)
              "tf_max_age": 1.0}
    if INPROCESS:  # the backend runs the detector itself (tf_source: builtin), as the GUI does
        params.pop("detector_status_topic")
        params.update({"tf_source": "builtin", "image_topic": "/sim_camera/image_raw",
                       "camera_info_topic": "/sim_camera/camera_info", "detector_max_rate": 0.0})
        params.update({"target_" + k: v for k, v in TARGET.items()})
        # the simulated camera renders ~3 Hz in this shared process; give it time to show the settled arm
        params["settle_time"] = 1.0
    b = ri.SamplerBackend(node_name=name, parameter_overrides=[Parameter(k, value=v) for k, v in params.items()])
    b.start_spinning()
    return b


def move_joints(b, target):
    b.reset_stop()
    traj, why = b.plan_to_joints(target)
    return b.execute_trajectory(traj) if traj is not None else (False, why)


def run_setup(setup, cam, ex, tmp):
    print(f"===== {setup} =====")
    b = backend(f"ahc_{setup}", setup)
    t_end = time.time() + 15.0  # wait for discovery: joint states + robot TF
    while time.time() < t_end:
        try:
            b.fresh_positions(JOINTS)
            cam.robot()
            break
        except Exception:  # noqa: BLE001
            time.sleep(0.2)
    ok, why = move_joints(b, HOME)
    check(ok, f"[{setup}] park at HOME: {why}")
    bTe0, _ = cam.robot()
    T_cb = T_of([math.pi + 0.15, -0.1, 0.2], [0.02, -0.01, 0.55])  # camera_T_board at the centre pose
    if setup == "eye_on_base":
        eff_T_board = T_of([0.0, 0.0, 0.17], [0.01, -0.02, 0.03])
        gt = bTe0 @ eff_T_board @ hs.inv_T(T_cb)
        cam.configure(setup, eff_T_board=eff_T_board, base_T_cam=gt)
    else:
        gt = T_of([0.05, -0.08, 0.3], [0.06, 0.0, 0.04])
        cam.configure(setup, eff_T_cam=gt, base_T_board=bTe0 @ gt @ T_cb)
    time.sleep(2.0)

    centre = b.capture_centre()
    st = sampling.SamplerSettings(x=(-0.03, 0.03), y=(-0.03, 0.03), z=(-0.03, 0.03), rx=(-15, 15), ry=(-15, 15),
                                  rz=(-20, 20), count=12, mode="halton", seed=4, pivot=(0.0, 0.0, 0.03))
    b.set_samples(centre, sampling.generate(centre, st), st)
    c = b.check_reachability()
    check(c.get(ri.REACHABLE, 0) >= 10, f"[{setup}] reachability {c}")
    summary = b.run_all()
    print("run summary:", summary)
    for i, r in enumerate(b.snapshot()):
        print(f"  #{i:2d} {r.status:13s} {r.reason}")
    n = len(b.hand_samples)
    check(n >= 10 and summary["sample_failed"] == 0, f"[{setup}] {n} built-in samples, summary {summary}")
    check(all("marker_count" in s.info and s.info["reprojection_rms_px"] < 1.0 for s in b.hand_samples),
          f"[{setup}] detector marker count / RMS recorded with every sample "
          f"(RMS px {[round(s.info['reprojection_rms_px'], 2) for s in b.hand_samples]})")
    ok, text = b.compute_builtin()
    if ok:
        from auto_handeye_calibration.report import Thresholds, lines

        print("\n".join(lines(b.hand_result, Thresholds(), per_sample=False)))
    else:
        print(text)
    e_mm, e_deg = hs.T_diff(b.hand_result.transform, gt) if ok else (999, 999)
    # bound: 5 mm / 0.3 deg (12 samples, +-15/20 deg, detector noise ~0.4 px RMS; cf. unit-test noise study)
    check(ok and e_mm < 5.0 and e_deg < 0.3, f"[{setup}] result vs ground truth: {e_mm:.3f} mm / {e_deg:.4f} deg")
    check(ok and b.hand_result.rms_mm < 2.0, f"[{setup}] residual RMS {b.hand_result.rms_mm:.3f} mm / "
          f"{b.hand_result.rms_deg:.4f} deg, LOO max {b.hand_result.loo_max_mm:.3f} mm")
    cal = os.path.join(tmp, f"cal_{setup}.yaml")
    poses = os.path.join(tmp, f"poses_{setup}.yaml")
    b.save_builtin(cal)
    sampling.save_pose_set(poses, sampling.PoseSet(centre, st, [r.sample for r in b.snapshot()], b.base_frame,
                                                   b.tool_frame, b.centre_joints))
    # gates: no fresh marker TF -> sample rejected
    cam.set_paused(True)
    time.sleep(1.0)
    b.reset_stop()
    ok2, why2 = b.capture_sample(0)
    check(not ok2 and key_of(why2) in ("m.marker_stale", "m.marker_too_few"), f"[{setup}] no camera images -> sample rejected: {why2}")
    cam.set_paused(False)
    # static TF publisher from the saved file
    pub = make_publisher(cal, setup)
    ex.add_node(pub)
    time.sleep(1.0)
    parent = "base_link" if setup == "eye_on_base" else "flange"
    try:
        tr = b.tf_buffer.lookup_transform(parent, "sim_camera_optical", Time())
        q, p = tr.transform.rotation, tr.transform.translation
        Tpub = hs.make_T(hs.R_from_quat((q.x, q.y, q.z, q.w)), (p.x, p.y, p.z))
        d = hs.T_diff(Tpub, gt)
        check(d[0] < 5.0 and d[1] < 0.3, f"[{setup}] calibration_publisher static TF {parent}->sim_camera_optical "
              f"matches ground truth ({d[0]:.3f} mm / {d[1]:.4f} deg)")
    except Exception as exc:  # noqa: BLE001
        check(False, f"[{setup}] static TF lookup: {exc}")
    ex.remove_node(pub)
    pub.destroy_node()
    # CLI: recompute (no ROS) and plan-only dry run with a profile (no motion: no --execute)
    r = subprocess.run([sys.executable, "-m", "auto_handeye_calibration.cli", "--recompute", cal, "--method", "horaud"],
                       capture_output=True, text=True, timeout=120)
    check(r.returncode == 0 and "residual" in r.stdout, f"[{setup}] CLI --recompute (horaud):\n{r.stdout[-400:]}")
    prof = os.path.join(tmp, "profile.yaml")
    from auto_handeye_calibration.profile import save_profile

    save_profile(prof, {"move_group_name": "manipulator", "base_frame": "base_link", "tool_frame": "flange",
                        "joint_names": JOINTS, "setup": setup})
    r = subprocess.run([sys.executable, "-m", "auto_handeye_calibration.cli", "--profile", prof, "--poses", poses,
                        "--dry-run", "--ros-args", "-r", "__node:=ahc_cli_" + setup],
                       capture_output=True, text=True, timeout=300)
    print(r.stdout[-1500:], r.stderr[-500:])
    check(r.returncode == 0 and "plan #" in r.stdout and "EXECUTING" not in r.stdout,
          f"[{setup}] CLI --dry-run plans without executing")
    cam.configure(None)
    move_joints(b, HOME)
    b.shutdown()


def make_publisher(cal, setup):
    return CalibrationPublisher(parameter_overrides=[Parameter("calibration_file", value=cal)])


def main():
    import argparse

    ap = argparse.ArgumentParser()
    ap.add_argument("--inprocess-detector", action="store_true",
                    help="tf_source=builtin: the SamplerBackend runs the detector (as inside the GUI)")
    ap.add_argument("--setups", default="eye_on_base,eye_in_hand")
    a = ap.parse_args()
    global INPROCESS
    INPROCESS = a.inprocess_detector
    print("detector:", "in-process (tf_source=builtin)" if INPROCESS else "separate fiducial_detector node")
    rclpy.init()
    tmp = tempfile.mkdtemp()
    cam = CameraProcess("base_link", "flange", os.path.join(tmp, "sim_camera.yaml"))
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(cam.tfnode)
    if not INPROCESS:
        det = FiducialNode(parameter_overrides=[
            Parameter("image_topic", value="/sim_camera/image_raw"),
            Parameter("camera_info_topic", value="/sim_camera/camera_info"),
            Parameter("marker_frame", value="calibration_target")] +
            [Parameter("target_" + k, value=v) for k, v in TARGET.items()])
        ex.add_node(det)
    threading.Thread(target=ex.spin, daemon=True).start()
    for setup in a.setups.split(","):
        run_setup(setup, cam, ex, tmp)
    cam.close()
    print("RESULT:", "ALL PASS" if not FAILS else f"{len(FAILS)} FAILED: {FAILS}", flush=True)
    # skip interpreter teardown: rclpy executor threads can abort it ("terminate called without an
    # active exception"), which would hide the result code; the camera subprocess is already closed
    sys.stdout.flush()
    os._exit(1 if FAILS else 0)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--camera-server":
        camera_server(sys.argv[2])
    else:
        main()
