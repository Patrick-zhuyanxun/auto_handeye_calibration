# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""ROS 2 layer: TF centre, MoveIt IK / plan / execute, RViz visualisation, sample hook.

Uses only MoveIt services/actions (no moveit_py):
  * ``/compute_ik``          moveit_msgs/srv/GetPositionIK
  * ``/move_action``         moveit_msgs/action/MoveGroup   (plan_only=True, joint goal)
  * ``/execute_trajectory``  moveit_msgs/action/ExecuteTrajectory

Threading: the node is spun by a MultiThreadedExecutor in its own thread
(``start_spinning``).  All blocking methods (``check_reachability``, ``plan``,
``execute`` ...) must be called from a worker thread, never from the executor
thread.  Every wait polls ``stop_event`` so Stop returns promptly.

Safety:
  * ``execute_motion`` (read-only, default False): when False every execute path
    raises ``ExecutionRefused`` before an ExecuteTrajectory goal is created.
  * All parameters are read-only (runtime ``ros2 param set`` is rejected).
  * A pose is only executed if it passed IK + collision check, has a plan that is
    younger than ``plan_max_age`` and starts at the current (fresh) joint state,
    and the arm is in the centre configuration's neighbourhood.
  * Stop: sets ``stop_event``; while this tool has an execute goal in flight it
    keeps publishing ``"stop"`` on ``execution_event_topic`` (Humble move_group
    ignores ExecuteTrajectory cancel) and re-sending cancel until the result
    arrives.  Software stop only - not a safety function.
  * ``request_shutdown`` (SIGINT / SIGTERM) latches a process-wide flag that nothing
    clears: no backend of this process sends a goal afterwards.  ``stop_event`` is
    cleared only by ``reset_stop`` when the user starts a new operation.
  * Execution needs the URDF (joint types and limits); configured user joint ranges
    that cannot be applied refuse checking, planning and execution.
"""
from __future__ import annotations

import math
import queue
import threading
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import Point, PoseStamped
from geometry_msgs.msg import Pose as PoseMsg
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    Constraints,
    DisplayRobotState,
    DisplayTrajectory,
    JointConstraint,
    MoveItErrorCodes,
    ObjectColor,
    OrientationConstraint,
    PositionConstraint,
    RobotState,
    RobotTrajectory,
)
from moveit_msgs.srv import GetPositionIK
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from auto_handeye_calibration.i18n import Msg, key_of
from auto_handeye_calibration.joints import JointModel, Thresholds
from auto_handeye_calibration.sampling import (
    Pose,
    SamplePose,
    SamplerSettings,
    matrix_to_rpy_deg,
    quat_to_matrix,
    rotation_angle,
)

# ----------------------------------------------------------------------------
# Status
# ----------------------------------------------------------------------------
UNCHECKED = "unchecked"
REACHABLE = "reachable"
UNREACHABLE = "unreachable"
PLANNED = "planned"
DONE = "done"
FAILED = "failed"
SAMPLE_FAILED = "sample_failed"
SKIPPED = "skipped"

STATUS_COLORS = {
    UNCHECKED: (0.6, 0.6, 0.6),
    REACHABLE: (0.1, 0.85, 0.1),
    UNREACHABLE: (0.9, 0.1, 0.1),
    PLANNED: (0.1, 0.8, 0.9),
    DONE: (0.15, 0.3, 1.0),
    FAILED: (1.0, 0.5, 0.0),
    SAMPLE_FAILED: (0.85, 0.0, 0.85),
    SKIPPED: (0.9, 0.9, 0.2),
}

_ERROR_NAMES = {
    getattr(MoveItErrorCodes, n): n
    for n in dir(MoveItErrorCodes)
    if n.isupper() and isinstance(getattr(MoveItErrorCodes, n), int)
}


def _exc_msg(exc):
    """The Msg carried by an exception (or its text)."""
    return exc.args[0] if exc.args else str(exc)


def error_name(val: int) -> str:
    return _ERROR_NAMES.get(val, str(val))


class ExecutionRefused(RuntimeError):
    """Raised when motion is not allowed (safety)."""


class Stopped(RuntimeError):
    """Raised internally when Stop interrupts a wait."""


@dataclass
class PoseRecord:
    sample: SamplePose
    status: str = UNCHECKED
    reason: str = ""
    ik_ok: bool = False  # passed IK + collision + joint-jump check
    solution: Optional[JointState] = None  # full IK solution
    trajectory: Optional[RobotTrajectory] = None  # last successful plan (what Execute runs)
    plan_time: float = 0.0  # time.monotonic() of that plan
    max_jump_deg: Optional[float] = None
    sampled: bool = False


DEFAULT_PARAMS = {
    "move_group_name": "manipulator",
    "base_frame": "base_link",
    "tool_frame": "flange",
    # Group joints. Empty ([""]) -> derived from the SRDF group + URDF (fallback: plan_only probe to MoveIt).
    "joint_names": [""],
    "ik_service": "/compute_ik",
    "move_group_action": "/move_action",
    "execute_action": "/execute_trajectory",
    # Humble move_group ignores ExecuteTrajectory cancel; "stop" on this topic halts execution.
    "execution_event_topic": "/trajectory_execution_event",
    "joint_states_topic": "/joint_states",
    "robot_description_topic": "/robot_description",
    "joint_state_max_age": 0.5,
    "ik_timeout": 0.1,
    "ik_attempts": 3,
    "avoid_collisions": True,
    "velocity_scaling": 0.1,
    "acceleration_scaling": 0.1,
    "max_velocity_scaling": 0.5,
    "max_acceleration_scaling": 0.5,
    "planning_time": 5.0,
    "planning_attempts": 3,
    "planner_id": "",
    "pipeline_id": "",
    "plan_max_age": 60.0,
    "settle_time": 1.0,
    "joint_jump_threshold_deg": 90.0,
    "joint_jump_threshold_m": 0.2,
    "centre_ik_tolerance_deg": 2.0,
    "centre_pose_tolerance": 0.002,
    "start_tolerance": 0.01,  # rad (rotary joints)
    "goal_check_tolerance": 0.01,  # rad
    "start_tolerance_m": 0.001,  # m (prismatic joints)
    "goal_check_tolerance_m": 0.001,
    # planned-path checks (every plan is validated before it can be executed)
    "path_excursion_deg": 10.0,  # how far a joint may leave the [start, goal] span along the path
    "path_excursion_m": 0.02,
    "path_step_max_deg": 30.0,  # max change between consecutive trajectory points
    "path_step_max_m": 0.05,
    "max_move_deg": 90.0,  # max travel of one joint in one move (pose to pose)
    "max_move_m": 0.2,
    # user joint ranges, tighter than the URDF (e.g. hose routing on the wrist): "NAME:MIN:MAX" entries,
    # deg for rotary joints, m for prismatic joints; applied to IK choice, IK rejection and every path point
    "joint_limits_override": [""],
    # weighted IK preference: "NAME:WEIGHT" entries (default 1.0); among the IK solutions found from several
    # seeds, the one with the lowest weighted joint distance from the centre configuration is kept
    "joint_weights": [""],
    "ik_extra_seeds": 2,  # perturbed seeds tried per pose in addition to the previous solution and the centre
    "service_timeout": 5.0,
    "stop_ack_timeout": 3.0,
    "execute_motion": False,
    "sample_mode": "builtin",  # builtin | none | easy_handeye2 | trigger
    "trigger_service": "",  # std_srvs/Trigger service for sample_mode=trigger
    "sample_timeout": 10.0,
    # easy_handeye2 calibration services (compute / save / sample list) live in this namespace
    "handeye_namespace": "/easy_handeye2/calibration/",
    "calibration_timeout": 30.0,
    # ---- built-in hand-eye calibration (sample_mode=builtin)
    "setup": "eye_on_base",  # eye_on_base (camera fixed) | eye_in_hand (camera on the arm)
    "robot_base_frame": "",  # empty -> base_frame
    "robot_effector_frame": "",  # empty -> tool_frame
    "tracking_base_frame": "",  # camera frame (parent of the marker TF)
    "tracking_marker_frame": "",  # calibration target frame
    "tf_max_age": 0.5,  # s, newest camera->marker TF must be younger than this
    "stable_window": 1.0,  # s, marker pose must be stable over this window
    "stable_translation_mm": 0.5,
    "stable_rotation_deg": 0.1,
    "detector_status_topic": "",  # e.g. /fiducial_detector/status: extra gate + recorded numbers
    # TF source: "external" (any tracker publishes camera->marker) or "builtin" (run this package's
    # detector inside this process with the image_topic / camera_info_topic / target_* settings)
    "tf_source": "external",
    "image_topic": "/camera/image_raw",
    "camera_info_topic": "/camera/camera_info",
    "detector_max_rate": 5.0,
    "preview_image_topic": "",  # empty: the built-in detector's debug image (if tf_source=builtin)
    # result verdict thresholds (worse of residual RMS and leave-one-out max)
    "quality_good_mm": 1.0,
    "quality_good_deg": 0.2,
    "quality_marginal_mm": 3.0,
    "quality_marginal_deg": 0.5,
    "language": "",  # en | zh_TW | empty = system locale
    "detector_max_rms_px": 1.0,
    # a sample rejected for a transient reason (too few / stale / unstable marker TF, missing or poor
    # detector status) is measured again over a fresh window, up to this many times; the gates are unchanged
    "sample_retries": 2,
    "detector_min_markers": 1,
    "solver_method": "park",
    "robot_description_semantic_topic": "/robot_description_semantic",
    "marker_scale": 0.05,
    "robot_model_name": "",
    "ghost_trajectory_dt": 0.5,
}

SAMPLE_MODES = ("builtin", "none", "easy_handeye2", "trigger")
TF_SOURCES = ("external", "builtin")
DETECTOR_NODE = "auto_handeye_calibration_detector"


def _target_defaults():
    from auto_handeye_calibration.fiducial import TargetConfig

    return {"target_" + k: v for k, v in TargetConfig().to_dict().items()}


DEFAULT_PARAMS.update(_target_defaults())


def _dur(t: float) -> DurationMsg:
    return DurationMsg(sec=int(t), nanosec=int((t - int(t)) * 1e9))


def _secs(d) -> float:
    return d.sec + d.nanosec * 1e-9


class SamplerBackend(Node):
    process_shutdown = False  # latched by request_shutdown() for the whole process, never cleared

    def __init__(self, node_name: str = "auto_handeye_calibration", **kwargs):
        super().__init__(node_name, **kwargs)
        ro = ParameterDescriptor(read_only=True)
        for name, default in DEFAULT_PARAMS.items():
            self.declare_parameter(name, default, ro)
        P = {name: self.get_parameter(name).value for name in DEFAULT_PARAMS}
        self.P = P
        self.group = P["move_group_name"]
        self.base_frame = P["base_frame"]
        self.tool_frame = P["tool_frame"]
        self.execute_motion = bool(P["execute_motion"])
        self.max_velocity_scaling = float(P["max_velocity_scaling"])
        self.max_acceleration_scaling = float(P["max_acceleration_scaling"])
        self.velocity_scaling = min(float(P["velocity_scaling"]), self.max_velocity_scaling)
        self.acceleration_scaling = min(float(P["acceleration_scaling"]), self.max_acceleration_scaling)
        self.settle_time = float(P["settle_time"])
        if P["sample_mode"] not in SAMPLE_MODES:
            raise ValueError(f"sample_mode must be one of {SAMPLE_MODES}")
        self.sample_mode = str(P["sample_mode"])
        self.jump_thr_deg = float(P["joint_jump_threshold_deg"])
        self.jump_thr_m = float(P["joint_jump_threshold_m"])
        self._joint_names_param = [j for j in P["joint_names"] if j]
        self.group_joints: List[str] = list(self._joint_names_param)

        self._cb = ReentrantCallbackGroup()
        self._ik = self.create_client(GetPositionIK, P["ik_service"], callback_group=self._cb)
        self._move_group = ActionClient(self, MoveGroup, P["move_group_action"], callback_group=self._cb)
        self._exec = ActionClient(self, ExecuteTrajectory, P["execute_action"], callback_group=self._cb)
        self._sample_clients: Dict[str, object] = {}

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self._js_lock = threading.Lock()
        self._js_pos: Dict[str, float] = {}
        self._js_time: Dict[str, float] = {}
        self.create_subscription(JointState, P["joint_states_topic"], self._on_js, 10, callback_group=self._cb)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.jm = JointModel()  # URDF + SRDF joint model (pure, unit-tested)
        from auto_handeye_calibration.joints import parse_joint_map

        self.user_ranges_raw = parse_joint_map(P["joint_limits_override"], 2, "joint_limits_override")
        self.joint_weights = {k: v[0] for k, v in parse_joint_map(P["joint_weights"], 1, "joint_weights").items()}
        self.centre_warning = None
        self._group_checked = False
        self.thr = Thresholds(
            jump_deg=self.jump_thr_deg, jump_m=self.jump_thr_m, excursion_deg=float(P["path_excursion_deg"]),
            excursion_m=float(P["path_excursion_m"]), step_deg=float(P["path_step_max_deg"]),
            step_m=float(P["path_step_max_m"]), move_deg=float(P["max_move_deg"]), move_m=float(P["max_move_m"]),
            goal_rad=1e-3 * 5, goal_m=5e-4)
        self.create_subscription(String, P["robot_description_topic"], self._on_description, latched,
                                 callback_group=self._cb)

        self.planning_groups: List[str] = []
        self.create_subscription(String, P["robot_description_semantic_topic"], self._on_srdf, latched,
                                 callback_group=self._cb)
        if P["tf_source"] not in TF_SOURCES:
            raise ValueError(f"tf_source must be one of {TF_SOURCES}")
        if P["tf_source"] == "builtin":
            if not P["detector_status_topic"]:
                P["detector_status_topic"] = f"/{DETECTOR_NODE}/status"
            if not P["preview_image_topic"]:
                P["preview_image_topic"] = f"/{DETECTOR_NODE}/debug_image"
        self.detector = None
        self._preview = None  # latest sensor_msgs/Image for the GUI preview
        self._preview_time = 0.0
        if P["preview_image_topic"]:
            from rclpy.qos import qos_profile_sensor_data
            from sensor_msgs.msg import Image

            self.create_subscription(Image, P["preview_image_topic"], self._on_preview, qos_profile_sensor_data,
                                     callback_group=self._cb)
        self._det_status: Dict[Tuple[int, int], Dict[str, str]] = {}  # (sec, nanosec) -> key/values
        self._det_last: Optional[Dict[str, str]] = None
        if P["detector_status_topic"]:
            from diagnostic_msgs.msg import DiagnosticArray

            self.create_subscription(DiagnosticArray, P["detector_status_topic"], self._on_det_status, 20,
                                     callback_group=self._cb)
        self.robot_base_frame = P["robot_base_frame"] or self.base_frame
        self.robot_effector_frame = P["robot_effector_frame"] or self.tool_frame
        self.hand_samples: List = []  # handeye_solver.Sample
        self.hand_result = None

        self.marker_pub = self.create_publisher(MarkerArray, "~/markers", latched)
        self.ghost_pub = self.create_publisher(DisplayRobotState, "~/ghost_state", latched)
        self.trail_pub = self.create_publisher(DisplayTrajectory, "~/ghost_trajectory", latched)
        self.plan_pub = self.create_publisher(DisplayTrajectory, "~/planned_path", latched)
        self.event_pub = self.create_publisher(String, P["execution_event_topic"], 10)

        self.lock = threading.RLock()
        self.records: List[PoseRecord] = []
        self.settings: Optional[SamplerSettings] = None  # settings that produced the current poses
        self.centre: Optional[Pose] = None
        self.centre_joints: Optional[Dict[str, float]] = None  # group joints when the centre was captured
        self.centre_solution: Optional[JointState] = None
        self.centre_plan: Optional[RobotTrajectory] = None
        self.centre_plan_time = 0.0
        self.selected: Optional[int] = None
        self.stop_event = threading.Event()
        self._closed = False  # latched by shutdown()
        self._exec_gh = None  # ExecuteTrajectory goal handle in flight (ours)
        self._exec_in_flight = False
        self._operator_q: "queue.Queue[str]" = queue.Queue()
        self._executor = None
        self._spin_thread = None

    # ------------------------------------------------------------------ spin
    def start_spinning(self):
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self)
        if self.P["tf_source"] == "builtin":
            from rclpy.parameter import Parameter

            from auto_handeye_calibration.fiducial_node import FiducialNode

            tp = [Parameter(k, value=v) for k, v in self.P.items() if k.startswith("target_")]
            # A launch `name` is a global __node remap: it would also rename this second node, moving its
            # ~/debug_image and ~/status away from where the GUI listens (no preview on site, 2026-12-07).
            self.detector = FiducialNode(node_name=DETECTOR_NODE, use_global_arguments=False, parameter_overrides=tp + [
                Parameter("image_topic", value=self.P["image_topic"]),
                Parameter("camera_info_topic", value=self.P["camera_info_topic"]),
                Parameter("marker_frame", value=self.P["tracking_marker_frame"] or "calibration_target"),
                Parameter("max_rate", value=float(self.P["detector_max_rate"]))])
            # own executor + thread: sharing the backend executor with the high-rate joint_states / TF
            # callbacks starved detection (about 2 Hz, >1 s old marker TF in the mock test)
            from rclpy.executors import SingleThreadedExecutor

            self._det_executor = SingleThreadedExecutor()
            self._det_executor.add_node(self.detector)
            self._det_thread = threading.Thread(target=self._det_executor.spin, daemon=True)
            self._det_thread.start()
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()

    def stopping(self) -> bool:
        return self.stop_event.is_set() or self._closed or SamplerBackend.process_shutdown

    def request_shutdown(self):
        """For signal handlers: stop, and never send a goal from this process again.

        Uses only a flag, the re-entrant lock and a publisher (no Event / Queue / action client lock, which
        the interrupted thread may hold); the thread waiting for the execution re-sends stop and cancel.
        """
        SamplerBackend.process_shutdown = True
        with self.lock:
            in_flight = self._exec_in_flight
        if in_flight:
            self._halt()

    def goal_in_flight(self) -> bool:
        return self._exec_in_flight

    def shutdown(self):
        self._closed = True
        self.stop()
        # keep spinning until the halt is confirmed: a "stop" that reaches move_group before it starts the
        # goal is ignored, so the waiting thread must be able to repeat it (bounded by its own timeouts)
        t_end = time.monotonic() + 10.0 + float(self.P["stop_ack_timeout"]) + 1.0
        while self._exec_in_flight and self._spin_thread is not None and time.monotonic() < t_end:
            time.sleep(0.02)
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=1.0)
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=2.0)  # avoid tearing down while the spin thread still runs
        if self.detector is not None:
            self._det_executor.shutdown(timeout_sec=1.0)
            self._det_thread.join(timeout=2.0)
            self.detector.destroy_node()
        self.destroy_node()

    def _wait(self, future, timeout: float, stoppable: bool = True, server_ok: Optional[Callable[[], bool]] = None):
        """Wait for ``future``. Returns its result, None on timeout. Raises Stopped if stop requested.

        ``server_ok``: if given and it reports False for > 1 s, raise RuntimeError (server vanished).
        """
        ev = threading.Event()
        future.add_done_callback(lambda _f: ev.set())
        deadline = time.monotonic() + timeout
        missing_since = None
        while not future.done():
            if stoppable and self.stopping():
                raise Stopped(Msg("m.stopped"))
            now = time.monotonic()
            if now > deadline:
                return None
            if server_ok is not None:
                if server_ok():
                    missing_since = None
                elif missing_since is None:
                    missing_since = now
                elif now - missing_since > 1.0:
                    raise RuntimeError(Msg("m.server_gone"))
            ev.wait(0.05)
        return future.result()

    def _sleep(self, t: float) -> bool:
        """Interruptible sleep. False if stopped."""
        self.stop_event.wait(t)
        return not self.stopping()

    def reset_stop(self):
        """Clear a previous Stop. Call it where the user requests a new operation, not in the worker that
        runs it: a Stop pressed in between must survive. Never clears the shutdown latches."""
        self.stop_event.clear()

    # ------------------------------------------------------------- state io
    def _on_js(self, msg: JointState):
        now = time.monotonic()
        with self._js_lock:
            for n, p in zip(msg.name, msg.position):
                self._js_pos[n] = p
                self._js_time[n] = now

    def _on_description(self, msg: String):
        try:
            self.jm.set_urdf(msg.data)
            self._apply_user_ranges()
        except ET.ParseError as exc:
            self.get_logger().warn(f"cannot parse robot_description: {exc}")

    def _apply_user_ranges(self):
        """User ranges are given in deg for rotary joints and m for prismatic joints (types from the URDF)."""
        lim = {}
        for n, (lo, hi) in self.user_ranges_raw.items():
            if self.jm.info(n).type == "prismatic":
                lim[n] = (lo, hi)
            else:
                lim[n] = (math.radians(lo), math.radians(hi))
        self.jm.set_user_limits(lim)

    def model_problem(self, motion: bool = False, wait: float = 2.0) -> Optional[Msg]:
        """Why the joint model does not allow planning (``motion``: execution), or None.

        Configured user ranges must all be applied (needs the URDF and joints that exist in it).  Execution
        also needs the URDF of every group joint: without it types, units and limits are guesses.
        Waits up to ``wait`` s for the latched robot_description.
        """
        t_end = time.monotonic() + wait
        while True:
            missing = [n for n in self.user_ranges_raw if n not in self.jm.joints or n not in self.jm.user_limits]
            if not missing and (not motion or self.limits_known()):
                return None
            if time.monotonic() >= t_end or self.stopping():
                break
            time.sleep(0.05)
        topic = str(self.P["robot_description_topic"])
        if missing:
            return Msg("m.user_ranges_unapplied", joints=", ".join(missing), topic=topic)
        return Msg("m.limits_unknown", topic=topic)

    def override_summary(self):
        """Msg describing active user ranges / joint weights, or "" when none are set (for the GUI)."""
        if not self.user_ranges_raw and not self.joint_weights:
            return ""
        ranges = ", ".join(f"{n} [{lo:g}, {hi:g}]" for n, (lo, hi) in self.user_ranges_raw.items()) or "-"
        weights = ", ".join(f"{n}×{w:g}" for n, w in self.joint_weights.items()) or "-"
        applied = self.model_problem(wait=0.0) is None
        return Msg("m.overrides" if applied else "m.overrides_unapplied", ranges=ranges, weights=weights)

    @property
    def joint_types(self) -> Dict[str, Tuple[str, float, float]]:
        return {n: (j.type, j.lower, j.upper) for n, j in self.jm.joints.items()}

    def current_positions(self, names: Optional[Sequence[str]] = None, max_age: Optional[float] = None) -> Dict[str, float]:
        """Latest joint positions. With ``max_age`` raise RuntimeError if any requested joint is stale."""
        now = time.monotonic()
        with self._js_lock:
            names = list(names) if names is not None else list(self._js_pos)
            out = {}
            for n in names:
                if n not in self._js_pos:
                    raise RuntimeError(Msg("m.js_missing_joint", joint=n))
                age = now - self._js_time[n]
                if max_age is not None and age > max_age:
                    raise RuntimeError(Msg("m.js_stale", joint=n, age=age, max=max_age))
                out[n] = self._js_pos[n]
            return out

    def fresh_positions(self, names: Optional[Sequence[str]] = None) -> Dict[str, float]:
        names = list(names or self.group_joints)
        if not names:  # fail closed: an empty joint list would make every check pass vacuously
            raise RuntimeError(Msg("m.no_group_joints"))
        return self.current_positions(names, float(self.P["joint_state_max_age"]))

    def current_joint_state(self) -> Optional[JointState]:
        with self._js_lock:
            if not self._js_pos:
                return None
            return JointState(name=list(self._js_pos), position=list(self._js_pos.values()))

    def tool_pose_from_tf(self, timeout: float = 2.0) -> Pose:
        if not self.tf_buffer.can_transform(self.base_frame, self.tool_frame, Time(), Duration(seconds=timeout)):
            raise RuntimeError(Msg("m.tf_unavailable", parent=self.base_frame, child=self.tool_frame))
        t = self.tf_buffer.lookup_transform(self.base_frame, self.tool_frame, Time())
        tr, q = t.transform.translation, t.transform.rotation
        return Pose((tr.x, tr.y, tr.z), (q.x, q.y, q.z, q.w))

    # ---------------------------------------------------------- joint model
    def _jtype(self, name: str) -> str:
        return self.jm.info(name).type

    def joint_delta(self, name: str, a: float, b: float) -> float:
        """Real signed travel b -> a (wrapped for continuous joints)."""
        return self.jm.travel(name, a, b)

    def limits_known(self) -> bool:
        return bool(self.group_joints) and all(n in self.jm.joints for n in self.group_joints)

    def normalise_solution(self, js: JointState, ref: Dict[str, float]) -> Tuple[JointState, str]:
        """2*pi equivalents nearest ``ref`` inside the URDF limits (see joints.JointModel.normalise)."""
        pos, err = self.jm.normalise(dict(zip(js.name, js.position)), ref, self.group_joints)
        return JointState(name=list(js.name), position=[pos[n] for n in js.name]), err

    def worst_jump(self, a: Dict[str, float], b: Dict[str, float]) -> Tuple[float, str, float]:
        """(ratio to the threshold, description, max rotary change in deg) over the group joints."""
        return self.jm.worst_jump(a, b, self.group_joints, self.thr)

    def ensure_group_joints(self) -> List[str]:
        """Group joints from ``joint_names`` or, if empty, from a plan_only request to MoveIt."""
        if self.group_joints and self._group_checked:
            return self.group_joints
        t_end = time.monotonic() + 3.0  # robot_description(_semantic) are latched topics
        while time.monotonic() < t_end:
            names = self.group_joints_from_srdf(self.group)
            if names and self._joint_names_param:  # an override must name exactly the group's joints
                if set(names) != set(self._joint_names_param):
                    raise RuntimeError(Msg("m.joint_names_mismatch", given=self._joint_names_param,
                                           group=self.group, srdf=names))
                self._group_checked = True
                return self.group_joints
            if names:
                self.group_joints = names
                self._group_checked = True
                self.get_logger().info(f"group '{self.group}' joints (from SRDF/URDF): {names}")
                return names
            time.sleep(0.1)
        if self._joint_names_param:  # no SRDF to compare with: use the override as given
            self._group_checked = True
            return self.group_joints
        pose = self.tool_pose_from_tf()  # fallback: ask MoveIt with a plan_only pose-goal probe
        c = Constraints(name="auto_handeye_calibration_probe")
        pc = PositionConstraint(link_name=self.tool_frame, weight=1.0)
        pc.header.frame_id = self.base_frame
        pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.005])]
        pm = PoseMsg()
        pm.position.x, pm.position.y, pm.position.z = pose.position
        pm.orientation.w = 1.0
        pc.constraint_region.primitive_poses = [pm]
        oc = OrientationConstraint(link_name=self.tool_frame, weight=1.0,
                                   absolute_x_axis_tolerance=0.02, absolute_y_axis_tolerance=0.02,
                                   absolute_z_axis_tolerance=0.02)
        oc.header.frame_id = self.base_frame
        q = oc.orientation
        q.x, q.y, q.z, q.w = pose.quaternion
        c.position_constraints, c.orientation_constraints = [pc], [oc]
        traj, why = self._plan(c)
        if traj is None or not traj.joint_trajectory.joint_names:
            raise RuntimeError(Msg("m.group_joints_failed", group=self.group, why=why))
        self.group_joints = list(traj.joint_trajectory.joint_names)
        self._group_checked = True
        self.get_logger().info(f"group '{self.group}' joints (from MoveIt): {self.group_joints}")
        return self.group_joints

    # ------------------------------------------------------------- centre
    def capture_centre(self) -> Pose:
        """Centre = current tool pose (TF) + current group joint configuration."""
        names = self.ensure_group_joints()
        joints = self.fresh_positions(names)
        pose = self.tool_pose_from_tf()
        self.centre_warning = self.model_problem()  # user ranges that cannot be applied
        for n in names:  # the operator must know if the parked configuration already violates a user range
            ji = self.jm.info(n)
            if ji.user_limited and not (ji.user_lower - 1e-6 <= joints[n] <= ji.user_upper + 1e-6):
                self.centre_warning = Msg("m.centre_outside_user_limit", detail=self.jm.limit_msg(ji, joints[n]))
                self.get_logger().warn(str(self.centre_warning))
                break
        with self.lock:
            self.centre, self.centre_joints = pose, joints
            self.centre_solution = None
            self.centre_plan = None
            for rec in self.records:  # results computed for the old centre are no longer valid
                rec.status, rec.reason, rec.ik_ok = UNCHECKED, "", False
                rec.solution, rec.trajectory, rec.max_jump_deg = None, None, None
        self.publish_markers()
        self.publish_trail()
        self.publish_planned(None)
        return pose

    def require_centre_joints(self) -> Dict[str, float]:
        """The recorded centre configuration; it must name exactly the group joints, all finite."""
        if self.centre_joints is None:
            raise RuntimeError(Msg("m.no_centre_joints"))
        names = self.ensure_group_joints()
        if not names:
            raise RuntimeError(Msg("m.no_group_joints"))
        missing = sorted(set(names) - set(self.centre_joints))
        extra = sorted(set(self.centre_joints) - set(names))
        bad = [n for n, v in self.centre_joints.items() if not math.isfinite(float(v))]
        if missing or extra or bad:
            raise RuntimeError(Msg("m.centre_joints_mismatch", missing=", ".join(missing + bad) or "-",
                                   extra=", ".join(extra) or "-"))
        return dict(self.centre_joints)

    def lookup_centre(self, timeout: float = 2.0) -> Pose:  # backwards-compatible name
        return self.capture_centre()

    def _adopt_current_as_centre_config(self) -> None:
        """For pose sets without centre_joints: accept the current configuration only if the
        arm is physically at the centre pose."""
        cur = self.tool_pose_from_tf()
        tc, tn = self.centre.matrix(), cur.matrix()
        dp = float(sum((tc[:3, 3] - tn[:3, 3]) ** 2) ** 0.5)
        da = math.degrees(rotation_angle(tc[:3, :3].T @ tn[:3, :3]))
        tol = float(self.P["centre_pose_tolerance"])
        if dp > tol or da > 0.5:
            raise RuntimeError(Msg("m.centre_joints_unknown_away", mm=dp * 1000, deg=da))
        self.centre_joints = self.fresh_positions(self.ensure_group_joints())
        self.get_logger().info("centre joints adopted from current state (arm is at the centre pose)")

    def check_near_centre(self) -> None:
        """Refuse motion when the arm is not in the centre configuration's neighbourhood."""
        try:
            cj = self.require_centre_joints()
        except RuntimeError as exc:
            raise ExecutionRefused(_exc_msg(exc))
        cur = self.fresh_positions()
        r, desc, _ = self.worst_jump(cur, cj)
        if r > 1.0:
            raise ExecutionRefused(Msg("m.far_from_centre", desc=desc))

    # ---------------------------------------------------------- pose set
    def set_samples(self, centre: Pose, samples: Sequence[SamplePose], settings: Optional[SamplerSettings] = None,
                    centre_joints: Optional[Dict[str, float]] = None):
        with self.lock:
            same_centre = self.centre is not None and centre.position == self.centre.position \
                and centre.quaternion == self.centre.quaternion
            if centre_joints is not None:
                cj = {str(k): float(v) for k, v in centre_joints.items()}
                if self.group_joints and self._group_checked and set(cj) != set(self.group_joints):
                    raise RuntimeError(Msg("m.centre_joints_mismatch",
                                           missing=", ".join(sorted(set(self.group_joints) - set(cj))) or "-",
                                           extra=", ".join(sorted(set(cj) - set(self.group_joints))) or "-"))
                self.centre_joints = cj
            elif not same_centre:
                self.centre_joints = None
            self.centre = centre
            self.settings = settings
            self.centre_solution = None
            self.centre_plan = None
            self.records = [PoseRecord(s) for s in samples]
            self.selected = None
        self.publish_markers()
        self.publish_trail()
        self.publish_planned(None)

    def snapshot(self) -> List[PoseRecord]:
        with self.lock:
            return list(self.records)

    # ------------------------------------------------------------------- IK
    def _pose_stamped(self, pose: Pose) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = self.base_frame
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = pose.position
        q = ps.pose.orientation
        q.x, q.y, q.z, q.w = pose.quaternion
        return ps

    def compute_ik(self, pose: Pose, seed: Optional[Dict[str, float]]) -> Tuple[Optional[JointState], str]:
        if not self._ik.wait_for_service(timeout_sec=float(self.P["service_timeout"])):
            return None, Msg("m.ik_service_missing", name=self._ik.srv_name)
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = self.group
        r.avoid_collisions = bool(self.P["avoid_collisions"])
        r.ik_link_name = self.tool_frame
        r.pose_stamped = self._pose_stamped(pose)
        t = float(self.P["ik_timeout"])
        r.timeout = _dur(t)
        r.robot_state = RobotState(is_diff=True)
        if seed:
            r.robot_state.joint_state = JointState(name=list(seed), position=list(seed.values()))
        code = None
        for _ in range(max(1, int(self.P["ik_attempts"]))):
            res = self._wait(self._ik.call_async(req), t + float(self.P["service_timeout"]))
            if res is None:
                code = Msg("m.ik_timeout")
                continue
            if res.error_code.val == MoveItErrorCodes.SUCCESS:
                return res.solution.joint_state, ""
            code = error_name(res.error_code.val)
            if res.error_code.val not in (MoveItErrorCodes.NO_IK_SOLUTION, MoveItErrorCodes.TIMED_OUT):
                break  # e.g. collision: retrying with the same seed won't help
        return None, Msg("m.ik_failed", code=code)

    def ik_seeds(self, prev: Dict[str, float], cj: Dict[str, float]) -> List[Dict[str, float]]:
        """Deterministic seed list: previous solution, centre, then ``ik_extra_seeds`` perturbations of the
        centre (rotary joints shifted by +-pi, the most expensive joints first) to reach other branches."""
        seeds = [prev] if prev is not cj else []
        seeds.append(cj)
        rot = [n for n in self.group_joints if self.jm.info(n).rotary]
        rot.sort(key=lambda n: (-self.joint_weights.get(n, 1.0), -self.group_joints.index(n)))
        for k in range(max(0, int(self.P["ik_extra_seeds"]))):
            if not rot:
                break
            n = rot[(k // 2) % len(rot)]
            s = dict(cj)
            s[n] = cj[n] + (math.pi if k % 2 == 0 else -math.pi)
            seeds.append(s)
        return seeds

    def best_ik(self, pose: Pose, prev: Dict[str, float], cj: Dict[str, float]):
        """IK from several seeds; each result normalised (2*pi equivalents, URDF + user ranges) and checked
        (limits, jump from the centre); keep the valid one with the lowest weighted joint distance from the
        centre. Returns (solution or None, reason, (chosen index 1-based, candidates, cost) or None)."""
        cands, first_err = [], None
        for seed in self.ik_seeds(prev, cj):
            sol, why = self.compute_ik(pose, seed)
            if sol is None:
                first_err = first_err or why
                continue
            sol, err = self.normalise_solution(sol, cj)
            sd = self._as_dict(sol)
            if any(max(abs(self.joint_delta(n, sd[n], c[1][n])) for n in self.group_joints) < 1e-4
                   for c in cands):
                continue  # same solution as an earlier seed
            r, _, _ = self.worst_jump(sd, cj)
            cost = self.jm.weighted_cost(sd, cj, self.group_joints, self.joint_weights)
            cands.append((sol, sd, err, r, cost))
        if not cands:
            return None, first_err or Msg("m.ik_failed", code="-"), None
        valid = [c for c in cands if not c[2] and c[3] <= 1.0]
        if valid:
            best = min(valid, key=lambda c: (c[4], c[3]))
            return best[0], "", (cands.index(best) + 1, len(cands), best[4])
        # no candidate passes: name every kind of failure (a range violation first), so the operator sees
        # e.g. "J6 outside the user range" even when another branch only fails the jump check
        lim = [c for c in cands if c[2]]
        jump = [c for c in cands if not c[2]]
        best = min(lim or jump, key=lambda c: (c[4], c[3]))
        if lim and jump:
            other = min(jump, key=lambda c: c[3])
            why = Msg("m.ik_none_valid", first=Msg("m.out_of_limits", detail=best[2]),
                      second=Msg("m.joint_jump", desc=self.worst_jump(other[1], cj)[1]))
        elif lim:
            why = Msg("m.out_of_limits", detail=best[2])
        else:
            why = Msg("m.joint_jump", desc=self.worst_jump(best[1], cj)[1])
        return best[0], why, (cands.index(best) + 1, len(cands), best[4])

    @staticmethod
    def _as_dict(js: JointState) -> Dict[str, float]:
        return dict(zip(js.name, js.position))

    def check_reachability(self, progress: Optional[Callable[[int, PoseRecord], None]] = None) -> Dict[str, int]:
        """IK + collision + joint-jump check of every pose, seeded along the execution order.

        The centre IK is seeded from, and jumps are measured against, the joint configuration
        recorded when the centre was captured (never from wherever the arm is now).
        """
        with self.lock:
            records = list(self.records)
            centre = self.centre
        if not records or centre is None:
            raise RuntimeError(Msg("m.no_poses"))
        self.ensure_group_joints()
        if self.centre_joints is None:
            self._adopt_current_as_centre_config()
        cj = self.require_centre_joints()  # must name exactly the group joints
        bad = self.model_problem()
        if bad is not None:
            raise RuntimeError(bad)
        if self.model_problem(motion=True) is not None:
            self.get_logger().warn("robot_description not received: multi-turn joints cannot be normalised; "
                                   "preview only, execution will be refused")
        try:
            centre_sol, why = self.compute_ik(centre, cj)
        except Stopped:
            raise RuntimeError(Msg("m.stopped"))
        if centre_sol is None:
            raise RuntimeError(Msg("m.centre_no_ik", why=why))
        centre_sol, _ = self.normalise_solution(centre_sol, cj)
        r, desc, _ = self.worst_jump(self._as_dict(centre_sol), cj)
        tol = float(self.P["centre_ik_tolerance_deg"]) / self.jump_thr_deg
        if r > tol:
            raise RuntimeError(Msg("m.centre_ik_mismatch", desc=desc))
        self.centre_solution = centre_sol
        prev = cj
        counts = {REACHABLE: 0, UNREACHABLE: 0}
        done_upto = -1
        try:
            for i, rec in enumerate(records):
                if self.stopping():
                    raise Stopped()
                choice = None
                if rec.sample.is_centre:
                    sol, why = centre_sol, ""
                    _, why = self.normalise_solution(centre_sol, cj)  # user range check of the centre itself
                else:
                    sol, why, choice = self.best_ik(rec.sample.pose, prev, cj)
                with self.lock:
                    rec.trajectory, rec.sampled, rec.ik_ok = None, False, False
                    if sol is None:
                        rec.status, rec.reason, rec.solution, rec.max_jump_deg = UNREACHABLE, why, None, None
                    else:
                        sd = self._as_dict(sol)
                        r, desc, max_deg = self.worst_jump(sd, cj)
                        rec.max_jump_deg = max_deg
                        rec.solution = sol
                        if key_of(why) in ("m.ik_none_valid", "m.out_of_limits", "m.joint_jump"):
                            rec.status, rec.reason = UNREACHABLE, why  # from best_ik: already complete
                        elif why:
                            rec.status, rec.reason = UNREACHABLE, Msg("m.out_of_limits", detail=why)
                        elif r > 1.0:
                            rec.status, rec.reason = UNREACHABLE, Msg("m.joint_jump", desc=desc)
                        else:
                            reason = Msg("m.max_joint_change", deg=max_deg) if choice is None else \
                                Msg("m.ik_choice", deg=max_deg, chosen=choice[0], n=choice[1], cost=choice[2])
                            rec.status, rec.reason, rec.ik_ok = REACHABLE, reason, True
                            prev = sd
                counts[rec.status] = counts.get(rec.status, 0) + 1
                done_upto = i
                if progress:
                    progress(i, rec)
        except Stopped:
            with self.lock:
                for rec in records[done_upto + 1:]:
                    rec.status, rec.reason, rec.ik_ok = UNCHECKED, Msg("m.check_stopped"), False
                    rec.solution, rec.trajectory, rec.max_jump_deg = None, None, None
            counts["stopped"] = 1
        finally:
            self.publish_markers()
            self.publish_trail()
        return counts

    def generate_reachable(self, centre: Pose, settings: SamplerSettings, max_rounds: int = 8,
                           progress: Optional[Callable[[int, PoseRecord], None]] = None) -> Dict:
        """Generate and check, keep only reachable poses, and draw more until ``settings.count`` are found.

        Up to ``max_rounds`` x count candidates (grid mode: the grid once).  Deterministic for one seed.
        Returns {ok, dropped, wanted, stopped, reasons}; ``records`` then holds the centre and the reachable poses.
        """
        import dataclasses

        from collections import Counter

        from auto_handeye_calibration import sampling as smp

        settings.validate()
        grid = settings.mode == "grid"
        kept: List[PoseRecord] = []
        reasons: Counter = Counter()
        centre_rec, seen, stopped, wanted = None, 1, False, settings.count - 1
        for r in range(1, (1 if grid else max_rounds) + 1):
            n = settings.count if grid else 1 + r * max(settings.count - 1, 0)
            cand = smp.generate(centre, dataclasses.replace(settings, count=n, order=False))
            if grid:
                wanted = len(cand) - 1
            self.set_samples(centre, [cand[0]] + cand[seen:], settings)
            seen = len(cand)
            stopped = bool(self.check_reachability(progress).get("stopped"))
            recs = self.snapshot()
            centre_rec = recs[0]
            kept += [x for x in recs[1:] if x.ik_ok]
            for x in recs[1:]:
                if x.status == UNREACHABLE:
                    reasons[x.reason] += 1
            # nothing at all after two rounds: the range is hopeless, do not keep the operator waiting
            if stopped or len(kept) >= wanted or not centre_rec.ik_ok or (r >= 2 and not kept):
                break
        kept = kept[:wanted]
        by_sample = {id(x.sample): x for x in kept}
        ordered = smp.order_samples([centre_rec.sample] + [x.sample for x in kept], settings)
        with self.lock:
            self.records = [centre_rec] + [by_sample[id(x)] for x in ordered[1:]]
            self.selected = None
        self.publish_markers()
        self.publish_trail()
        top = reasons.most_common(1)
        return {"ok": len(kept) + int(centre_rec.ik_ok), "wanted": wanted + 1, "dropped": sum(reasons.values()),
                "stopped": stopped, "reason": top[0][0] if top else ""}

    # ------------------------------------------------------------- planning
    def _joint_goal(self, target: Dict[str, float]) -> Constraints:
        if not self.group_joints:  # fail closed: an empty goal would let MoveIt pick anything
            raise RuntimeError(Msg("m.no_group_joints"))
        c = Constraints(name="auto_handeye_calibration_joint_goal")
        for n in self.group_joints:
            c.joint_constraints.append(
                JointConstraint(joint_name=n, position=target[n], tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0)
            )
        return c

    def _plan(self, goal_constraints: Constraints) -> Tuple[Optional[RobotTrajectory], str]:
        if not self._move_group.wait_for_server(timeout_sec=float(self.P["service_timeout"])):
            return None, Msg("m.movegroup_missing")
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.group
        req.start_state.is_diff = True
        req.goal_constraints = [goal_constraints]
        req.num_planning_attempts = int(self.P["planning_attempts"])
        req.allowed_planning_time = float(self.P["planning_time"])
        req.max_velocity_scaling_factor = float(self.velocity_scaling)
        req.max_acceleration_scaling_factor = float(self.acceleration_scaling)
        req.planner_id = str(self.P["planner_id"])
        req.pipeline_id = str(self.P["pipeline_id"])
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        timeout = req.allowed_planning_time + 10.0
        ok = self._move_group.server_is_ready
        gh = None
        if self.stopping():
            return None, Msg("m.stopped")
        try:
            gh = self._wait(self._move_group.send_goal_async(goal), timeout, server_ok=ok)
            if gh is None or not gh.accepted:
                return None, Msg("m.plan_rejected")
            res = self._wait(gh.get_result_async(), timeout, server_ok=ok)
        except Stopped:
            if gh is not None:
                gh.cancel_goal_async()
            return None, Msg("m.stopped")
        except RuntimeError as exc:
            return None, Msg("m.plan_interrupted", detail=_exc_msg(exc))
        if res is None:
            return None, Msg("m.plan_timeout")
        if res.result.error_code.val != MoveItErrorCodes.SUCCESS:
            return None, Msg("m.plan_failed", code=error_name(res.result.error_code.val))
        traj = res.result.planned_trajectory
        if not traj.joint_trajectory.points:
            return None, Msg("m.plan_empty")
        return traj, ""

    def plan_to_joints(self, target: Dict[str, float]) -> Tuple[Optional[RobotTrajectory], str]:
        bad = self.model_problem()
        if bad is not None:
            return None, bad
        try:
            self.fresh_positions()
            goal = self._joint_goal(target)
        except RuntimeError as exc:
            return None, _exc_msg(exc)
        return self._plan(goal)

    def check_trajectory(self, traj: RobotTrajectory, goal: Dict[str, float], near_centre: bool = True,
                         check_move: bool = True) -> Optional[Msg]:
        """Validate a planned trajectory before it may be executed (see joints.JointModel.check_path):
        limits at every point, continuity, final point = goal, excursion beyond the start/goal span,
        every point near the centre configuration (``near_centre``) and the length of the move."""
        jt = traj.joint_trajectory
        names = list(jt.joint_names)
        if set(self.group_joints) - set(names):
            return Msg("m.path_joint_missing", joint=", ".join(sorted(set(self.group_joints) - set(names))))
        pts = [list(p.positions) for p in jt.points]
        start = dict(zip(names, pts[0])) if pts else {}
        centre = self.centre_joints if near_centre else None
        return self.jm.check_path(names, pts, start, goal, self.thr, centre=centre, check_move=check_move)

    def plan(self, index: int) -> Tuple[bool, str]:
        """Plan (preview only) from the current state to pose ``index``'s IK solution."""
        with self.lock:
            rec = self.records[index]
            sol, ik_ok = rec.solution, rec.ik_ok
        if sol is None or not ik_ok:
            return False, Msg("m.not_ik_checked")
        goal = self._as_dict(sol)
        traj, why = self.plan_to_joints(goal)
        if traj is not None:
            bad = self.check_trajectory(traj, goal)
            if bad is not None:  # never store a plan that fails the path checks
                traj, why = None, bad
        with self.lock:
            if traj is None:
                rec.trajectory = None
                rec.reason = why
            else:
                rec.trajectory, rec.plan_time = traj, time.monotonic()
                rec.status = PLANNED
                pts = traj.joint_trajectory.points
                rec.reason = Msg("m.planned", points=len(pts), secs=_secs(pts[-1].time_from_start))
        if traj is not None:
            self.publish_planned(traj)
        self.publish_markers()
        return traj is not None, why or rec.reason

    # ------------------------------------------------------------ execution
    def _start_matches_current(self, traj: RobotTrajectory) -> Tuple[bool, str]:
        jt = traj.joint_trajectory
        try:
            cur = self.current_positions(jt.joint_names, float(self.P["joint_state_max_age"]))
        except RuntimeError as exc:
            return False, _exc_msg(exc)
        tol, tol_m = float(self.P["start_tolerance"]), float(self.P["start_tolerance_m"])
        for n, v in zip(jt.joint_names, jt.points[0].positions):
            d = self.joint_delta(n, cur[n], v)
            if not self.jm.within_tolerance(n, d, tol, tol_m):
                if self._jtype(n) == "prismatic":
                    return False, Msg("m.start_mismatch_m", joint=n, mm=abs(d) * 1000)
                return False, Msg("m.start_mismatch", joint=n, deg=math.degrees(abs(d)))
        return True, ""

    def _halt(self, gh=None):
        """Publish "stop" (honoured by Humble's trajectory execution manager) and cancel ``gh``."""
        self.event_pub.publish(String(data="stop"))
        if gh is not None:
            try:
                gh.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f"cancel failed: {exc}")

    def execute_trajectory(self, traj: RobotTrajectory, plan_time: Optional[float] = None) -> Tuple[bool, str]:
        """Send one ExecuteTrajectory goal and wait for it. Refuses unless execute_motion is True."""
        if not self.execute_motion:
            raise ExecutionRefused(Msg("m.motion_disabled"))
        if plan_time is not None:
            age = time.monotonic() - plan_time
            if age > float(self.P["plan_max_age"]):
                return False, Msg("m.plan_expired", age=age, max=float(self.P["plan_max_age"]))
        if self.stopping():
            return False, Msg("m.stopped")
        bad = self.model_problem(motion=True)
        if bad is not None:
            return False, bad
        ok, why = self._start_matches_current(traj)
        if not ok:
            return False, why
        if not self._exec.wait_for_server(timeout_sec=float(self.P["service_timeout"])):
            return False, Msg("m.exec_missing")
        pts = traj.joint_trajectory.points
        timeout = _secs(pts[-1].time_from_start) * 3.0 + 30.0
        goal = ExecuteTrajectory.Goal(trajectory=traj)
        state = {"abandoned": False}

        def on_response(fut):  # a goal accepted after we gave up waiting must still be stopped
            gh = fut.result()
            if state["abandoned"] and gh is not None and gh.accepted:
                self.get_logger().warn("late-accepted ExecuteTrajectory goal: stopping it")
                self._halt(gh)

        # Last check and send under the lock that stop() / request_shutdown() take: a stop from another
        # thread either prevents the send or sees the goal in flight and halts it.
        with self.lock:
            if self.stopping():
                return False, Msg("m.stopped")
            self._exec_in_flight = True
            try:
                send = self._exec.send_goal_async(goal)
            except BaseException:
                self._exec_in_flight = False
                raise
        try:
            send.add_done_callback(on_response)
            gh = self._wait(send, 10.0, stoppable=False)  # need the handle even when stopping
            if gh is None:
                state["abandoned"] = True
                self._halt()
                return False, Msg("m.exec_send_timeout")
            if not gh.accepted:
                return False, Msg("m.exec_rejected")
            with self.lock:
                self._exec_gh = gh
            return self._wait_execution(gh, timeout)
        finally:
            with self.lock:
                self._exec_gh = None
                self._exec_in_flight = False

    def _wait_execution(self, gh, timeout: float) -> Tuple[bool, str]:
        fut = gh.get_result_async()
        t0 = time.monotonic()
        stop_at = None
        missing_since = None
        last_halt = 0.0
        while not fut.done():
            now = time.monotonic()
            if self.stopping():
                if stop_at is None:
                    stop_at = now
                if now - last_halt > 0.1:  # keep stopping until MoveIt reports a result
                    self._halt(gh)
                    last_halt = now
                if now - stop_at > float(self.P["stop_ack_timeout"]):
                    return False, Msg("m.stop_no_ack", secs=float(self.P["stop_ack_timeout"]))
            if not self._exec.server_is_ready():
                missing_since = missing_since or now
                if now - missing_since > 1.0:
                    return False, Msg("m.exec_server_gone")
            else:
                missing_since = None
            if now - t0 > timeout:
                self._halt(gh)
                return False, Msg("m.exec_timeout")
            time.sleep(0.02)
        res = fut.result()
        if res.result.error_code.val != MoveItErrorCodes.SUCCESS:
            return False, Msg("m.exec_failed", code=error_name(res.result.error_code.val))
        if stop_at is not None:
            return False, Msg("m.stopped_after_finish")
        return True, ""

    def _goal_error(self, target: Dict[str, float]):
        """(Msg if a joint misses the goal by more than goal_check_tolerance[_m] else None,
        largest rotary error in rad)."""
        cur = self.fresh_positions()
        tol, tol_m = float(self.P["goal_check_tolerance"]), float(self.P["goal_check_tolerance_m"])
        bad, worst_rot = None, 0.0
        for n in self.group_joints:
            d = self.joint_delta(n, cur[n], target[n])
            if self._jtype(n) != "prismatic":
                worst_rot = max(worst_rot, abs(d))
            if bad is None and not self.jm.within_tolerance(n, d, tol, tol_m):
                bad = Msg("m.goal_error_m", joint=n, mm=abs(d) * 1000) if self._jtype(n) == "prismatic" \
                    else Msg("m.goal_error", joint=n, deg=math.degrees(abs(d)))
        return bad, worst_rot

    def execute(self, index: int) -> Tuple[bool, str]:
        """Execute the stored (previewed) plan of pose ``index``."""
        if not self.execute_motion:
            raise ExecutionRefused(Msg("m.motion_disabled"))
        with self.lock:
            rec = self.records[index]
            traj, sol, ik_ok, pt = rec.trajectory, rec.solution, rec.ik_ok, rec.plan_time
        if sol is None or not ik_ok:
            return False, Msg("m.exec_not_checked")
        if traj is None:
            return False, Msg("m.no_plan")
        try:
            self.check_near_centre()
        except (ExecutionRefused, RuntimeError) as exc:
            return False, _exc_msg(exc)
        ok, why = self.execute_trajectory(traj, pt)
        err = None
        if ok:
            time.sleep(0.3)  # let /joint_states catch up
            try:
                err = self._goal_error(self._as_dict(sol))
            except RuntimeError as exc:
                ok, why = False, _exc_msg(exc)
        with self.lock:
            rec.trajectory = None  # a plan is used once
            if ok:
                if err[0] is not None:
                    rec.status, rec.reason = FAILED, err[0]
                    ok, why = False, rec.reason
                else:
                    rec.status, rec.reason = DONE, Msg("m.reached", deg=math.degrees(err[1]))
            elif key_of(why) in ("m.plan_expired", "m.start_mismatch", "m.js_stale", "m.js_missing_joint", "m.stopped",
                                 "m.user_ranges_unapplied", "m.limits_unknown"):
                rec.reason = why  # nothing moved; keep status
            else:
                rec.status, rec.reason = FAILED, why
        self.publish_markers()
        return ok, why or rec.reason

    def stop(self):
        """Halt sequences / waits; stop MoveIt execution only if this tool has a goal in flight."""
        self.stop_event.set()
        self._operator_q.put("stop")
        with self.lock:
            in_flight, gh = self._exec_in_flight, self._exec_gh
        if in_flight:
            self._halt(gh)

    # --------------------------------------------------- return to centre
    def plan_centre(self) -> Tuple[bool, str]:
        """Preview the motion back to the recorded centre configuration (step 1 of 2)."""
        try:
            cj = self.require_centre_joints()
        except RuntimeError as exc:
            return False, _exc_msg(exc)
        traj, why = self.plan_to_joints(cj)
        if traj is not None:
            # recovery move: may start anywhere, but must stay inside the limits, be continuous, end at
            # the centre and not swing beyond the start/goal span
            bad = self.check_trajectory(traj, cj, near_centre=False, check_move=False)
            if bad is not None:
                traj, why = None, bad
        with self.lock:
            self.centre_plan = traj
            self.centre_plan_time = time.monotonic()
        if traj is None:
            return False, why
        self.publish_planned(traj)
        return True, Msg("m.centre_path", secs=_secs(traj.joint_trajectory.points[-1].time_from_start))

    def execute_centre(self) -> Tuple[bool, str]:
        """Execute the previewed return-to-centre plan (step 2 of 2)."""
        if not self.execute_motion:
            raise ExecutionRefused(Msg("m.motion_disabled"))
        with self.lock:
            traj, pt = self.centre_plan, self.centre_plan_time
            self.centre_plan = None
        if traj is None:
            return False, Msg("m.preview_centre_first")
        return self.execute_trajectory(traj, pt)

    def return_to_centre(self) -> Tuple[bool, str]:
        """Headless convenience: plan_centre() then execute_centre()."""
        if not self.execute_motion:
            raise ExecutionRefused(Msg("m.motion_disabled"))
        ok, why = self.plan_centre()
        if not ok:
            return ok, why
        return self.execute_centre()

    # --------------------------------------------------------- sample hook
    def set_sample_mode(self, mode: str):
        if mode not in SAMPLE_MODES:
            raise ValueError(mode)
        self.sample_mode = mode

    def set_scaling(self, vel: float, acc: float):
        self.velocity_scaling = max(0.01, min(float(vel), self.max_velocity_scaling))
        self.acceleration_scaling = max(0.01, min(float(acc), self.max_acceleration_scaling))

    def take_sample(self) -> Tuple[bool, str]:
        mode = self.sample_mode
        if mode == "none":
            return False, Msg("m.sample_disabled")
        if mode == "builtin":
            return self.capture_sample(self.selected)
        timeout = float(self.P["sample_timeout"])
        if mode == "easy_handeye2":
            name = str(self.P["handeye_namespace"]) + "take_sample"
        else:
            name = str(self.P["trigger_service"])
            if not name:
                return False, Msg("m.trigger_unset")
        if mode not in self._sample_clients:
            if mode == "easy_handeye2":
                try:
                    from easy_handeye2_msgs.srv import TakeSample as srv  # lazy, optional
                except ImportError:
                    return False, Msg("m.eh_missing")
            else:
                from std_srvs.srv import Trigger as srv
            try:
                self._sample_clients[mode] = (srv, self.create_client(srv, name, callback_group=self._cb))
            except Exception as exc:  # noqa: BLE001  e.g. name already used with another type
                return False, Msg("m.client_failed", name=name, detail=str(exc))
        srv, client = self._sample_clients[mode]
        if not client.wait_for_service(timeout_sec=min(timeout, 3.0)):
            return False, Msg("m.service_missing", name=name)
        res = self._wait(client.call_async(srv.Request()), timeout)  # may raise Stopped
        if res is None:
            return False, Msg("m.service_timeout", name=name)
        if mode == "trigger":
            return bool(res.success), res.message
        return True, Msg("m.eh_sampled", n=len(res.samples.samples))

    # ------------------------------------------------ built-in hand-eye calibration
    def _on_srdf(self, msg: String):
        try:
            self.jm.set_srdf(msg.data)
            self.planning_groups = list(self.jm.groups)
        except ET.ParseError:
            pass

    def group_joints_from_srdf(self, group: str) -> List[str]:
        """Active (non-fixed, non-mimic) joints of an SRDF group, URDF order (joints.JointModel)."""
        return self.jm.group_joints(group)

    def _on_preview(self, msg):
        self._preview = msg
        self._preview_time = time.monotonic()

    def preview_image(self, max_age: float = 5.0):
        """Latest preview image as a numpy array (BGR or grey), or None if absent / older than max_age."""
        msg = self._preview
        if msg is None or time.monotonic() - self._preview_time > max_age:
            return None
        from auto_handeye_calibration.fiducial_node import image_to_numpy

        try:
            return image_to_numpy(msg)
        except ValueError:
            return None

    def health(self) -> Dict:
        """Non-blocking connection / data health for the GUI header."""
        h = {"moveit": self._move_group.server_is_ready() and self._ik.service_is_ready()}
        names = self.group_joints or list(self._js_pos)
        now = time.monotonic()
        with self._js_lock:
            ages = [now - self._js_time[n] for n in names if n in self._js_time]
        h["js_age"] = max(ages) if ages and len(ages) == len(names) else None
        h["js_ok"] = h["js_age"] is not None and h["js_age"] <= float(self.P["joint_state_max_age"])
        cam, marker = self.P["tracking_base_frame"], self.P["tracking_marker_frame"]
        h["marker_age"] = None
        if cam and marker:
            try:
                tr = self.tf_buffer.lookup_transform(cam, marker, Time())
                st = tr.header.stamp
                h["marker_age"] = self.get_clock().now().nanoseconds * 1e-9 - (st.sec + st.nanosec * 1e-9)
            except Exception:  # noqa: BLE001
                pass
        h["marker_ok"] = h["marker_age"] is not None and h["marker_age"] <= float(self.P["tf_max_age"])
        h["detector"] = self._det_last
        return h

    def _on_det_status(self, msg):
        for st in msg.status:
            kv = {v.key: v.value for v in st.values}
            kv["level"] = str(int.from_bytes(st.level, "little") if isinstance(st.level, bytes) else st.level)
            self._det_status[(msg.header.stamp.sec, msg.header.stamp.nanosec)] = kv
            self._det_last = kv
        while len(self._det_status) > 200:
            self._det_status.pop(next(iter(self._det_status)))

    def _lookup(self, parent: str, child: str, t=None):
        tr = self.tf_buffer.lookup_transform(parent, child, t if t is not None else Time())
        from auto_handeye_calibration.handeye_solver import R_from_quat, make_T

        q, p = tr.transform.rotation, tr.transform.translation
        return make_T(R_from_quat((q.x, q.y, q.z, q.w)), (p.x, p.y, p.z)), tr.header.stamp

    RETRYABLE_SAMPLE = ("m.marker_too_few", "m.marker_stale", "m.marker_unstable", "m.no_det_status",
                        "m.det_quality", "m.marker_tf_missing", "m.robot_tf_at_time")

    def capture_sample(self, pose_index: Optional[int] = None) -> Tuple[bool, str]:
        """Built-in sample with retries (see ``_capture_once`` for the gates)."""
        ok, why = self._capture_once(pose_index)
        for _ in range(max(0, int(self.P["sample_retries"]))):
            if ok or key_of(why) not in self.RETRYABLE_SAMPLE:
                break
            self.get_logger().info(f"sample rejected ({why}); measuring again")
            ok, why = self._capture_once(pose_index)
        return ok, why

    def _capture_once(self, pose_index: Optional[int] = None) -> Tuple[bool, str]:
        """Record base->effector and camera->marker at the same settled instant (built-in mode).

        Rejects when either TF is missing, the newest marker TF is older than tf_max_age, the marker
        pose is not stable over stable_window, or (if detector_status_topic is set) the detector
        status for that very image is missing / fails the marker-count or reprojection gate.
        """
        from auto_handeye_calibration import handeye_solver as hs

        cam, marker = self.P["tracking_base_frame"], self.P["tracking_marker_frame"]
        if not cam or not marker:
            return False, Msg("m.tracking_unset")
        window = float(self.P["stable_window"])
        obs = {}
        t_end = time.monotonic() + window
        while True:
            if self.stopping():
                raise Stopped(Msg("m.stopped"))
            try:
                T, st = self._lookup(cam, marker)
                obs[(st.sec, st.nanosec)] = T
            except Exception as exc:  # noqa: BLE001  tf2 exceptions
                if time.monotonic() > t_end:
                    return False, Msg("m.marker_tf_missing", cam=cam, marker=marker, detail=str(exc))
            if time.monotonic() > t_end:
                break
            time.sleep(0.05)
        if len(obs) < 2:
            return False, Msg("m.marker_too_few", n=len(obs), cam=cam, marker=marker, window=window)
        stamps = sorted(obs)
        last = stamps[-1]
        now = self.get_clock().now().nanoseconds * 1e-9
        age = now - (last[0] + last[1] * 1e-9)
        if age > float(self.P["tf_max_age"]):
            return False, Msg("m.marker_stale", cam=cam, marker=marker, age=age, max=self.P["tf_max_age"])
        Ts = list(obs.values())
        Tm = hs.mean_T(Ts)
        spread = [hs.T_diff(T, Tm) for T in Ts]
        smm, sdeg = max(x[0] for x in spread), max(x[1] for x in spread)
        if smm > float(self.P["stable_translation_mm"]) or sdeg > float(self.P["stable_rotation_deg"]):
            return False, Msg("m.marker_unstable", n=len(Ts), mm=smm, deg=sdeg, tmm=self.P["stable_translation_mm"],
                              tdeg=self.P["stable_rotation_deg"])
        info = {"pose_index": -1 if pose_index is None else int(pose_index), "observations": len(Ts),
                "stability_mm": round(smm, 4), "stability_deg": round(sdeg, 5)}
        if self.P["detector_status_topic"]:
            kv = self._det_status.get(last)
            if kv is None:
                return False, Msg("m.no_det_status")
            n, rms = int(kv.get("markers", 0)), float(kv.get("reprojection_rms_px", "nan"))
            if kv.get("detected") != "true" or n < int(self.P["detector_min_markers"]) or \
                    not rms <= float(self.P["detector_max_rms_px"]):
                return False, Msg("m.det_quality", n=n, rms=rms, reason=kv.get("reason", ""))
            info.update({"marker_count": n, "reprojection_rms_px": rms})
        try:
            from rclpy.time import Time as RTime

            bTe, _ = self._lookup(self.robot_base_frame, self.robot_effector_frame,
                                  RTime(seconds=last[0], nanoseconds=last[1]))
        except Exception as exc:  # noqa: BLE001
            return False, Msg("m.robot_tf_at_time", base=self.robot_base_frame, eff=self.robot_effector_frame, detail=str(exc))
        cTm = obs[last]
        with self.lock:
            self.hand_samples.append(hs.Sample(bTe, cTm, last[0] + last[1] * 1e-9, info))
            n = len(self.hand_samples)
        if "marker_count" in info:
            return True, Msg("m.sampled_det", n=n, mm=smm, deg=sdeg, markers=info["marker_count"],
                             rms=info["reprojection_rms_px"])
        return True, Msg("m.sampled", n=n, mm=smm, deg=sdeg)

    def remove_sample(self, i: int):
        with self.lock:
            del self.hand_samples[i]
            self.hand_result = None

    def calibration_frames(self) -> Dict[str, str]:
        return {"robot_base": self.robot_base_frame, "robot_effector": self.robot_effector_frame,
                "tracking_base": self.P["tracking_base_frame"], "tracking_marker": self.P["tracking_marker_frame"]}

    def compute_builtin(self, method: Optional[str] = None) -> Tuple[bool, str]:
        from auto_handeye_calibration import handeye_solver as hs

        with self.lock:
            samples = list(self.hand_samples)
        try:
            r = hs.solve(samples, str(self.P["setup"]), method or str(self.P["solver_method"]))
        except (ValueError, hs.DegenerateSamples) as exc:
            self.hand_result = None
            return False, self._solver_error(exc)
        self.hand_result = r
        return True, Msg("m.calib_done", n=len(samples))

    @staticmethod
    def _solver_error(exc) -> Msg:
        from auto_handeye_calibration import handeye_solver as hs

        if isinstance(exc, hs.UnreliableMethod):
            return Msg("m.calib_unreliable", method=exc.method, version=exc.version,
                       available=", ".join(exc.available))
        if isinstance(exc, hs.DegenerateSamples):
            return Msg("m.calib_degenerate", deg=exc.second_axis_deg, min=exc.minimum)
        if isinstance(exc, hs.TooFewSamples):
            return Msg("m.calib_too_few", n=exc.n, min=exc.minimum)
        return Msg("m.calib_failed", detail=str(exc))

    def save_builtin(self, path: str) -> Tuple[bool, str]:
        from datetime import datetime

        from auto_handeye_calibration import handeye_solver as hs

        with self.lock:
            samples = list(self.hand_samples)
        hs.save(path, samples, self.calibration_frames(), str(self.P["setup"]), self.hand_result,
                method=self.hand_result.method if self.hand_result else str(self.P["solver_method"]),
                created=datetime.now().isoformat(timespec="seconds"))
        return True, Msg("m.saved_samples_result" if self.hand_result else "m.saved_samples", n=len(samples), path=path)

    def load_builtin(self, path: str) -> Tuple[bool, str]:
        from auto_handeye_calibration import handeye_solver as hs

        d = hs.load(path)
        if d["setup"] != self.P["setup"] or d["frames"] != self.calibration_frames():
            return False, Msg("m.load_mismatch", setup=d["setup"], frames=d["frames"])
        with self.lock:
            self.hand_samples = list(d["samples"])
            self.hand_result = None
        return True, Msg("m.loaded_samples", n=len(d["samples"]))

    # ------------------------------------------------ discovery (settings panel)
    def discover(self) -> Dict[str, List[str]]:
        from rclpy.action import get_action_names_and_types

        def by_type(pairs, t):
            return sorted(n for n, types in pairs if t in types)

        actions = get_action_names_and_types(self)
        services = self.get_service_names_and_types()
        topics = self.get_topic_names_and_types()
        try:
            import yaml

            y = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
            frames = sorted(set(y) | {v.get("parent") for v in y.values() if isinstance(v, dict) and v.get("parent")})
        except Exception:  # noqa: BLE001
            frames = []
        return {
            "frames": frames,
            "groups": list(self.planning_groups),
            "move_group_actions": by_type(actions, "moveit_msgs/action/MoveGroup"),
            "execute_actions": by_type(actions, "moveit_msgs/action/ExecuteTrajectory"),
            "ik_services": by_type(services, "moveit_msgs/srv/GetPositionIK"),
            "trigger_services": by_type(services, "std_srvs/srv/Trigger"),
            "joint_state_topics": by_type(topics, "sensor_msgs/msg/JointState"),
            "string_topics": by_type(topics, "std_msgs/msg/String"),
            "diagnostic_topics": by_type(topics, "diagnostic_msgs/msg/DiagnosticArray"),
            "image_topics": by_type(topics, "sensor_msgs/msg/Image"),
            "camera_info_topics": by_type(topics, "sensor_msgs/msg/CameraInfo"),
        }

    # ------------------------------------------------ easy_handeye2 calibration
    def _eh_call(self, srv_name: str, type_name: str):
        try:
            import easy_handeye2_msgs.srv as ehs  # lazy, optional
        except ImportError:
            raise RuntimeError(Msg("m.eh_missing"))
        srv = getattr(ehs, type_name)
        name = str(self.P["handeye_namespace"]) + srv_name
        key = ("eh", name)
        if key not in self._sample_clients:
            try:
                self._sample_clients[key] = self.create_client(srv, name, callback_group=self._cb)
            except Exception as exc:  # noqa: BLE001
                raise RuntimeError(Msg("m.client_failed", name=name, detail=str(exc)))
        client = self._sample_clients[key]
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError(Msg("m.eh_server_hint", name=name))
        res = self._wait(client.call_async(srv.Request()), float(self.P["calibration_timeout"]), stoppable=False)
        if res is None:
            raise RuntimeError(Msg("m.service_timeout", name=name))
        return res

    def compute_calibration(self) -> Tuple[bool, str]:
        """Call easy_handeye2 compute_calibration; report the transform and the sample count."""
        try:
            n = len(self._eh_call("get_sample_list", "TakeSample").samples.samples)
            res = self._eh_call("compute_calibration", "ComputeCalibration")
        except RuntimeError as exc:
            return False, _exc_msg(exc)
        if not res.valid:
            return False, Msg("m.eh_invalid", n=n)
        cal = res.calibration
        t, q = cal.transform.translation, cal.transform.rotation
        rpy = matrix_to_rpy_deg(quat_to_matrix((q.x, q.y, q.z, q.w)))
        prm = cal.parameters
        return True, Msg("m.eh_result", name=prm.name, type=prm.calibration_type, n=n, tx=t.x, ty=t.y, tz=t.z,
                         qx=q.x, qy=q.y, qz=q.z, qw=q.w, r=rpy[0], p=rpy[1], y=rpy[2])

    def save_calibration(self) -> Tuple[bool, str]:
        try:
            res = self._eh_call("save_calibration", "SaveCalibration")
        except RuntimeError as exc:
            return False, _exc_msg(exc)
        if not res.success:
            return False, Msg("m.eh_save_failed")
        return True, Msg("m.eh_saved", path=res.filepath.data)

    # ------------------------------------------------------- run sequence
    def operator_respond(self, decision: str):
        """Step-confirm decisions: before a move 'go' | 'skip' | 'stop';
        after arrival 'sample' | 'continue' (no sample) | 'skip' | 'stop'."""
        if decision == "stop":
            self.stop()
        else:
            self._operator_q.put(decision)

    def _wait_operator(self) -> str:
        while True:
            if self.stopping():
                return "stop"
            try:
                d = self._operator_q.get(timeout=0.1)
            except queue.Empty:
                continue
            return "stop" if self.stopping() else d

    def run_all(
        self,
        step_confirm: bool = False,
        confirm_before_move: bool = False,
        progress: Optional[Callable[[int, PoseRecord], None]] = None,
        waiting: Optional[Callable[[int, str], None]] = None,
    ) -> Dict[str, int]:
        """For every IK-checked pose: plan -> (confirm) -> execute -> settle -> (confirm) -> sample.

        Fully automatic (default): each plan is executed right after it is computed.
        ``step_confirm``: after arrival wait for operator_respond('sample'|'continue'|'skip'|'stop').
        ``confirm_before_move`` (with step_confirm): after planning, the plan is published and the
        sequence waits for operator_respond('go'|'skip'|'stop') before moving.
        ``waiting(index, phase)`` is called with phase 'before' or 'after'.
        Returns {done, failed, skipped, sample_failed, stopped}.
        A Stop requested earlier is NOT cleared here (see ``reset_stop``): the run then returns stopped.
        """
        if not self.execute_motion:
            raise ExecutionRefused(Msg("m.motion_disabled"))
        if self.stopping():
            return {"done": 0, "failed": 0, "skipped": 0, "sample_failed": 0, "stopped": 1}
        bad = self.model_problem(motion=True)
        if bad is not None:
            raise ExecutionRefused(bad)
        while not self._operator_q.empty():
            self._operator_q.get_nowait()
        self.check_near_centre()
        summary = {"done": 0, "failed": 0, "skipped": 0, "sample_failed": 0, "stopped": 0}
        with self.lock:
            n = len(self.records)

        def note(i, status=None, reason=None):
            if status is not None:
                with self.lock:
                    self.records[i].status, self.records[i].reason = status, reason
            self.publish_markers()
            if progress:
                progress(i, self.records[i])

        try:
            for i in range(n):
                rec = self.records[i]
                if self.stopping():
                    raise Stopped()
                if rec.solution is None or not rec.ik_ok:
                    summary["skipped"] += 1
                    continue
                self.select(i)
                while True:
                    ok, why = self.plan(i)
                    if not ok:
                        break
                    self.select(i)  # shows the stored plan that will be executed
                    if not (step_confirm and confirm_before_move):
                        decision = "go"
                        break
                    if waiting:
                        waiting(i, "before")
                    decision = self._wait_operator()
                    if decision == "go" and time.monotonic() - rec.plan_time > float(self.P["plan_max_age"]):
                        self.get_logger().info(f"pose {i}: preview expired while waiting, re-planning")
                        continue
                    break
                if self.stopping():
                    raise Stopped()
                if not ok:
                    summary["failed"] += 1
                    note(i, FAILED, why)
                    continue  # robot did not move
                if decision == "stop":
                    raise Stopped()
                if decision == "skip":
                    with self.lock:
                        rec.trajectory = None
                    summary["skipped"] += 1
                    note(i, SKIPPED, Msg("m.skipped_not_moved"))
                    continue
                ok, why = self.execute(i)
                note(i)
                if not ok:
                    if self.stopping():
                        raise Stopped()
                    summary["failed"] += 1
                    summary["stopped"] = 1
                    self.get_logger().error(f"pose {i}: {why}; sequence aborted")
                    break  # robot state uncertain after a failed execution
                if not self._sleep(self.settle_time):
                    raise Stopped()
                do_sample = self.sample_mode != "none"
                if step_confirm:
                    if waiting:
                        waiting(i, "after")
                    decision = self._wait_operator()
                    if decision == "stop":
                        raise Stopped()
                    if decision == "skip":
                        summary["skipped"] += 1
                        note(i, SKIPPED, Msg("m.skipped_no_sample"))
                        continue
                    do_sample = decision == "sample"
                if do_sample:
                    ok, why = self.take_sample()
                    with self.lock:
                        rec.sampled = ok
                    if not ok:
                        summary["sample_failed"] += 1
                        note(i, SAMPLE_FAILED, Msg("m.sample_failed", why=why))
                        continue
                    note(i, DONE, why)
                summary["done"] += 1
                note(i)
        except Stopped:
            summary["stopped"] = 1
        return summary

    # -------------------------------------------------------- visualisation
    def _color(self, status: str, a: float = 1.0) -> ColorRGBA:
        r, g, b = STATUS_COLORS.get(status, (1.0, 1.0, 1.0))
        return ColorRGBA(r=r, g=g, b=b, a=a)

    def publish_markers(self):
        with self.lock:
            records = list(self.records)
            sel = self.selected
        arr = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        clear.header.frame_id = self.base_frame
        arr.markers.append(clear)
        s = float(self.P["marker_scale"])
        stamp = self.get_clock().now().to_msg()
        for i, rec in enumerate(records):
            pose = rec.sample.pose
            m = quat_to_matrix(pose.quaternion)
            o = Point(x=pose.position[0], y=pose.position[1], z=pose.position[2])
            k = 1.8 if i == sel else 1.0
            triad = Marker(ns="triads", id=i, type=Marker.LINE_LIST, action=Marker.ADD)
            triad.header.frame_id, triad.header.stamp = self.base_frame, stamp
            triad.pose.orientation.w = 1.0
            triad.scale.x = 0.004 * k
            for ax, col in enumerate(((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))):
                end = Point(x=o.x + s * k * m[0, ax], y=o.y + s * k * m[1, ax], z=o.z + s * k * m[2, ax])
                triad.points += [o, end]
                c = ColorRGBA(r=col[0], g=col[1], b=col[2], a=1.0)
                triad.colors += [c, c]
            sphere = Marker(ns="status", id=i, type=Marker.SPHERE, action=Marker.ADD)
            sphere.header.frame_id, sphere.header.stamp = self.base_frame, stamp
            sphere.pose.position = o
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.25 * s * k
            sphere.color = self._color(rec.status)
            label = Marker(ns="labels", id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
            label.header.frame_id, label.header.stamp = self.base_frame, stamp
            label.pose.position = Point(x=o.x, y=o.y, z=o.z + 0.4 * s)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.35 * s
            label.color = self._color(rec.status)
            label.text = f"{i}" + ("*" if i == sel else "")
            arr.markers += [triad, sphere, label]
        self.marker_pub.publish(arr)

    def select(self, index: Optional[int]):
        """Select a row: highlight it, show its ghost and its stored plan (what Execute would run)."""
        self.selected = index
        self.publish_markers()
        if index is None:
            return
        self.publish_ghost(index)
        with self.lock:
            traj = self.records[index].trajectory if index < len(self.records) else None
        self.publish_planned(traj)

    def publish_ghost(self, index: int):
        with self.lock:
            if index is None or index >= len(self.records):
                return
            rec = self.records[index]
            sol, status = rec.solution, rec.status
        msg = DisplayRobotState()
        if sol is None:
            msg.hide = True
        else:
            msg.state = RobotState(joint_state=sol)
            if status == UNREACHABLE:
                msg.highlight_links.append(ObjectColor(id=self.tool_frame, color=self._color(UNREACHABLE, 0.6)))
        self.ghost_pub.publish(msg)

    def publish_trail(self):
        with self.lock:
            sols = [r.solution for r in self.records if r.solution is not None and r.ik_ok]
        start = self.centre_solution or (sols[0] if sols else None)
        msg = DisplayTrajectory(model_id=str(self.P["robot_model_name"]))
        if start is None or not self.group_joints:
            self.trail_pub.publish(msg)
            return
        names = self.group_joints
        msg.trajectory_start = RobotState(joint_state=start)
        jt = JointTrajectory(joint_names=names)
        dt = float(self.P["ghost_trajectory_dt"])
        for k, sol in enumerate(sols):
            pos = self._as_dict(sol)
            jt.points.append(JointTrajectoryPoint(positions=[pos[n] for n in names], time_from_start=_dur((k + 1) * dt)))
        msg.trajectory = [RobotTrajectory(joint_trajectory=jt)]
        self.trail_pub.publish(msg)

    def publish_planned(self, traj: Optional[RobotTrajectory]):
        msg = DisplayTrajectory(model_id=str(self.P["robot_model_name"]))
        if traj is not None:
            js = self.current_joint_state()
            if js is not None:
                msg.trajectory_start = RobotState(joint_state=js)
            msg.trajectory = [traj]
        self.plan_pub.publish(msg)


def make_backend(args=None, **kwargs) -> SamplerBackend:
    if not rclpy.ok():
        rclpy.init(args=args)
    node = SamplerBackend(**kwargs)
    node.start_spinning()
    return node
