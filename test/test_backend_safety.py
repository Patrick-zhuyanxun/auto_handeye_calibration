# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 Patrick-zhu
"""Backend gates without any robot: stop / shutdown latch and joint-range fail-closed behaviour.
Action names are private to this test and the execute client is a stub that only records goals."""
import math
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("moveit_msgs")
from moveit_msgs.msg import RobotTrajectory  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.task import Future  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from trajectory_msgs.msg import JointTrajectoryPoint  # noqa: E402

from auto_handeye_calibration import ros_interface as ri  # noqa: E402
from auto_handeye_calibration.i18n import key_of  # noqa: E402
from auto_handeye_calibration.sampling import Pose, SamplePose  # noqa: E402

URDF = """<robot name="r"><link name="a"/><link name="b"/><joint name="J6" type="revolute"><parent link="a"/>
<child link="b"/><limit lower="-3.9" upper="3.9" effort="1" velocity="1"/></joint></robot>"""


class ExecStub:
    def __init__(self):
        self.sent = 0

    def wait_for_server(self, timeout_sec=None):
        return True

    def server_is_ready(self):
        return True

    def send_goal_async(self, _goal):
        self.sent += 1
        f = Future()
        f.set_result(type("GH", (), {"accepted": False})())
        return f


@pytest.fixture
def make(monkeypatch):
    monkeypatch.setattr(ri.SamplerBackend, "process_shutdown", False)  # restored after the test
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    nodes = []

    def f(urdf=True, **params):
        p = {"execute_motion": True, "joint_names": ["J6"], "sample_mode": "none", "execute_action": "/ahc_unit/exec",
             "move_group_action": "/ahc_unit/move", "ik_service": "/ahc_unit/ik", "joint_states_topic": "/ahc_unit/js",
             "execution_event_topic": "/ahc_unit/event", "robot_description_topic": "/ahc_unit/description",
             "robot_description_semantic_topic": "/ahc_unit/semantic", **params}
        b = ri.SamplerBackend(node_name="ahc_unit", context=ctx,
                              parameter_overrides=[Parameter(k, value=v) for k, v in p.items()])
        nodes.append(b)
        b._exec = ExecStub()
        b._group_checked = True
        b._on_js(JointState(name=["J6"], position=[0.0]))
        b.centre, b.centre_joints = Pose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)), {"J6": 0.0}
        b.records = [ri.PoseRecord(SamplePose(b.centre, (0,) * 6, True))]
        if urdf:
            b._on_description(String(data=URDF))
        return b

    yield f
    for b in nodes:
        b.destroy_node()
    rclpy.shutdown(context=ctx)


def send(b):
    """execute_trajectory with a fresh joint state; returns the reason key."""
    b._on_js(JointState(name=["J6"], position=[0.0]))
    t = RobotTrajectory()
    t.joint_trajectory.joint_names = ["J6"]
    t.joint_trajectory.points = [JointTrajectoryPoint(positions=[0.0])]
    ok, why = b.execute_trajectory(t, time.monotonic())
    assert not ok
    return key_of(why)


def test_positive_control_goal_is_sent(make):
    b = make()
    assert send(b) == "m.exec_rejected" and b._exec.sent == 1


def test_shutdown_request_is_latched_for_the_process(make):
    b, other = make(), make()
    b.request_shutdown()
    for x in (b, other, make()):  # also backends created afterwards (GUI settings rebuild)
        x.reset_stop()
        assert send(x) == "m.stopped"
        assert x.run_all()["stopped"] == 1
        assert x._exec.sent == 0


def test_shutdown_request_during_the_last_checks(make, monkeypatch):
    b = make()
    monkeypatch.setattr(b._exec, "wait_for_server", lambda timeout_sec=None: b.request_shutdown() or True)
    assert send(b) == "m.stopped" and b._exec.sent == 0


def test_run_all_does_not_clear_an_earlier_stop(make):
    b = make()
    b.stop()
    assert b.run_all()["stopped"] == 1 and b.stop_event.is_set()
    assert send(b) == "m.stopped" and b._exec.sent == 0
    b.reset_stop()  # a new user request
    assert send(b) == "m.exec_rejected" and b._exec.sent == 1


@pytest.mark.parametrize("urdf,rng", [(False, "J6:-90:90"), (True, "J66:-90:90")])  # no URDF; joint name typo
def test_user_range_that_cannot_be_applied_refuses_everything(make, urdf, rng):
    b = make(urdf=urdf, joint_limits_override=[rng])
    key = "m.user_ranges_unapplied"
    assert key_of(b.override_summary()) == "m.overrides_unapplied"
    with pytest.raises(RuntimeError) as e:
        b.check_reachability()
    assert key_of(e.value) == key
    assert key_of(b.plan_to_joints({"J6": math.radians(95)})[1]) == key
    assert key_of(b.plan_centre()[1]) == key
    assert send(b) == key
    with pytest.raises(ri.ExecutionRefused) as e:
        b.run_all()
    assert key_of(e.value) == key and b._exec.sent == 0


def test_user_range_applied_once_the_urdf_arrives(make):
    b = make(urdf=False, joint_limits_override=["J6:-90:90"])
    b._on_description(String(data=URDF))
    assert b.model_problem(motion=True) is None
    assert key_of(b.override_summary()) == "m.overrides"
    assert b.jm.info("J6").upper == pytest.approx(math.pi / 2)


def test_no_user_range_and_no_urdf_is_preview_only(make):
    b = make(urdf=False)
    assert b.model_problem(wait=0.0) is None  # checking / planning allowed
    assert send(b) == "m.limits_unknown"
    with pytest.raises(ri.ExecutionRefused) as e:
        b.run_all()
    assert key_of(e.value) == "m.limits_unknown" and b._exec.sent == 0
