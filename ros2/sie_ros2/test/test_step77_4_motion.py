"""Verify the supervised action sequence with the Step 77.2 mock UART."""
from types import SimpleNamespace

import pytest

pytest.importorskip("nav2_msgs.msg")
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration, Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from test_step77_2_nav2_unified import Fixture
from tools.diagnostics import step77_4_motion as motion


def future(value, *, done=lambda: True):
    return SimpleNamespace(done=done, result=lambda: value)


@pytest.mark.parametrize("exit_reason", ["goal", "operator_cancel", "input_loss"])
def test_real_follow_path_goal_through_stamped_mock_wire(monkeypatch, exit_reason):
    fx = Fixture(monkeypatch)
    owner = fx.owner
    owner.mode = fx.device.mode = "LEGACY"
    owner.claim_attempted = False
    check = SimpleNamespace(last_disarmed_velocity=None)
    report = {"submitted_goals": 0}
    path = Path()
    path.header.frame_id = "map"
    canceled = []
    sent = []

    def cancel():
        # The independent action service cannot delay priority STOP.
        assert fx.device.operations[-2:] == ["STOP", "CSTATUS_V1"]
        canceled.append(True)
        return future(SimpleNamespace(goals_canceling=[object()]))

    def send(goal):
        assert goal.path is path and not owner.armed
        sent.append(goal)
        outcome = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                  result=SimpleNamespace(error_code=0, error_msg=""))
        result = future(outcome, done=lambda: exit_reason == "goal" and "CVEL_V1" in fx.device.operations)
        return future(SimpleNamespace(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel))

    def pump(seconds, ready):
        end = fx.device.now + seconds * 1000
        while fx.device.now < end:
            if ready():
                return True
            if sent:
                # Capture a real stamped command via the adapter, including
                # the initially disarmed Nav2 stream and fresh post-arm input.
                fx.command()
                if fx.events and fx.events[-1]["event"] == "nav2_velocity_not_offered":
                    check.last_disarmed_velocity = motion_velocity(fx.events[-1]["source"])
            fx.step(.02)
        return ready()

    def guard():
        if "CVEL_V1" not in fx.device.operations:
            return
        if exit_reason == "operator_cancel":
            raise motion.OperatorCancel("OPERATOR_CANCELLED")
        if exit_reason == "input_loss":
            raise ValueError("MOTION_INPUTS_LOST")

    monkeypatch.setattr(motion.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    action = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send)
    if exit_reason == "goal":
        motion.execute_follow_path(check, owner, pump, report, action, path, guard)
        assert report["follow_path"]["status"] == GoalStatus.STATUS_SUCCEEDED
        assert not canceled
    else:
        expected = motion.OperatorCancel if exit_reason == "operator_cancel" else ValueError
        with pytest.raises(expected):
            motion.execute_follow_path(check, owner, pump, report, action, path, guard)
        assert canceled and report["follow_path_cancel_acknowledged"]
    assert report["priority_stop_verified"] and report["submitted_goals"] == 1
    assert not owner.armed and owner.pending is None and fx.device.targets == (0, 0)
    assert fx.device.operations.index("CENTRY_V1") < fx.device.operations.index("CARM_V1")
    assert fx.device.operations.index("CARM_V1") < fx.device.operations.index("CVEL_V1")
    assert not any(op.startswith("CPWM_") for op in fx.device.operations)


def motion_velocity(source):
    from tools.diagnostics.step76.execution import Velocity

    return Velocity(**source)


def test_rejected_plan_never_becomes_follow_path(monkeypatch):
    monkeypatch.setattr(motion.planner, "evaluate_path", lambda *args: None)
    with pytest.raises(ValueError, match="LIVE_PATH_REFUSED:SWEPT_FOOTPRINT_BLOCKED"):
        motion.validate_path({"validation": "SWEPT_FOOTPRINT_BLOCKED"}, None, None)


def test_compute_path_preserves_planner_payload_and_pumps_uart():
    stamp = Time(sec=42, nanosec=123)
    path = Path()
    path.header.frame_id, path.header.stamp = "map", stamp
    waypoint = PoseStamped()
    waypoint.header = path.header
    waypoint.pose.orientation.w = 1.
    path.poses.append(waypoint)
    received, intervals, forwarded = [], [], []
    result = SimpleNamespace(error_code=0, error_msg="", planning_time=Duration(nanosec=10), path=path)
    outcome = future(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=result))
    handle = future(SimpleNamespace(accepted=True, get_result_async=lambda: outcome))
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp)))
    client = SimpleNamespace(send_goal_async=lambda goal: (received.append(goal), handle)[1])

    def pump(seconds, ready):
        intervals.append(seconds)
        return ready()

    row = motion.planner.submit(node, client, (0., 0., 0.), (1., 0., 0.), "test",
                                start_stamp=stamp, pump=pump, on_path=forwarded.append)
    assert forwarded == [path] and forwarded[0] is path
    assert received[0].use_start and received[0].planner_id == "GridBased"
    assert received[0].start.header.stamp == stamp
    assert row["path_stamp_ns"] == row["start_stamp_ns"] == 42_000_000_123
    assert intervals == [5, 10]


def test_path_clearance_includes_navigation_turns(monkeypatch):
    route = [(0., 0., 0.), (0., 1., 0.), (1., 1., 0.)]
    monkeypatch.setattr(motion.planner, "evaluate_path", lambda *_: route)
    checked = []
    footprint = SimpleNamespace(sweep=lambda _, poses: checked.extend(poses))
    result, tangents = motion.validate_path({"validation": "PASS"}, None, footprint)
    assert result == route and tangents == checked
    assert (0., 1., pytest.approx(1.57079632679)) in tangents
