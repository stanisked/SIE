"""Verify the supervised action sequence with the Step 77.2 mock UART."""
import json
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


@pytest.mark.parametrize("exit_reason", ["goal", "nav2_abort", "operator_cancel", "input_loss", "feedback_stale",
                                         "costmap_timeout_before_arm", "costmap_timeout_armed", "lease_stop_inflight",
                                         "unsupported_departure"])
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
        assert fx.device.operations.count("STOP") == 1
        stop_index = fx.device.operations.index("STOP")
        assert fx.device.operations[stop_index + 1] == "CSTATUS_V1"
        assert owner.drive_state()[0] == "STOPPED"
        canceled.append(True)
        return future(SimpleNamespace(goals_canceling=[object()]))

    def send(goal):
        assert goal.path is path and not owner.armed
        sent.append(goal)
        outcome = SimpleNamespace(status=GoalStatus.STATUS_ABORTED if exit_reason in {"nav2_abort", "costmap_timeout_before_arm",
                                                                               "costmap_timeout_armed"}
                                  else GoalStatus.STATUS_SUCCEEDED,
                                  result=SimpleNamespace(error_code=motion.FollowPath.Result.CONTROLLER_TIMED_OUT
                                                         if exit_reason.startswith("costmap_timeout")
                                                         else (106 if exit_reason == "nav2_abort" else 0),
                                                         error_msg=""))
        result = future(outcome, done=lambda: (exit_reason == "costmap_timeout_before_arm"
                                          or "CVEL_V1" in fx.device.operations
                                          and exit_reason in {"goal", "nav2_abort", "costmap_timeout_armed"}
                                          or bool(canceled) and exit_reason in {"feedback_stale", "lease_stop_inflight", "unsupported_departure"}))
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
        if exit_reason == "feedback_stale" and owner.armed:
            owner.request_stop("ENCODER_ODOMETRY_STALE")
            owner.step()
        if exit_reason == "lease_stop_inflight" and owner.armed:
            with owner.lock:
                owner.begin_stop_locked("COMMAND_LEASE_STALE")
            # Pause the worker between its transition and the wire confirmation.
            assert owner.stop_reason is None
            assert owner.drive_state() == ("STOPPING", "COMMAND_LEASE_STALE")

            def finish_worker_stop():
                assert owner.drive_state() == ("STOPPING", "COMMAND_LEASE_STALE")
                owner.send_stop("COMMAND_LEASE_STALE")

            monkeypatch.setattr(owner, "step", finish_worker_stop)
        if exit_reason == "input_loss":
            raise ValueError("MOTION_INPUTS_LOST")

    monkeypatch.setattr(motion.planner.rclpy, "spin_until_future_complete", lambda *args, **kwargs: None)
    action = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=send)
    if exit_reason == "goal":
        motion.execute_follow_path(check, owner, pump, report, action, path, guard)
        assert report["follow_path"]["status"] == GoalStatus.STATUS_SUCCEEDED
        assert not canceled
    elif exit_reason == "unsupported_departure":
        assert motion.execute_follow_path(
            check, owner, pump, report, action, path, guard,
            start_check=lambda: "NATIVE_DEPARTURE_BLOCKED") == "NATIVE_DEPARTURE_BLOCKED"
        assert canceled and report["follow_path_terminated"]
    elif exit_reason == "nav2_abort":
        assert motion.execute_follow_path(check, owner, pump, report, action, path, guard) == "FOLLOW_PATH_FAILED"
        assert not canceled
    elif exit_reason.startswith("costmap_timeout"):
        assert motion.execute_follow_path(check, owner, pump, report, action, path, guard) == \
            "NAV2_LOCAL_COSTMAP_UPDATE_TIMEOUT"
        assert report["follow_path"]["error_code"] == motion.FollowPath.Result.CONTROLLER_TIMED_OUT
        assert not canceled
    elif exit_reason == "lease_stop_inflight":
        assert motion.execute_follow_path(check, owner, pump, report, action, path, guard) == "COMMAND_LEASE_STALE"
        assert canceled and report["stop_request_reason"] == "COMMAND_LEASE_STALE"
    elif exit_reason == "feedback_stale":
        assert motion.execute_follow_path(check, owner, pump, report, action, path, guard) == "ENCODER_ODOMETRY_STALE"
        assert canceled and report["follow_path_terminated"]
    else:
        expected = motion.OperatorCancel if exit_reason == "operator_cancel" else ValueError
        with pytest.raises(expected):
            motion.execute_follow_path(check, owner, pump, report, action, path, guard)
        assert canceled and report["follow_path_cancel_acknowledged"]
    assert report["priority_stop_verified"] and report["submitted_goals"] == 1
    assert not owner.armed and owner.pending is None and fx.device.targets == (0, 0)
    if exit_reason in {"costmap_timeout_before_arm", "unsupported_departure"}:
        assert "CARM_V1" not in fx.device.operations and "CVEL_V1" not in fx.device.operations
    else:
        assert fx.device.operations.index("CENTRY_V1") < fx.device.operations.index("CARM_V1")
        assert fx.device.operations.index("CARM_V1") < fx.device.operations.index("CVEL_V1")
    assert not any(op.startswith("CPWM_") for op in fx.device.operations)


def motion_velocity(source):
    from tools.diagnostics.step76.execution import Velocity

    return Velocity(**source)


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


def test_session_reuses_stack_after_nav2_failures_without_route_confirmation(monkeypatch, tmp_path):
    check = SimpleNamespace(
        evidence=tmp_path, failure=None, edge_owners={("base_link", "ld19_sensor"): []},
        reconcile_native_tf=lambda **_: pytest.fail("GOAL depended on an audit journal"),
    )
    owner = SimpleNamespace(claim_attempted=False)
    report = {"submitted_goals": 0}
    inputs = iter(["START", "GOAL 0.4 0 0", "GOAL 0.5 0 0", "GOAL 0.6 0 0", "GOAL 2 0 0", "GOAL 3 0 0", "GOAL 4 0 0"])
    clients, destroyed, planned, followed = [], [], [], []

    def prompt(*args):
        line = next(inputs, None)
        if line is None:
            raise motion.OperatorCancel()
        return line

    def client(node, kind, topic):
        clients.append(kind)
        return SimpleNamespace(server_is_ready=lambda: len(ready_checks) != 2, destroy=lambda: destroyed.append(kind))

    def submit(node, action, start, goal, kind, *, start_stamp, pump, on_path, live):
        planned.append(goal)
        if len(planned) == 1:
            return {"status": GoalStatus.STATUS_ABORTED, "error_code": 208}
        path = Path()
        path.header.frame_id = "map"
        path.poses.append(PoseStamped())
        on_path(path)
        return {"status": GoalStatus.STATUS_SUCCEEDED, "error_code": 0}

    def follow(check, owner, pump, report, action, path, guard):
        followed.append(path)
        if len(followed) == 2:
            absent = SimpleNamespace(server_is_ready=lambda: False)
            return real_follow(check, owner, pump, report, absent, path, guard)
        owner.claim_attempted = True
        report.update(priority_stop_verified=True, follow_path={"status": 6})
        return "NAV2_LOCAL_COSTMAP_UPDATE_TIMEOUT" if len(followed) == 1 else "FOLLOW_PATH_SUCCEEDED"

    monkeypatch.setattr(motion, "ActionClient", client)
    ready_checks, stopped_poses = [], []

    def localization(_):
        ready_checks.append(None)
        return None if len(ready_checks) == 1 else ((0., 0., 0.), 123)

    monkeypatch.setattr(motion, "localization", localization)
    monkeypatch.setattr(motion, "trace_stopped_pose", lambda *_: stopped_poses.append(True))
    monkeypatch.setattr(motion.planner, "submit", submit)
    real_follow = motion.execute_follow_path
    monkeypatch.setattr(motion, "execute_follow_path", follow)
    monkeypatch.setattr(motion, "settle", lambda *_: {"mode": "STOPPED"})

    rows = []
    motion.exercise(check, owner, lambda seconds, ready: ready(), report,
                    read_command=prompt, poll_command=lambda: None, journal=rows.append)
    assert report["operator_session_authorized"] and report["motion_outcome"] == "OPERATOR_CANCELLED"
    assert len(planned) == 4 and len(followed) == 3 and len(stopped_poses) == 2 and len(clients) == len(destroyed) == 2
    assert rows[0]["event"] == "GOAL_DEFERRED"
    assert [row["outcome"] for row in rows if row["event"] == "FOLLOW_PATH_RESULT"] == [
        "NAV2_LOCAL_COSTMAP_UPDATE_TIMEOUT", "FOLLOW_PATH_UNAVAILABLE",
        "FOLLOW_PATH_SUCCEEDED"]
    unavailable = next(row for row in rows if row.get("outcome") == "FOLLOW_PATH_UNAVAILABLE")
    assert unavailable["stop"] is None and unavailable["action"] is None


def test_stopped_pose_trace_preserves_lookup_stamps_and_reports_missing_frame():
    from geometry_msgs.msg import TransformStamped

    rows = []
    calls = []

    def lookup(frame, child, time):
        calls.append((frame, child, time.nanoseconds))
        if frame == "map":
            raise motion.TransformException("no map transform")
        row = TransformStamped()
        row.header.stamp.nanosec = 123
        row.transform.translation.x = .42
        row.transform.rotation.w = 1.
        return row

    check = SimpleNamespace(last_encoder_stamp=123, tf_buffer=SimpleNamespace(lookup_transform=lookup),
                            motion_trace=SimpleNamespace(emit=lambda kind, **fields: rows.append((kind, fields))))
    motion.trace_stopped_pose(check, 3, (0., 0., 0.), {"epoch": 5})
    event, fields = rows[0]
    assert event == "post_stop_pose" and fields["goal_index"] == 3 and fields["stop_epoch"] == 5
    assert fields["poses"]["odom"]["stamp_ns"] == 123
    assert fields["poses"]["odom"]["position_m"][0] == .42
    assert "unavailable" in fields["poses"]["map"]
    assert calls == [("odom", "base_link", 123), ("map", "base_link", 123)]


def test_pipe_operator_source_retains_explicit_start_and_cancel():
    import os

    reader, writer = os.pipe()
    try:
        os.write(writer, b"START\nGOAL 0.6 0 0\nCANCEL\n")
        commands = motion.LineCommands(reader)
        assert commands.poll() == "START"
        assert commands.poll() == "GOAL 0.6 0 0"
        with pytest.raises(motion.OperatorCancel):
            commands.poll()
    finally:
        os.close(writer)
        os.close(reader)


def test_live_planner_keeps_waiting_beyond_offline_compute_budget():
    stamp = Time(sec=42)
    path = Path()
    path.header.frame_id = "map"
    intervals = []
    result = future(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=SimpleNamespace(error_code=0, error_msg="", planning_time=Duration(sec=20), path=path)),
        done=lambda: len(intervals) >= 5)
    request = future(SimpleNamespace(accepted=True, get_result_async=lambda: result))
    client = SimpleNamespace(send_goal_async=lambda goal: request, server_is_ready=lambda: True)
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp)))

    def pump(seconds, ready):
        intervals.append(seconds)
        return ready()

    row = motion.planner.submit(node, client, (0., 0., 0.), (1., 0., 0.), "test", pump=pump, live=True)
    assert row["status"] == GoalStatus.STATUS_SUCCEEDED
    assert len(intervals) == 5


@pytest.mark.parametrize("accepted", [False, True])
def test_delayed_follow_acceptance_is_resolved_after_stop(monkeypatch, accepted):
    calls = []
    report = {"submitted_goals": 0}
    reason = "FOLLOW_PATH_GOAL_RESPONSE_TIMEOUT"
    owner = SimpleNamespace(mode="STOPPED", claim_attempted=True,
                            request_stop=lambda why, **kw: calls.append("stop_requested") or why,
                            step=lambda: calls.append("stop_confirmed"),
                            drive_state=lambda: ("STOPPED", reason))
    result = future(SimpleNamespace(status=GoalStatus.STATUS_CANCELED),
                    done=lambda: "cancel_requested" in calls)

    def cancel():
        calls.append("cancel_requested")
        return future(SimpleNamespace(goals_canceling=[]))

    handle = SimpleNamespace(accepted=accepted, get_result_async=lambda: result, cancel_goal_async=cancel)
    request = future(handle, done=lambda: "stop_confirmed" in calls)
    action = SimpleNamespace(server_is_ready=lambda: True, send_goal_async=lambda _: request)
    monkeypatch.setattr(motion.planner.rclpy, "spin_until_future_complete", lambda *args, **kw: None)

    assert motion.execute_follow_path(SimpleNamespace(), owner, lambda _, ready: ready(), report,
                                      action, Path(), lambda: None) == reason
    assert report["follow_path_terminated"] and report["priority_stop_verified"]
    assert calls == ["stop_requested", "stop_confirmed"] + (["cancel_requested"] if accepted else [])


def test_unknown_request_is_fenced_and_late_acceptance_is_cancelled(monkeypatch):
    callbacks, cancellations = [], []
    handle = SimpleNamespace(accepted=True, cancel_goal_async=lambda: cancellations.append(True))
    request = future(handle, done=lambda: False)
    request.add_done_callback = callbacks.append
    monkeypatch.setattr(motion.planner.rclpy, "spin_until_future_complete", lambda *args, **kw: None)
    assert motion.planner.finish_action(SimpleNamespace(), request) == (False, None)
    callbacks[0](future(handle))
    assert cancellations == [True]


@pytest.mark.parametrize("stop_verified,action_terminated", [(False, True), (True, False)])
def test_follow_path_cannot_return_to_goals_with_unconfirmed_stop_or_action(monkeypatch,
                                                                        stop_verified, action_terminated):
    owner = SimpleNamespace(mode="STOPPED", claim_attempted=True,
                            request_stop=lambda why, **kw: why, step=lambda: None,
                            drive_state=lambda: ("STOPPED" if stop_verified else "STOPPING",
                                                 "FOLLOW_PATH_REJECTED"))
    action = SimpleNamespace(server_is_ready=lambda: True,
                             send_goal_async=lambda _: future(SimpleNamespace(accepted=False)))
    monkeypatch.setattr(motion.planner, "finish_action", lambda *args: (action_terminated, None))
    reason = "FOLLOW_PATH_TERMINATION_UNVERIFIED" if stop_verified else "PRIORITY_STOP_UNVERIFIED"
    with pytest.raises(ValueError, match=reason):
        motion.execute_follow_path(SimpleNamespace(), owner, lambda _, ready: ready(),
                                   {"submitted_goals": 0}, action, Path(), lambda: None)


@pytest.mark.parametrize("command", ["STOP\n", "CANCEL\n", ""])
def test_handshake_operator_interrupt_drains_delayed_planner_goal(monkeypatch, command):
    import os

    reader, writer = os.pipe()
    if command:
        os.write(writer, command.encode())
    os.close(writer)
    calls = []
    result = future(SimpleNamespace(status=GoalStatus.STATUS_CANCELED),
                    done=lambda: "cancel" in calls)

    def cancel():
        calls.append("cancel")
        return future(SimpleNamespace(goals_canceling=[]))

    handle = SimpleNamespace(accepted=True, get_result_async=lambda: result, cancel_goal_async=cancel)
    request = future(handle, done=lambda: "accepted" in calls)
    client = SimpleNamespace(send_goal_async=lambda _: request)
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=1))))
    monkeypatch.setattr(motion.planner.rclpy, "spin_until_future_complete",
                        lambda *args, **kw: calls.append("accepted"))

    def interrupted_pump(seconds, ready):
        motion.LineCommands(reader).poll()
        return ready()

    try:
        with pytest.raises(motion.OperatorCancel):
            motion.planner.submit(node, client, (0., 0., 0.), (1., 0., 0.), "test",
                                  pump=interrupted_pump, live=True)
    finally:
        os.close(reader)
    assert calls == ["accepted", "cancel", "accepted"]


def test_worker_fault_invalidates_prior_stop_and_captures_fresh_latch_before_cancel(monkeypatch):
    calls = []
    fault = {"mode": "FAULT", "epoch": 80, "reason": "BREAKAWAY_NOT_FOUND", "fault_wheel": "LEFT"}
    owner = SimpleNamespace(mode="STOPPED", claim_attempted=True,
                            request_stop=lambda why, **kw: calls.append("stop_requested") or why)

    def step():
        raise ValueError("ENCODER_ODOMETRY_FAULT_LATCHED")

    def cleanup():
        calls.append("emergency_stop_and_status")
        owner.last_status = fault
        return True

    owner.step, owner.cleanup = step, cleanup
    action = SimpleNamespace(server_is_ready=lambda: True,
                             send_goal_async=lambda _: future(SimpleNamespace(accepted=False)))
    monkeypatch.setattr(motion.planner, "finish_action", lambda *_: (calls.append("action_cleanup") is None, None))
    report = {"submitted_goals": 5, "priority_stop_verified": True}
    with pytest.raises(ValueError, match="ENCODER_ODOMETRY_FAULT_LATCHED"):
        motion.execute_follow_path(SimpleNamespace(), owner, lambda _, ready: ready(),
                                   report, action, Path(), lambda: None)
    assert report["submitted_goals"] == 6 and report["priority_stop_verified"] is False
    assert report["emergency_stop_acknowledged"]
    assert report["terminal_controller_fault"] == fault
    assert calls == ["stop_requested", "emergency_stop_and_status", "action_cleanup"]
