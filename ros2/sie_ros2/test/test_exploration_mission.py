"""Mission through the R38 supervisor, stamped velocity adapter and mock UART."""
import json
from types import SimpleNamespace

import pytest

pytest.importorskip("nav2_msgs.msg")
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path

from test_step77_2_nav2_unified import Fixture
from test_step77_4_motion import future, motion_velocity
from tools.diagnostics import exploration_mission, step77_4_motion as motion


def grid(stamp, *lines):
    values = {"#": 100, ".": 0, "?": -1}
    return dict(width=len(lines[0]), height=len(lines), resolution_m=.5, frame="map",
                header_stamp_ns=stamp, data=[values[cell] for line in lines for cell in line],
                origin={"position_m": [0., 0., 0.], "orientation_xyzw": [0., 0., 0., 1.]})


def test_multiroom_mission_uses_supervisor_and_mock_uart(monkeypatch, tmp_path):
    first = grid(1, "#########", "#...????#", "#...????#", "#...????#", "#########")
    second = grid(2, "#########", "#......?#", "#......?#", "#......?#", "#########")
    final = grid(3, "#########", "#.......#", "#.......#", "#.......#", "#########")
    fx = Fixture(monkeypatch)
    owner = fx.owner
    owner.mode = fx.device.mode = "LEGACY"
    owner.claim_attempted = False
    check = SimpleNamespace(live_map=first, last_disarmed_velocity=None, failure=None)
    state = {"pose": (.75, 1.25, 0.), "localization_reads": 0}

    def locate(_):
        state["localization_reads"] += 1
        if state["localization_reads"] == 1:
            return None
        return state["pose"], fx.ros_ns()

    report = {"submitted_goals": 0}
    mission = exploration_mission.ExplorationMission(
        check, report, commands=SimpleNamespace(read=lambda *_: "START", poll=lambda: None), locate=locate)
    monkeypatch.setattr(motion, "localization", locate)
    monkeypatch.setattr(motion.planner.rclpy, "spin_until_future_complete", lambda *_, **__: None)
    planned, followed = [], []
    active = None

    def plan(node, action, start, goal, kind, *, start_stamp, pump, on_path, live):
        planned.append(goal)
        if len(planned) == 1:
            return dict(status=GoalStatus.STATUS_ABORTED, error_code=208)
        path = Path()
        path.header.frame_id = "map"
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = goal[:2]
        path.poses.append(pose)
        on_path(path)
        return dict(status=GoalStatus.STATUS_SUCCEEDED, error_code=0)

    def send(goal):
        nonlocal active
        previous = fx.device.operations.count("CVEL_V1")
        followed.append(goal.path.poses[-1].pose.position)
        accepted_goal = len(followed)
        active = True

        def done():
            return fx.device.operations.count("CVEL_V1") > previous

        def result():
            nonlocal active
            if active:
                active = False
                if accepted_goal > 1:
                    target = followed[-1]
                    state["pose"] = (target.x, target.y, 0.)
                    check.live_map = second if accepted_goal == 2 else final
            return SimpleNamespace(status=GoalStatus.STATUS_ABORTED if accepted_goal == 1
                                   else GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0))
        return future(SimpleNamespace(accepted=True, get_result_async=lambda: SimpleNamespace(done=done, result=result)))

    def pump(seconds, ready):
        deadline = fx.device.now + seconds * 1000
        while fx.device.now < deadline:
            if ready():
                return True
            if active:
                fx.command()
                if fx.events and fx.events[-1]["event"] == "nav2_velocity_not_offered":
                    check.last_disarmed_velocity = motion_velocity(fx.events[-1]["source"])
            fx.step(.02)
        return ready()

    monkeypatch.setattr(motion, "ActionClient", lambda *_: SimpleNamespace(
        server_is_ready=lambda: True, send_goal_async=send, destroy=lambda: None))
    monkeypatch.setattr(motion.planner, "submit", plan)
    rows = []
    motion.exercise(check, owner, pump, report, read_command=mission.read, poll_command=mission.poll,
                    journal=rows.append, on_outcome=mission.observe_outcome)
    mission.save_map(tmp_path)
    assert report["motion_outcome"] == "EXPLORATION_COMPLETE"
    assert len(planned) == 4 and len(set(planned)) == 4 and report["submitted_goals"] == 3
    assert [row["outcome"] for row in rows if row["event"] == "FOLLOW_PATH_RESULT"] == [
        "FOLLOW_PATH_FAILED", "FOLLOW_PATH_SUCCEEDED", "FOLLOW_PATH_SUCCEEDED"]
    assert owner.drive_state()[0] == "STOPPED" and fx.device.operations.count("STOP") == 3
    assert state["localization_reads"] > len(planned)
    assert json.loads((tmp_path / report["mission_map"]).read_text()) == final


def test_rejected_frontier_is_incomplete_and_localization_recovers():
    source = grid(1, "#####", "#..?#", "#####")
    check = SimpleNamespace(live_map=source)
    pose = None
    mission = exploration_mission.ExplorationMission(
        check, {}, commands=object(), locate=lambda _: pose)
    assert mission.next_goal() is None
    pose = ((.75, .75, 0.), 1)
    assert mission.next_goal().startswith("GOAL")
    mission.observe_outcome({"event": "PLAN_RESULT", "status": GoalStatus.STATUS_ABORTED, "error_code": 208})
    assert mission.next_goal() is None
    check.live_map = {**source, "header_stamp_ns": 2}
    assert mission.next_goal().startswith("GOAL")


def test_operator_cancellation_preserves_partial_map(tmp_path):
    def cancel():
        raise motion.OperatorCancel()

    source = grid(1, "#####", "#..?#", "#####")
    mission = exploration_mission.ExplorationMission(
        SimpleNamespace(live_map=source), {}, commands=SimpleNamespace(poll=cancel))
    mission.authorized = True
    with pytest.raises(motion.OperatorCancel):
        mission.read(lambda _, ready: ready(), "")
    mission.save_map(tmp_path)
    assert json.loads((tmp_path / mission.report["mission_map"]).read_text()) == source


def test_free_space_at_map_boundary_is_not_completion():
    source = grid(1, "...", "...")
    mission = exploration_mission.ExplorationMission(
        SimpleNamespace(live_map=source), {}, commands=object(),
        locate=lambda _: ((.75, .75, 0.), 1))
    assert mission.next_goal() is None
    assert mission.report["exploration_status"] == "WAITING_FOR_MAP_COVERAGE_AT_OPEN_BOUNDARY"
