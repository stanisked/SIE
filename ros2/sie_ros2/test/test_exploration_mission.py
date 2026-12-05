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


@pytest.mark.parametrize("avoid_approach", (False, True))
def test_multiroom_mission_uses_supervisor_and_mock_uart(monkeypatch, tmp_path, avoid_approach):
    first = grid(1, "#########", "#...????#", "#...????#", "#...????#", "#########")
    second = grid(2, "#########", "#......?#", "#......?#", "#......?#", "#########")
    final = grid(3, "#########", "#.......#", "#.......#", "#.......#", "#########")
    fx = Fixture(monkeypatch)
    owner = fx.owner
    owner.mode = fx.device.mode = "LEGACY"
    owner.claim_attempted = False
    check = SimpleNamespace(live_map=first, last_disarmed_velocity=None, failure=None)
    state = {"pose": (.75, 1.25, 0.), "localization_reads": 0}
    if avoid_approach:
        check.grids = {exploration_mission.LOCAL_COSTMAP: {
            "frame": "odom", "resolution_m": .5, "origin_m": [0., 0.],
            "orientation_xyzw": [0., 0., 0., 1.], "width": 1, "height": 1, "data": [0],
        }}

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
        if avoid_approach:
            for x, y in (start[:2], (start[0] + .5, start[1]) if len(planned) in {2, 3}
                         else (start[0], start[1] + .5)):
                entry = PoseStamped()
                entry.pose.position.x, entry.pose.position.y = x, y
                path.poses.append(entry)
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
                                   else GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(
                                       error_code=106 if avoid_approach and accepted_goal == 1 else 0))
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
                    journal=rows.append, on_outcome=mission.observe_outcome, orient_path=mission.orient_path,
                    approach_is_new=mission.approach_is_new if avoid_approach else None)
    if avoid_approach:
        assert sum(row.get("reason") == "APPROACH_REPEATS_NO_VALID_CONTROL" for row in rows) == 1
    mission.save_map(tmp_path)
    assert report["motion_outcome"] == "EXPLORATION_COMPLETE"
    assert len(planned) == len(set(planned)) == (5 if avoid_approach else 4)
    assert report["submitted_goals"] == 3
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


def test_unknown_start_uses_nav2_without_modifying_grid_or_declaring_completion():
    source = grid(1, "#######", "#?...?#", "#######")
    state = SimpleNamespace(live_map=source)
    journal = []
    mission = exploration_mission.ExplorationMission(
        state, {}, commands=object(), journal=journal.append,
        locate=lambda _: ((.75, .75, 0.), 1))
    command = mission.next_goal()
    assert command.startswith("GOAL")
    assert mission.report["exploration_progress"]["robot_cell_occupancy"] == -1
    assert mission.grid.cell(*mission.grid.index(*map(float, command.split()[1:3]))) == 0
    assert state.live_map == source
    assert any(row["event"] == "EXPLORATION_GOAL_SELECTED" for row in journal)


def test_physical_trial_map_replay():
    import math
    import os
    from pathlib import Path

    evidence = os.environ.get("SIE_EXPLORATION_REPLAY_EVIDENCE")
    if evidence is None:
        pytest.skip("set SIE_EXPLORATION_REPLAY_EVIDENCE to verified cWagux evidence")
    directory = Path(evidence)
    first = json.loads((directory / "first_occupancy_grid.json").read_text())
    source = json.loads((directory / "unified_occupancy_grid.json").read_text())
    assert first["data"] == source["data"]
    with (directory / "navigation_goals.jsonl").open() as stream:
        plans = [row for line in stream if (row := json.loads(line))["event"] == "PLAN_RESULT"]
    check = SimpleNamespace(live_map=source)
    mission = exploration_mission.ExplorationMission(
        check, {}, commands=object(), locate=lambda _: ((0., 0., 0.), 1))
    goal = tuple(map(float, mission.next_goal().split()[1:]))
    assert math.hypot(*goal[:2]) > max(math.dist(row["start"][:2], row["goal"][:2]) for row in plans)
    assert goal[2] == pytest.approx(math.atan2(goal[1], goal[0]))
    with (directory / "navigation_command_trace.jsonl").open() as stream:
        settled = [row for line in stream if (row := json.loads(line))["event"] == "post_stop_pose"][-1]
    final = settled["poses"]["map"]
    mission = exploration_mission.ExplorationMission(
        check, {}, commands=object(),
        locate=lambda _: ((*final["position_m"][:2], -1.4237454617144372), final["stamp_ns"]))
    assert mission.next_goal().startswith("GOAL")
    assert mission.report["exploration_progress"]["robot_map_cell"] == (25, 54)
    assert mission.report["exploration_progress"]["robot_cell_occupancy"] == -1
    assert mission.grid.data == first["data"]


def test_second_trial_map_replay_diversifies_failed_approach():
    import math
    import os
    from pathlib import Path

    evidence = os.environ.get("SIE_EXPLORATION_SECOND_REPLAY_EVIDENCE")
    if evidence is None:
        pytest.skip("set SIE_EXPLORATION_SECOND_REPLAY_EVIDENCE to verified xkavDq evidence")
    directory = Path(evidence)
    source = json.loads((directory / "unified_occupancy_grid.json").read_text())
    with (directory / "navigation_goals.jsonl").open() as stream:
        selections = [row for line in stream if (row := json.loads(line))["event"] == "EXPLORATION_GOAL_SELECTED"]
    assert len(selections) == 6
    current = selections[-1]
    mission = exploration_mission.ExplorationMission(
        SimpleNamespace(live_map=source), {}, commands=object(),
        locate=lambda _: (tuple(current["robot_pose_map"]), current["pose_stamp_ns"]))
    mission.next_goal()
    assert mission.revision.hex() == current["map_revision_sha256"]
    mission.attempted = {tuple(row["goal"][:2]) for row in selections[2:5]}
    failed = {tuple(row["goal"][:2]) for row in selections[3:5]}
    mission.failed = failed.copy()
    mission.last_successful_start = tuple(selections[2]["robot_pose_map"][:2])
    goal = tuple(map(float, mission.next_goal().split()[1:]))
    assert min(math.dist(goal[:2], point) for point in failed) > min(
        math.dist(current["goal"][:2], point) for point in failed)
    assert mission.grid.cell(*mission.grid.index(*goal[:2])) == 0
    assert source == mission.grid.source


def test_autonomous_orientation_follows_actual_final_approach_only():
    mission = exploration_mission.ExplorationMission(SimpleNamespace(), {}, commands=object())
    path = Path()
    for x, y in ((0., 0.), (1., 0.), (1., .3), (1., .3)):
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.w = 1.
        path.poses.append(pose)
    original = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    from math import pi, atan2
    assert mission.orient_path(path) == pytest.approx(pi / 2)
    assert [(p.pose.position.x, p.pose.position.y) for p in path.poses] == original
    assert path.poses[0].pose.orientation.w == 1.
    end = path.poses[-1].pose.orientation
    assert 2 * atan2(end.z, end.w) == pytest.approx(pi / 2)
    assert mission.orient_path(Path()) is None


@pytest.mark.parametrize("scenario", ["single", "repeat", "pending_cancel", "no_pose", "no_route",
                                      "controller_fault", "operator_stop"])
def test_operational_motion_block_recovery(monkeypatch, scenario):
    from test_step76_unified_uart import ManualRecoveryDevice

    fx = Fixture(monkeypatch, device=ManualRecoveryDevice(), recovery=True)
    owner = fx.owner
    state = {"pose": (.75, 1.25, 0.), "active": None, "block": None, "holds": 0}
    source = grid(1, "#########", "#....???#", "#....???#", "#....???#", "#########")
    check = SimpleNamespace(live_map=source, last_disarmed_velocity=None, failure=None,
                            get_clock=fx.node.get_clock)
    report = {"submitted_goals": 0}
    planned, followed, rows, canceled = [], [], [], []

    def locate(_):
        if scenario == "no_pose" and state["block"] is not None:
            return None
        return state["pose"], fx.ros_ns()

    def poll():
        if state["block"] is not None and state["active"] is None:
            state["holds"] += 1
            if scenario == "controller_fault":
                fx.device.mode = "FAULT"
            if scenario == "operator_stop" or (scenario in {"no_pose", "no_route"} and state["holds"] > 10):
                raise motion.OperatorCancel()

    mission = exploration_mission.ExplorationMission(
        check, report, commands=SimpleNamespace(read=lambda *_: "START", poll=poll), locate=locate)
    monkeypatch.setattr(motion, "localization", locate)
    monkeypatch.setattr(motion.planner.rclpy, "spin_until_future_complete", lambda *_, **__: None)

    def plan(node, action, start, goal, kind, *, start_stamp, pump, on_path, live):
        planned.append(goal)
        if scenario == "no_route" and state["block"] is not None:
            return dict(status=GoalStatus.STATUS_ABORTED, error_code=208)
        path = Path()
        path.header.frame_id = "map"
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = goal[:2]
        path.poses.append(pose)
        on_path(path)
        return dict(status=GoalStatus.STATUS_SUCCEEDED, error_code=0)

    def send(goal):
        old = state["active"]
        assert old is None or old["terminal"]
        slot = {"terminal": False, "cancel": False, "start_count": fx.device.operations.count("CVEL_V1"),
                "target": goal.path.poses[-1].pose.position, "index": len(followed)}
        followed.append(slot)
        state["active"] = slot

        def done():
            return slot["terminal"]

        def result():
            assert slot["terminal"]
            state["active"] = None
            if not slot["cancel"]:
                state["pose"] = (slot["target"].x, slot["target"].y, 0.)
                state["block"] = None
                check.live_map = grid(2 + slot["index"], "#########", "#.......#", "#.......#", "#.......#", "#########")
            return SimpleNamespace(status=GoalStatus.STATUS_CANCELED if slot["cancel"] else GoalStatus.STATUS_SUCCEEDED,
                                   result=SimpleNamespace(error_code=0))

        def cancel():
            canceled.append(slot["index"])
            slot["cancel"] = True
            slot["terminal"] = scenario != "pending_cancel"
            return future(SimpleNamespace(goals_canceling=[object()]))

        return future(SimpleNamespace(accepted=True,
                                      get_result_async=lambda: SimpleNamespace(done=done, result=result),
                                      cancel_goal_async=cancel))

    def pump(seconds, ready):
        deadline = fx.device.now + seconds * 1000
        while fx.device.now < deadline:
            if ready():
                return True
            slot = state["active"]
            if slot is not None and not slot["terminal"]:
                old = fx.command()
                if fx.events[-1]["event"] == "nav2_velocity_not_offered":
                    check.last_disarmed_velocity = motion_velocity(fx.events[-1]["source"])
                if fx.device.operations.count("CVEL_V1") > slot["start_count"]:
                    if slot["index"] < (2 if scenario == "repeat" else 1):
                        if state["block"] != slot["index"]:
                            fx.device.block()
                            state["block"] = slot["index"]
                            slot["stale"] = old
                    else:
                        # Re-inject old DDS data after the new arm.
                        previous = followed[-2]["stale"]
                        fx.node.callback(previous, {})
                        assert owner.stop_pending is None
                        assert owner.pending is None or owner.pending[0].stamp_ros_ns != (
                            previous.header.stamp.sec * 10**9 + previous.header.stamp.nanosec)
                        slot["terminal"] = True
            fx.step(.02)
        return ready()

    monkeypatch.setattr(motion, "ActionClient", lambda *_: SimpleNamespace(
        server_is_ready=lambda: True, send_goal_async=send, destroy=lambda: None))
    monkeypatch.setattr(motion.planner, "submit", plan)

    def exercise():
        motion.exercise(check, owner, pump, report, read_command=mission.read, poll_command=mission.poll,
                        journal=rows.append, on_outcome=mission.observe_outcome,
                        recovery_epoch=mission.recovery_epoch, recovery_path_is_new=mission.recovery_path_is_new)

    if scenario == "pending_cancel":
        with pytest.raises(ValueError, match="FOLLOW_PATH_TERMINATION_UNVERIFIED"):
            exercise()
    elif scenario == "controller_fault":
        with pytest.raises(ValueError, match="CONTINUOUS_FAULT_OR_INVALID_MODE|ENCODER_ODOMETRY_FAULT_LATCHED"):
            exercise()
    else:
        exercise()
    arms = fx.device.operations.count("CARM_V1")
    if scenario in {"single", "repeat"}:
        assert report["motion_outcome"] == "EXPLORATION_COMPLETE"
        assert arms == (3 if scenario == "repeat" else 2)
        assert len({goal[:2] for goal in planned}) == arms
        assert mission.world.stopped_motion_block is None
        assert len([r for r in rows if r["event"] == "MOTION_BLOCK_STOPPED"]) == arms - 1
    else:
        assert arms == 1
        assert len(followed) == (2 if scenario == "controller_fault" else 1)
    assert canceled == list(range(2 if scenario in {"repeat", "controller_fault"} else 1))


def test_sixth_mission_approach_replay():
    import os
    from pathlib import Path as FilePath
    from tools.diagnostics.step75_6b.recorded_grid import Grid
    from tools.diagnostics.step75_6d.local_costmap import TOPIC

    evidence = os.environ.get("SIE_STEP79_REPLAY_EVIDENCE")
    if evidence is None:
        pytest.skip("set SIE_STEP79_REPLAY_EVIDENCE to checksum-verified sixth mission")
    directory = FilePath(evidence)
    goals = [json.loads(line) for line in (directory / "navigation_goals.jsonl").read_text().splitlines()]
    plans = [row for row in goals if row["event"] == "PLAN_RESULT"]
    collisions = [json.loads(line) for line in (directory / "nav2_collision_context.jsonl").read_text().splitlines()]
    check = SimpleNamespace(grids={})
    mission = exploration_mission.ExplorationMission(check, {}, commands=object())
    mission.grid = Grid(json.loads((directory / "unified_occupancy_grid.json").read_text()))
    mission.revision = b"same map content for goals 6 through 14"
    deferred = []
    for index, collision in zip(range(6, 15), collisions, strict=True):
        row = plans[index - 1]
        assert row["path"][-1]["position_m"] == collision["path_endpoint_m"]
        check.grids[TOPIC] = collision["local_costmap"]
        path = Path()
        for item in row["path"]:
            pose = PoseStamped()
            pose.pose.position.x, pose.pose.position.y = item["position_m"][:2]
            path.poses.append(pose)
        if mission.approach_is_new(path, row["start"]):
            mission.observe_outcome({"event": "FOLLOW_PATH_RESULT", "outcome": "FOLLOW_PATH_FAILED",
                                     "action": {"error_code": 106}})
        else:
            deferred.append(index)
    assert deferred == [9, 11, 12]
