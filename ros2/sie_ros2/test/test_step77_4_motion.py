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
from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid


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
    monkeypatch.setattr(motion.planner, "evaluate_path", lambda *args, **kwargs: None)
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
    monkeypatch.setattr(motion.planner, "evaluate_path", lambda *args, **kwargs: route)
    checked = []
    footprint = SimpleNamespace(sweep=lambda _, poses, **kwargs: checked.extend(poses))
    result, tangents = motion.validate_path({"validation": "PASS"}, None, footprint)
    assert result == route and tangents == checked
    assert (0., 1., pytest.approx(1.57079632679)) in tangents


START = (0., 0., 0.)
REFUSED_GOAL = (.5, 0., 0.)
CLEAR_GOAL = (.12, 0., 0.)


@pytest.fixture
def footprint_failure_grid():
    # Saved Step 77.4 grid geometry and the three UNKNOWN cells intersecting
    # START/GOAL. All other cells are synthetic FREE for a focused regression.
    width, height = 93, 124
    grid = Grid({"width": width, "height": height, "resolution_m": .05000000074505806,
                 "origin": {"position_m": [-.4206816122813903, -2.5231526359730903, 0.],
                            "orientation_xyzw": [0., 0., 0., 1.]},
                 "frame": "map", "header_stamp_ns": 1, "data": [0] * (width * height)})
    for x in (3, 13, 14):
        grid.data[47 * width + x] = -1
    return grid, Footprint([[.034, .16], [-.2645, .16], [-.2645, -.16], [.034, -.16]])


def test_recorded_footprint_refusal_distinguishes_start_and_goal(footprint_failure_grid):
    grid, footprint = footprint_failure_grid
    attempt = {}
    with pytest.raises(motion.GoalRefused, match="GOAL_FOOTPRINT_NOT_OBSERVED_FREE"):
        motion.admit_footprints(grid, footprint, START, REFUSED_GOAL, attempt)
    assert attempt["start_nonfree_cells"] == [{"cell": [3, 47], "occupancy": -1}]
    assert attempt["goal_nonfree_cells"] == [{"cell": [x, 47], "occupancy": -1} for x in (13, 14)]

    before = grid.data.copy()
    assert footprint.sweep(grid, [START, CLEAR_GOAL])["cell"] == [3, 47]
    assert footprint.sweep(grid, [START, CLEAR_GOAL], allow_initial_unknown=True) is None
    assert grid.data == before


def test_sweep_refuses_reentry_and_never_waives_occupied_start(footprint_failure_grid):
    grid, footprint = footprint_failure_grid
    hit = footprint.sweep(grid, [START, CLEAR_GOAL, START, CLEAR_GOAL], allow_initial_unknown=True)
    assert hit == {"path_pose": 2, "cell": [3, 47], "occupancy": -1}

    grid.data[47 * grid.width + 3] = 100
    with pytest.raises(ValueError, match="START_FOOTPRINT_OCCUPIED_OR_OUTSIDE_MAP"):
        motion.admit_footprints(grid, footprint, START, CLEAR_GOAL, {})
    assert footprint.sweep(grid, [START, CLEAR_GOAL], allow_initial_unknown=True)["occupancy"] == 100


def test_unknown_intermediate_cell_blocks_even_with_free_endpoints(footprint_failure_grid):
    grid, footprint = footprint_failure_grid
    goal = (.75, 0., 0.)
    motion.admit_footprints(grid, footprint, START, goal, {})
    hit = footprint.sweep(grid, [START, goal], allow_initial_unknown=True)
    assert hit["cell"] == [13, 47] and hit["occupancy"] == -1
    assert "subinterval" in hit


@pytest.mark.parametrize("stale_preview", [False, True])
def test_rejected_goal_reuses_planner_and_writes_decision_snapshots(
        monkeypatch, tmp_path, footprint_failure_grid, stale_preview):
    grid, footprint = footprint_failure_grid
    check = SimpleNamespace(live_map=grid.source, evidence=tmp_path)
    check.grids = {motion.planner.COSTMAP: {"frame": "map", "stamp_ns": 2, "width": grid.width,
                                          "height": grid.height, "resolution_m": grid.resolution,
                                          "origin_m": grid.origin, "orientation_xyzw": grid.orientation,
                                          "data": grid.expected_costs()}}
    prompts = ["GOAL 0.5 0 0", "GOAL 0.12 0 0", "DRIVE"]
    if stale_preview:
        prompts.extend(["GOAL 0.12 0 0", "DRIVE"])
    inputs = iter(prompts)
    path = Path()
    clients, destroyed, goals, preflights = [], [], [], []

    def client(*args):
        clients.append(args)
        return SimpleNamespace(server_is_ready=lambda: True, destroy=lambda: destroyed.append(True))

    def submit(node, action, start, goal, kind, *, start_stamp, pump, on_path):
        goals.append(goal)
        on_path(path)
        return {"status": GoalStatus.STATUS_SUCCEEDED, "error_code": 0, "start": start, "goal": goal,
                "path_frame": "map", "path": [{"frame_id": "map", "position_m": [x, y, 0.],
                                               "orientation_xyzw": [0., 0., 0., 1.]}
                                              for x, y, _ in (start, goal)]}

    def preflight():
        preflights.append(True)
        grid.data[50 * grid.width + 10] = 100 if stale_preview and len(preflights) == 1 else 0
        check.grids[motion.planner.COSTMAP]["data"] = grid.expected_costs()

    def read_operator(*args):
        line = next(inputs)
        if line.startswith("GOAL"):
            grid.data[50 * grid.width + 10] = 0
            check.grids[motion.planner.COSTMAP]["data"] = grid.expected_costs()
        return line

    monkeypatch.setattr(motion, "ActionClient", client)
    monkeypatch.setattr(motion, "verify_tf_owners", lambda _: None)
    monkeypatch.setattr(motion, "live_inputs", lambda _: True)
    monkeypatch.setattr(motion, "localization", lambda _: (START, 123))
    monkeypatch.setattr(motion, "read_operator", read_operator)
    monkeypatch.setattr(motion.planner, "submit", submit)
    monkeypatch.setattr(motion.planner, "render", lambda *args, **kwargs: None)

    reviewed, route = motion.select_route(check, lambda seconds, ready: ready(), footprint, preflight)
    assert reviewed is path and route[-1] == CLEAR_GOAL
    assert len(clients) == len(destroyed) == 1
    assert goals == [CLEAR_GOAL] * (2 if stale_preview else 1)
    rows = [json.loads(line) for line in (tmp_path / "goal_attempts.jsonl").read_text().splitlines()]
    assert rows[0]["refusal"].startswith("GOAL_FOOTPRINT_NOT_OBSERVED_FREE")
    assert rows[0]["start_stamp_ns"] == 123 and rows[0]["map_stamp_ns"] == 1
    assert all((tmp_path / row[key]).is_file() for row in rows for key in ("map", "costmap"))
    if stale_preview:
        assert rows[2]["refusal"].startswith("REVIEWED_ROUTE_NO_LONGER_VALID")
    assert rows[-1]["event"] == "PRE_ARM_REVALIDATION" and rows[-1]["refusal"] is None
