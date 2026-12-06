"""Recorded continuation, return orientation and perimeter UNKNOWN regressions."""

from hashlib import sha256
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from sie.contracts.maneuver import Outcome, StampedPose
from tools.diagnostics.exploration_mission import LOCAL_COSTMAP, ExplorationMission
from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid, planar_yaw
from tools.diagnostics.step80_experience import cost_grid, pose_of, prefix, probe, spatial_departure, transform
from tools.diagnostics.step81_route import reached_transition, run_segments, segments
from tools.diagnostics.step84_strategy import return_proxies, visited_anchors
from test_step81_route import path


@pytest.fixture(scope="module")
def ninth():
    evidence = os.environ.get("SIE_STEP84_EVIDENCE")
    if evidence is None:
        pytest.skip("Set SIE_STEP84_EVIDENCE to the original ninth mission")
    root = Path(evidence)
    manifest = (root / "SHA256SUMS.txt").read_bytes()
    assert sha256(manifest).hexdigest() == "174161bf4561ac96097ed4f07767d8e425478e13d62cd158c59ceacd2d2c2548"
    for line in manifest.decode().splitlines():
        digest, filename = line.split("  ", 1)
        assert sha256((root / filename).read_bytes()).hexdigest() == digest

    def read(name):
        return json.loads((root / name).read_text())

    goals = [json.loads(line) for line in (root / "navigation_goals.jsonl").open()]
    events = [json.loads(line) for line in (root / "unified_uart.jsonl").open()]
    return SimpleNamespace(
        grid=Grid(read("unified_occupancy_grid.json")),
        local=cost_grid(read("local_costmap.json")),
        body=Footprint(read("robot_geometry_footprint_v2.json")["physical_footprint"]["vertices_xy_m"]),
        plans=[row for row in goals if row["event"] == "PLAN_RESULT"],
        results=[row for row in goals if row["event"] == "FOLLOW_PATH_RESULT"],
        encoder={row["attempt"]["ros_receipt_ns"]: row["sample"] for row in events if row["event"] == "sample"})


def recorded_poses(plan):
    return [(*p["position_m"][:2], planar_yaw(p["orientation_xyzw"])) for p in plan["path"]]


def se2(pose):
    return (*pose["position_m"][:2], planar_yaw(pose["orientation_xyzw"]))


def test_recorded_goal5_validates_requested_terminal_after_real_guard_stop(ninth):
    from sie_ros2.wheel_odometry import WheelGeometry

    row = ninth.results[4]
    assert row["outcome"] == "MANEUVER_CONTINUATION_WRONG_DIRECTION"
    plan = ninth.plans[4]
    start, terminal = tuple(plan["start"]), tuple(row["goal"])
    parts = segments(path(recorded_poses(plan)), start, allow_rotation=True)
    spin, straight = row["maneuvers"]
    stopped = row["stopped_poses"]["map"]
    a, b = [ninth.encoder[stamp] for stamp in (spin["stopped_stamp_ns"], stopped["stamp_ns"])]
    ticks = [b[f"{side}_total_signed_ticks"] - a[f"{side}_total_signed_ticks"] for side in ("right", "left")]
    geometry = WheelGeometry()
    actual = sum(geometry.wheel_displacements(*ticks)) / 2
    assert actual > 0.1
    assert reached_transition(parts[-1], tuple(spin["stopped_pose"]), se2(stopped))

    def resolve(goal, *, encoder=actual):
        poses = iter(((tuple(spin["stopped_pose"]), spin["stopped_stamp_ns"]),
                      (se2(stopped), stopped["stamp_ns"])))
        def move(_, index, _start, _continuation):
            return ("SPIN_SUCCEEDED", spin) if index == 0 else (
                row["outcome"], {**straight, "translation_encoder_m": encoder})
        return run_segments(parts, start, move, lambda: next(poses), geometry=geometry,
                            terminal_goal=goal, xy_tolerance=.02, yaw_tolerance=.15,
                            observe_departure=lambda *_: None)

    assert resolve(tuple(recorded_poses(plan)[-1]))[0] == row["outcome"]
    outcome, proof = resolve(terminal)
    assert outcome == "MANEUVER_ROUTE_COMPLETED_AFTER_STOP"
    assert proof[-1]["outcome"] == row["outcome"]
    assert resolve(terminal, encoder=-actual)[0] == row["outcome"]


def test_recorded_goal6_has_different_occupancy_at_visited_orientation(ninth):
    stopped = se2(ninth.results[0]["stopped_poses"]["odom"])
    attempted = tuple(ninth.plans[5]["goal"])
    assert ninth.plans[5]["error_code"] == 206
    assert ninth.body.blocked(ninth.grid, attempted)["occupancy"] == -1
    assert not ninth.body.blocked(ninth.grid, stopped)
    current = tuple(ninth.plans[5]["start"])
    proxies = list(return_proxies(current, stopped, float("inf"), ninth.body.radius))
    assert {direction for _, direction in proxies} == {True, False}
    for route, _ in proxies:
        assert transform(current, route[-1]) == pytest.approx(stopped)


def test_confirmed_intermediate_stop_survives_later_segment_refusal():
    mission = ExplorationMission(SimpleNamespace(), {"boot_session_id": "boot"}, commands=object())
    mission.revision = b"map"
    mission.inflight = (.5, .0, .0)
    segment = dict(completion_verified=True, priority_stop_verified=True, follow_path_terminated=True,
                   stopped_stamp_ns=21, stopped_pose=(.21, 0., -.2), stopped_odom_pose=(.12, .1, -.2),
                   post_stop_controller={"mode": "STOPPED", "epoch": 2})
    mission.record_maneuver(dict(event="FOLLOW_PATH_RESULT", outcome="MANEUVER_OBSERVATION_UNAVAILABLE",
                                 maneuvers=[segment]))
    fact, = mission.world.maneuvers
    assert fact.outcome == Outcome.EXECUTION_INTERRUPTED
    assert list(visited_anchors((fact,), mission.continuity())) == [StampedPose("odom", 21, (.12, .1, -.2))]
    assert not list(visited_anchors((fact,), "other:epoch"))


def test_recorded_goal7_boundary_can_only_leave_with_independent_support(ninth):
    outcome = ninth.results[-1]
    obs = outcome["departure_observation"]
    start, margin = tuple(obs["map_pose"]), obs["footprint_margin_m"]
    reverse = [transform(start, p) for p in probe(.30, 0., True)]
    grid, local, body = ninth.grid, ninth.local, ninth.body
    initial = obs["hits"]["global"]
    assert initial["cell"] == [75, 73] and initial["occupancy"] == -1 and obs["hits"]["local"] is None
    assert body.blocked(grid, start) == {"cell": [75, 73], "occupancy": -1}
    assert body.blocked(grid, start, -margin) is None
    assert spatial_departure(body, grid, local, reverse, reverse, margin=margin)["global"]["cell"] == [75, 73]
    allowed = spatial_departure(body, grid, local, reverse, reverse, margin=margin, initial_unknown=True)
    assert allowed["global"] is None and allowed["local"] is None and allowed["initial_boundary"] == [(75, 73)]
    # Startup costmap is an archived probe, not proof of conditions at the final stop.
    original = prefix([start, *recorded_poses(ninth.plans[-1])[1:]], .3, body.radius)
    verdict = spatial_departure(body, grid, local, original, original, margin=margin, initial_unknown=True)
    assert verdict["global"]["reason"] == "NEW_UNKNOWN" and verdict["global"]["cell"] == [82, 74]
    assert grid.cell(75, 73) == -1


@pytest.mark.parametrize("local_cell", (0, 254, 255))
def test_boundary_exit_does_not_authorize_reentry_or_missing_local_clearance(local_cell):
    resolution = .05
    source = dict(frame="map", header_stamp_ns=1, width=40, height=40, resolution_m=resolution,
                  origin=dict(position_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.)),
                  data=[0] * 1600)
    grid = Grid(source)
    raw = dict(source, data=[0] * 1600)
    idx = 20 * 40 + 15
    grid.data[idx] = -1
    local = Grid(raw)
    local.data[idx] = local_cell
    body = Footprint(((-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)))
    start, away = (-.002, 0., 0.), (.002, 0., 0.)
    exit_route = (start, away)
    result = spatial_departure(body, grid, local, exit_route, exit_route, margin=.003, initial_unknown=True)
    if local_cell != 0:
        assert result["local"]["occupancy"] == local_cell
    else:
        assert result["global"] is None
        back = (start, away, start)
        result = spatial_departure(body, grid, local, back, back, margin=.003, initial_unknown=True)
        assert result["global"]["reason"] == "VACATED_UNKNOWN_REENTRY"


def test_intermediate_stop_uses_supported_actual_exit_and_preserves_terminal_accuracy():
    start, stopped = (0., 0., 0.), (.31, .035, .18)
    terminal = (-.30, 0., 0.)
    parts = segments(path((start, (.25, .0, .0), terminal)), start)
    state = iter(((stopped, 10), (terminal, 20)))
    action, checked = [], []

    def move(part, index, _, continuation):
        action.append(part.path)
        if index:
            assert continuation["departure_supported"]
            assert pose_of(part.path.poses[0].pose) == pytest.approx(stopped)
        stop = dict(armed_epoch=index+1, follow_path_terminated=True, priority_stop_verified=True,
                    translation_encoder_m=.25 if index == 0 else -.6)
        return ("MANEUVER_TRANSITION_REACHED" if index == 0 else "FOLLOW_PATH_SUCCEEDED"), stop

    def departure(part, pose, _stamp):
        checked.append((pose, part.path))

    result, _ = run_segments(parts, start, move, lambda: next(state), xy_tolerance=.02, yaw_tolerance=.15,
                             observe_departure=departure, terminal_goal=terminal)
    assert result == "FOLLOW_PATH_SUCCEEDED"
    assert [row[1] for row in checked] == action


def test_strategy_can_choose_previous_intermediate_stop_in_its_visited_orientation():
    from tools.diagnostics.step84_strategy import FrozenGrid, StrategyInput, compute_strategy

    mission = ExplorationMission(SimpleNamespace(), {"boot_session_id": "boot"}, commands=object())
    mission.revision = b"map"
    goal = (-.32, .02, -.08)
    mission.record_maneuver(dict(
        event="FOLLOW_PATH_RESULT", goal=(.42, 0., 0.), outcome="MANEUVER_OBSERVATION_UNAVAILABLE",
        maneuvers=[dict(completion_verified=True, priority_stop_verified=True, follow_path_terminated=True,
                        stopped_stamp_ns=21, stopped_pose=goal, stopped_odom_pose=goal,
                        post_stop_controller={"mode": "STOPPED", "epoch": 2})]))
    grid = FrozenGrid(40, 40, .05, (-1., -1., 0.), (0., 0., 0., 1.), (0,) * 1600, 30)
    start = StampedPose("map", 31, (0., 0., 0.))
    anchor = StampedPose("odom", 31, start.se2)
    polygon = ((-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15))
    request = StrategyInput(1, b"map", grid, grid, start, anchor, mission.continuity(), ("boot", 3, 0),
                            mission.world.maneuvers, frozenset(), frozenset(), frozenset(), frozenset(),
                            False, 30, True, polygon, "lattice", frozenset({"RETURN"}), .003, .3, .5)
    result = compute_strategy(request)
    assert result.selected.kind == "RETURN" and result.selected.reverse
    assert result.selected.goal == pytest.approx(goal)


def test_native_route_stop_can_remain_visited_without_fulfilling_the_task_goal():
    start, native, requested = (0., 0., 0.), (.2, 0., 0.), (.2, 0., .3)
    part, = segments(path((start, native)), start)
    outcome, proof = run_segments(
        (part,), start,
        lambda *_: ("FOLLOW_PATH_SUCCEEDED", dict(follow_path_terminated=True, priority_stop_verified=True,
                                                translation_encoder_m=.2)),
        lambda: (native, 11, native), xy_tolerance=.02, yaw_tolerance=.15, terminal_goal=requested)
    assert outcome == "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED"
    assert proof[0]["visited_stop_verified"]
    assert not proof[0]["completion_verified"]


def test_cusp_terminal_miss_preserves_pose_and_allows_new_autonomous_goal():
    from test_exploration_mission import grid

    # 807HXz cusp positions and signed encoder travel, translated into
    # a synthetic room with a supported alternative frontier.
    start = (.9, 1.25, 0.)
    target = (.75, 1.25, 0.)
    turn = (1.3613501964191596, 1.2500104898570472, -.0001237479726039979)
    stopped = (.7204191813015698, 1.2500586268608729, .0027115787098160385)
    parts = segments(path((start, (1.35, 1.25, 0.), target)), start)
    observations = iter(((turn, 11, turn), (stopped, 12, stopped)))
    controller = {"mode": "STOPPED", "boot_session_id": "boot", "epoch": 6}

    def move(_part, index, _start, _continuation):
        armed = 3 + index * 2
        return "FOLLOW_PATH_SUCCEEDED", dict(
            priority_stop_verified=True, follow_path_terminated=True, armed_epoch=armed,
            translation_encoder_m=(.4613508634882505, -.6409312924566081)[index],
            post_stop_controller={**controller, "epoch": armed + 1})

    outcome, proof = run_segments(
        parts, start, move, lambda: next(observations), xy_tolerance=.02, yaw_tolerance=.15,
        observe_departure=lambda *_: None, terminal_goal=target)
    assert outcome == "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED"
    assert proof[0]["completion_verified"] and not proof[1]["completion_verified"]

    source = grid(10, "#########", "#.....??#", "#.....??#", "#.....??#", "#########")
    local = dict(frame="odom", stamp_ns=12, resolution_m=.5, origin_m=[0., 0., 0.],
                 orientation_xyzw=[0., 0., 0., 1.], width=9, height=5, data=[0] * 45)
    pair = SimpleNamespace(encoder=SimpleNamespace(stamp_ns=12), odom=stopped)
    check = SimpleNamespace(live_map=source, grids={LOCAL_COSTMAP: local},
                            coherent_spatial=SimpleNamespace(last=SimpleNamespace(pair=pair)))
    current = (stopped, 12)
    mission = ExplorationMission(
        check, {"boot_session_id": "boot"}, commands=SimpleNamespace(poll=lambda: None),
        locate=lambda _: current, footprint=Footprint(((-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15))),
        capability="lattice")
    mission.authorized = True
    mission.source, mission.grid, mission.revision = source, Grid(source), b"map"
    mission.inflight = target[:2]
    mission.attempted.add(target[:2])
    mission.maneuver_start = StampedPose("map", 10, start)
    stopped_msg = {"stamp_ns": 12, "position_m": [*stopped[:2], 0.],
                   "orientation_xyzw": [0., 0., math.sin(stopped[2] / 2), math.cos(stopped[2] / 2)]}
    mission.observe_outcome(dict(
        event="FOLLOW_PATH_RESULT", goal=target, outcome=outcome, action={"status": 4, "error_code": 0},
        stop=controller, armed_epoch=5, action_terminated=True, maneuvers=proof,
        stopped_poses={"map": stopped_msg}, accepted_nonzero_commands=59))
    fact, = mission.world.maneuvers
    assert fact.outcome == Outcome.INSUFFICIENT_PROGRESS
    assert fact.stop_epoch == 6 and fact.action_terminated and fact.accepted_velocity_commands == 59
    assert fact.stopped[0].stamp_ns == 12 and fact.stopped[0].se2 == pytest.approx(stopped)
    assert StampedPose("odom", 11, turn) in tuple(visited_anchors(mission.world.maneuvers, fact.continuity))
    assert target[:2] in mission.failed and mission.last_successful_start is None

    current = None
    assert mission.next_goal() is None
    current = (stopped, 12)

    def pump(_, ready):
        assert ready(), "The supported frontier should be selected from the stopped pose"
        return True

    command = mission.read(pump, "unused")
    assert command.startswith("GOAL ")
    assert tuple(map(float, command.split()[1:])) != target
    assert mission.world.navigation.pose == stopped
    assert mission.report["exploration_progress"]["robot_pose_map"] == stopped
    assert mission.maneuver_start == StampedPose("map", 12, stopped)
