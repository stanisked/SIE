"""Departure support, including the eighth mission's unchanged occupancy grid."""

from dataclasses import replace
from hashlib import sha256
import json
import os
from pathlib import Path
from types import SimpleNamespace
import time

from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import FollowPath
import pytest

from sie.contracts.maneuver import Outcome
from sie.task_evaluator.evaluator import Viewpoint
from tools.diagnostics import exploration_mission
from tools.diagnostics.exploration_mission import ExplorationMission, LOCAL_COSTMAP
from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid, planar_yaw
from tools.diagnostics.step76.fixture import geometry_from_checkout
from tools.diagnostics.step80_experience import cost_grid, encoder_pose_margin, prefix, relative, spatial_departure, transform
from tools.diagnostics.step81_route import segments
from test_step81_route import path


BODY = Footprint([(-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)])
S = (0., 0., 0.)
END = (.33, 0., 0.)
STUCK = (18, 19)
AHEAD = (25, 19)


def observations():
    base = dict(width=40, height=40, resolution_m=.05)
    origin = dict(position_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.))
    global_raw = dict(**base, frame="map", header_stamp_ns=1, origin=origin, data=[0] * 1600)
    local_raw = dict(**base, frame="odom", stamp_ns=1, origin_m=origin["position_m"],
                     orientation_xyzw=origin["orientation_xyzw"], data=[0] * 1600)
    global_raw["data"][STUCK[1] * 40 + STUCK[0]] = -1
    return global_raw, local_raw


@pytest.mark.parametrize(("cell", "value", "route", "supported", "result"), [
    (STUCK, -1, (S, END), True, None),
    (STUCK, -1, (S, END), False, "INITIAL_FOOTPRINT_SUPPORT"),
    (AHEAD, -1, (S, END), True, "NEW_UNKNOWN"),
    (STUCK, 100, (S, END), True, "OCCUPIED"),
    (AHEAD, 100, (S, END), True, "OCCUPIED"),
    (STUCK, -1, (S, END, S), True, "VACATED_UNKNOWN_REENTRY"),
    (STUCK, -1, (S, (2., 0., 0.)), True, "OUT_OF_BOUNDS"),
])
def test_departure_sweep(cell, value, route, supported, result):
    raw, local = observations()
    raw["data"][cell[1] * 40 + cell[0]] = value
    # Use a larger supporting local map to isolate the global bounds case.
    local.update(width=100, height=100, origin_m=(-2.5, -2.5, 0.), data=[0] * 10000)
    before = raw["data"].copy()
    output = spatial_departure(BODY, Grid(raw), cost_grid(local), route, route, margin=.003,
                               initial_unknown=supported)
    assert (output["global"] or {}).get("reason") == result
    assert raw["data"] == before


def test_margin_prevents_exception_for_contact_uncertain_at_start():
    raw, local = observations()
    raw["data"][STUCK[1] * 40 + STUCK[0]] = 0
    raw["data"][19 * 40 + 15] = -1  # Nominal trailing boundary only.
    output = spatial_departure(BODY, Grid(raw), cost_grid(local), (S, END), (S, END),
                               margin=.003, initial_unknown=True)
    assert output["global"]["reason"] == "INITIAL_FOOTPRINT_SUPPORT"


def test_vacated_cell_cannot_be_readmitted_by_a_later_observation():
    raw, local = observations()
    g, l = Grid(raw), cost_grid(local)
    first = spatial_departure(BODY, g, l, (S, END), (S, END), initial_unknown=True)
    assert first["remaining"] == set()
    later = spatial_departure(BODY, g, l, (END, S), (END, S),
                              initial_unknown=first["remaining"], initial_origin=first["initial_unknown"])
    assert later["global"]["reason"] == "VACATED_UNKNOWN_REENTRY"


@pytest.fixture
def mission_context(monkeypatch):
    stamp = 5_000_000_000
    raw, local = observations()
    local["stamp_ns"] = stamp + 10_000_000
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    check = SimpleNamespace(
        live_map=raw, grids={LOCAL_COSTMAP: local}, uart_worker=SimpleNamespace(mode="STOPPED", armed=False, transition=False, quiet_feedback=lambda: True),
        grid_receipt_s={LOCAL_COSTMAP: time.monotonic()},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp + 20_000_000)),
        scans={stamp: {"input_tf": "AVAILABLE", "receipt_monotonic_ns": time.monotonic_ns() - 10_000_000}},
        tf_buffer=SimpleNamespace(lookup_transform=lambda *args: tf))
    evaluate = exploration_mission.evaluate_exploration
    monkeypatch.setattr(exploration_mission, "evaluate_exploration", lambda o: replace(
        evaluate(o), frontiers=((26, 20),), viewpoints=(Viewpoint((26, 20), (26, 20), 1, 0, 1),)))
    report = {"boot_session_id": "boot"}
    mission = ExplorationMission(check, report, footprint=BODY, capability="lattice", commands=object(),
                                 locate=lambda _: (S, stamp), pose_margin=.003,
                                 verified_strategies={"FRONTIER_DEPARTURE"})
    return mission, check, report


def test_strategy_and_execution_consume_the_same_support(mission_context):
    mission, check, report = mission_context
    assert mission.next_goal().startswith("GOAL")
    part, = segments(path((S, END)), S)
    assert mission.maneuver_departure(part, S, None, (.02, .15)) is None
    assert report["maneuver_departure"]["initial_unknown"] == [STUCK]
    check.grids[LOCAL_COSTMAP]["data"][AHEAD[1] * 40 + AHEAD[0]] = 254
    assert mission.next_goal() is None
    assert mission.maneuver_departure(part, S, None, (.02, .15)) == "MANEUVER_DEPARTURE_BLOCKED"
    assert report["maneuver_departure"]["hits"]["local"]["occupancy"] == 254


@pytest.mark.parametrize("stale", ("COSTMAP", "SCAN", "TF", "LOCAL_UNKNOWN", "STATIONARY"))
def test_without_independent_support_neither_consumer_authorizes(mission_context, stale):
    mission, check, report = mission_context
    assert mission.next_goal()
    part, = segments(path((S, END)), S)
    if stale == "COSTMAP":
        check.grid_receipt_s[LOCAL_COSTMAP] -= 2
    elif stale == "SCAN":
        next(iter(check.scans.values()))["receipt_monotonic_ns"] -= 2_000_000_000
    elif stale == "TF":
        mission.locate = lambda _: None
    elif stale == "LOCAL_UNKNOWN":
        check.grids[LOCAL_COSTMAP]["data"][STUCK[1] * 40 + STUCK[0]] = 255
    else:
        check.uart_worker.quiet_feedback = lambda: False
    assert mission.next_goal() is None
    reason = mission.maneuver_departure(part, S, None, (.02, .15))
    assert reason == {"TF": "MANEUVER_LOCALIZATION_UNAVAILABLE",
                      "LOCAL_UNKNOWN": "MANEUVER_INITIAL_FOOTPRINT_SUPPORT_UNVERIFIED",
                      "STATIONARY": "MANEUVER_INITIAL_FOOTPRINT_SUPPORT_UNVERIFIED"}.get(
                          stale, "MANEUVER_OBSERVATION_UNAVAILABLE")
    if stale != "TF":
        mission.record_maneuver(dict(event="FOLLOW_PATH_RESULT", outcome=reason, goal=mission.selected.goal,
                                     action={"error_code": FollowPath.Result.NO_VALID_CONTROL}))
        fact = mission.world.maneuvers[-1]
        assert fact.outcome == Outcome.EXECUTION_INTERRUPTED and fact.native_error is None
        assert not mission.route_deferrals


def test_active_spin_keeps_its_initial_cells_but_stops_for_new_local_obstacle(mission_context):
    from tools.diagnostics.step75_6e.synthetic import planar_rotation

    mission, check, report = mission_context
    part, = segments(path(((0., 0., .14),)), S, allow_rotation=True)
    assert mission.maneuver_departure(part, S, None, (.02, .15)) is None
    check.uart_worker.armed = True
    check.uart_worker.quiet_feedback = lambda: False
    current = (0., 0., .05)
    mission.locate = lambda _: (current, 5_000_000_001)
    tf = check.tf_buffer.lookup_transform()
    planar_rotation(tf.transform.rotation, current[2])
    assert mission.maneuver_departure(part, None, None, (.02, .15)) is None
    assert report["maneuver_departure"]["initial_unknown"] == [STUCK]
    check.grids[LOCAL_COSTMAP]["data"][STUCK[1] * 40 + STUCK[0]] = 254
    assert mission.maneuver_departure(part, None, None, (.02, .15)) == "MANEUVER_DEPARTURE_BLOCKED"


def test_departure_refusal_does_not_borrow_native_controller_error(mission_context):
    mission, _, _ = mission_context
    assert mission.next_goal()
    mission.planned_approach = "previous action"
    mission.observe_outcome(dict(event="FOLLOW_PATH_RESULT", outcome="MANEUVER_DEPARTURE_BLOCKED",
                                 goal=mission.selected.goal, action={"error_code": FollowPath.Result.NO_VALID_CONTROL}))
    assert mission.world.maneuvers[-1].outcome == Outcome.DEPARTURE_BLOCKED
    assert mission.world.maneuvers[-1].native_error is None
    assert not mission.failed_approaches


def test_eighth_mission_replay():
    root = os.environ.get("SIE_STEP82_EVIDENCE")
    if root is None:
        pytest.skip("Set SIE_STEP82_EVIDENCE to the original eighth-mission package")
    root = Path(root)
    manifest = (root / "SHA256SUMS.txt").read_bytes()
    assert sha256(manifest).hexdigest() == "fe281b50f4c41d44be3480f6fa1aa4f7f092946857911f408008c57a0047391c"
    for line in manifest.decode().splitlines():
        digest, name = line.split("  ", 1)
        assert sha256((root / name).read_bytes()).hexdigest() == digest
    read = lambda name: json.loads((root / name).read_text())
    body = Footprint(read("robot_geometry_footprint_v2.json")["physical_footprint"]["vertices_xy_m"])
    grid = Grid(read("unified_occupancy_grid.json"))
    margin = encoder_pose_margin(geometry_from_checkout(Path(__file__).resolve().parents[3]), body)
    plans = [row for line in (root / "navigation_goals.jsonl").open() if
             (row := json.loads(line))["event"] == "PLAN_RESULT"]
    stops = [row for line in (root / "navigation_command_trace.jsonl").open() if
             (row := json.loads(line))["event"] == "post_stop_pose"]
    stop = stops[-1]
    assert stop["goal_index"] == 4
    a, b = (stop["poses"][frame] for frame in ("map", "odom"))
    assert a["stamp_ns"] == b["stamp_ns"] == stop["expected_encoder_stamp_ns"]
    start, odom = ((*r["position_m"][:2], planar_yaw(r["orientation_xyzw"])) for r in (a, b))
    selected = [(index, row) for index, row in enumerate(plans, 1)
                if tuple(row["start"]) == start and row["status"] == 4 and row["error_code"] == 0]
    assert [i for i, _ in selected] == [5, 6, 7, 8, 9, 10, 12, 13, 14, 15, 16, 17]
    # The full final rolling costmap was not retained. The startup grid is
    # historical. A free fixture tests geometric eligibility conditional on
    # independent support; it is not replayed as a new physical observation.
    archived = read("local_costmap.json")
    optimistic = cost_grid({**archived, "data": [0] * len(archived["data"])})
    full_supported, limited_supported = [], []
    for index, plan in selected:
        points = [start] + [(*r["position_m"][:2], planar_yaw(r["orientation_xyzw"])) for r in plan["path"]]
        for route, admitted in ((points, full_supported), (prefix(points, .3, body.radius), limited_supported)):
            assert body.sweep(grid, route) == {"interval": 0, "cell": [70, 74], "occupancy": -1}
            target = [transform(odom, relative(start, p)) for p in route]
            without_observation = spatial_departure(body, grid, optimistic, route, target, margin=margin)
            assert without_observation["global"]["reason"] == "INITIAL_FOOTPRINT_SUPPORT"
            with_observation = spatial_departure(body, grid, optimistic, route, target, margin=margin,
                                                 initial_unknown=True)
            if with_observation["global"] is None and with_observation["local"] is None:
                admitted.append(index)
    assert full_supported == [5, 6, 7, 10]
    assert len(limited_supported) == 12
    print(f"Recorded routes with conditional support: full {full_supported}; departure {limited_supported}")
