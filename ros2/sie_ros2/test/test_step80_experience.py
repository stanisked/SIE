import json
import math
import os
from pathlib import Path

import pytest

from sie.contracts.maneuver import ManeuverOutcome, Outcome, StampedPose
from sie.decision_engine.engine import departure_strategy
from sie.task_evaluator.evaluator import DepartureValue, evaluate_departures, failed_departure
from sie.world_state.updater import WorldStateManager
from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid
from tools.diagnostics.step80_experience import cost_grid, departure_context, departure_model, probe, relative, transform


BODY = Footprint(((.034, .16), (.034, -.16), (-.2645, .16), (-.2645, -.16)))


def grid(origin=(-1., -1.), changed=None):
    raw = dict(frame="odom", stamp_ns=1, width=40, height=40, resolution_m=.05,
               origin_m=(*origin, 0.), orientation_xyzw=(0., 0., 0., 1.), data=[0] * 1600)
    if changed:
        x, y = changed
        i = math.floor((x - origin[0]) / .05)
        j = math.floor((y - origin[1]) / .05)
        raw["data"][j * 40 + i] = 254
    return cost_grid(raw)


def fact(context, outcome=Outcome.CONTROLLER_REFUSED_BEFORE_MOTION):
    return ManeuverOutcome(1, "navfn", outcome, context.start, (), (), context,
                           (), "boot", None, None, "test", 106, ())


def test_spatial_memory_preserves_facts_and_reconsiders_relevant_changes():
    world = WorldStateManager()
    start = StampedPose("odom", 1, (0., 0., 0.))
    model = probe(.30, 0.)
    baseline = departure_context(grid(), start, model, BODY, "boot")
    world.observe_maneuver(fact(baseline))
    world.observe_map({"unrelated_change": True})
    rolled = departure_context(grid((-.90, -.90), (.72, .72)), start, model, BODY, "boot")
    assert failed_departure(rolled, world.maneuvers)
    changed = departure_context(grid(changed=(.24, 0.)), start, model, BODY, "boot")
    assert not failed_departure(changed, world.maneuvers)
    reboot = departure_context(grid(), start, model, BODY, "new_boot")
    assert not failed_departure(reboot, world.maneuvers)
    assert world.maneuvers[0].outcome == Outcome.CONTROLLER_REFUSED_BEFORE_MOTION


def test_return_competes_and_wait_reconsiders_without_retry_counter():
    start = StampedPose("odom", 1, (0., 0., 0.))
    forward = departure_context(grid(), start, probe(.30, 0.), BODY, "boot")
    reverse = departure_context(grid(), start, probe(.30, 0., True), BODY, "boot")
    options = (DepartureValue("FORWARD", (.3, 0., 0.), forward, 2., 0., False),
               DepartureValue("RETURN", (-.3, 0., 0.), reverse, 1., 0., True))
    assert departure_strategy(evaluate_departures(options, [fact(forward)])).kind == "RETURN"
    assert departure_strategy(evaluate_departures(options, [fact(forward), fact(reverse)])) is None
    won = fact(reverse, Outcome.SUCCEEDED)
    assert departure_strategy(evaluate_departures(options, [fact(forward), fact(reverse), won])).kind == "RETURN"


def test_reprojection_keeps_odom_anchor_and_original_pose():
    pose = (1., 2., -.7)
    body = (2., .5, .1)
    assert transform(body, relative(body, pose)) == pytest.approx(pose)
    correction = (2.1, .6, .2)
    assert transform(correction, relative(body, pose)) != pytest.approx(pose)


def test_seventh_mission_terminal_sequence():
    root = Path(os.environ.get("SIE_STEP80_EVIDENCE", "~/SIEE_evidence/sie_exploration.r4F1gY")).expanduser()
    if not root.is_dir():
        pytest.skip("Step 80 primary evidence is unavailable")
    def rows(name):
        return [json.loads(row) for row in (root / name).read_text().splitlines()]

    from tools.diagnostics.step75_6b.recorded_grid import planar_yaw

    end = [row for row in rows("navigation_command_trace.jsonl") if row["event"] == "post_stop_pose"][-1]
    def pose(frame):
        row = end["poses"][frame]
        return (*row["position_m"][:2], planar_yaw(row["orientation_xyzw"]))

    odom, mapped = pose("odom"), pose("map")
    anchor = StampedPose("odom", end["expected_encoder_stamp_ns"], odom)
    plans = {row["path_stamp_ns"]: row for row in rows("navigation_goals.jsonl")
             if row.get("path_stamp_ns")}
    sequence = [row for row in rows("nav2_collision_context.jsonl")
                if tuple(plans[row["path_stamp_ns"]]["start"]) == mapped]
    assert len(sequence) == 184
    world = WorldStateManager()
    repeated = 0
    return_available = 0
    mapped_grid = Grid(json.loads((root / "unified_occupancy_grid.json").read_text()))
    for index, row in enumerate(sequence):
        local = cost_grid(row["local_costmap"])
        path = plans[row["path_stamp_ns"]]["path"]
        proxy = departure_model(mapped, [p["position_m"][:2] for p in path], .30, BODY.radius)
        route = [transform(odom, relative(mapped, p)) for p in proxy]
        context = departure_context(local, anchor, route, BODY, "2AF2C60B88871D6D")
        candidate = DepartureValue("FRONTIER_DEPARTURE", proxy[-1], context, 1., 0., False)
        reverse = probe(.30, 0., True)
        # Compare actual observed support for an alternative instead of
        # interpreting a new context hash as a successful departure.
        available = BODY.sweep(mapped_grid, [transform(mapped, p) for p in reverse]) is None
        return_available += available
        if departure_strategy(evaluate_departures((candidate,), world.maneuvers)) is None:
            repeated += 1
        else:
            world.observe_maneuver(fact(context))
        world.observe_map({"revision": index})
    print(f"recorded_refusals={len(sequence)} modeled_repeats={repeated} "
          f"new_contexts={len(world.maneuvers)} shared_clear_reverse={return_available}")
    assert repeated > 0
    assert return_available == 0


def test_mission_waits_on_stale_pocket_and_resumes_after_spatial_change():
    from types import SimpleNamespace
    from tools.diagnostics.exploration_mission import ExplorationMission, LOCAL_COSTMAP

    source = dict(frame="map", header_stamp_ns=1, width=40, height=40, resolution_m=.05,
                  origin=dict(position_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.)),
                  data=[0] * 1600)
    for y in range(40):
        source["data"][y * 40 + 36] = -1
    # Surround the robot with occupied support ahead of any departure.
    raw = dict(frame="odom", stamp_ns=1, width=40, height=40, resolution_m=.05,
               origin_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.), data=[254] * 1600)
    check = SimpleNamespace(live_map=source, grids={LOCAL_COSTMAP: raw},
                            tf_buffer=SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
                                transform=SimpleNamespace(translation=SimpleNamespace(x=0., y=0.),
                                                          rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))))
    report = {"boot_session_id": "boot"}
    mission = ExplorationMission(check, report, commands=object(), footprint=BODY,
                                 locate=lambda _: ((0., 0., 0.), 1))
    assert mission.next_goal() is None
    assert report["exploration_status"] == "WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"
    changed = list(raw["data"])
    changed[-1] = 0
    check.grids[LOCAL_COSTMAP] = {**raw, "stamp_ns": 2, "data": changed}
    assert mission.next_goal() is None
    check.grids[LOCAL_COSTMAP] = {**raw, "stamp_ns": 3, "data": [0] * 1600}
    assert mission.next_goal().startswith("GOAL")
    assert report["exploration_status"] == "EXPLORING"


def test_recorded_departure_wait_reconsiders_relevant_observation(tmp_path):
    import json
    from tools.diagnostics.step80_report import recorded_plan_assessment

    grid = dict(frame="map", header_stamp_ns=1, width=40, height=40, resolution_m=.05,
                origin=dict(position_m=[-1., -1., 0.], orientation_xyzw=[0., 0., 0., 1.]),
                data=[0] * 1600)
    local = dict(frame="odom", stamp_ns=1, width=40, height=40, resolution_m=.05,
                 origin_m=[-1., -1., 0.], orientation_xyzw=[0., 0., 0., 1.], data=[0] * 1600)
    state = dict(prior_goal_index=303, map_pose=(0., 0., 0.), odom_pose=(0., 0., 0.),
                 observer_local_costmap=local)
    bundle = dict(states=[state], final_global_map=grid, footprint={
        "physical_footprint": {"vertices_xy_m": ((.034, .16), (.034, -.16), (-.2645, .16), (-.2645, -.16))}})
    selections = [dict(prior_goal_index=303, profile="rpp", hypothetical_goal="GOAL 0.3 0 0")]
    case = tmp_path / "state303-rpp"
    case.mkdir()
    (case / "comparison.json").write_text(json.dumps([dict(status=4, error_code=0,
        path=[dict(position_m=[.30, 0., 0.], orientation_xyzw=[0., 0., 0., 1.])])]))

    def evaluate():
        return recorded_plan_assessment(tmp_path, bundle, {"rpp": {"FORWARD"}}, selections)[0]["result"]

    obstacle = 20 * 40 + 25
    local["data"][obstacle] = 255
    assert evaluate() == "WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"
    local["data"][-1] = 254
    assert evaluate() == "WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"
    local["data"][obstacle] = 0
    assert evaluate() == "DEPARTURE_SUPPORTED_IN_RETAINED_SNAPSHOTS"
