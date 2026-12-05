"""Regressions for mandatory path transitions and their execution evidence."""

import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from tools.diagnostics.step75_6e.synthetic import planar_rotation
from tools.diagnostics.step81_route import UnsupportedRoute, run_segments, segments


def path(points):
    result = RosPath()
    result.header.frame_id = "map"
    for x, y, yaw in points:
        p = PoseStamped()
        p.header = result.header
        p.pose.position.x, p.pose.position.y = x, y
        planar_rotation(p.pose.orientation, yaw)
        result.poses.append(p)
    return result


@pytest.mark.parametrize("sign", (-1, 1))
def test_preserves_original_cusp_and_continuous_segments(sign):
    source = path([(0., 0., 0.), (sign * .19, 0., 0.), (sign * .45, 0., 0.), (-sign * .15, 0., 0.)])
    a, b = segments(source, (0., 0., 0.))
    assert a.path.poses == source.poses[:3]
    assert b.path.poses == source.poses[2:]
    assert (a.direction, b.direction) == (("FORWARD", "REVERSE") if sign == 1 else ("REVERSE", "FORWARD"))
    assert len(segments(a.path, (0., 0., 0.))) == 1


@pytest.mark.parametrize("rotation", [0, 1])
def test_preserves_initial_and_embedded_rotation_as_explicit_refusal(rotation):
    source = [(0., 0., 0.), (.4, 0., 0.)]
    x = source[rotation][0]
    source.insert(rotation+1, (x + 3e-8, 0., math.pi / 12))
    with pytest.raises(UnsupportedRoute, match="ROTATION_PRIMITIVE_UNSUPPORTED"):
        segments(path(source), (0., 0., 0.))


@pytest.mark.parametrize(("stop", "pose", "expected"), [
    (True, (.45, 0., 0.), "FOLLOW_PATH_SUCCEEDED"),
    (False, (.45, 0., 0.), "MANEUVER_STOP_OR_ACTION_UNVERIFIED"),
    (True, (0., 0., 0.), "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED"),
    (True, None, "MANEUVER_LOCALIZATION_UNAVAILABLE"),
])
def test_never_continues_on_action_success_alone(stop, pose, expected):
    calls = []
    parts = segments(path([(0., 0., 0.), (.45, 0., 0.), (-.15, 0., 0.)]), (0., 0., 0.))
    def move(part, _, start):
        calls.append(part.direction)
        return "FOLLOW_PATH_SUCCEEDED", dict(follow_path_terminated=True, priority_stop_verified=stop)
    def observe():
        return (pose if len(calls) == 1 else (-.15, 0., 0.), len(calls)) if pose else None
    outcome, proof = run_segments(parts, (0., 0., 0.), move, observe, xy_tolerance=.02, yaw_tolerance=.15)
    assert outcome == expected
    assert calls == (["FORWARD", "REVERSE"] if outcome == "FOLLOW_PATH_SUCCEEDED" else ["FORWARD"])
    assert len(proof) == len(calls)


def test_native_recorded_state303_route_preserves_unsupported_heading_correction():
    source = os.environ.get("SIE_STEP81_ROUTE")
    if source is None:
        pytest.skip("Set SIE_STEP81_ROUTE to the verified state 303 extract")
    row = json.loads(Path(source).read_text())
    assert row["recorded_sweep"] == {"global_hit": None, "local_hit": None}
    assert row["explicit_path"][0][2] > .1
    assert row["explicit_path"][1][0] < 0 < row["explicit_path"][-1][0]
    with pytest.raises(UnsupportedRoute, match="ROTATION_PRIMITIVE_UNSUPPORTED"):
        segments(path(row["explicit_path"]), tuple(row["start"]))
    after_heading = tuple(row["explicit_path"][0])
    reverse, forward = segments(path(row["explicit_path"]), after_heading)
    assert (reverse.direction, forward.direction) == ("REVERSE", "FORWARD")
    assert reverse.path.poses[-1] == forward.path.poses[0]


def test_mission_keeps_unsupported_goal_deferred_until_relevant_context_changes(monkeypatch):
    from dataclasses import replace
    from test_step80_experience import BODY
    from tools.diagnostics.exploration_mission import ExplorationMission, LOCAL_COSTMAP
    from sie.task_evaluator.evaluator import Viewpoint

    grid = dict(frame="map", header_stamp_ns=1, width=40, height=40, resolution_m=.05,
                origin=dict(position_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.)),
                data=[0] * 1600)
    cost = dict(frame="odom", stamp_ns=1, width=40, height=40, resolution_m=.05,
                origin_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.), data=[0] * 1600)
    check = SimpleNamespace(live_map=grid, grids={LOCAL_COSTMAP: cost},
                            tf_buffer=SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
                                transform=SimpleNamespace(translation=SimpleNamespace(x=0., y=0.),
                                                          rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))))
    from tools.diagnostics import exploration_mission
    evaluate = exploration_mission.evaluate_exploration
    monkeypatch.setattr(exploration_mission, "evaluate_exploration", lambda o: replace(
        evaluate(o), frontiers=((26, 20),), viewpoints=(Viewpoint((26, 20), (26, 20), 1, 0, 1),)))
    report = {"boot_session_id": "boot"}
    mission = ExplorationMission(check, report, footprint=BODY, capability="lattice", commands=object(),
                                 locate=lambda _: ((0., 0., 0.), 1), verified_strategies={"FRONTIER_DEPARTURE"})
    first = mission.next_goal()
    assert first.startswith("GOAL")
    mission.observe_outcome(dict(event="FOLLOW_PATH_RESULT", outcome="MANEUVER_ROTATION_PRIMITIVE_UNSUPPORTED",
                                 goal=mission.selected.goal))
    assert mission.next_goal() is None
    changed = list(grid["data"])
    changed[-1] = 100
    check.live_map = {**grid, "data": changed, "header_stamp_ns": 2}
    assert mission.next_goal() is None
    assert report["exploration_status"] == "WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"
    changed = list(cost["data"])
    changed[20 * 40 + 25] = 1  # fresh relevant cost observation, still traversable
    check.grids[LOCAL_COSTMAP] = {**cost, "stamp_ns": 3, "data": changed}
    assert mission.next_goal() == first
