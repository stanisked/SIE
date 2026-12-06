"""Recorded frontier refusal and issued-plan departure regressions."""
from hashlib import sha256
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from sie.contracts.maneuver import Outcome
from tools.diagnostics.exploration_mission import ExplorationMission, LOCAL_COSTMAP
from tools.diagnostics.step75_6b.recorded_grid import Footprint, planar_yaw
from tools.diagnostics.step84_strategy import choose_frontier
from test_step81_route import path


class CompletedWork:
    """Deliver one evaluation at the next mission poll."""
    result = None

    def submit(self, work):
        self.result = choose_frontier(work)

    def poll(self):
        result, self.result = self.result, None
        return result


@pytest.fixture
def mission_factory():
    def build(root, pose):
        def read(name):
            return json.loads((root / name).read_text())

        report = {"boot_session_id": read("qualification.json")["boot_session_id"]}
        body = Footprint(read("robot_geometry_footprint_v2.json")["physical_footprint"]["vertices_xy_m"])
        check = SimpleNamespace(
            live_map=read("unified_occupancy_grid.json"),
            grids={LOCAL_COSTMAP: read("local_costmap.json")},
            coherent_spatial=SimpleNamespace(last=SimpleNamespace(
                pair=SimpleNamespace(encoder=SimpleNamespace(stamp_ns=pose[1]), odom=pose[0]))),
        )
        mission = ExplorationMission(check, report, commands=SimpleNamespace(poll=lambda: None),
                                     locate=lambda _: pose, footprint=body, native_frontiers=True,
                                     strategy_process=CompletedWork())
        # Replay provides the original stopped observation and owner generation.
        mission.strategy_authority = lambda: (report["boot_session_id"], "STOPPED")
        mission.local_costmap_fresh = lambda _: True
        mission.authorized = True
        return mission
    return build


def evidence(suffix, checksum):
    root = Path(os.environ.get("SIE_MISSION_EVIDENCE_ROOT", str(Path.home() / ".local/state/sie/evidence")))
    folder = root / f"sie_exploration.{suffix}"
    if not folder.is_dir():
        pytest.skip(f"Missing original evidence directory {folder}")
    manifest = (folder / "SHA256SUMS.txt").read_bytes()
    assert sha256(manifest).hexdigest() == checksum
    for line in manifest.decode().splitlines():
        digest, name = line.split("  ", 1)
        assert sha256((folder / name).read_bytes()).hexdigest() == digest
    return folder


def journal(folder, name):
    return [json.loads(line) for line in (folder / name).read_text().splitlines()]



def test_recorded_206_allows_different_plan_without_departure_proxy(mission_factory, monkeypatch):
    folder = evidence("IVIym7", "ddf07da42a17c2919762f6a0fed3a3a2ddb97e8c486fb7fea6833cd0b42e93e8")
    refusal = next(row for row in journal(folder, "navigation_goals.jsonl")
                   if row.get("event") == "PLAN_RESULT" and row.get("error_code") == 206)
    pose = tuple(refusal["start"]), refusal["start_stamp_ns"]
    mission = mission_factory(folder, pose)
    from tools.diagnostics import step77_4_motion as motion

    requests = []
    owner = SimpleNamespace(claim_attempted=False)
    read = mission.read

    def command(pump, prompt):
        if not requests:
            return ("GOAL " + " ".join(map(str, refusal["goal"]))) if mission.authorized else read(pump, prompt)
        return read(pump, prompt)

    def plan(_node, _action, start, goal, *_args, **_kwargs):
        requests.append((start, goal))
        if len(requests) == 1:
            source = mission.check.live_map
            cells = source["data"].copy()
            cells[-1] = 100 if cells[-1] != 100 else -1
            mission.check.live_map = {**source, "data": cells}
            mission.check.grids.clear()
            return {k: v for k, v in refusal.items() if k != "event"}
        raise motion.OperatorCancel()

    def pump(_, ready):
        assert ready() or ready(), "No alternative frontier was selected"
        return True

    mission.commands.read = lambda *_: "START"
    mission.authorized = False
    mission.check.failure = None
    mission.next_goal()  # Load the retained grid before the reproduced first request.
    mission.strategy_inflight = None
    mission.strategy_process.poll()
    monkeypatch.setattr(motion, "ActionClient", lambda *_: SimpleNamespace(
        server_is_ready=lambda: True, destroy=lambda: None))
    monkeypatch.setattr(motion.planner, "submit", plan)
    monkeypatch.setattr(motion, "localization", lambda _: pose)
    mission.report["submitted_goals"] = 0
    motion.exercise(mission.check, owner, pump, mission.report, read_command=command,
                    poll_command=mission.poll, on_outcome=mission.observe_outcome,
                    native_departure=mission.native_departure)
    assert mission.world.maneuvers[-1].outcome == Outcome.PLAN_REFUSED
    assert len(requests) == 2 and requests[0][1] == tuple(refusal["goal"])
    start, alternative = requests[1]
    assert start == pose[0] and alternative[:2] != tuple(refusal["goal"][:2])
    assert mission.grid.cell(*mission.grid.index(*alternative[:2])) == 0
    assert mission.actual_departure is None and mission.report["submitted_goals"] == 0
    print(f"Recorded 206 followed by planning request {alternative} from {start}")


def test_stationary_refusals_do_not_repeat_under_rolling_grid_updates(mission_factory):
    folder = evidence("r4F1gY", "b13258b07596978451c110b2f37224bd16831c46e79e49a0de6b1c447421e202")
    collisions = journal(folder, "nav2_collision_context.jsonl")[-184:]
    plans = {row["path_stamp_ns"]: row for row in journal(folder, "navigation_goals.jsonl")
             if row.get("event") == "PLAN_RESULT"}
    first = plans[collisions[0]["path_stamp_ns"]]
    mission = mission_factory(folder, (tuple(first["start"]), first["start_stamp_ns"]))
    mission.next_goal()
    repeated = evaluated = 0
    for recorded in collisions:
        plan = plans[recorded["path_stamp_ns"]]
        assert plan["start"] == pytest.approx(first["start"], abs=1e-8)
        mission.check.grids[LOCAL_COSTMAP] = recorded["local_costmap"]
        mission.observe_outcome(plan)
        candidate = path([(*item["position_m"][:2], planar_yaw(item["orientation_xyzw"]))
                          for item in plan["path"]])
        refusal = mission.native_departure(candidate)
        if refusal == "APPROACH_REPEATS_FAILED_DEPARTURE":
            repeated += 1
        else:
            evaluated += 1
            if refusal == "NATIVE_DEPARTURE_BLOCKED":
                mission.observe_outcome({"event": "FOLLOW_PATH_RESULT", "goal": plan["goal"], "outcome": refusal})
            else:
                assert refusal is None
                mission.observe_outcome({"event": "FOLLOW_PATH_RESULT", "goal": plan["goal"],
                                         "outcome": "FOLLOW_PATH_FAILED", "action": {"error_code": 106}})
    print(f"Recorded paths: {evaluated} first/different supports, {repeated} equivalent failed departures")
    assert evaluated + repeated == 184 and evaluated < repeated


def test_native_plan_support_is_separate_from_goal_selection(mission_factory):
    folder = evidence("IVIym7", "ddf07da42a17c2919762f6a0fed3a3a2ddb97e8c486fb7fea6833cd0b42e93e8")
    initial = next(row for row in journal(folder, "navigation_goals.jsonl")
                   if row.get("event") == "PLAN_RESULT" and row.get("status") == 4)
    mission = mission_factory(folder, (tuple(initial["start"]), initial["start_stamp_ns"]))
    mission.next_goal()
    issued = path([(*item["position_m"][:2], planar_yaw(item["orientation_xyzw"])) for item in initial["path"]])
    assert mission.native_departure(issued) is None
    local = mission.check.grids[LOCAL_COSTMAP]
    changed = local["data"].copy()
    from tools.diagnostics.step80_experience import cost_grid

    x, y = cost_grid(local).index(.08, .02)
    changed[y * local["width"] + x] = 255
    mission.check.grids[LOCAL_COSTMAP] = {**local, "data": changed}
    assert mission.native_departure(issued) == "NATIVE_DEPARTURE_BLOCKED"
    assert mission.report["maneuver_departure"]["hits"]["local"]["occupancy"] == 255


@pytest.mark.parametrize("support_changed", [False, True])
def test_frontier_retry_checks_relevant_cells_at_departure_resolution(support_changed):
    import time

    from sie.contracts.maneuver import DepartureContext, StampedPose
    from sie.world_state.updater import SpatialObservation
    from tools.diagnostics.step75_6b.recorded_grid import Grid
    from test_exploration_mission import grid

    pose = (1.25, 1.25, 0.)
    previous_stamp = 100
    stamp = previous_stamp + 1
    cells = [0] * 25
    cells[12 if support_changed else 24] = 254
    local = dict(frame="odom", stamp_ns=stamp, resolution_m=.5, origin_m=[0., 0., 0.],
                 orientation_xyzw=[0., 0., 0., 1.], width=5, height=5, data=cells)
    check = SimpleNamespace(grids={LOCAL_COSTMAP: local}, grid_receipt_s={LOCAL_COSTMAP: time.monotonic()},
                            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=stamp)))
    footprint = Footprint(((-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)))
    mission = ExplorationMission(check, {"boot_session_id": "boot"}, commands=object(), footprint=footprint,
                                 native_frontiers=True, strategy_process=CompletedWork())
    mission.strategy_authority = lambda: ("boot", "STOPPED")
    observed = Grid(grid(1, "#####", "#...#", "#...#", "#...#", "#####"))
    mission.frontier_cell = observed.index(*pose[:2])
    goal = (1.75, 1.25)
    context = DepartureContext(StampedPose("odom", previous_stamp, pose), (1, 0, 0), previous_stamp,
                               .5, (((2, 2), 0),), footprint.polygon, "boot:0")
    mission.attempted.add(goal)
    mission.frontier_retries[goal] = (context, previous_stamp)

    mission.next_frontier(SpatialObservation(observed, pose, stamp))

    assert (goal in mission.attempted) is not support_changed
    assert (goal in mission.frontier_retries) is not support_changed
