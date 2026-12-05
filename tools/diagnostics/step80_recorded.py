"""Extract and compare recorded spatial states without reproducing controller inputs."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from types import SimpleNamespace

from .step75_6b.recorded_grid import Footprint, Grid, planar_yaw
from .step80_experience import cost_grid, probe, transform

MANIFEST = "b13258b07596978451c110b2f37224bd16831c46e79e49a0de6b1c447421e202"


def rows(root, name):
    with (root / name).open() as stream:
        return [json.loads(line) for line in stream]


def stamped_pose(row):
    return (*row["position_m"][:2], planar_yaw(row["orientation_xyzw"]))


def verified_package(root):
    manifest = (root / "SHA256SUMS.txt").read_bytes()
    if sha256(manifest).hexdigest() != MANIFEST:
        raise ValueError("SEVENTH_MISSION_MANIFEST_MISMATCH")
    for line in manifest.decode().splitlines():
        digest, filename = line.split("  ", 1)
        if sha256((root / filename).read_bytes()).hexdigest() != digest:
            raise ValueError(f"SEVENTH_MISSION_CHECKSUM_MISMATCH:{filename}")


def recorded_states(root):
    verified_package(root)
    grid = json.loads((root / "unified_occupancy_grid.json").read_text())
    body = json.loads((root / "robot_geometry_footprint_v2.json").read_text())
    stops = {row["goal_index"]: row for row in rows(root, "navigation_command_trace.jsonl")
             if row["event"] == "post_stop_pose"}
    plans = {row["path_stamp_ns"]: row for row in rows(root, "navigation_goals.jsonl")
             if row.get("path_stamp_ns")}
    collisions = rows(root, "nav2_collision_context.jsonl")
    states = []
    for index in (17, 100, 303):
        stop = stops[index]
        o, m = (stop["poses"][frame] for frame in ("odom", "map"))
        if o["stamp_ns"] != m["stamp_ns"]:
            raise ValueError("MISMATCHED_RECORDED_POSE_STAMPS")
        start = stamped_pose(m)
        matching = [row for row in collisions
                    if tuple(plans[row["path_stamp_ns"]]["start"]) == start]
        chosen = matching[-1]
        plan = plans[chosen["path_stamp_ns"]]
        states.append(dict(prior_goal_index=index, recorded_pose_pair=stop, map_pose=start,
                           odom_pose=stamped_pose(o), observer_local_costmap=chosen["local_costmap"],
                           local_observer_receipt_s=chosen["local_costmap_receipt_monotonic_s"],
                           collision_event_receipt_monotonic_ns=chosen["receipt_monotonic_ns"],
                           collision_context_count=len(matching), recorded_plan=plan))
    return dict(manifest_sha256=MANIFEST, footprint=body, final_global_map=grid, states=states,
                temporal_scope="Final global grid and selected observer snapshots. "
                "The pose pair is stamped at prior STOP, not at each controller call.")


def comparisons(bundle):
    grid = Grid(bundle["final_global_map"])
    body = Footprint(bundle["footprint"]["physical_footprint"]["vertices_xy_m"])
    result = []
    for state in bundle["states"]:
        local = cost_grid(state["observer_local_costmap"])
        checks = {}
        for name, distance, turn, reverse in (
                ("forward", .30, 0., False), ("reverse", .30, 0., True),
                ("arc_left", .30, math.pi / 4, False), ("arc_right", .30, -math.pi / 4, False),
                ("pivot_left", 0., math.pi / 4, False), ("pivot_right", 0., -math.pi / 4, False)):
            route = probe(distance, turn, reverse)
            checks[name] = {
                "global_first_nonfree": body.sweep(grid, [transform(state["map_pose"], p) for p in route]),
                "local_first_nonfree": body.sweep(local, [transform(state["odom_pose"], p) for p in route]),
            }
        result.append(dict(prior_goal_index=state["prior_goal_index"], departures=checks))
    return result


def strategy_replay(bundle, eligible_profiles):
    from .exploration_mission import ExplorationMission, LOCAL_COSTMAP
    from .step75_6e.synthetic import planar_rotation
    from geometry_msgs.msg import TransformStamped

    outcomes = []
    for state in bundle["states"]:
        raw = state["observer_local_costmap"]
        pose, odom = state["map_pose"], state["odom_pose"]
        stamp = state["recorded_pose_pair"]["expected_encoder_stamp_ns"]
        tf = TransformStamped()
        tf.transform.translation.x, tf.transform.translation.y = odom[:2]
        planar_rotation(tf.transform.rotation, odom[2])
        for name, strategies in eligible_profiles.items():
            report = {"boot_session_id": state["recorded_pose_pair"]["boot_session_id"]}
            check = SimpleNamespace(live_map=bundle["final_global_map"], grids={LOCAL_COSTMAP: raw},
                                    tf_buffer=SimpleNamespace(lookup_transform=lambda *args: tf))
            body = Footprint(bundle["footprint"]["physical_footprint"]["vertices_xy_m"])
            mission = ExplorationMission(check, report, locate=lambda _: (tuple(pose), stamp),
                                         commands=object(), footprint=body, capability=name,
                                         verified_strategies=strategies)
            from .step77_4_motion import MissionComplete

            try:
                goal = mission.next_goal()
            except MissionComplete:
                goal = None
            outcomes.append(dict(prior_goal_index=state["prior_goal_index"], profile=name,
                                 strategy=report.get("departure_strategy"), result=report.get("exploration_status"),
                                 hypothetical_goal=goal, stamp_ns=stamp))
    return outcomes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--strategy", action="store_true")
    args = parser.parse_args()
    source = recorded_states(args.source)
    result = dict(recorded=source, geometry=comparisons(source))
    if args.strategy:
        # Without an integrated capability result, keep reverse disabled
        # in this replay of the existing NavFn-based mission policy.
        result["strategy"] = strategy_replay(source, {"navfn": None})
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")


if __name__ == "__main__":
    main()
