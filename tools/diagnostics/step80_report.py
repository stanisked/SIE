"""Summarize qualified mock-backed scenarios and replay strategy selection."""

import argparse
import json
import math
from pathlib import Path

from .step75_6b.diagnostic import json_file
from .step80_recorded import strategy_replay
from .step75_6b.recorded_grid import Footprint, Grid
from .step80_experience import cost_grid, prefix, relative, transform
from .step80_maneuvers import path_intent
from .step80_recorded import stamped_pose


def supported_profiles(directory):
    results = {}
    for name in ("rpp", "shim", "mppi"):
        package = directory / name
        comparison = package / "comparison.json"
        if not comparison.exists():
            continue
        rows = {r["kind"]: r for r in json.loads(comparison.read_text())}
        readback = package / "parameter_readback.json"
        if not readback.exists():
            continue
        limits = json.loads(readback.read_text())["/controller_server"]
        support = set()
        for case, options in {
                "forward": ("FORWARD", "FRONTIER_DEPARTURE", "RETURN"),
                "reverse": ("REVERSE",),
                "arc": ("ARC_LEFT",),
                "embedded_rotation": ("ROTATE_LEFT_AND_DEPART",),
        }.items():
            row = rows.get(case, {})
            execution = row.get("mock_execution", {})
            targets = execution.get("accepted_targets", ())
            if (execution.get("outcome") != "FOLLOW_PATH_SUCCEEDED"
                    or not execution.get("follow_path_terminated")
                    or not execution.get("priority_stop_verified")
                    or not execution.get("stop_spatial_proof")
                    or not execution.get("start_spatial_proof")
                    or row.get("xy_error_m", math.inf) > limits["goal_checker.xy_goal_tolerance"]
                    or abs(row.get("yaw_error_rad", math.inf)) > limits["goal_checker.yaw_goal_tolerance"]
                    or row.get("executed_sweep_first_nonfree") is not None or not targets):
                continue
            if case == "reverse" and not all(r <= 0 and l <= 0 for r, l in targets):
                continue
            if case in {"forward", "arc"} and not any(r > 0 and l > 0 for r, l in targets):
                continue
            support.update(options)
        results[name] = support
    return results


def recorded_plan_assessment(output, bundle, qualified, selections, *, prepare=False):
    state = next(row for row in bundle["states"] if row["prior_goal_index"] == 303)
    candidates = {row["profile"]: row["hypothetical_goal"] for row in selections
                  if row["prior_goal_index"] == 303}
    if prepare:
        json_file(output / "state303-map.json", bundle["final_global_map"])
        for profile, goal in candidates.items():
            if goal:
                json_file(output / f"state303-{profile}-cases.json",
                          [dict(name="state303", start=state["map_pose"], goal=list(map(float, goal.split()[1:])))])
        return []
    body = Footprint(bundle["footprint"]["physical_footprint"]["vertices_xy_m"])
    mapped = Grid(bundle["final_global_map"])
    local = cost_grid(state["observer_local_costmap"])
    output_rows = []
    for profile, goal in candidates.items():
        path_file = output / f"state303-{profile}" / "comparison.json"
        if goal is None:
            output_rows.append(dict(profile=profile, result="WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"))
            continue
        if not path_file.exists():
            output_rows.append(dict(profile=profile, result="NATIVE_PLAN_NOT_OBSERVED"))
            continue
        native, = json.loads(path_file.read_text())
        record = dict(profile=profile, goal=goal, native_status=native["status"], native_error=native["error_code"])
        if native["status"] != 4 or native["error_code"] != 0:
            output_rows.append(dict(**record, result="WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"))
            continue
        start = state["map_pose"]
        route = [tuple(start), *(stamped_pose(point) for point in native["path"])]
        departure = prefix(route, .30, body.radius)
        odom = [transform(state["odom_pose"], relative(start, point)) for point in departure]
        global_hit = body.sweep(mapped, departure)
        local_hit = body.sweep(local, odom)
        intent = path_intent(departure)
        cap = qualified.get(profile, set())
        # Verify only the controlled capability represented by the departure.
        turning = sum(abs(math.remainder(b[2] - a[2], math.tau))
                      for a, b in zip(departure, departure[1:]))
        required = ({"REVERSE"} if intent == ["REVERSE"] and turning < 1e-6 else
                    {"FORWARD"} if intent == ["FORWARD"] and turning < 1e-6 else set())
        supported = bool(required) and required <= cap
        result = ("DEPARTURE_SUPPORTED_IN_RETAINED_SNAPSHOTS" if not global_hit and not local_hit and supported
                  else "WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE")
        output_rows.append(dict(**record, intent=intent, departure_map=departure,
                                global_first_nonfree=global_hit, local_first_nonfree=local_hit,
                                capability_supported=supported, result=result))
    return output_rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--recorded-only", action="store_true")
    parser.add_argument("--prepare-plans", action="store_true")
    args = parser.parse_args()
    bundle = json.loads((args.output / "recorded-states.json").read_text())
    qualified = {} if args.recorded_only else supported_profiles(args.output)
    profiles = {"navfn": None, **qualified}
    result = {"observed_capabilities": {name: sorted(values) for name, values in qualified.items()},
              "scope": "Counterfactual selection from recorded observations, no action submitted",
              "selections": strategy_replay(bundle["recorded"], profiles)}
    if not args.recorded_only:
        result["state303_native_departures"] = recorded_plan_assessment(
            args.output, bundle["recorded"], qualified, result["selections"], prepare=args.prepare_plans)
    json_file(args.output / "strategy-replay.json", result)


if __name__ == "__main__":
    main()
