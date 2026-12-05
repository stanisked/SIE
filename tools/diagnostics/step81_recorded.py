"""Verify and stage the original State 303 path without a ROS or hardware dependency."""

import argparse
import hashlib
import json
from pathlib import Path

from .step75_6b.recorded_grid import Footprint, Grid
from .step80_experience import cost_grid, relative, transform
from .step80_recorded import stamped_pose

MANIFEST = "1ecfabb40f17cffca26ca149086fb7a42ad23b00ac036df90c7d7b699366b0d2"


def fixture(source):
    manifest = (source / "SHA256SUMS.txt").read_bytes()
    if hashlib.sha256(manifest).hexdigest() != MANIFEST:
        raise ValueError("KE9VNP_MANIFEST_MISMATCH")
    for record in manifest.decode().splitlines():
        digest, name = record.split("  ", 1)
        if hashlib.sha256((source / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"KE9VNP_CHECKSUM_MISMATCH:{name}")
    bundle = json.loads((source / "recorded-states.json").read_text())["recorded"]
    state = next(row for row in bundle["states"] if row["prior_goal_index"] == 303)
    plan, = json.loads((source / "state303-rpp/comparison.json").read_text())
    if (plan["status"], plan["error_code"]) != (4, 0) or plan["start"] != state["map_pose"]:
        raise ValueError("STATE303_PLAN_PROVENANCE_MISMATCH")
    route = [stamped_pose(point) for point in plan["path"]]
    body = Footprint(bundle["footprint"]["physical_footprint"]["vertices_xy_m"])
    local = cost_grid(state["observer_local_costmap"])
    global_grid = Grid(bundle["final_global_map"])
    start = state["map_pose"]
    placed = [relative(start, point) for point in route]
    full_sweep = dict(global_hit=body.sweep(global_grid, [start, *route]),
                      local_hit=body.sweep(local, [state["odom_pose"],
                          *(transform(state["odom_pose"], p) for p in placed)]))
    return dict(name="state303_original_rigid_placement", start=[0., 0., 0.],
                goal=placed[-1], explicit_path=placed, recorded_plan=plan,
                recorded_sweep=full_sweep, manifest_sha256=MANIFEST)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.output.open("x") as stream:
        json.dump(fixture(args.source), stream, indent=2)


if __name__ == "__main__":
    main()
