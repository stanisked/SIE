"""Summarize qualified mock-backed scenarios and replay strategy selection."""

import argparse
import json
from pathlib import Path

from .step75_6b.diagnostic import json_file
from .step80_recorded import strategy_replay


def supported_profiles(directory):
    results = {}
    for name in ("rpp", "shim", "mppi"):
        package = directory / name
        comparison = package / "comparison.json"
        if not comparison.exists():
            continue
        rows = {r["kind"]: r for r in json.loads(comparison.read_text())}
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
                    or not execution.get("settled_pose")
                    or row.get("executed_sweep_first_nonfree") is not None or not targets):
                continue
            if case == "reverse" and not all(r <= 0 and l <= 0 for r, l in targets):
                continue
            if case in {"forward", "arc"} and not any(r > 0 and l > 0 for r, l in targets):
                continue
            support.update(options)
        results[name] = support
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--recorded-only", action="store_true")
    args = parser.parse_args()
    bundle = json.loads((args.output / "recorded-states.json").read_text())
    qualified = {} if args.recorded_only else supported_profiles(args.output)
    profiles = {"navfn": None, **qualified}
    result = {"observed_capabilities": {name: sorted(values) for name, values in qualified.items()},
              "scope": "Counterfactual selection from recorded observations, no action submitted",
              "selections": strategy_replay(bundle["recorded"], profiles)}
    json_file(args.output / "strategy-replay.json", result)


if __name__ == "__main__":
    main()
