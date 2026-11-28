"""Verify complete capture manifests and replay the same online classifier."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import re

from .self_body_filter import POLICY, load_filter
from .self_body_scan import PROFILE, spread

# Historical map centers at pose [0, 0, 0]. These bins count endpoints, never occupancy.
HISTORICAL_CENTERS = [(-0.260739, 0.011210), (-0.210739, 0.011210), (-0.260739, 0.061210)]
CELL_METRES = 0.05


def verified_capture(directory, allowed_manifests):
    manifest = (directory / "SHA256SUMS.txt").read_bytes()
    digest = hashlib.sha256(manifest).hexdigest()
    if digest not in allowed_manifests:
        raise ValueError("UNREVIEWED_CAPTURE_MANIFEST")
    members = {}
    for line in manifest.decode("ascii").splitlines():
        match = re.fullmatch(r"([0-9a-f]{64})  ([A-Za-z0-9_.-]+)", line)
        if not match:
            raise ValueError("INVALID_CAPTURE_MANIFEST_ENTRY")
        checksum, name = match.groups()
        path = directory / name
        if name in {".", "..", "SHA256SUMS.txt"} or name in members or path.is_symlink() or not path.is_file():
            raise ValueError("UNSAFE_OR_DUPLICATE_CAPTURE_MEMBER")
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != checksum:
            raise ValueError(f"CAPTURE_CHECKSUM_MISMATCH:{name}")
        members[name] = raw
    capture = json.loads(members["qualification.json"])
    rows = [json.loads(line) for line in members["scan_raw.jsonl"].splitlines()]
    if (capture["result"] != "CAPTURE_COMPLETE" or capture["scans_recorded"] != len(rows)
            or len(rows) != 60 or capture["boot_session_unchanged"] is not True):
        raise ValueError("CAPTURE_INCOMPLETE")
    return digest, members[PROFILE.name], rows


def replay(rows, diagnostic, journal):
    counts = Counter()
    candidate = []
    finite = total = distant_nominal = 0
    nearest = []
    endpoint_bins = [{"center_m": xy, "input_hits": 0, "retained_hits": 0} for xy in HISTORICAL_CENTERS]
    for scan in rows:
        filtered, record = diagnostic.evaluate(scan)
        journal.write(json.dumps(record, allow_nan=False) + "\n")
        counts.update(record["counts"])
        candidate.extend(row for row in record["sector_beams"] if row["empirical_candidate"])
        axis_hits = []
        for i, raw in enumerate(scan["ranges"]):
            reading = float(raw)
            total += 1
            if not math.isfinite(reading):
                continue
            finite += 1
            if not scan["range_min"] <= reading <= scan["range_max"]:
                continue
            angle = scan["angle_min"] + i * scan["angle_increment"]
            if diagnostic.column.intersection(angle) is not None:
                distant_nominal += reading > 1
                intensities = scan["intensities"]
                axis_hits.append((reading, math.degrees(angle % math.tau),
                                  float(intensities[i]) if i < len(intensities) else math.nan))
            x, y = diagnostic.project(angle, reading)
            for cell in endpoint_bins:
                cx, cy = cell["center_m"]
                if cx - CELL_METRES / 2 <= x < cx + CELL_METRES / 2 and cy - CELL_METRES / 2 <= y < cy + CELL_METRES / 2:
                    cell["input_hits"] += 1
                    cell["retained_hits"] += math.isfinite(float(filtered[i]))
        if axis_hits:
            nearest.append(min(axis_hits))
    outside = [row for row in candidate if not row["inside_qualified_footprint"]]
    rejected = counts["SUPPRESSED_PROVISIONAL_SELF_BODY"]
    return {
        "scans": len(rows), "total_beams": total, "finite_input_ranges": finite,
        "rejected_provisional": rejected, "retained_beams": total - rejected,
        "counts": dict(counts), "empirical_candidates": len(candidate),
        "ambiguous_candidates_retained": len(candidate) - rejected,
        "candidate_endpoints_outside_footprint": len(outside),
        "outside_candidates_intersecting_nominal_circle": sum(row["predicted_range_m"] is not None for row in outside),
        "outside_range_m": spread([row["range_m"] for row in outside]),
        "outside_endpoint_x_m": spread([row["endpoint_base_link_xy_m"][0] for row in outside]),
        "outside_endpoint_y_m": spread([row["endpoint_base_link_xy_m"][1] for row in outside]),
        "outside_nominal_residual_m": spread([row["signed_residual_m"] for row in outside
                                             if row["signed_residual_m"] is not None]),
        "distant_nominal_sector_retained": distant_nominal,
        "nearest_nominal_range_m": spread([row[0] for row in nearest]),
        "nearest_nominal_azimuth_deg": spread([row[1] for row in nearest]),
        "nearest_nominal_intensity": spread([row[2] for row in nearest if math.isfinite(row[2])]),
        "historical_cell_endpoint_projection": endpoint_bins,
        "projection_scope": "POSE_ZERO_BASE_LINK_ENDPOINT_COMPARISON_ONLY",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("datasets", type=Path, nargs="+")
    parser.add_argument("--source", type=Path, default=Path.cwd())
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    policy = POLICY.read_bytes()
    trusted = set(json.loads(policy)["evidence_manifest_sha256"])
    captures = [verified_capture(path, trusted) for path in args.datasets]
    args.output.mkdir(mode=0o700, parents=True, exist_ok=False)
    summary = {}
    for directory, (digest, geometry, rows) in zip(args.datasets, captures):
        diagnostic = load_filter(args.source, policy_bytes=policy, geometry_bytes=geometry)
        with (args.output / f"{directory.name}_decisions.jsonl").open("x") as journal:
            summary[directory.name] = replay(rows, diagnostic, journal)
        summary[directory.name].update(manifest_sha256=digest, policy_sha256=diagnostic.digest,
                                       geometry_sha256=diagnostic.column.sha256)
    result = json.dumps(summary, indent=2, allow_nan=False) + "\n"
    (args.output / "replay_summary.json").write_text(result)
    print(result, end="")


if __name__ == "__main__":
    main()
