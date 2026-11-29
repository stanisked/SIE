"""Replay verified A/B/C observations through RAW, archived v1 and offline v2."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path, PurePosixPath
import re
import subprocess
import tempfile

import yaml

from .self_body_filter import POLICY
from .self_body_filter_v2 import POLICY_V2, load_filter_v2
from .self_body_scan import PROFILE

FIXTURES = {
    "A": ("655479f8ac98868688d155adf012d2926fdf7ef9345a921a0c86041f904999d0",
          "4989376a667be09057cf1f3a5a41575449a6d524e93c31df14c5f01e69c6bf94", "scan_raw.jsonl", 8, 60),
    "B": ("3baeff9820c784195159d4163fd5047afc1e458ba3409a3b4892274c2d979a11",
          "8c02db972e173c2d9c9fc234f0518fae33a6b3c8f791c0b2e68a13c0c685cbff", "scan_raw.jsonl", 8, 60),
    "C": ("a6c6d05693eb68302b447690048f2cbe3fc2e6a8cc5bde62fa92020639903493",
          "af3a88c2360733e3c38e1d82d6f8e3574ddc77f5d975a4c30c51246484793550", "self_body_raw.jsonl", 33, 309),
}
CELLS = {(34, 74), (35, 75)}
KARTO_REVISION = "ec8f7635dea317b531c419f798f87d90a336f32e"
MAP_CODES = {0: "unknown", 100: "occupied", 255: "free"}


def sha(data):
    return hashlib.sha256(data).hexdigest()


def read_manifest(directory, trusted_sha):
    manifest = (directory / "SHA256SUMS.txt").read_bytes()
    if sha(manifest) != trusted_sha:
        raise ValueError("UNREVIEWED_CAPTURE_MANIFEST")
    members = {}
    for line in manifest.decode("ascii").splitlines():
        match = re.fullmatch(r"([0-9a-f]{64})  ([A-Za-z0-9_./-]+)", line)
        if not match:
            raise ValueError("INVALID_CAPTURE_MANIFEST_ENTRY")
        digest, name = match.groups()
        relative = PurePosixPath(name)
        if (relative.is_absolute() or str(relative) != name or relative == PurePosixPath(".")
                or ".." in relative.parts or name in members or name == "SHA256SUMS.txt"
                or any((directory / part).is_symlink() for part in (relative, *relative.parents))):
            raise ValueError("UNSAFE_OR_DUPLICATE_CAPTURE_MEMBER")
        raw = (directory / relative).read_bytes()
        if sha(raw) != digest:
            raise ValueError(f"CAPTURE_CHECKSUM_MISMATCH:{name}")
        members[name] = raw
    return members


def stamp(header):
    return header["stamp"]["sec"] * 1_000_000_000 + header["stamp"]["nanosec"]


def lines(data):
    return [json.loads(row) for row in data.splitlines()]


def checked_capture(name, directory):
    manifest_sha, raw_sha, filename, files, count = FIXTURES[name]
    members = read_manifest(directory, manifest_sha)
    rows = lines(members[filename])
    stamps = [stamp(scan["header"]) for scan in rows]
    qual = json.loads(members["qualification.json"])
    if (len(members) != files or sha(members[filename]) != raw_sha or len(rows) != count
            or not 0 < stamps[0] or any(a >= b for a, b in zip(stamps, stamps[1:]))):
        raise ValueError(f"CAPTURE_INCOMPLETE:{name}")
    if name == "C":
        if (qual["result"] != "FAIL" or qual["self_body_filter"]["filtered_scans"] != count
                or qual["refusal_reasons"] != ["RuntimeError:SELF_BODY_FILTERED_FOOTPRINT_REMAINS_BLOCKED"]
                or members[POLICY.name] != POLICY.read_bytes()):
            raise ValueError("C_LIVE_BASELINE_MISMATCH")
    elif not (qual["result"] == "CAPTURE_COMPLETE" and qual["scans_recorded"] == count
              and qual["boot_session_unchanged"] is True):
        raise ValueError(f"CAPTURE_QUALIFICATION_MISMATCH:{name}")
    return members, rows


def classify(rows, classifier, journal, *, original_v1=()):
    v1_totals, v2_totals, raw_counts = Counter(), Counter(), Counter()
    output_v1, output_v2, comparison = [], [], Counter()
    archive_matches = 0
    comparison.update({key: 0 for key in (
        "nominal_beyond_1m", "nominal_beyond_1m_retained_v2", "out_of_footprint_candidates",
        "out_of_footprint_candidates_retained_v2", "nearer_returns", "nearer_returns_retained_v2",
        "v1_nearer_or_uncertain", "v1_nearer_or_uncertain_retained_v2",
    )})
    nearest = []
    for index, scan in enumerate(rows):
        raw = scan["ranges"]
        v1, audit1 = classifier.baseline.evaluate(scan)
        v2, audit2 = classifier.evaluate(scan)
        if original_v1:
            if json.loads(json.dumps(audit1, allow_nan=False)) != original_v1[index]:
                raise ValueError(f"C_V1_DECISION_REPLAY_MISMATCH:{index}")
            archive_matches += 1
        if raw != v2 or not (len(raw) == len(v1) == len(v2)):
            raise ValueError("V2_RAW_INDEX_OR_PAYLOAD_MISMATCH")
        if not (sum(audit1["counts"].values()) == sum(audit2["counts"].values()) == len(raw)):
            raise ValueError("BEAM_ACCOUNTING_MISMATCH")
        raw_counts["RETAIN_RAW_VALID"] += sum(scan["range_min"] <= float(r) <= scan["range_max"] for r in raw)
        raw_counts["RETAIN_RAW_NONFINITE"] += sum(not math.isfinite(float(r)) for r in raw)
        raw_counts["RETAIN_RAW_OUT_OF_RANGE"] += sum(math.isfinite(float(r)) and not
                                                   scan["range_min"] <= float(r) <= scan["range_max"] for r in raw)
        v1_totals.update(audit1["counts"])
        v2_totals.update(audit2["counts"])
        nominal_returns = []
        for i, reading in enumerate(raw):
            value = float(reading)
            angle = scan["angle_min"] + i * scan["angle_increment"]
            if (scan["range_min"] <= value <= scan["range_max"]
                    and classifier.baseline.column.intersection(angle) is not None):
                nominal_returns.append(value)
                if value > 1:
                    comparison["nominal_beyond_1m"] += 1
                    comparison["nominal_beyond_1m_retained_v2"] += reading == v2[i]
        for item in audit2["sector_beams"]:
            i = item["beam_index"]
            if item["v1_decision"] == "AMBIGUOUS_NEARER_OR_SURFACE_UNCERTAINTY":
                comparison["v1_nearer_or_uncertain"] += 1
                comparison["v1_nearer_or_uncertain_retained_v2"] += raw[i] == v2[i]
            if item["v1_decision"] == "AMBIGUOUS_OUTSIDE_FOOTPRINT":
                comparison["out_of_footprint_candidates"] += 1
                comparison["out_of_footprint_candidates_retained_v2"] += raw[i] == v2[i]
            elif item["v1_decision"] == "RETAIN_NEARER_OBSTACLE" or (
                item["signed_residual_m"] is not None and item["signed_residual_m"] < 0
            ):
                comparison["nearer_returns"] += 1
                comparison["nearer_returns_retained_v2"] += raw[i] == v2[i]
        if nominal_returns:
            nearest.append(min(nominal_returns))
        journal.write(json.dumps(audit2, allow_nan=False, separators=(",", ":")) + "\n")
        output_v1.append(v1)
        output_v2.append(v2)

    total = sum(raw_counts.values())
    suppressed = v1_totals["SUPPRESSED_PROVISIONAL_SELF_BODY"]
    return ({
        "scans": len(rows), "beams": total, "raw": {"suppressed": 0, "retained": total, "reasons": dict(raw_counts)},
        "v1": {"suppressed": suppressed, "retained": total - suppressed, "reasons": dict(v1_totals)},
        "v2": {"suppressed": 0, "retained": total, "reasons": dict(v2_totals)},
        "v1_suppressions_restored_by_v2": suppressed, "preservation_checks": dict(comparison),
        "v1_archived_decisions_matched": archive_matches if original_v1 else None,
    }, nearest, output_v1, output_v2)


def raster(executable, grid, params, classifier, rows, ranges):
    with tempfile.NamedTemporaryFile(mode="w", encoding="ascii") as stream:
        values = (grid["width"], grid["height"], *grid["origin"]["position_m"][:2], grid["resolution_m"],
                  params["min_pass_through"], params["occupancy_threshold"], *classifier.baseline.mount_xy,
                  params["max_laser_range"], len(rows))
        print(*values, file=stream)
        for scan, output in zip(rows, ranges, strict=True):
            print(len(output), scan["angle_min"], scan["angle_increment"], scan["range_min"], scan["range_max"],
                  file=stream)
            print(*output, file=stream)
        stream.flush()
        result = subprocess.run([str(executable), stream.name], capture_output=True, check=True, text=True, timeout=30)
    cells = {}
    for line in result.stdout.splitlines():
        if line.startswith("CELL "):
            x, y, passes, hits, rays, value = map(int, line.split()[1:])
            if passes != rays + hits or rays < hits:
                raise ValueError("KARTO_COUNTER_MISMATCH")
            cells[(x, y)] = {"passes": passes, "hits": hits, "ray_visits": rays, "occupancy": MAP_CODES[value]}
    if cells.keys() != CELLS:
        raise ValueError("KARTO_CELL_OUTPUT_INCOMPLETE")
    return {f"{x},{y}": result for (x, y), result in sorted(cells.items())}


def analyze(args, destination):
    captures = {name: checked_capture(name, getattr(args, name.lower())) for name in FIXTURES}
    data_c, rows_c = captures["C"]
    grid = json.loads(data_c["self_body_final_map.json"])
    first_grid = json.loads(data_c["first_occupancy_grid.json"])
    params = yaml.safe_load(data_c["effective_mapper.yaml"])["slam_toolbox"]["ros__parameters"]
    qual = json.loads(data_c["qualification.json"])
    timing = lines(data_c["scan_timing.jsonl"])
    archive = lines(data_c["self_body_decisions.jsonl"])
    if len(archive) != len(rows_c):
        raise ValueError("C_ARCHIVED_DECISIONS_INCOMPLETE")
    witnessed = {row["header_stamp_ns"] for row in timing if row["matched_slam_pose"]}
    selected = [i for i, row in enumerate(rows_c) if stamp(row["header"]) in witnessed]
    if not witnessed or len(selected) != len(witnessed) or len(timing) != qual["observer_received_scans"]:
        raise ValueError("C_MAPPER_POSE_CORRELATION_MISMATCH")
    result = {
        "karto_source_revision": KARTO_REVISION, "karto_executable_sha256": sha(args.karto.read_bytes()),
        "raster_scope": "FIXED_ZERO_BASE_LINK_POSE_ON_C_GRID_NO_SCAN_MATCHING",
        "grid": {"resolution_m": grid["resolution_m"], "origin_m": grid["origin"]["position_m"],
                 "min_pass_through": params["min_pass_through"], "occupancy_threshold": params["occupancy_threshold"],
                 "max_laser_range": params["max_laser_range"]},
        "datasets": {},
        "live_c": {
            "result": qual["result"], "mapper_pose_witness_stamps_ns": sorted(witnessed),
            "scans_seen_by_observer": len(timing), "map_messages": qual["map_messages"],
            "first_and_final_map_cells_identical": first_grid["data"] == grid["data"],
            "first_and_final_map_geometry_identical": (
                first_grid["width"] == grid["width"] and first_grid["height"] == grid["height"]
                and first_grid["origin_xy_m"] == grid["origin"]["position_m"][:2]
                and first_grid["resolution_m"] == grid["resolution_m"]),
            "minimum_travel_distance_m": params["minimum_travel_distance"],
            "precise_travel_check": params["check_min_dist_and_heading_precisely"],
            "cells": {f"{x},{y}": grid["data"][y * grid["width"] + x] for x, y in sorted(CELLS)},
        },
    }
    for name, (members, rows) in captures.items():
        classifier = load_filter_v2(args.source, geometry_bytes=members[PROFILE.name])
        with (destination / f"{name}_v2_decisions.jsonl").open("x", encoding="utf-8") as journal:
            data, nearest, v1, v2 = classify(rows, classifier, journal, original_v1=archive if name == "C" else ())
        manifest, raw_digest, _, files, _ = FIXTURES[name]
        data.update(verified_files=files, manifest_sha256=manifest, raw_sha256=raw_digest,
                    geometry_sha256=classifier.baseline.column.sha256, v1_policy_sha256=classifier.baseline.digest,
                    v2_policy_sha256=classifier.digest)
        if name == "A":
            dev = json.loads(POLICY_V2.read_bytes())["development"]
            bin_m, margin = dev["nominal_nearest_quantization_m"], dev["descriptive_margin_bins"]
            endpoints = [round(v / bin_m) for v in nearest]
            derived = [(min(endpoints) - margin) * bin_m, (max(endpoints) + margin) * bin_m]
            if len(nearest) != len(rows) or not all(math.isclose(a, b) for a, b in zip(derived, classifier.empirical_range)):
                raise ValueError("A_DEVELOPMENT_ENVELOPE_MISMATCH")
            data["development_nearest_range_bin_limits_m"] = [min(endpoints) * bin_m, max(endpoints) * bin_m]
        modes = {"raw": [scan["ranges"] for scan in rows], "v1": v1, "v2": v2}
        data["raster"] = {mode: raster(args.karto, grid, params, classifier, rows, output)
                          for mode, output in modes.items()}
        if data["raster"]["raw"] != data["raster"]["v2"]:
            raise ValueError("V2_RASTER_CHANGED_RAW_EVIDENCE")
        if name == "C":
            result["live_c"]["witness_only_fixed_pose_raster"] = {
                mode: raster(args.karto, grid, params, classifier, [rows[i] for i in selected],
                             [output[i] for i in selected]) for mode, output in modes.items()
            }
        result["datasets"][name] = data
    a = result["datasets"]["A"]["preservation_checks"]
    b = result["datasets"]["B"]["preservation_checks"]
    if not (a["out_of_footprint_candidates"] == a["out_of_footprint_candidates_retained_v2"] == 39
            and b["nominal_beyond_1m"] == b["nominal_beyond_1m_retained_v2"] == 34):
        raise ValueError("HELD_OUT_BEAM_PRESERVATION_REGRESSION")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("a", "b", "c", "karto", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--source", type=Path, default=Path.cwd())
    args = parser.parse_args()
    args.karto = args.karto.resolve(strict=True)
    args.output.mkdir(mode=0o700, parents=True, exist_ok=False)
    result = analyze(args, args.output)
    report = json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + "\n"
    (args.output / "summary.json").write_text(report)
    print(report, end="")


if __name__ == "__main__":
    main()
