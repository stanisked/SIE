"""Preregistered A/B/A2 comparison and Karto snapshot reconciliation."""
from collections import defaultdict
import json
import math
import sys

from .self_body_scan import FOOTPRINT_PATH, PROFILE, load_column

PHASES = ("A", "B", "A2")
ROI_CENTER = (-0.2477512743809116, -0.03615792436848997)  # C zero-pose base_link
ROI_HALF = 0.05000000074505806 / 2
SIGHTLINE_DEG = 189.22007299946716
BAND = (0.218, 0.225)
MIN_SCANS = 20
MIN_EDGE_SCANS = 10
MIN_CONTROL_RATE = 0.80
RANGE_COMPARISON_MARGIN_M = 0.003


def angle(x, y):
    return math.degrees(math.atan2(y, x)) % 360


def require_setup(setup, source):
    """Use an independently surveyed outboard target face, with conservative bounds."""
    profile_bytes = PROFILE.read_bytes()
    column = load_column(profile_bytes, (source / FOOTPRINT_PATH).read_bytes())
    x, (lo, hi) = setup["target_x_m"], setup["target_y_m"]
    zlo, zhi = setup["target_z_floor_m"]
    cx, cy = setup["column_xy_m"]
    radius = setup["column_radius_m"]
    u, reg = setup["survey_uncertainty_m"], setup["registration_uncertainty_m"]
    far, uf = setup["sightline_range_m"], setup["sightline_uncertainty_m"]
    if not (all(math.isfinite(v) for v in (x, lo, hi, zlo, zhi, cx, cy, radius, u, reg, far, uf))
            and 0 < u <= .0005 and 0 < reg <= .005 and .003 <= hi - lo <= .014
            and -.224 < x < -.216 and 0 < lo < hi <= .024
            and zlo + u <= .217 and zhi - u >= .227 and .26 <= far <= 2 and 0 < uf <= .015
            and abs(cx - column.x) <= .003 and abs(cy - column.y) <= .003
            and abs(radius - column.radius) <= .002
            and setup["sightline_verified"] is True and setup["target_clearance_verified"] is True
            and setup["baseline_target_removed"] is True
            and str(setup["survey_method"]).strip() and str(setup["target_surface"]).strip()):
        raise ValueError("BLOCKED_EXTERNAL_SETUP_OUTSIDE_REVIEWED_PROTOCOL")
    # All centerlines hitting the surveyed face pass laterally outside the
    # inflated measured column. The outermost ray bounds this angular wedge.
    target_azimuth = [angle(x + u, hi + u), angle(x - u, lo - u)]
    near_edge = math.radians(target_azimuth[1])
    clearance = abs(cx * math.sin(near_edge) - cy * math.cos(near_edge)) - radius - 3 * u
    if not (clearance > 0 and target_azimuth[1] < angle(cx, cy)
            and math.hypot(x + u, lo - u) >= BAND[0]
            and math.hypot(x - u, hi + u) <= BAND[1]):
        raise ValueError("BLOCKED_EXTERNAL_TARGET_OVERLAPS_BODY_OR_MISSES_SIGNATURE")
    inner = [angle(x - u, hi - u), angle(x + u, lo + u)]
    if inner[0] >= inner[1]:
        raise ValueError("BLOCKED_NO_GUARANTEED_TARGET_CENTERLINE")
    line = math.radians(SIGHTLINE_DEG)
    sightline_margin = abs(cx * math.sin(line) - cy * math.cos(line)) - radius - 3 * u
    if sightline_margin <= 0:
        raise ValueError("BLOCKED_SURVEY_SIGHTLINE_INTERSECTS_COLUMN")
    return {**setup, "geometry_sha256": column.sha256, "scan_plane_height_floor_m": .222,
            "target_guaranteed_azimuth_deg": inner, "target_possible_azimuth_deg": target_azimuth,
            "target_ray_clearance_lower_bound_m": clearance,
            "nominal_column_near_edge_deg": 180 - math.degrees(column.half_angle),
            "sightline_azimuth_deg": SIGHTLINE_DEG, "sightline_column_clearance_lower_bound_m": sightline_margin,
            "physical_ld19_acquisition_time": "UNKNOWN"}


def survey_scan(record, setup):
    """Use per-message angular indexing. A straddling bin is an ambiguity control."""
    lo, hi = setup["target_guaranteed_azimuth_deg"]
    edge = setup["nominal_column_near_edge_deg"]
    step = record["angle_increment"]
    if not (math.isfinite(step) and 0 < step < 0.05):
        raise ValueError("ATTRIBUTION_INVALID_ANGULAR_SAMPLING")
    half = math.degrees(step) / 2
    results = []
    for i, raw in enumerate(record["ranges"]):
        az = (math.degrees(record["angle_min"] + i * step)) % 360
        centerline = lo <= az <= hi
        straddling = az - half <= hi and az + half >= edge
        sightline = abs(az - SIGHTLINE_DEG) <= half
        nominal_signature = edge <= az <= 360 - edge
        if not (centerline or straddling or sightline or nominal_signature):
            continue
        value = float(raw)
        valid = math.isfinite(value) and record["range_min"] <= value <= record["range_max"]
        expected = setup["target_x_m"] / math.cos(math.radians(az)) if centerline else None
        residual = value - expected if valid and centerline else None
        in_band = valid and BAND[0] <= value <= BAND[1]
        results.append({
            "beam_index": i, "angle_deg": az, "range_m": raw,
            "intensity": record["intensities"][i] if record["intensities"] else None,
            "guaranteed_target_centerline": centerline, "sampling_bin_straddles_nominal_edge": straddling,
            "range_expected_m": expected, "range_residual_m": residual,
            "target_compatible": (in_band and centerline and abs(residual) <=
                                  RANGE_COMPARISON_MARGIN_M + setup["survey_uncertainty_m"]),
            "nominal_signature": nominal_signature and in_band,
            "sightline_sample": sightline,
            "sightline_matches_surveyed_background": (
                valid and sightline and abs(value - setup["sightline_range_m"]) <=
                setup["sightline_uncertainty_m"] + RANGE_COMPARISON_MARGIN_M),
        })
    return results


def phase_result(records):
    def count(field):
        return sum(any(beam[field] for beam in scan) for scan in records)
    return {"scans": len(records), "opportunities": count("guaranteed_target_centerline"),
            "target_compatible": count("target_compatible"),
            "edge_overlap": count("sampling_bin_straddles_nominal_edge"),
            "baseline_signature": count("nominal_signature"),
            "sightline_matches": count("sightline_matches_surveyed_background")}


def attribution_result(phases):
    if any(phases[p]["opportunities"] < MIN_SCANS or phases[p]["edge_overlap"] < MIN_EDGE_SCANS for p in PHASES):
        return "BLOCKED_INSUFFICIENT_TARGET_CENTERLINES_OR_EDGE_SAMPLING"
    if any(phases[p]["sightline_matches"] < MIN_CONTROL_RATE * phases[p]["scans"] for p in PHASES):
        return "INCONCLUSIVE_SURVEYED_SIGHTLINE_UNCONFIRMED_IN_SCANS"
    if any(phases[p]["baseline_signature"] < MIN_CONTROL_RATE * phases[p]["scans"] for p in ("A", "A2")):
        return "INCONCLUSIVE_BASELINE_SIGNATURE_NOT_REPEATABLE"
    rates = {p: phases[p]["target_compatible"] / phases[p]["opportunities"] for p in PHASES}
    return ("EXTERNAL_TARGET_DISCRIMINATED_AT_CLEAR_CENTERLINES"
            if rates["B"] >= MIN_CONTROL_RATE and max(rates["A"], rates["A2"]) <= 1 - MIN_CONTROL_RATE
            else "INCONCLUSIVE_NO_REPEATABLE_TARGET_CONTRAST")


def source_stamp(record):
    stamp = record["header"]["stamp"]
    return stamp["sec"] * 1_000_000_000 + stamp["nanosec"]


def reconcile(native_output, observations):
    """Join the unique representable double stored by Karto to the original integer stamp."""
    index = defaultdict(list)
    for ns, row in observations.items():
        index[float(ns) / 1e9].append((ns, row))
    scans, ids, seen_stamps = [], set(), set()
    for line in native_output.splitlines():
        if not line.startswith("SCAN "):
            continue
        _, identity, time_string, *fields = line.split()
        scan_id, timestamp = int(identity), float(time_string)
        candidates = index[timestamp]
        if len(candidates) != 1 or scan_id < 0 or scan_id in ids or timestamp in seen_stamps or len(fields) != 15:
            raise ValueError("ACCEPTED_SCAN_IDENTITY_NOT_UNIQUE_OR_MISSING")
        ns, row = candidates[0]
        raw, phase = row["raw"], row["phase"]
        pose = list(map(float, fields[:9]))
        if not all(map(math.isfinite, pose)) or int(fields[9]) != len(raw["ranges"]):
            raise ValueError("ACCEPTED_SCAN_GEOMETRY_MISMATCH")
        ids.add(scan_id)
        seen_stamps.add(timestamp)
        scans.append({"karto_scan_id": scan_id, "karto_timestamp_seconds": time_string, "source_stamp_ns": ns,
                      "source_header": raw["header"], "phase": phase, "corrected_body_pose_map": pose[:3],
                      "odometric_body_pose": pose[3:6], "corrected_sensor_pose_map": pose[6:],
                      "native_beams": int(fields[9]), "native_laser_model": list(map(float, fields[10:]))})
    if not scans or any(a["source_stamp_ns"] >= b["source_stamp_ns"] for a, b in zip(scans, scans[1:])):
        raise ValueError("ACCEPTED_SCAN_ORDER_UNVERIFIED")
    return scans


def check_raster(native_output, accepted, cells):
    expected = {(row["karto_scan_id"], *cell) for row in accepted for cell in cells}
    rays, totals = {}, {}
    for line in native_output.splitlines():
        parts = line.split()
        if parts and parts[0] == "RAY":
            scan, x, y, visits, hits = map(int, parts[1:])
            key = (scan, x, y)
            if key not in expected or key in rays or not 0 <= hits <= visits:
                raise ValueError("INVALID_ACCEPTED_RAY_RECORD")
            rays[key] = (visits, hits)
        elif parts and parts[0] == "CELL":
            x, y, passes, hits, value = map(int, parts[1:])
            key = (x, y)
            if key not in cells or key in totals or value not in (0, 100, 255) or not 0 <= hits <= passes:
                raise ValueError("INVALID_ACCEPTED_CELL_RECORD")
            totals[key] = (passes, hits, {0: -1, 100: 100, 255: 0}[value])
    if rays.keys() != expected or totals.keys() != set(cells):
        raise ValueError("INCOMPLETE_ACCEPTED_RAY_JOURNAL")
    for (x, y), (passes, hits, _) in totals.items():
        visit_count, hit_count = map(sum, zip(*(rays[(row["karto_scan_id"], x, y)] for row in accepted)))
        if (passes, hits) != (visit_count + hit_count, hit_count):
            raise ValueError("ACCEPTED_RAY_COUNTER_MISMATCH")
    return rays, totals


def main():
    from pathlib import Path
    output, source = map(Path, sys.argv[1:])
    try:
        print("Paste one surveyed setup JSON line from the Step 75.6c.3 guide. No example values without measurement.",
              flush=True)
        setup = json.loads(sys.stdin.readline(8192))
        prepared = require_setup(setup, source)
    except (KeyError, OSError, TypeError, ValueError) as error:
        print(f"BLOCKED: {error}", file=sys.stderr)
        return 2
    output.write_text(json.dumps(prepared, indent=2, allow_nan=False) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
