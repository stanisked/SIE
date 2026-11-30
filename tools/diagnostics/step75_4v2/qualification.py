"""Pure qualification checks for the revised LD19 mount and unmodified scan data."""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import select
from statistics import median
import sys

PROFILE = "robot_geometry_footprint_v2.json"
HISTORICAL_PROFILE = "robot_geometry_footprint_v1.json"
SECTORS = 12
BIN_DEG = 5
OPEN_SCANS = 40
SECTOR_SCANS = 10
CLEAR_RADIUS_M = .45
MIN_OBSERVED_FRACTION = .8
SURVEY_TIMEOUT_S = 180


def equal(a, b):
    return math.isclose(a, b, abs_tol=1e-9)


def validate_profile(profile, historical, historical_bytes):
    mount = profile["ld19_mount"]
    tf = mount["candidate_static_tf"]
    candidate = tf["translation_xyz_m"]
    footprint = profile["physical_footprint"]
    expected = historical["physical_footprint"]
    datum = profile["body_datum"]
    if not (profile["profile_id"] == "robot_geometry_footprint_v2"
            and profile["schema_version"] == "sie.diagnostic.robot_geometry_footprint.v2"
            and profile["status"] == "CANDIDATE_MOTOR_OFF_QUALIFICATION_PENDING"
            and (profile["length_unit"], profile["angle_unit"]) == ("m", "rad")
            and profile["provenance"]["historical_profile_sha256"] == hashlib.sha256(historical_bytes).hexdigest()
            and datum == historical["body_datum"]
            and all(footprint[k] == v for k, v in expected.items() if k not in ("coverage_status", "coverage_limit"))
            and (tf["parent_frame_id"], tf["child_frame_id"]) == ("base_link", "ld19_sensor")
            and tf["rpy_rad"] == [0., 0., 0.] and candidate == [-.225, 0., .430]
            and equal(candidate[0], -mount["axis_behind_drive_axle_m"])
            and equal(candidate[1], mount["axis_lateral_offset_m"])
            and equal(candidate[2], mount["optical_window_center_height_above_floor_m"] - datum["axle_height_above_floor_m"])
            and equal(mount["top_cover_height_above_floor_m"], .475)
            and equal(mount["scan_plane_height_above_floor_m"], mount["optical_window_center_height_above_floor_m"])
            and abs(candidate[0] + mount["axis_to_chassis_front_edge_m"] -
                    historical["provenance"]["original_chassis_front_x_m"]) <= .001
            and tf["runtime_enabled"] is False
            and profile["navigation_admitted"] is False and profile["powered_motion_authorized"] is False
            and profile["observability"]["self_body_suppression_enabled"] is False):
        raise ValueError("V2_PROFILE_GEOMETRY_OR_SCOPE_MISMATCH")
    return tf


def validate_survey(survey):
    """Check declared geometry and keep unmeasured values explicitly unknown."""
    nominal = {"top_height_m": .475, "window_height_m": .465, "axle_height_m": .035,
               "rearward_m": .225, "axis_to_front_m": .250, "lateral_m": 0.}
    u = survey["dimension_uncertainty_m"]
    a = survey["level_uncertainty_deg"]
    if not ((u is None or 0 < u <= .005) and (a is None or 0 < a <= .2)
            and all(abs(survey[key] - value) + (u or 0) <= .01 for key, value in nominal.items())
            and all(survey[key] is None or abs(survey[key]) + (a or 0) <= .75
                    for key in ("pitch_deg", "roll_deg"))
            and survey["horizontal_alignment_checked_with_water_level"] is True
            and CLEAR_RADIUS_M <= survey["minimum_clear_radius_m"] <= 5
            and all(0 < survey[key] < math.inf for key in ("target_width_m", "target_height_m"))
            and all(survey[key] is None or 0 < survey[key] < math.inf for key in (
                "target_width_uncertainty_m", "target_height_uncertainty_m",
                "sector_range_uncertainty_m", "sector_bearing_uncertainty_deg"))
            and survey["target_face_spans_window_height"] is True
            and survey["outside_objects_excluded_in_clear_radius"] is True
            and survey["installed_envelope_within_v1_polygon"] is True
            and survey["target_face_surveyed"] is True and survey["axle_and_heading_marked"] is True
            and isinstance(survey["method"], str) and survey["method"].strip()):
        raise ValueError("BLOCKED_V2_PHYSICAL_SURVEY_OR_TEST_SETUP")
    return survey


def target_placement(placement):
    radius, heading_error = placement
    if not (.63 <= radius <= .67 and (heading_error is None or abs(heading_error) <= 1)):
        raise ValueError("BLOCKED_TARGET_PLACEMENT_OUTSIDE_SURVEY_BOUNDS")
    return radius, heading_error


def target_angular_support(placement, survey):
    radius, bearing = target_placement(placement)
    width = survey["target_width_m"]
    half_target = math.degrees(math.atan2(width / 2, radius))
    width_lower = width - (survey["target_width_uncertainty_m"] or 0)
    range_upper = radius + (survey["sector_range_uncertainty_m"] or 0)
    half_lower = math.degrees(math.atan2(width_lower / 2, range_upper))
    if half_lower < 15 + abs(bearing or 0) + (survey["sector_bearing_uncertainty_deg"] or 0):
        raise ValueError("BLOCKED_TARGET_CANNOT_COVER_ASSIGNED_30_DEG_SECTOR")
    return half_target


def beams(record):
    start, step, low, high = (record[k] for k in ("angle_min", "angle_increment", "range_min", "range_max"))
    if not (all(map(math.isfinite, (start, step, low, high))) and 0 < step < math.radians(2)
            and 0 <= low < CLEAR_RADIUS_M < high
            and 200 <= len(record["ranges"]) <= 8192
            and abs((len(record["ranges"]) - 1) * step - math.tau) <= 2 * step):
        raise ValueError("INVALID_OR_INCOMPLETE_LD19_SWEEP")
    for index, raw in enumerate(record["ranges"]):
        az = math.degrees(start + index * step) % 360
        value = float(raw)
        valid = math.isfinite(value) and low <= value <= high
        yield index, az, value if valid else None


def open_baseline(records):
    """Count repeats in overlapping 2° windows, including the wrap at 0°."""
    repeats, returns = Counter(), []
    missing = 0
    for row in records:
        seen = set()
        for index, az, value in beams(row):
            if value is None:
                missing += 1
            elif value <= CLEAR_RADIUS_M:
                floor = math.floor(az)
                seen.update((floor, (floor - 1) % 360))
                returns.append({"stamp_ns": row["stamp_ns"], "beam_index": index, "azimuth_deg": az, "range_m": value})
        repeats.update(seen)
    persistent = {str(k): v for k, v in sorted(repeats.items()) if v >= math.ceil(.2 * OPEN_SCANS)}
    return {"scans": len(records), "near_returns": returns, "persistent_windows": persistent,
            "missing_or_invalid_beams_unknown": missing}


def sector_result(records, sector, placement, survey):
    radius, bearing = target_placement(placement)
    center = sector * 30
    seen, usable = Counter(), Counter()
    evidence = []
    orientation_offsets = []
    half_target = target_angular_support(placement, survey)
    for row in records:
        hits, sampled = set(), set()
        face = []
        for index, az, value in beams(row):
            # These half-open cells partition the whole circle, including the 0° sector.
            relative = math.remainder(az - center, 360)
            deviation = relative - (bearing or 0)
            if abs(deviation) > half_target + 6:
                continue
            expected = radius / math.cos(math.radians(deviation))
            matched = value is not None and abs(value - expected) <= .035
            if matched:
                face.append(deviation)
            if not -15 <= relative < 15:
                continue
            slot = min(29, math.floor(relative + 15))
            sampled.add(slot)
            if matched and abs(deviation) <= half_target:
                hits.add(slot)
                evidence.append({"stamp_ns": row["stamp_ns"], "beam_index": index, "bin": slot // BIN_DEG,
                                 "degree_subbin": slot,
                                 "azimuth_deg": az, "range_m": value, "expected_m": expected})
        seen.update(hits)
        usable.update(sampled)
        if face and abs(max(face) - min(face) - 2 * half_target) <= 5:
            orientation_offsets.append((max(face) + min(face)) / 2)
    counts = [min(seen[i+j] for j in range(BIN_DEG)) for i in range(0, 30, BIN_DEG)]
    measured_offset = median(orientation_offsets) if orientation_offsets else None
    orientation_check = (len(orientation_offsets) >= math.ceil(MIN_OBSERVED_FRACTION * SECTOR_SCANS)
                         and abs(measured_offset) <= 2) if sector in (0, 3, 6, 9) else None
    return {"azimuth_center_deg": center, "scans": len(records),
            "surveyed_target": {"face_distance_m": radius, "bearing_error_deg": bearing,
                                "bearing_reference": "MARKED_SECTOR" if bearing is None else "MEASURED_OFFSET"},
            "target_angular_width_deg": 2 * half_target,
            "bin_target_hit_scans": counts, "degree_target_hit_scans": [seen[i] for i in range(30)],
            "degree_sampled_scans": [usable[i] for i in range(30)],
            "target_edge_center_offsets_deg": orientation_offsets, "median_orientation_offset_deg": measured_offset,
            "cardinal_orientation_check": orientation_check,
            "hits": evidence,
            "qualified": len(records) == SECTOR_SCANS and min(counts) >= math.ceil(MIN_OBSERVED_FRACTION * SECTOR_SCANS)}


def disposition(baselines, sectors):
    if (len(baselines) != 2 or any(b["scans"] != OPEN_SCANS for b in baselines)
            or set(sectors) != set(range(SECTORS))):
        return "INCONCLUSIVE_INCOMPLETE_CAPTURE"
    if any(b["persistent_windows"] for b in baselines):
        return "FAIL_PERSISTENT_NEAR_RETURN"
    if any(sectors[i]["cardinal_orientation_check"] is not True for i in (0, 3, 6, 9)):
        return "INCONCLUSIVE_CARDINAL_ORIENTATION"
    if any(not r["qualified"] for r in sectors.values()):
        return "INCONCLUSIVE_360_TARGET_COVERAGE"
    return "PASS_STATIC_MOTOR_OFF_MOUNT_DIAGNOSTIC"


def main():
    print("Paste the mount setup JSON line from the v2 guide, or enter ABORT.", flush=True)
    try:
        if not select.select([sys.stdin], [], [], SURVEY_TIMEOUT_S)[0]:
            raise ValueError("MOUNT_V2_SURVEY_TIMEOUT")
        line = sys.stdin.readline(8192)
        if not line or line.strip() == "ABORT":
            raise KeyboardInterrupt
        survey = validate_survey(json.loads(line))
        Path(sys.argv[1]).write_text(json.dumps(survey, indent=2, allow_nan=False) + "\n")
    except KeyboardInterrupt:
        print("CANCELLED: mount survey. No diagnostic driver was started.", file=sys.stderr)
        return 130
    except (KeyError, OSError, TypeError, ValueError) as error:
        print(f"BLOCKED: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
