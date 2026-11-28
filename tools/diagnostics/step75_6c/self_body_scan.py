"""Nominal ray-circle evidence comparison. No scan filtering or publishing."""
from collections import Counter, defaultdict
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from statistics import median

PROFILE = Path(__file__).with_name("self_body_geometry_v1.json")
FOOTPRINT_PATH = Path("ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json")


@dataclass(frozen=True)
class Column:
    profile_id: str
    frame: str
    x: float
    y: float
    radius: float
    sha256: str

    @property
    def azimuth(self):
        return math.atan2(self.y, self.x)

    @property
    def half_angle(self):
        return math.asin(self.radius / math.hypot(self.x, self.y))

    def intersection(self, azimuth):
        cx, cy = math.cos(azimuth), math.sin(azimuth)
        projection = self.x * cx + self.y * cy
        cross = self.x * cy - self.y * cx
        discriminant = self.radius ** 2 - cross ** 2
        if projection <= 0 or discriminant < -1e-15:
            return None
        return projection - math.sqrt(max(0.0, discriminant))


def load_column(profile_bytes, footprint_bytes):
    profile = json.loads(profile_bytes)
    footprint = json.loads(footprint_bytes)
    if (profile["schema_version"] != "sie.diagnostic.ld19_self_body_geometry.v1"
            or profile["status"] != "OPERATOR_GEOMETRY_OBSERVATION_ONLY"
            or profile["platform"] != footprint["platform"]
            or (profile["length_unit"], profile["angle_unit"]) != ("m", "rad")
            or any(profile[key] is not False for key in (
                "filter_enabled", "navigation_admitted", "powered_motion_authorized"))
            or profile["qualified_mount_and_footprint_sha256"] != hashlib.sha256(footprint_bytes).hexdigest()):
        raise ValueError("SELF_BODY_PROFILE_OR_QUALIFIED_MOUNT_MISMATCH")
    mount = footprint["ld19_mount"]["candidate_static_tf"]
    if ((mount["parent_frame_id"], mount["child_frame_id"]) != (profile["body_frame_id"], profile["scan_frame_id"])
            or mount["rpy_rad"] != [0, 0, 0]):
        raise ValueError("SELF_BODY_FRAME_ORIENTATION_MISMATCH")
    geometry = profile["objects"]["camera_mounting_column"]
    x, y = geometry["center_in_scan_xy_m"]
    bx, by = geometry["center_in_body_xy_m"]
    mx, my, _ = mount["translation_xyz_m"]
    radius = geometry["radius_m"]
    diameter = geometry["diameter_m"]
    if (geometry["shape_in_scan_plane"] != "circle" or geometry["axis_in_body_frame"] != "+Z"
            or not all(math.isfinite(v) for v in (x, y, bx, by, radius, diameter))
            or not 0 < radius < math.hypot(x, y)
            or not math.isclose(diameter, 2 * radius, abs_tol=1e-12)
            or not math.isclose(bx, mx + x, abs_tol=1e-12) or not math.isclose(by, my + y, abs_tol=1e-12)):
        raise ValueError("SELF_BODY_COLUMN_GEOMETRY_MISMATCH")
    return Column(profile["profile_id"], profile["scan_frame_id"], x, y, radius,
                  hashlib.sha256(profile_bytes).hexdigest())


def json_number(value):
    if math.isfinite(value):
        return value
    return "NaN" if math.isnan(value) else "+Inf" if value > 0 else "-Inf"


def scan_record(message, receipt_ros_ns, receipt_monotonic_ns):
    record = {
        "header": {"frame_id": message.header.frame_id,
                   "stamp": {"sec": message.header.stamp.sec, "nanosec": message.header.stamp.nanosec}},
        "receipt_ros_ns": receipt_ros_ns, "receipt_monotonic_ns": receipt_monotonic_ns,
        "ranges": [json_number(value) for value in message.ranges],
        "intensities": [json_number(value) for value in message.intensities],
    }
    for field in ("angle_min", "angle_max", "angle_increment", "time_increment", "scan_time", "range_min", "range_max"):
        record[field] = json_number(getattr(message, field))
    return record


def scan_comparison(record, column):
    if record["header"]["frame_id"] != column.frame:
        raise ValueError("SELF_BODY_SCAN_FRAME_MISMATCH")
    start, increment, low, high = (record[key] for key in (
        "angle_min", "angle_increment", "range_min", "range_max"))
    ranges = record["ranges"]
    if (not all(isinstance(v, (float, int)) and math.isfinite(v) for v in (start, increment, low, high))
            or increment == 0 or not 0 <= low < high or not ranges):
        raise ValueError("SELF_BODY_INVALID_SCAN_GEOMETRY")
    rows = []
    counts = Counter()
    for index, stored in enumerate(ranges):
        reading = float(stored)
        angle = start + index * increment
        angular_residual = math.remainder(angle - column.azimuth, math.tau)
        expected = column.intersection(angle)
        if not math.isfinite(reading):
            state = "NONFINITE_RANGE"
        elif not low <= reading <= high:
            state = "OUTSIDE_MESSAGE_RANGE_LIMITS"
        elif expected is None:
            state = "OUTSIDE_NOMINAL_COLUMN_DIRECTION"
        elif reading < expected:
            state = "NEARER_THAN_NOMINAL_SURFACE"
        elif reading > expected:
            state = "FARTHER_THAN_NOMINAL_SURFACE"
        else:
            state = "EQUAL_TO_NOMINAL_SURFACE"
        counts[state] += 1
        # Keep the nominal sector and a one-beam border for inspection, without classifying membership.
        if abs(angular_residual) <= column.half_angle + abs(increment):
            values = state not in {"NONFINITE_RANGE", "OUTSIDE_MESSAGE_RANGE_LIMITS"}
            rows.append({
                "beam_index": index, "beam_angle_rad": angle, "angular_offset_from_axis_rad": angular_residual,
                "measured_range_m": stored, "predicted_range_m": expected, "comparison": state,
                "range_residual_m": reading - expected if expected is not None and values else None,
            })
    return counts, rows


def spread(values):
    if not values:
        return {"count": 0}
    middle = median(values)
    return {"count": len(values), "median": middle, "mad": median(abs(x - middle) for x in values),
            "min": min(values), "max": max(values)}


def analyze(source, column):
    counts = Counter()
    scans = []
    residuals = []
    angular_offsets = []
    by_direction = defaultdict(list)
    for record in source:
        stats, rows = scan_comparison(record, column)
        counts.update(stats)
        candidates = [row for row in rows if row["range_residual_m"] is not None]
        for row in candidates:
            residuals.append(row["range_residual_m"])
            by_direction[(row["beam_index"], row["beam_angle_rad"])].append(row["range_residual_m"])
        closest = min(candidates, key=lambda row: row["measured_range_m"], default=None)
        if closest is not None:
            angular_offsets.append(closest["angular_offset_from_axis_rad"])
        scans.append({"header": record["header"], "column_sector_beams": rows,
                      "nearest_valid_return_in_nominal_sector": closest})

    return {
        "profile_id": column.profile_id, "geometry_sha256": column.sha256,
        "reference_frame": column.frame, "nominal_azimuth_rad": column.azimuth,
        "nominal_angular_occlusion_rad": 2 * column.half_angle,
        "nominal_nearest_range_m": math.hypot(column.x, column.y) - column.radius,
        "geometry_uncertainty_m": None, "matching_tolerances": None,
        "membership": "UNDETERMINED", "scan_count": len(scans), "beam_counts": dict(counts),
        "range_residual_m": spread(residuals), "nearest_return_angular_offset_rad": spread(angular_offsets),
        "repeatability_by_beam": [
            {"beam_index": index, "angle_rad": angle, "range_residual_m": spread(values)}
            for (index, angle), values in sorted(by_direction.items())
        ],
        "scans": scans,
    }
