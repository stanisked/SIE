"""LD19 stationary diagnostic filter. Provisional geometry matches only."""
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

from step75_6b.recorded_grid import Footprint
from .self_body_scan import Column, FOOTPRINT_PATH, PROFILE, load_column

POLICY = Path(__file__).with_name("self_body_filter_v1.json")
RAW_TOPIC = "/sie/lidar/scan_raw"
FILTERED_TOPIC = "/sie/lidar/scan_environment"


@dataclass(frozen=True)
class Filter:
    column: Column
    footprint: Footprint
    mount_xy: tuple
    profile_id: str
    digest: str
    candidate_angles: tuple
    candidate_ranges: tuple
    range_ceiling: float
    residual_limits: tuple

    def project(self, azimuth, reading):
        x, y = self.mount_xy
        return (x + reading * math.cos(azimuth), y + reading * math.sin(azimuth))

    def in_footprint(self, endpoint):
        x, y = endpoint
        f = self.footprint
        return f.xmin <= x <= f.xmax and f.ymin <= y <= f.ymax

    def evaluate(self, record):
        if record["header"]["frame_id"] != self.column.frame:
            raise ValueError("SELF_BODY_SCAN_FRAME_MISMATCH")
        start, increment, minimum, maximum = (record[name] for name in (
            "angle_min", "angle_increment", "range_min", "range_max"))
        ranges = record["ranges"]
        if (not all(isinstance(v, (float, int)) and math.isfinite(v) for v in (start, increment, minimum, maximum))
                or increment == 0 or not 0 <= minimum < maximum or not ranges
                or not math.isfinite(start + (len(ranges) - 1) * increment)):
            raise ValueError("SELF_BODY_INVALID_SCAN_GEOMETRY")
        output = list(ranges)
        counts, events = Counter(), []
        for index, measurement in enumerate(ranges):
            reading = float(measurement)
            angle = start + index * increment
            degrees = math.degrees(angle % math.tau)
            in_sector = self.candidate_angles[0] <= degrees <= self.candidate_angles[1]
            valid = math.isfinite(reading) and minimum <= reading <= maximum
            if not valid:
                reason = "RETAIN_NONFINITE" if not math.isfinite(reading) else "RETAIN_INVALID_RANGE"
            elif not in_sector:
                reason = "RETAIN_OUTSIDE_CANDIDATE_DIRECTION"
            elif reading < self.candidate_ranges[0]:
                reason = "RETAIN_NEARER_OBSTACLE"
            elif reading > self.candidate_ranges[1]:
                reason = "RETAIN_DISTANT_RETURN"
            else:
                reason = None
            candidate = reason is None
            if in_sector:
                predicted = self.column.intersection(angle)
                endpoint = self.project(angle, reading) if valid else None
                within_footprint = self.in_footprint(endpoint) if endpoint else None
                residual = reading - predicted if valid and predicted is not None else None
                if candidate:
                    if not within_footprint:
                        reason = "AMBIGUOUS_OUTSIDE_FOOTPRINT"
                    elif residual is None:
                        reason = "AMBIGUOUS_NO_NOMINAL_INTERSECTION"
                    elif residual < self.residual_limits[0]:
                        reason = "AMBIGUOUS_NEARER_OR_SURFACE_UNCERTAINTY"
                    elif reading > self.range_ceiling or residual > self.residual_limits[1]:
                        reason = "AMBIGUOUS_FARTHER_OR_SURFACE_UNCERTAINTY"
                    else:
                        reason = "SUPPRESSED_PROVISIONAL_SELF_BODY"
                        output[index] = "NaN"
                events.append({
                    "beam_index": index, "angle_rad": angle, "azimuth_deg": degrees,
                    "range_m": measurement, "predicted_range_m": predicted, "signed_residual_m": residual,
                    "endpoint_base_link_xy_m": endpoint, "inside_qualified_footprint": within_footprint,
                    "empirical_candidate": candidate, "decision": reason,
                })
            counts[reason] += 1
        return output, {
            "source_header": record["header"], "source_topic": RAW_TOPIC, "filtered_topic": FILTERED_TOPIC,
            "geometry_sha256": self.column.sha256, "policy_id": self.profile_id, "policy_sha256": self.digest,
            "counts": dict(counts), "sector_beams": events,
        }


def load_filter(source, policy_bytes=None, geometry_bytes=None):
    policy_bytes = POLICY.read_bytes() if policy_bytes is None else policy_bytes
    geometry_bytes = PROFILE.read_bytes() if geometry_bytes is None else geometry_bytes
    policy = json.loads(policy_bytes)
    footprint_bytes = (source / FOOTPRINT_PATH).read_bytes()
    column = load_column(geometry_bytes, footprint_bytes)
    footprint = json.loads(footprint_bytes)
    lower, upper = policy["empirical_candidate_azimuth_deg"]
    nearby, distant = policy["empirical_candidate_range_m"]
    minimum, maximum = policy["diagnostic_signed_ray_residual_m"]
    ceiling = policy["diagnostic_range_ceiling_m"]
    if (policy["schema_version"] != "sie.diagnostic.ld19_self_body_filter.v1"
            or policy["status"] != "PROVISIONAL_STATIONARY_DIAGNOSTIC"
            or policy["geometry_sha256"] != column.sha256 or policy["replacement"] != "NaN"
            or (policy["raw_topic"], policy["filtered_topic"]) != (RAW_TOPIC, FILTERED_TOPIC)
            or not 0 <= lower < upper <= 360 or not 0 < nearby < ceiling < distant
            or not 0 <= minimum < maximum < distant
            or any(policy[key] is not True for key in (
                "requires_nominal_ray_intersection", "requires_endpoint_in_qualified_footprint"))
            or any(policy[key] is not False for key in (
                "safety_qualified", "navigation_admitted", "powered_motion_authorized"))):
        raise ValueError("SELF_BODY_FILTER_POLICY_MISMATCH")
    mount = footprint["ld19_mount"]["candidate_static_tf"]["translation_xyz_m"]
    return Filter(column, Footprint(footprint["physical_footprint"]["vertices_xy_m"]), tuple(mount[:2]),
                  policy["profile_id"], hashlib.sha256(policy_bytes).hexdigest(), (lower, upper),
                  (nearby, distant), ceiling, (minimum, maximum))
