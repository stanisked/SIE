"""Separate geometric consistency from evidence sufficient to suppress a laser return."""
from collections import Counter
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path

from .self_body_filter import Filter, load_filter

POLICY_V2 = Path(__file__).with_name("self_body_filter_v2.json")


@dataclass(frozen=True)
class FilterV2:
    baseline: Filter
    profile_id: str
    digest: str
    empirical_range: tuple[float, float]

    def evaluate(self, scan):
        _, comparison = self.baseline.evaluate(scan)
        half_spacing = abs(scan["angle_increment"]) / 2
        counts = Counter(comparison["counts"])
        for sample in comparison["sector_beams"]:
            previous = sample["decision"]
            sample["v1_decision"] = previous
            if not sample["empirical_candidate"]:
                continue
            angle_from_axis = abs(math.remainder(sample["angle_rad"] - self.baseline.column.azimuth, math.tau))
            nominal = sample["predicted_range_m"] is not None
            sampling_overlap = angle_from_axis <= self.baseline.column.half_angle + half_spacing
            lo, hi = self.empirical_range
            empirical = lo <= sample["range_m"] <= hi
            if not sample["inside_qualified_footprint"]:
                reason = "RETAIN_OUTSIDE_FOOTPRINT"
            elif sample["signed_residual_m"] is not None and sample["signed_residual_m"] < 0:
                reason = "RETAIN_NEARER_THAN_NOMINAL_SURFACE"
            elif not empirical:
                reason = "RETAIN_UNCERTAIN_OUTSIDE_EMPIRICAL_SUPPORT"
            elif nominal:
                reason = "RETAIN_AMBIGUOUS_NOMINAL_AND_EMPIRICAL"
            elif sampling_overlap:
                reason = "RETAIN_AMBIGUOUS_SAMPLING_EDGE"
            else:
                reason = "RETAIN_AMBIGUOUS_EMPIRICAL_ONLY"
            sample.update(
                decision=reason, nominal_geometry_intersection=nominal, overlaps_nominal_sampling_bin=sampling_overlap,
                empirical_range_support=empirical, geometry_uncertainty="UNQUANTIFIED",
                independent_body_attribution=False,
            )
            counts[previous] -= 1
            counts[reason] += 1
        comparison.update(policy_id=self.profile_id, policy_sha256=self.digest, filtered_topic=None,
                          geometry_uncertainty="UNQUANTIFIED", angular_half_spacing_rad=half_spacing,
                          suppression_enabled=False, counts=dict(+counts))
        return list(scan["ranges"]), comparison


def load_filter_v2(source, *, geometry_bytes=None, policy_bytes=None):
    baseline = load_filter(source, geometry_bytes=geometry_bytes)
    data = POLICY_V2.read_bytes() if policy_bytes is None else policy_bytes
    policy = json.loads(data)
    uncertainty = policy["measurement_uncertainty"]
    low, high = policy["development"]["empirical_support_range_m"]
    if (policy["schema_version"] != "sie.diagnostic.ld19_self_body_filter.v2"
            or policy["status"] != "OFFLINE_CLASSIFICATION_ONLY"
            or policy["geometry_sha256"] != baseline.column.sha256
            or policy["v1_policy_sha256"] != baseline.digest
            or policy["development"]["dataset"] != "A"
            or not 0 < low < high
            or uncertainty["use_half_beam_spacing_for_angular_sampling_context"] is not True
            or any(uncertainty[key] is not None for key in
                   ("column_and_mount_m", "range_accuracy_m", "beam_angle_accuracy_rad"))
            or any(policy[key] is not False for key in
                   ("suppression_enabled", "navigation_admitted", "powered_motion_authorized"))):
        raise ValueError("SELF_BODY_V2_POLICY_MISMATCH")
    return FilterV2(baseline, policy["profile_id"], hashlib.sha256(data).hexdigest(), (low, high))
