"""Opt-in Smac State Lattice profile for isolated native-plugin verification."""

import hashlib
import json
import math
from pathlib import Path


def configure(planner, controller, primitive_file, resolution, geometry):
    """Apply a candidate, leaving the baseline dictionaries untouched."""
    from copy import deepcopy

    primitive_file = Path(primitive_file).resolve(strict=True)
    raw = primitive_file.read_bytes()
    source = json.loads(raw)
    metadata = source["lattice_metadata"]
    model = metadata["motion_model"].lower()
    if model not in {"diff", "differential", "diff_drive"}:
        raise ValueError(f"STEP80_DIFFERENTIAL_PRIMITIVES_REQUIRED:{model}")
    if not math.isclose(metadata["grid_resolution"], resolution, abs_tol=1e-8):
        raise ValueError("STEP80_PRIMITIVE_GRID_RESOLUTION_MISMATCH")
    poses = [entry["poses"] for entry in source["primitives"]]
    if not all(path and all(len(p) == 3 and all(map(math.isfinite, p)) for p in path) for path in poses):
        raise ValueError("STEP80_INVALID_SE2_PRIMITIVE")
    angles = metadata["heading_angles"]
    if len(angles) % 2 or not all(
            abs(abs(math.remainder(angles[i + len(angles)//2] - angle, math.tau)) - math.pi) < 1e-3
            for i, angle in enumerate(angles[:len(angles)//2])):
        raise ValueError("STEP80_OPPOSITE_REVERSE_HEADINGS_REQUIRED")
    straight = sum(abs(p[-1][2] - p[0][2]) < 1e-5 and math.hypot(*p[-1][:2]) > 1e-5 for p in poses)
    pivot = sum(math.hypot(*p[-1][:2]) < 1e-5 for p in poses)
    curved = len(poses) - straight - pivot
    if not (straight and pivot and curved):
        raise ValueError("STEP80_STRAIGHT_CURVED_AND_ROTATION_PRIMITIVES_REQUIRED")
    radius = metadata["turning_radius"]
    if not math.isfinite(radius) or radius <= 0 or geometry.track_width_m <= 0:
        raise ValueError("STEP80_INVALID_PROFILE_GEOMETRY")

    planner, controller = deepcopy(planner), deepcopy(controller)
    planner["planner_server"]["ros__parameters"]["GridBased"] = {
        "plugin": "nav2_smac_planner::SmacPlannerLattice",
        "tolerance": 0.0, "allow_unknown": False, "smooth_path": False,
        "allow_reverse_expansion": True, "lattice_filepath": str(primitive_file),
    }
    settings = controller["/controller_server"]["ros__parameters"]
    if settings["progress_checker"]["plugin"] != "nav2_controller::PoseProgressChecker":
        raise ValueError("STEP80_POSE_PROGRESS_CHECKER_REQUIRED")
    settings["FollowPath"].update(allow_reversing=True, use_rotate_to_heading=False)
    readback = {
        "sha256": hashlib.sha256(raw).hexdigest(), "metadata": metadata,
        "straight_primitives": straight, "curved_primitives": curved, "rotation_primitives": pivot,
        "track_width_m": geometry.track_width_m,
        "minimum_radius_nominal_inner_outer_velocity_ratio":
            (radius - geometry.track_width_m / 2) / (radius + geometry.track_width_m / 2),
        "rotation_execution": "UNVERIFIED_RPP_REVERSE_PROFILE_HAS_NO_ROTATE_TO_HEADING",
    }
    return planner, controller, readback
