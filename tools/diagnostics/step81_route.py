"""Execute mandatory SE(2) transitions through the existing navigation execution owner."""

from dataclasses import dataclass
import math

from nav_msgs.msg import Path


from .step80_experience import pose_of, prefix, relative, transform
from .step80_maneuvers import path_intent


class UnsupportedRoute(ValueError):
    pass


@dataclass(frozen=True)
class Segment:
    direction: str
    path: Path


def segments(path, start, *, allow_rotation=False):
    """Split at direction changes and explicit heading-only planner edges."""
    if not path.poses:
        raise UnsupportedRoute("EMPTY_ROUTE")
    pts = [pose_of(p.pose) for p in path.poses]
    result = []
    first = 0
    direction = None

    def append(kind, begin, end):
        result.append(Segment(kind, Path(header=path.header, poses=path.poses[begin:end])))

    for i, (a, b) in enumerate(zip([start, *pts], pts)):
        if math.dist(a[:2], b[:2]) <= 1e-6:
            if abs(math.remainder(b[2] - a[2], math.tau)) <= 1e-6:
                continue
            if not allow_rotation:
                raise UnsupportedRoute("ROTATION_PRIMITIVE_UNSUPPORTED")
            if direction is not None:
                append(direction, first, i)
            elif i == 1 and not result and math.dist(start[:2], a[:2]) > 1e-6:
                direction_to_first, = path_intent((start, a))
                append(direction_to_first, 0, 1)
            append("ROTATION", max(0, i - 1), i + 1)
            first, direction = i, None
            continue
        if i == 0:
            # The measured start is not an original planner waypoint.
            continue
        next_direction, = path_intent((a, b))
        if direction is not None and direction != next_direction:
            append(direction, first, i)
            first = i - 1
        direction = next_direction
    if direction is not None:
        append(direction, first, len(pts))
    elif not result:
        if math.dist(start[:2], pts[-1][:2]) <= 1e-6:
            raise UnsupportedRoute("NO_TRANSLATIONAL_MANEUVER")
        direction, = path_intent((start, pts[-1]))
        append(direction, 0, len(pts))
    return result


def rotation_target(start, part):
    target = pose_of(part.path.poses[-1].pose)
    return (*start[:2], target[2])


def rotation_completion(start, end, requested, ticks, geometry, xy_tolerance):
    """Require direction and angle from localization and independent wheel totals."""
    right, left = geometry.wheel_displacements(*ticks)
    quantum = sum(geometry.wheel_displacements(1, 1)) / geometry.track_width_m
    wheel_yaw = (right - left) / geometry.track_width_m
    yaw = wheel_yaw + math.remainder(end[2] - start[2] - wheel_yaw, math.tau)
    drift = math.dist(start[:2], end[:2])
    sign = math.copysign(1., requested)
    error = yaw - requested
    proof = dict(requested_rad=requested, signed_progress_rad=yaw, heading_error_rad=error,
                 translation_drift_m=drift, encoder_delta_ticks=ticks, encoder_displacement_m=(right, left),
                 encoder_yaw_rad=wheel_yaw, encoder_yaw_quantum_rad=quantum)
    # A resolved turn must be corroborated by opposed wheel travel. One
    # tick per wheel bounds the two readings' quantization uncertainty.
    completed = (sign * yaw > 0 and sign * right > 0 and sign * left < 0
                 and abs(wheel_yaw - yaw) <= quantum
                 and abs(error) <= quantum
                 and max(drift, abs(right + left) / 2) <= xy_tolerance)
    return completed, proof


def spatial_completion(start, end, target, xy_tolerance, yaw_tolerance):
    displacement = tuple(b - a for a, b in zip(start[:2], end[:2]))
    intended = tuple(b - a for a, b in zip(start[:2], target[:2]))
    return (math.dist(end[:2], target[:2]) <= xy_tolerance
            and abs(math.remainder(end[2] - target[2], math.tau)) <= yaw_tolerance
            and sum(a * b for a, b in zip(displacement, intended)) > 0)


def departure_hits(body, global_grid, local, start_map, start_odom, points, lookahead=None):
    """Check the original departure at current localization in both grids."""
    path = (prefix([start_map, *points], lookahead, body.radius) if lookahead is not None
            else [start_map, *points])
    odom = [transform(start_odom, relative(start_map, p)) for p in path]
    return {"global": body.sweep(global_grid, path), "local": body.sweep(local, odom)}


def run_segments(parts, start, move, observe, *, xy_tolerance, yaw_tolerance, observe_departure=None, geometry=None):
    """Move and observe are the existing action/STOP and fresh-localization bindings."""
    records = []
    stopped_stamp = None
    for index, part in enumerate(parts):
        if observe_departure is not None:
            reason = observe_departure(part, start, stopped_stamp)
            if reason:
                return reason, records
        outcome, attempt = move(part, index, start)
        row = dict(index=index, direction=part.direction, outcome=outcome, **attempt)
        records.append(row)
        if outcome == "SPIN_ALREADY_RESOLVED":
            resolution = attempt["rotation_already_resolved"]
            start, stopped_stamp = resolution["pose"], resolution["stamp_ns"]
            continue
        if outcome != ("SPIN_SUCCEEDED" if part.direction == "ROTATION" else "FOLLOW_PATH_SUCCEEDED"):
            return outcome, records
        if not (attempt.get("follow_path_terminated") and attempt.get("priority_stop_verified")):
            return "MANEUVER_STOP_OR_ACTION_UNVERIFIED", records
        localized = observe()
        if localized is None:
            return "MANEUVER_LOCALIZATION_UNAVAILABLE", records
        end, stamp = localized
        target = pose_of(part.path.poses[-1].pose)
        row.update(stopped_pose=end, stopped_stamp_ns=stamp, target=target)
        if part.direction == "ROTATION":
            if "rotation_encoder" not in attempt:
                return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
            initial, ticks, requested = attempt["rotation_encoder"]
            completed, row["rotation_proof"] = rotation_completion(initial, end, requested, ticks,
                                                                   geometry, xy_tolerance)
            # If braking passed the goal, the actual stopped pose must still
            # support the connector to the original heading and next segment.
            if completed and observe_departure is not None:
                reason = observe_departure(part, end, stamp)
                if reason:
                    return reason, records
        else:
            completed = spatial_completion(start, end, target, xy_tolerance, yaw_tolerance)
        if not completed:
            return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
        start = end
        stopped_stamp = stamp
    return "FOLLOW_PATH_SUCCEEDED", records
