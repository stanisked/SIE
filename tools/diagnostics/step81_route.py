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
    rotation_rad: float = 0.


def segments(path, start, *, allow_rotation=False):
    """Split at direction changes and explicit heading-only planner edges."""
    if not path.poses:
        raise UnsupportedRoute("EMPTY_ROUTE")
    pts = [pose_of(p.pose) for p in path.poses]
    result = []
    first = 0
    direction = None

    def append(kind, begin, end, rotation_rad=0.):
        result.append(Segment(kind, Path(header=path.header, poses=path.poses[begin:end]), rotation_rad))

    for i, (a, b) in enumerate(zip([start, *pts], pts)):
        if math.dist(a[:2], b[:2]) <= 1e-6:
            rotation_rad = math.remainder(b[2] - a[2], math.tau)
            if abs(rotation_rad) <= 1e-6:
                continue
            if not allow_rotation:
                raise UnsupportedRoute("ROTATION_PRIMITIVE_UNSUPPORTED")
            if direction is not None:
                append(direction, first, i)
            elif i == 1 and not result and math.dist(start[:2], a[:2]) > 1e-6:
                direction_to_first, = path_intent((start, a))
                append(direction_to_first, 0, 1)
            append("ROTATION", max(0, i - 1), i + 1, rotation_rad)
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


def rotation_measurement(start, end, requested, ticks, geometry):
    """Use encoder resolution for agreement between observations, not goal accuracy."""
    right, left = geometry.wheel_displacements(*ticks)
    quantum = sum(geometry.wheel_displacements(1, 1)) / geometry.track_width_m
    wheel_yaw = (right - left) / geometry.track_width_m
    yaw = wheel_yaw + math.remainder(end[2] - start[2] - wheel_yaw, math.tau)
    sign = math.copysign(1., requested)
    valid = (sign * yaw > 0 and sign * right > 0 and sign * left < 0
             and abs(wheel_yaw - yaw) <= quantum)
    return valid, dict(requested_rad=requested, signed_progress_rad=yaw, heading_error_rad=yaw - requested,
                       translation_drift_m=math.dist(start[:2], end[:2]), encoder_delta_ticks=ticks,
                       encoder_displacement_m=(right, left), encoder_yaw_rad=wheel_yaw,
                       encoder_yaw_quantum_rad=quantum, measurement_valid=valid)


def entry_projection(part, start):
    """Check that the next original translational leg lies in its driving half-plane."""
    points = [pose_of(p.pose) for p in part.path.poses]
    # The waypoint shared with Spin is the intended pivot, not a waypoint
    # to drive back to from the measured stopped pose.
    target = next((p for p in points[1:] if math.dist(p[:2], points[0][:2]) > 1e-6), points[-1])
    return relative(start, target)[0]


def terminal_rotation_met(end, target, xy_tolerance, yaw_tolerance):
    return (math.dist(end[:2], target[:2]) <= xy_tolerance
            and abs(math.remainder(end[2] - target[2], math.tau)) <= yaw_tolerance)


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


def run_segments(parts, start, move, observe, *, xy_tolerance, yaw_tolerance, observe_departure=None, geometry=None, terminal_goal=None):
    """Move and observe are the existing action/STOP and fresh-localization bindings."""
    records = []
    stopped_stamp = None
    rotation_row = None
    for index, part in enumerate(parts):
        continuation = None
        reason = None
        if rotation_row is not None:
            continuation = dict(direction=part.direction, from_pose=start, stamp_ns=stopped_stamp)
            rotation_row["continuation"] = continuation
            if part.direction != "ROTATION":
                projection = entry_projection(part, start)
                continuation["entry_x_in_base_m"] = projection
                if (projection if part.direction == "FORWARD" else -projection) <= 0:
                    reason = "MANEUVER_CONTINUATION_WRONG_DIRECTION"
            if observe_departure is None:
                reason = "MANEUVER_OBSERVATION_UNAVAILABLE"
        if reason is None and observe_departure is not None:
            reason = observe_departure(part, start, stopped_stamp)
        if continuation is not None:
            continuation.update(departure_supported=reason is None, refusal=reason)
        if reason:
            return reason, records
        outcome, attempt = move(part, index, start, continuation)
        row = dict(index=index, direction=part.direction, outcome=outcome, **attempt)
        records.append(row)
        if continuation is not None:
            continuation["action_outcome"] = outcome
        rotating = part.direction == "ROTATION"
        target = pose_of(part.path.poses[-1].pose)
        if outcome == "SPIN_ALREADY_RESOLVED":
            resolution = attempt["rotation_already_resolved"]
            end, stamp = resolution["pose"], resolution["stamp_ns"]
        else:
            if outcome != ("SPIN_SUCCEEDED" if rotating else "FOLLOW_PATH_SUCCEEDED"):
                return outcome, records
            if not (attempt.get("follow_path_terminated") and attempt.get("priority_stop_verified")):
                return "MANEUVER_STOP_OR_ACTION_UNVERIFIED", records
            localized = observe()
            if localized is None:
                return "MANEUVER_LOCALIZATION_UNAVAILABLE", records
            end, stamp = localized
        row.update(stopped_pose=end, stopped_stamp_ns=stamp, target=target)
        rotation_row = None
        if rotating:
            if outcome == "SPIN_SUCCEEDED":
                if "rotation_encoder" not in attempt:
                    return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
                initial, ticks, requested = attempt["rotation_encoder"]
                valid, row["rotation_proof"] = rotation_measurement(initial, end, requested, ticks, geometry)
                if not valid:
                    return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
            terminal = index == len(parts) - 1
            if terminal:
                row["terminal_goal"] = target if terminal_goal is None else terminal_goal
                row["terminal_orientation_met"] = completed = terminal_rotation_met(
                    end, row["terminal_goal"], xy_tolerance, yaw_tolerance)
            else:
                rotation_row = row
                completed = True
        else:
            completed = spatial_completion(start, end, target, xy_tolerance, yaw_tolerance)
        if not completed:
            return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
        start = end
        stopped_stamp = stamp
    return "FOLLOW_PATH_SUCCEEDED", records
