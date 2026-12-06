"""Execute mandatory SE(2) transitions through the existing navigation execution owner."""

from copy import deepcopy
from dataclasses import dataclass, replace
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


def signed_translation(start, end, target):
    return sum((b - a) * (t - a) for a, b, t in zip(start[:2], end[:2], target[:2])) > 0


def reached_transition(part, start, end):
    """The measured pose crossed the final leg's exit, rather than a fixed radius."""
    points = [start, *(pose_of(p.pose) for p in part.path.poses)]
    target = points[-1]
    legs = [(a, b) for a, b in zip(points, points[1:]) if math.dist(a[:2], b[:2]) > 1e-6]
    if not legs:
        return False

    def projection(leg):
        a, b = leg
        dx, dy = b[0] - a[0], b[1] - a[1]
        fraction = ((end[0] - a[0]) * dx + (end[1] - a[1]) * dy) / (dx*dx + dy*dy)
        t = min(1., max(0., fraction))
        return fraction, math.dist(end[:2], (a[0] + t*dx, a[1] + t*dy))

    fraction, distance = projection(legs[-1])
    return (signed_translation(start, end, target) and fraction >= 1.
            and all(distance <= projection(leg)[1] for leg in legs[:-1]))


def anchor_translation(part, start, stamp):
    """Replace the shared, already completed transition waypoint only."""
    from rclpy.time import Time

    poses = list(part.path.poses)
    anchor = deepcopy(poses[0])
    anchor.header.stamp = Time(nanoseconds=stamp).to_msg()
    anchor.pose.position.x, anchor.pose.position.y = start[:2]
    q = anchor.pose.orientation
    q.x = q.y = 0.
    q.z, q.w = math.sin(start[2] / 2), math.cos(start[2] / 2)
    rest = poses[1:] if len(poses) > 1 else poses
    return replace(part, path=Path(header=part.path.header, poses=[anchor, *rest]))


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
    previous_row = None
    for index, original in enumerate(parts):
        part = original
        continuation = None
        reason = None
        rotating = part.direction == "ROTATION"
        if previous_row is not None and (observe_departure is not None or previous_row["direction"] == "ROTATION"):
            continuation = dict(direction=part.direction, from_pose=start, stamp_ns=stopped_stamp)
            previous_row["continuation"] = continuation
            if not rotating:
                projection = entry_projection(part, start)
                continuation["entry_x_in_base_m"] = projection
                if (projection if part.direction == "FORWARD" else -projection) <= 0:
                    reason = "MANEUVER_CONTINUATION_WRONG_DIRECTION"
                elif observe_departure is not None:
                    part = anchor_translation(part, start, stopped_stamp)
            if observe_departure is None:
                reason = "MANEUVER_OBSERVATION_UNAVAILABLE"
        if reason is None and observe_departure is not None:
            reason = observe_departure(part, start, stopped_stamp)
        if continuation is not None:
            continuation.update(departure_supported=reason is None, refusal=reason)
        if reason:
            return reason, records
        outcome, attempt = move(part, index, start, continuation)
        row = dict(attempt, index=index, direction=part.direction, outcome=outcome)
        records.append(row)
        if continuation is not None:
            continuation["action_outcome"] = outcome
        target = pose_of(part.path.poses[-1].pose)
        terminal = index == len(parts) - 1
        protected_stop = (not rotating and attempt.get("armed_epoch") is not None
                          and outcome in {"MANEUVER_TRANSITION_REACHED", "MANEUVER_CONTINUATION_WRONG_DIRECTION"})
        if outcome == "SPIN_ALREADY_RESOLVED":
            resolution = attempt["rotation_already_resolved"]
            end, stamp = resolution["pose"], resolution["stamp_ns"]
        else:
            if not protected_stop and outcome != ("SPIN_SUCCEEDED" if rotating else "FOLLOW_PATH_SUCCEEDED"):
                return outcome, records
            if not (attempt.get("follow_path_terminated") and attempt.get("priority_stop_verified")):
                return "MANEUVER_STOP_OR_ACTION_UNVERIFIED", records
            localized = observe()
            if localized is None:
                return "MANEUVER_LOCALIZATION_UNAVAILABLE", records
            end, stamp, *odom = localized
            if odom:
                row["stopped_odom_pose"] = odom[0]
        row.update(stopped_pose=end, stopped_stamp_ns=stamp, target=target)
        if rotating:
            if outcome == "SPIN_SUCCEEDED":
                if "rotation_encoder" not in attempt:
                    return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
                initial, ticks, requested = attempt["rotation_encoder"]
                valid, row["rotation_proof"] = rotation_measurement(initial, end, requested, ticks, geometry)
                if not valid:
                    return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
            completed = not terminal or terminal_rotation_met(end, terminal_goal or target, xy_tolerance, yaw_tolerance)
        else:
            progressed = signed_translation(start, end, target)
            if "translation_encoder_m" in attempt:
                progressed = progressed and (attempt["translation_encoder_m"] > 0 if part.direction == "FORWARD"
                                             else attempt["translation_encoder_m"] < 0)
            elif protected_stop:
                progressed = False
            if terminal:
                completed = progressed and terminal_rotation_met(end, terminal_goal or target, xy_tolerance, yaw_tolerance)
            elif observe_departure is None:
                completed = spatial_completion(start, end, target, xy_tolerance, yaw_tolerance)
            else:
                completed = progressed and (not protected_stop or reached_transition(part, start, end))
        if terminal:
            row["terminal_goal"] = terminal_goal or target
            row["terminal_orientation_met"] = completed
        row["completion_verified"] = completed
        row["visited_stop_verified"] = completed or (
            not rotating and terminal and outcome == "FOLLOW_PATH_SUCCEEDED" and progressed
            and terminal_rotation_met(end, target, xy_tolerance, yaw_tolerance))
        if not completed:
            return outcome if protected_stop else "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
        previous_row = row
        start = end
        stopped_stamp = stamp
    if protected_stop:
        return "MANEUVER_ROUTE_COMPLETED_AFTER_STOP", records
    return "FOLLOW_PATH_SUCCEEDED", records
