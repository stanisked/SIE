"""Execute mandatory SE(2) transitions through the existing FollowPath owner."""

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


def segments(path, start):
    """Split only at direction changes, preserving the original cusp pose in both portions."""
    if not path.poses:
        raise UnsupportedRoute("EMPTY_ROUTE")
    pts = [pose_of(p.pose) for p in path.poses]
    # Include the actual start only to inspect the first path pose. Never
    # insert it into the original path submitted to FollowPath.
    for a, b in zip([start, *pts], pts):
        xy = math.dist(a[:2], b[:2])
        yaw = abs(math.remainder(b[2] - a[2], math.tau))
        if xy <= 1e-6 and yaw > 1e-6:
            raise UnsupportedRoute("ROTATION_PRIMITIVE_UNSUPPORTED")
    result = []
    first = 0
    direction = None
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        if math.dist(a[:2], b[:2]) <= 1e-6:
            continue
        next_direction, = path_intent((a, b))
        if direction is not None and direction != next_direction:
            result.append(Segment(direction, Path(header=path.header, poses=path.poses[first:i+1])))
            first = i
        direction = next_direction
    if direction is None:
        # A single start-to-end translational pose has no internal cusp.
        if math.dist(start[:2], pts[-1][:2]) <= 1e-6:
            raise UnsupportedRoute("NO_TRANSLATIONAL_MANEUVER")
        direction, = path_intent((start, pts[-1]))
    result.append(Segment(direction, Path(header=path.header, poses=path.poses[first:])))
    return result


def spatial_completion(start, end, target, xy_tolerance, yaw_tolerance):
    displacement = tuple(b - a for a, b in zip(start[:2], end[:2]))
    intended = tuple(b - a for a, b in zip(start[:2], target[:2]))
    return (math.dist(end[:2], target[:2]) <= xy_tolerance
            and abs(math.remainder(end[2] - target[2], math.tau)) <= yaw_tolerance
            and sum(a * b for a, b in zip(displacement, intended)) > 0)


def departure_hits(body, global_grid, local, start_map, start_odom, points, lookahead):
    """Check the original departure at current localization in both grids."""
    path = prefix([start_map, *points], lookahead, body.radius)
    odom = [transform(start_odom, relative(start_map, p)) for p in path]
    return {"global": body.sweep(global_grid, path), "local": body.sweep(local, odom)}


def run_segments(parts, start, move, observe, *, xy_tolerance, yaw_tolerance, observe_departure=None):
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
        if outcome != "FOLLOW_PATH_SUCCEEDED":
            return outcome, records
        if not (attempt.get("follow_path_terminated") and attempt.get("priority_stop_verified")):
            return "MANEUVER_STOP_OR_ACTION_UNVERIFIED", records
        localized = observe()
        if localized is None:
            return "MANEUVER_LOCALIZATION_UNAVAILABLE", records
        end, stamp = localized
        target = pose_of(part.path.poses[-1].pose)
        row.update(stopped_pose=end, stopped_stamp_ns=stamp, target=target)
        if not spatial_completion(start, end, target, xy_tolerance, yaw_tolerance):
            return "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED", records
        start = end
        stopped_stamp = stamp
    return "FOLLOW_PATH_SUCCEEDED", records
