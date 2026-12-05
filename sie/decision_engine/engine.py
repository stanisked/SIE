"""Choose exploration goals from evaluated frontiers and navigation outcomes."""

import math


def exploration_goal(observation, progress, attempted, *, travel_reference, lookahead, recent_approaches=()):
    grid = observation.grid
    rx, ry, heading = observation.pose
    reference = max(travel_reference, grid.resolution)
    view_scale = max(lookahead, grid.resolution)

    def options():
        for view in progress.viewpoints:
            x, y = grid.center(*view.cell)
            point = (x, y)
            if point in attempted or view.cell == progress.start_cell:
                continue
            distance = math.hypot(x - rx, y - ry)
            yaw = math.atan2(y - ry, x - rx)
            turn = abs(math.remainder(yaw - heading, 2 * math.pi))
            clearance = min(1., view.clearance * grid.resolution / view_scale)
            standoff = view.frontier_distance * grid.resolution / view_scale
            # Compare with failed endpoints and with the start of the
            # last successful leg on this map. Nearby alternatives stay
            # eligible but different approaches can win the next trial.
            repetition = max((max(0., 1. - math.dist(point, other) / view_scale)
                              for other in recent_approaches), default=0.)
            # Prefer useful translation, some separation from the frontier,
            # and forward continuity. Small or reversing routes stay eligible.
            score = (math.sqrt(view.information_cells) * clearance
                     * min(1., distance / reference)
                     / ((1 + distance / reference + turn)
                        * (1 + abs(standoff - 1.) + repetition)))
            yield score, (x, y, yaw), view

    selected = max(options(), key=lambda row: row[0], default=None)
    return None if selected is None else selected[1:]


def arrival_heading(points, distance):
    """Heading of the last approach, from the planner's actual route."""
    if len(points) < 2 or distance <= 0:
        return None
    end = points[-1]
    near = end
    for far in reversed(points[:-1]):
        segment = math.dist(near, far)
        if segment > distance:
            near = tuple(a + (b - a) * distance / segment for a, b in zip(near, far))
            break
        near = far
        distance -= segment
        if distance == 0:
            break
    if near == end:
        return None
    return math.atan2(end[1] - near[1], end[0] - near[0])


def recovery_goal(observation, progress, block, attempted, *, travel_reference, lookahead, retreat_cell=None, avoid_failed_goal=True):
    """Offer a different observed frontier approach for fresh native planning."""
    if progress is None:
        return None
    grid = observation.grid
    excluded = {grid.center(*grid.index(*point)) for point in attempted}
    if avoid_failed_goal:
        excluded.add(grid.center(*grid.index(*block.failed_goal_xy)))
    candidate = exploration_goal(observation, progress, excluded,
                            travel_reference=travel_reference, lookahead=lookahead,
                            recent_approaches=(block.failed_goal_xy,))

    if candidate is not None or retreat_cell is None:
        return candidate
    x, y = observation.grid.center(*retreat_cell)
    if (x, y) in excluded:
        return None
    rx, ry, _ = observation.pose
    return (x, y, math.atan2(y - ry, x - rx)), None


def approach_signature(points, lookahead, resolution):
    """Approximate departure geometry at the configured controller lookahead.

    This is a strategy key, not a reconstruction of RPP's collision arc.
    """
    if not points:
        return None
    remaining = lookahead
    end = points[0]
    for point in points[1:]:
        distance = math.dist(end, point)
        if distance >= remaining and distance:
            end = tuple(a + (b - a) * remaining / distance for a, b in zip(end, point))
            break
        remaining -= distance
        end = point
    return tuple(round((b - a) / resolution) for a, b in zip(points[0], end))


def departure_strategy(options):
    """Choose useful travel, charging turns and reversal separately."""
    return max(options, key=lambda row: row.usefulness / (1 + row.turn + int(row.reverse)),
               default=None)
