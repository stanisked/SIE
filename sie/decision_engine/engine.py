"""Choose exploration goals from evaluated frontiers and navigation outcomes."""

import math


def exploration_goal(observation, progress, attempted, *, travel_reference, lookahead):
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
            # Prefer useful translation, some separation from the frontier,
            # and forward continuity. Small or reversing routes stay eligible.
            score = (math.sqrt(view.information_cells) * clearance
                     * min(1., distance / reference)
                     / ((1 + distance / reference + turn)
                        * (1 + abs(standoff - 1.))))
            yield score, (x, y, yaw), view

    selected = max(options(), key=lambda row: row[0], default=None)
    return None if selected is None else selected[1:]
