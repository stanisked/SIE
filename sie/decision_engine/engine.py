"""Choose exploration goals from evaluated frontiers and navigation outcomes."""

import math


def exploration_goal(observation, progress, attempted):
    grid = observation.grid
    # The evaluator yields breadth-first order on the currently connected
    # region. A failed candidate leaves other frontiers eligible.
    for cell, boundary in progress.frontiers:
        if cell in attempted:
            continue
        x, y = grid.center(*cell)
        bx, by = grid.center(*boundary)
        return cell, (x, y, math.atan2(by - y, bx - x))
    return None
