"""Evaluate mapped frontier availability from an observed robot pose."""

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class Viewpoint:
    cell: tuple
    frontier: tuple
    information_cells: int
    frontier_distance: int
    clearance: int


@dataclass(frozen=True)
class ExplorationProgress:
    frontiers: tuple
    reachable_free_cells: int
    unknown_cells: int
    reaches_map_boundary: bool
    start_cell: tuple
    start_occupancy: int | None
    viewpoints: tuple


def neighbors(cell):
    x, y = cell
    return ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1))


def spread(seeds, free):
    """Grid distance and nearest seed over observed free space."""
    distance = {cell: (0, cell) for cell in seeds}
    queue = deque(distance)
    while queue:
        cell = queue.popleft()
        steps, seed = distance[cell]
        for neighbor in neighbors(cell):
            if neighbor in free and neighbor not in distance:
                distance[neighbor] = steps + 1, seed
                queue.append(neighbor)
    return distance


def evaluate_exploration(observation):
    """Report topological frontiers. Nav2 decides route feasibility."""
    grid = observation.grid
    start = grid.index(*observation.pose[:2])
    occupancy = grid.cell(*start)
    free = {(i % grid.width, i // grid.width)
            for i, value in enumerate(grid.data) if value == 0}
    if occupancy == 0:
        free = spread([start], free)
    # A nonfree cell does not establish connectivity. Use observed-free
    # candidates for Nav2 without relabeling the start or inferring completion.
    frontiers = {}
    clearance_seeds = []
    reaches_map_boundary = False
    for cell in sorted(free):
        values = [(neighbor, grid.cell(*neighbor)) for neighbor in neighbors(cell)]
        unknown = tuple(neighbor for neighbor, value in values if value == -1)
        if unknown:
            frontiers[cell] = unknown
        if any(value != 0 for _, value in values):
            clearance_seeds.append(cell)
        reaches_map_boundary |= any(value is None for _, value in values)

    # Count distinct unknown neighbors shared by a contiguous frontier.
    # This is a relative information proxy, not a sensor visibility claim.
    gain = {}
    remaining = set(frontiers)
    for seed in frontiers:
        if seed not in remaining:
            continue
        queue = deque([seed])
        remaining.remove(seed)
        cluster = []
        unknown = set()
        while queue:
            x, y = cell = queue.popleft()
            cluster.append(cell)
            unknown.update(frontiers[cell])
            for yy in (y - 1, y, y + 1):
                for xx in (x - 1, x, x + 1):
                    if (xx, yy) in remaining:
                        remaining.remove((xx, yy))
                        queue.append((xx, yy))
        gain.update(dict.fromkeys(cluster, len(unknown)))

    standoff = spread(frontiers, free)
    clearance = spread(clearance_seeds, free)
    viewpoints = tuple(Viewpoint(cell, frontier, gain[frontier], steps, clearance[cell][0] + 1)
                       for cell, (steps, frontier) in standoff.items())
    return ExplorationProgress(tuple(frontiers), len(free) if occupancy == 0 else 0,
                               grid.data.count(-1), reaches_map_boundary, start, occupancy, viewpoints)


def evaluate_recovery(observation, block):
    """Reuse frontier evaluation after STOP. Nav2 still validates the route."""
    if observation is None or observation.pose_stamp_ns < block.minimum_pose_stamp_ns:
        return None
    progress = evaluate_exploration(observation)
    if progress.start_occupancy != 0:
        # Without a known-free start, this map does not prove connected free space.
        return None
    return progress


def recovery_retreat_cell(observation, block):
    """A previous position is a candidate only if connected and still observed free."""
    return observed_return_cell(observation, block.prior_start_xy)


def observed_return_cell(observation, previous_xy):
    if previous_xy is None:
        return None
    grid = observation.grid
    start = grid.index(*observation.pose[:2])
    retreat = grid.index(*previous_xy)
    if start == retreat or grid.cell(*start) != 0 or grid.cell(*retreat) != 0:
        return None
    free = {(i % grid.width, i // grid.width) for i, value in enumerate(grid.data) if value == 0}
    return retreat if retreat in spread([start], free) else None


def failed_departure(context, history):
    """Match overlapping same-epoch departure support, independent of global map revisions."""
    import math
    from sie.contracts.maneuver import Outcome

    if context is None:
        return False
    for fact in reversed(history):
        previous = fact.departure
        if previous is None or previous.support_key != context.support_key:
            continue
        a, b = previous.start.se2, context.start.se2
        radius = max(math.hypot(*vertex) for vertex in context.footprint)
        anchor_error = math.dist(a[:2], b[:2]) + radius * abs(math.remainder(a[2] - b[2], math.tau))
        if anchor_error > context.resolution_m / 2:
            continue
        return fact.outcome in {Outcome.CONTROLLER_REFUSED_BEFORE_MOTION,
                                Outcome.CONTROLLER_REFUSAL_PROGRESS_UNKNOWN,
                                Outcome.MOTION_BLOCKED_AFTER_TRACTION,
                                Outcome.INSUFFICIENT_PROGRESS, Outcome.ROUTE_UNSUPPORTED, Outcome.DEPARTURE_BLOCKED}
    return False


@dataclass(frozen=True)
class DepartureValue:
    kind: str
    goal: tuple
    support: object
    usefulness: float
    turn: float
    reverse: bool


def evaluate_departures(proposals, history):
    return tuple(option for option in proposals if not failed_departure(option.support, history))
