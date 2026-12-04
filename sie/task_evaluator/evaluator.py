"""Evaluate mapped frontier availability from an observed robot pose."""

from collections import deque
from dataclasses import dataclass


@dataclass(frozen=True)
class ExplorationProgress:
    frontiers: tuple
    reachable_free_cells: int
    unknown_cells: int
    reaches_map_boundary: bool


def neighbors(cell):
    x, y = cell
    return ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1))


def evaluate_exploration(observation):
    """Report topological frontiers. Nav2 decides route feasibility."""
    grid = observation.grid
    start = grid.index(*observation.pose[:2])
    if grid.cell(*start) != 0:
        return None
    queue = deque([start])
    visited = {start}
    frontiers = []
    reaches_map_boundary = False
    while queue:
        cell = queue.popleft()
        unknown = []
        for neighbor in neighbors(cell):
            value = grid.cell(*neighbor)
            if value is None:
                reaches_map_boundary = True
            elif value == -1:
                unknown.append(neighbor)
            elif value == 0 and neighbor not in visited:
                visited.add(neighbor)
                queue.append(neighbor)
        if unknown:
            frontiers.append((cell, unknown[0]))
    return ExplorationProgress(tuple(frontiers), len(visited), grid.data.count(-1), reaches_map_boundary)
