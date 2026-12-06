"""Evaluate autonomous departures from a versioned, immutable observation."""

from dataclasses import dataclass, replace
import math
from multiprocessing import get_context
from time import monotonic_ns

from sie.contracts.maneuver import Outcome, StampedPose
from sie.decision_engine.engine import departure_strategy, exploration_goal, recovery_goal
from sie.task_evaluator.evaluator import DepartureValue, evaluate_departures, evaluate_exploration, evaluate_recovery, observed_return_cell, recovery_retreat_cell
from sie.world_state.updater import SpatialObservation
from .step75_6b.recorded_grid import Footprint, Grid
from .step80_experience import departure_context, prefix, probe, relative, spatial_departure, swept_region, transform


@dataclass(frozen=True)
class FrozenGrid:
    width: int
    height: int
    resolution: float
    origin: tuple
    orientation: tuple
    data: tuple
    stamp: int

    cell = Grid.cell
    center = Grid.center
    index = Grid.index

    @classmethod
    def from_grid(cls, grid):
        return cls(grid.width, grid.height, grid.resolution, tuple(grid.origin), tuple(grid.orientation),
                   tuple(grid.data), grid.stamp)


@dataclass(frozen=True)
class StrategyInput:
    generation: int
    revision: bytes
    grid: FrozenGrid
    local: FrozenGrid
    start: StampedPose
    anchor: StampedPose
    continuity: str
    authority: tuple
    history: tuple
    deferred: frozenset
    route_deferrals: frozenset
    refused_goals: frozenset
    blocked_goals: frozenset
    recovery: bool
    scan_stamp: int | None
    initial_unknown: bool
    polygon: tuple
    capability: str
    strategies: frozenset | None
    pose_margin: float
    lookahead: float
    travel_reference: float

    def relevant_state(self):
        # Publication and pose stamps identify the evidence; identical
        # content at a new stamp does not revive an exhausted decision.
        return (self.revision, replace(self.local, stamp=0), self.start.se2, self.anchor.se2,
                self.continuity, self.authority, len(self.history), self.deferred, self.route_deferrals,
                self.refused_goals, self.blocked_goals, self.recovery,
                self.scan_stamp is not None, self.initial_unknown)


@dataclass(frozen=True)
class StrategyResult:
    generation: int
    selected: DepartureValue | None
    proxy: tuple
    viewpoint: object
    duration_ns: int


def deferred(snapshot, goal, support):
    return ((goal, support.support_key) in snapshot.route_deferrals
            or (goal, support.support_key, snapshot.revision) in snapshot.deferred)


def departure_support(snapshot, body, proxy, *, route=None):
    if route is None:
        route = [transform(snapshot.start.se2, point) for point in proxy]
    odom_route = [transform(snapshot.anchor.se2, relative(snapshot.start.se2, point)) for point in route]
    verdict = spatial_departure(
        body, snapshot.grid, snapshot.local, route, odom_route, margin=snapshot.pose_margin,
        initial_unknown=snapshot.initial_unknown if snapshot.scan_stamp is not None else None)
    if verdict["global"] is not None or verdict["local"] is not None:
        return None
    support = departure_context(snapshot.local, snapshot.anchor, odom_route, body, snapshot.continuity)
    if snapshot.capability == "lattice":
        grid = snapshot.grid
        cells = tuple(sorted((tuple(round(value, 6) for value in grid.center(*cell)), grid.cell(*cell))
                             for cell in swept_region(grid, route, body)))
        support = replace(support, global_support=cells)
    return support


def visited_anchors(history, continuity):
    """Retain independently certified intermediate stops on unfinished routes."""
    seen = set()
    for fact in history:
        if fact.continuity != continuity:
            continue
        intermediate = {entry[1] for entry in fact.evidence
                        if isinstance(entry, tuple) and len(entry) == 3 and entry[0] == "verified_maneuver_stop"}
        for stopped in fact.stopped:
            if (stopped.frame == "odom" and stopped.se2 not in seen
                    and (fact.outcome == Outcome.SUCCEEDED or stopped.stamp_ns in intermediate)):
                seen.add(stopped.se2)
                yield stopped


def return_proxies(anchor, visited, lookahead, body_radius):
    target = relative(anchor, visited)
    bearing = math.atan2(target[1], target[0])
    for reverse in (False, True):
        travel_yaw = math.remainder(bearing + (math.pi if reverse else 0.), math.tau)
        yield prefix(((0., 0., 0.), (0., 0., travel_yaw), (*target[:2], travel_yaw), target),
                     lookahead, body_radius), reverse


def compute_strategy(snapshot, progress=None):
    began = monotonic_ns()
    body = Footprint(snapshot.polygon)
    start, anchor = snapshot.start, snapshot.anchor
    observation = SpatialObservation(snapshot.grid, start.se2, start.stamp_ns)
    progress = evaluate_exploration(observation) if progress is None else progress
    continuity, local = snapshot.continuity, snapshot.local
    proposals, proxies = [], {}
    refused_goals = snapshot.refused_goals
    available = {view.cell: view for view in progress.viewpoints}
    visited = tuple(visited_anchors(snapshot.history, continuity))

    def option(kind, pose, proxy, usefulness, reverse=False):
        if snapshot.strategies is not None and kind not in snapshot.strategies:
            return
        if pose in refused_goals or pose[:2] in snapshot.blocked_goals:
            return
        support = departure_support(snapshot, body, proxy)
        if support is None or deferred(snapshot, pose, support):
            return
        yaw = proxy[-1][2]
        arrival = transform(anchor.se2, relative(start.se2, pose))
        revisits = any(math.dist(arrival[:2], p.se2[:2]) < local.resolution for p in visited)
        # Return is deliberately a revisit. Frontier/departure scoring
        # discounts repeated observations at a previously reached position.
        if revisits and kind != "RETURN":
            usefulness /= 2
        proposals.append(DepartureValue(kind, pose, support, usefulness, abs(yaw), reverse))
        proxies[pose, kind, reverse] = proxy

    # Expensive swept models operate on distinct grid-scale departure
    # directions. Remote viewpoints behind the same exit compete by
    # expected usefulness before the occupied support is sampled.
    exits = {}
    for view in progress.viewpoints:
        if view.cell == progress.start_cell:
            continue
        x, y = observation.grid.center(*view.cell)
        dx, dy = x - start.se2[0], y - start.se2[1]
        yaw = math.atan2(dy, dx)
        d = math.hypot(dx, dy)
        end = min(snapshot.lookahead, d)
        angle = math.remainder(yaw - start.se2[2], math.tau)
        key = tuple(round(v / observation.grid.resolution) for v in
                    (end * math.cos(angle), end * math.sin(angle)))
        value = (math.sqrt(view.information_cells) * view.clearance /
                 ((1 + view.frontier_distance) * (1 + d / snapshot.travel_reference)))
        if d < observation.grid.resolution:
            continue
        goal = (x, y, yaw)
        if goal not in refused_goals and (key not in exits or value > exits[key][0]):
            exits[key] = value, goal, angle, end
    for value, goal, angle, length in exits.values():
        proxy = ((0., 0., 0.), (0., 0., angle),
                 (length * math.cos(angle), length * math.sin(angle), angle))
        option("FRONTIER_DEPARTURE", goal, proxy, value)

    for kind, angle, reverse in (("FORWARD", 0., False), ("ARC_LEFT", math.pi / 4, False),
                                  ("ARC_RIGHT", -math.pi / 4, False), ("REVERSE", 0., True),
                                  ("ROTATE_LEFT_AND_DEPART", math.pi / 2, False),
                                  ("ROTATE_RIGHT_AND_DEPART", -math.pi / 2, False)):
        # XY planning cannot promise reverse or rotation primitives.
        if snapshot.capability == "navfn" and reverse:
            continue
        if kind.startswith("ROTATE"):
            proxy = ((0., 0., 0.), (0., 0., angle),
                     (snapshot.lookahead * math.cos(angle), snapshot.lookahead * math.sin(angle), angle))
        else:
            proxy = probe(snapshot.lookahead, angle, reverse)
        goal = transform(start.se2, proxy[-1])
        view = available.get(observation.grid.index(*goal[:2]))
        if view is not None:
            option(kind, goal, proxy, math.sqrt(view.information_cells) / (1 + view.frontier_distance),
                   reverse)

    for stopped in visited:
        offset = relative(anchor.se2, stopped.se2)
        length = math.hypot(*offset[:2])
        goal = transform(start.se2, offset)
        if observed_return_cell(observation, goal[:2]) is not None:
            for route, reverse in return_proxies(anchor.se2, stopped.se2, snapshot.lookahead, body.radius):
                if not reverse or snapshot.capability == "lattice":
                    option("RETURN", goal, route, min(1., length / snapshot.lookahead), reverse)

    selected = departure_strategy(evaluate_departures(proposals, snapshot.history))
    proxy = proxies[selected.goal, selected.kind, selected.reverse] if selected else ()
    view = available.get(snapshot.grid.index(*selected.goal[:2])) if selected else None
    return StrategyResult(snapshot.generation, selected, proxy, view, monotonic_ns() - began)


def goal_support(grid, goal, radius):
    """Sample the goal neighborhood at map resolution, including its body envelope."""
    x, y = goal[:2]
    low = grid.index(x - radius, y - radius)
    high = grid.index(x + radius, y + radius)
    return tuple((tuple(round(value, 6) for value in grid.center(i, j)), grid.cell(i, j))
                 for j in range(low[1], high[1] + 1) for i in range(low[0], high[0] + 1))


@dataclass(frozen=True)
class FrontierInput:
    observation: SpatialObservation
    revision: bytes
    continuity: str
    authority: tuple
    history: tuple
    attempted: frozenset
    block: object
    radius: float
    travel_reference: float
    lookahead: float

    def key(self):
        grid, pose = self.observation.grid, self.observation.pose
        return (self.revision, grid.index(*pose[:2]), self.continuity, self.authority,
                len(self.history), self.attempted, self.block)


def choose_frontier(work):
    """Rank observed viewpoints. Native planning is the first route feasibility check."""
    observation = work.observation
    grid, pose = observation.grid, observation.pose
    excluded = set(work.attempted)
    for fact in work.history:
        if fact.continuity != work.continuity or fact.outcome != Outcome.PLAN_REFUSED:
            continue
        if fact.start is None or grid.index(*fact.start.se2[:2]) != grid.index(*pose[:2]):
            continue
        support = next((entry[1] for entry in fact.evidence
                        if isinstance(entry, tuple) and len(entry) == 2 and entry[0] == "goal_support"), None)
        if support is not None and support == goal_support(grid, fact.goal, work.radius):
            excluded.add(grid.center(*grid.index(*fact.goal[:2])))

    progress = evaluate_exploration(observation)
    settings = dict(travel_reference=work.travel_reference, lookahead=work.lookahead)
    if work.block is not None:
        retreat = recovery_retreat_cell(observation, work.block)
        candidate = recovery_goal(observation, evaluate_recovery(observation, work.block), work.block,
                                  excluded, retreat_cell=retreat, **settings)
    else:
        candidate = exploration_goal(observation, progress, excluded, **settings)
    return progress, candidate


def _strategy_loop(requests, replies, evaluate):
    while True:
        work = requests.get()
        try:
            replies.send((evaluate(work), None))
        except Exception as exc:
            replies.send((None, f"{type(exc).__name__}:{exc}"))


class StrategyProcess:
    """One analysis-only process. No ROS node, motion handle or device lease crosses IPC."""

    def __init__(self, evaluate=compute_strategy):
        ctx = get_context("spawn")
        self.requests = ctx.Queue(maxsize=1)
        self.replies, writer = ctx.Pipe(duplex=False)
        self.process = ctx.Process(target=_strategy_loop, args=(self.requests, writer, evaluate),
                                   name="sie-spatial-strategy", daemon=True)
        self.process.start()
        writer.close()

    def submit(self, snapshot):
        self.requests.put_nowait(snapshot)

    def poll(self):
        if not self.process.is_alive():
            raise RuntimeError("SPATIAL_STRATEGY_PROCESS_EXITED")
        if not self.replies.poll():
            return None
        result, error = self.replies.recv()
        if error is not None:
            raise RuntimeError(f"SPATIAL_STRATEGY_FAILED:{error}")
        return result

    def close(self):
        if self.process.is_alive():
            self.process.terminate()
        self.requests.cancel_join_thread()
        self.requests.close()
        self.replies.close()
        self.process.join()
        self.process.close()
