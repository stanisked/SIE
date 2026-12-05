"""Navigation binding for Step 80. Modeled geometry is strategic evidence only."""

import math

from sie.contracts.maneuver import DepartureContext, StampedPose
from .step75_6b.recorded_grid import Grid, planar_yaw


def transform(origin, pose):
    x, y, yaw = origin
    dx, dy, angle = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * dx - s * dy, y + s * dx + c * dy, math.remainder(yaw + angle, math.tau)


def relative(origin, pose):
    x, y, yaw = origin
    return transform((0., 0., -yaw), (pose[0] - x, pose[1] - y, pose[2]))


def cost_grid(raw):
    # Preserve native cost categories as evidence. Inflation remains visible.
    grid = Grid(dict(frame="map", header_stamp_ns=raw["stamp_ns"], width=raw["width"],
                     height=raw["height"], resolution_m=raw["resolution_m"],
                     origin=dict(position_m=raw["origin_m"], orientation_xyzw=raw["orientation_xyzw"]),
                     data=[-1 if c == 255 else min(100, c) for c in raw["data"]]))
    grid.require_axis_aligned_costmap()
    grid.data = raw["data"]
    return grid


def pose_of(message):
    p, q = message.position, message.orientation
    return p.x, p.y, planar_yaw((q.x, q.y, q.z, q.w))


def prefix(path, distance, radius):
    """Limit the modeled support region by swept-body distance, including rotations."""
    start, *tail = path
    result = [start]
    for point in tail:
        old = result[-1]
        delta = math.remainder(point[2] - old[2], math.tau)
        span = math.dist(old[:2], point[:2]) + radius * abs(delta)
        if span > distance:
            t = distance / span
            result.append(tuple(a + (b - a) * t for a, b in zip(old[:2], point[:2]))
                          + (old[2] + t * delta,))
            break
        result.append(point)
        distance -= span
        if distance <= 0:
            break
    return tuple(result)


def swept_region(grid, path, body):
    """Cover the full planar interpolation between sampled body poses."""
    touched = set()
    pitch = grid.resolution
    def cover(pose, drift):
        for hit in body.covered_cells(grid, pose, drift):
            touched.add(tuple(hit["cell"]))

    cover(path[0], 0.)
    for a, b in zip(path, path[1:]):
        yaw = math.remainder(b[2] - a[2], math.tau)
        length = math.dist(a[:2], b[:2]) + body.radius * abs(yaw)
        count = max(1, math.ceil(length / (pitch / 4)))
        for i in range(count):
            t = (i + .5) / count
            cover((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + yaw * t),
                  length / (2 * count))
    return touched


def departure_context(grid, anchor, path, body, continuity):
    """Sample swept support on a fixed odom raster independent of rolling origin."""
    pitch = grid.resolution
    lattice = type(grid).__new__(type(grid))
    lattice.resolution, lattice.origin = pitch, (0., 0.)
    lattice.cell = lambda *_: 0
    touched = swept_region(lattice, path, body)
    # Use occupancy classes; changing an inflation value is not a new
    # obstacle observation. Unknown and out-of-bounds remain distinct.
    def category(cell):
        cost = grid.cell(*grid.index(*lattice.center(*cell)))
        return 0 if cost == 0 else 1 if cost is not None and 0 < cost < 253 else cost

    end = relative(anchor.se2, path[-1])
    motion = tuple(round(v / pitch) for v in (*end[:2], end[2] * body.radius))
    return DepartureContext(anchor, motion, grid.stamp, pitch,
                            tuple((cell, category(cell)) for cell in sorted(touched)),
                            tuple(map(tuple, body.polygon)), continuity)


def probe(distance, turn, reverse=False):
    """Sample a differential-drive constant-curvature model."""
    length = -distance if reverse else distance
    count = max(1, math.ceil(abs(turn) / (math.pi / 12)))
    if not turn:
        return ((0., 0., 0.), (length, 0., 0.))
    radius = length / turn
    return tuple((radius * math.sin(turn * i / count),
                  radius * (1 - math.cos(turn * i / count)), turn * i / count)
                 for i in range(count + 1))


def departure_model(start, points, lookahead, radius):
    """Approximate NavFn/RPP's initial turn and departure from the XY path."""
    target = prefix([(x, y, start[2]) for x, y in points], lookahead, radius)[-1]
    angle = math.atan2(target[1] - start[1], target[0] - start[0])
    if math.dist(target[:2], start[:2]) == 0:
        return (start,)
    return start, (*start[:2], angle), (*target[:2], angle)


def swept_observation_blocked(grid, route, body):
    """Offer no spatial support from unknown space ahead of the current body."""
    under_robot = swept_region(grid, route[:1], body)
    for cell in swept_region(grid, route, body):
        occupancy = grid.cell(*cell)
        if occupancy != 0 and not (occupancy == -1 and cell in under_robot):
            return True
    return False
