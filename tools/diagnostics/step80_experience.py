"""Navigation binding for Step 80. Modeled geometry is strategic evidence only."""

import math

from sie.contracts.maneuver import DepartureContext, StampedPose
from .step75_6b.recorded_grid import Footprint, Grid, planar_yaw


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


def sampled_departure_cost(grid, cell, resolution):
    """Classify a cell on the stable odom raster without changing the map."""
    x, y = ((index + .5) * resolution for index in cell)
    cost = grid.cell(*grid.index(x, y))
    return 1 if cost is not None and 0 < cost < 253 else cost


def departure_context(grid, anchor, path, body, continuity):
    """Sample swept support on a fixed odom raster independent of rolling origin."""
    pitch = grid.resolution
    lattice = Grid.__new__(Grid)
    lattice.resolution, lattice.origin = pitch, (0., 0.)
    lattice.cell = lambda *_: 0
    touched = swept_region(lattice, path, body)
    end = relative(anchor.se2, path[-1])
    motion = tuple(round(v / pitch) for v in (*end[:2], end[2] * body.radius))
    return DepartureContext(anchor, motion, grid.stamp, pitch,
                            tuple((cell, sampled_departure_cost(grid, cell, pitch)) for cell in sorted(touched)),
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


def encoder_pose_margin(geometry, body):
    """Bound one tick per wheel at a stationary sample, projected to the footprint."""
    travel = sum(geometry.wheel_displacements(1, 1))
    return travel / 2 + body.radius * travel / geometry.track_width_m


def _loss_only(grid, cell, body, mid, translation, yaw, margin):
    """Certify that no separating axis can regain overlap on this sweep interval."""
    x, y, angle = mid
    dx, dy = translation
    speed = math.hypot(dx, dy)
    c, s = math.cos(angle), math.sin(angle)
    gx, gy = grid.center(*cell)
    half = grid.resolution / 2
    # A pose envelope can perturb each support by at most margin. Include
    # its angular contribution in the derivative bounds as well.
    angle_bound = margin / body.radius

    def side(vertices, second, rate_error, position_error):
        signed_support = [(value, derivative + second / 2 + rate_error,
                           (abs(derivative) + second / 2 + rate_error) / 2 + position_error)
                          for value, derivative in vertices]
        # An axis is safe if a vertex cannot lose overlap, or if every
        # vertex that could cross the axis is moving away from overlap.
        return (any(value >= change for value, _, change in signed_support)
                or all(value + change < 0 or rate <= 0 for value, rate, change in signed_support))

    corners = [(c * u - s * v, s * u + c * v) for u, v in body.polygon]
    local_speed = (c * dx + s * dy, -s * dx + c * dy)
    local_corners = [(c * (gx + u - x) + s * (gy + v - y), -s * (gx + u - x) + c * (gy + v - y))
                     for u in (-half, half) for v in (-half, half)]
    world_rate_error = speed * angle_bound + abs(yaw) * margin
    cell_radius = max(math.hypot(*p) for p in local_corners) + speed / 2
    local_rate_error = world_rate_error + abs(yaw) * cell_radius * angle_bound
    local_position_error = margin + max(0., cell_radius - body.radius) * angle_bound
    for axis, offset, delta, low, high in (
        (0, x - gx, dx, body.xmin, body.xmax), (1, y - gy, dy, body.ymin, body.ymax)
    ):
        for sign, extent in ((1, -low), (-1, high)):
            world = [(half + sign * (offset + p[axis]),
                      sign * (delta + yaw * (-p[1] if axis == 0 else p[0]))) for p in corners]
            local = [(extent + sign * p[axis],
                      sign * (-local_speed[axis] + yaw * (p[1] if axis == 0 else -p[0])))
                     for p in local_corners]
            if (not side(world, yaw**2 * body.radius, world_rate_error, margin)
                    or not side(local, 2 * abs(yaw) * speed + yaw**2 * cell_radius, local_rate_error, local_position_error)):
                return False
    return True


def spatial_departure(body, global_grid, local, route_map, route_odom, *, margin=0., initial_unknown=None, initial_origin=None,
                      carried_motion=0., initial_boundary=(), boundary_vacated=()):
    """Check current local evidence and a single continuous exit from global UNKNOWN.

    None grants no exception. An explicit set carries an already verified
    stopped footprint across an active rotation. Occupancy stays immutable.
    """
    if local is None or global_grid is None:
        return {"local": None, "global": {"reason": "OBSERVATION_UNAVAILABLE"}, "remaining": set()}
    if not math.isfinite(margin) or not 0 <= margin < min(body.xmax-body.xmin, body.ymax-body.ymin) / 2:
        raise ValueError("INVALID_SPATIAL_POSE_MARGIN")
    if not math.isfinite(carried_motion) or carried_motion < 0 or carried_motion and initial_unknown is True:
        raise ValueError("INVALID_SPATIAL_MOTION_MARGIN")
    erosion = margin
    margin += carried_motion
    local_body = (Footprint([(x + math.copysign(margin, x), y + math.copysign(margin, y))
                             for x, y in body.polygon]) if margin else body)
    local_hit = local_body.sweep(local, route_odom)
    if local_hit is not None:
        value = local_hit["occupancy"]
        if value == 255:
            # See Footprint.sweep: a subinterval can also have interval=0.
            reason = "NEW_UNKNOWN" if "subinterval" in local_hit or "path_pose" in local_hit else "INITIAL_FOOTPRINT_SUPPORT"
        else:
            reason = "OUT_OF_BOUNDS" if value is None else "NONFREE_LOCAL_COST"
        return {"local": {**local_hit, "reason": reason}, "global": None, "remaining": set()}

    def cells(pose, padding):
        if padding <= -min(body.xmax - body.xmin, body.ymax - body.ymin) / 2:
            return {}
        return {tuple(row["cell"]): row["occupancy"] for row in body.covered_cells(global_grid, pose, padding)}

    start = route_map[0]
    initial_cells = cells(start, margin)
    if initial_unknown is True:
        interior = {cell for cell, value in cells(start, -erosion).items() if value == -1}
        # Only nominal body contacts can qualify. The independent local
        # sweep above has established clearance over the padded envelope.
        eligible = {cell for cell, value in cells(start, -1e-9).items() if value == -1}
        boundary = eligible - interior
    else:
        eligible = initial_cells.keys() & (initial_unknown or set())
        boundary = set(initial_boundary)
    origin = frozenset(eligible if initial_origin is None else initial_origin)

    def refusal(covered, active, interval, *, unverified=()):
        for cell, value in covered.items():
            if value == 0 or value == -1 and cell in active and cell not in unverified:
                continue
            reason = ("OUT_OF_BOUNDS" if value is None else "OCCUPIED" if value != -1
                      else "EXIT_CONTINUITY_UNVERIFIED" if cell in unverified
                      else "VACATED_UNKNOWN_REENTRY" if cell in origin
                      else "INITIAL_FOOTPRINT_SUPPORT" if interval == 0
                      else "NEW_UNKNOWN")
            return dict(cell=list(cell), occupancy=value, interval=interval, reason=reason)
        return None

    vacated = set(boundary_vacated)
    hit = refusal(initial_cells, eligible, 0)
    for index, (a, b) in enumerate(zip(route_map, route_map[1:]), 1):
        if hit:
            break
        yaw = math.remainder(b[2] - a[2], math.tau)
        dx, dy = b[0] - a[0], b[1] - a[1]
        span = math.hypot(dx, dy) + body.radius * abs(yaw)
        count = max(1, math.ceil(span / (global_grid.resolution / 4)))
        deltas = (yaw, -yaw) if math.isclose(abs(yaw), math.pi, abs_tol=1e-10) else (yaw,)
        remaining, exited = [], []
        for delta in deltas:
            active, left = eligible.copy(), vacated.copy()
            for step in range(count):
                t = (step + .5) / count
                mid = (a[0] + t * dx, a[1] + t * dy, a[2] + t * delta)
                drift = span / (2 * count)
                covered = cells(mid, drift + margin)
                active.intersection_update(covered)
                certain = cells(mid, -drift-margin)
                nominal_certain = {}
                if active & boundary:
                    nominal = cells(mid, drift + carried_motion)
                    left.update((active & boundary) - nominal.keys())
                    reentry = {cell for cell in left & active & nominal.keys() if nominal[cell] == -1}
                    if reentry:
                        cell = min(reentry)
                        hit = dict(cell=list(cell), occupancy=-1, interval=index, reason="VACATED_UNKNOWN_REENTRY")
                        break
                    nominal_certain = cells(mid, -drift - carried_motion)
                uncertain = {
                    cell for cell in active - certain.keys()
                    if not (cell in boundary and cell in nominal_certain)
                    and not _loss_only(global_grid, cell, body, mid, (dx/count, dy/count), delta/count,
                                       carried_motion if cell in boundary else margin)
                }
                hit = refusal(covered, active, index, unverified=uncertain)
                if hit:
                    break
            if hit:
                break
            # At the boundary retain possible contacts only. They are never
            # granted again after a following interval proves separation.
            remaining.append(active & cells(b, margin).keys())
            left.update((active & boundary) - cells(b, carried_motion).keys())
            exited.append(left)
        if not hit:
            eligible = set.intersection(*remaining)
            vacated = set.union(*exited)
    return {"global": hit, "local": None, "remaining": eligible, "initial_unknown": sorted(origin),
            "initial_boundary": sorted(boundary), "boundary_vacated": sorted(vacated)}
