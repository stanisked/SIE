"""Verified Step 75.5c map and conservative planar swept-footprint checks."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import re

MANIFEST_SHA256 = "7a1b318d7dfe43b479e67400ae3afdda14ae614b271a327485770af5b36a974a"
SOURCE = "/home/elwis/.local/state/sie/evidence/step75_5a_w1gh2dc1"
GRID_NAME = "final_occupancy_grid.json"


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def verified_grid(directory):
    manifest = (directory / "SHA256SUMS.txt").read_bytes()
    if sha256(manifest) != MANIFEST_SHA256:
        raise ValueError("RECORDED_MAP_MANIFEST_SHA256_MISMATCH")
    digests = re.findall(rf"^([0-9a-f]{{64}}) [ *]{re.escape(GRID_NAME)}$", manifest.decode(), re.M)
    content = (directory / GRID_NAME).read_bytes()
    if len(digests) != 1 or sha256(content) != digests[0]:
        raise ValueError("RECORDED_MAP_FILE_SHA256_MISMATCH")
    return Grid(json.loads(content)), content, manifest


def planar_yaw(quat):
    if (len(quat) != 4 or not all(map(math.isfinite, quat))
            or not math.isclose(math.hypot(*quat), 1.0, abs_tol=1e-6)
            or abs(quat[0]) > 1e-7 or abs(quat[1]) > 1e-7):
        raise ValueError("NON_PLANAR_OR_INVALID_QUATERNION")
    return math.atan2(2 * quat[2] * quat[3], 1 - 2 * quat[2] ** 2)


class Grid:
    def __init__(self, source):
        self.source = source
        self.width = source["width"]
        self.height = source["height"]
        self.resolution = source["resolution_m"]
        self.data = source["data"]
        self.origin = source["origin"]["position_m"]
        self.orientation = source["origin"]["orientation_xyzw"]
        self.frame = source["frame"]
        self.stamp = source["header_stamp_ns"]
        if (self.frame != "map" or type(self.stamp) is not int or self.stamp <= 0
                or type(self.width) is not int or type(self.height) is not int
                or min(self.width, self.height) <= 0 or len(self.data) != self.width * self.height
                or not math.isfinite(self.resolution) or self.resolution <= 0
                or len(self.origin) != 3 or not all(map(math.isfinite, self.origin))
                or any(type(cell) is not int or not -1 <= cell <= 100 for cell in self.data)):
            raise ValueError("INVALID_RECORDED_OCCUPANCY_GRID")
        self.yaw = planar_yaw(self.orientation)

    def require_axis_aligned_costmap(self):
        # Jazzy Costmap2D stores only an XY origin. Never flatten a rotated map.
        if abs(self.yaw) > 1e-7 or abs(self.origin[2]) > 1e-7:
            raise ValueError("RECORDED_ORIGIN_UNSUPPORTED_BY_AXIS_ALIGNED_COSTMAP")

    def cell(self, x, y):
        if 0 <= x < self.width and 0 <= y < self.height:
            return self.data[y * self.width + x]
        return None

    def center(self, x, y):
        return (self.origin[0] + (x + 0.5) * self.resolution,
                self.origin[1] + (y + 0.5) * self.resolution)

    def index(self, x, y):
        return (math.floor((x - self.origin[0]) / self.resolution),
                math.floor((y - self.origin[1]) / self.resolution))

    def expected_costs(self):
        return [255 if value == -1 else int(value / 100.0 * 254) for value in self.data]


class Footprint:
    """Axis-aligned physical rectangle in base_link; rotated in the map."""
    def __init__(self, polygon):
        self.polygon = polygon
        self.xmin, self.xmax = min(x for x, _ in polygon), max(x for x, _ in polygon)
        self.ymin, self.ymax = min(y for _, y in polygon), max(y for _, y in polygon)
        if (len(polygon) != 4 or set(map(tuple, polygon)) !=
                set(itertools.product((self.xmin, self.xmax), (self.ymin, self.ymax)))
                or not self.xmin < 0 < self.xmax or not self.ymin < 0 < self.ymax):
            raise ValueError("EXPECTED_AXLE_CENTRED_RECTANGLE")
        self.radius = max(math.hypot(x, y) for x, y in polygon)

    def blocked(self, grid, pose, drift=0.0):
        return next(self.covered_cells(grid, pose, drift, only_nonfree=True), None)

    def covered_cells(self, grid, pose, drift=0.0, *, only_nonfree=False):
        x, y, yaw = pose
        if not all(map(math.isfinite, pose)):
            raise ValueError("NONFINITE_PATH_POSE")
        c, s = math.cos(yaw), math.sin(yaw)
        half_x = (self.xmax - self.xmin) / 2 + drift
        half_y = (self.ymax - self.ymin) / 2 + drift
        cx = x + c * (self.xmax + self.xmin) / 2 - s * (self.ymax + self.ymin) / 2
        cy = y + s * (self.xmax + self.xmin) / 2 + c * (self.ymax + self.ymin) / 2
        rx = abs(c) * half_x + abs(s) * half_y
        ry = abs(s) * half_x + abs(c) * half_y
        epsilon = 1e-10
        lo = grid.index(cx - rx - epsilon, cy - ry - epsilon)
        hi = grid.index(cx + rx + epsilon, cy + ry + epsilon)
        cell_half = grid.resolution / 2
        projected_cell = (abs(c) + abs(s)) * cell_half
        for iy in range(lo[1], hi[1] + 1):
            for ix in range(lo[0], hi[0] + 1):
                value = grid.cell(ix, iy)
                if only_nonfree and value == 0:
                    continue
                gx, gy = grid.center(ix, iy)
                dx, dy = gx - cx, gy - cy
                # Separating axes of the two rectangles. Contact is blocked.
                if (abs(dx) <= rx + cell_half + epsilon and abs(dy) <= ry + cell_half + epsilon
                        and abs(c * dx + s * dy) <= half_x + projected_cell + epsilon
                        and abs(-s * dx + c * dy) <= half_y + projected_cell + epsilon):
                    yield {"cell": [ix, iy], "occupancy": value}

    def sweep(self, grid, poses, *, allow_initial_unknown=False):
        if not poses:
            raise ValueError("EMPTY_PATH")
        initial = None
        if allow_initial_unknown:
            initial = {tuple(hit["cell"]) for hit in self.covered_cells(grid, poses[0], only_nonfree=True)
                       if hit["occupancy"] == -1}

        def blocked(pose, drift=0.0, *, update=True):
            if initial is None:
                return self.blocked(grid, pose, drift)
            covered_unknown = set()
            for hit in self.covered_cells(grid, pose, drift, only_nonfree=True):
                cell = tuple(hit["cell"])
                if hit["occupancy"] != -1 or cell not in initial:
                    return hit
                covered_unknown.add(cell)
            if update:
                initial.intersection_update(covered_unknown)
            return None

        first = blocked(poses[0])
        if first:
            return {"interval": 0, **first}
        for i, (a, b) in enumerate(zip(poses, poses[1:])):
            hit = blocked(b, update=False)
            if hit:
                return {"path_pose": i + 1, **hit}
            dx, dy = b[0] - a[0], b[1] - a[1]
            yaw_delta = math.remainder(b[2] - a[2], math.tau)
            # A half-turn has two equally short interpolations.
            deltas = (yaw_delta, -yaw_delta) if math.isclose(abs(yaw_delta), math.pi, abs_tol=1e-10) else (yaw_delta,)
            remaining = None if initial is None else initial.copy()
            retained = None if remaining is None else remaining.copy()
            for delta in deltas:
                if remaining is not None:
                    initial.update(remaining)
                length_bound = math.hypot(dx, dy) + self.radius * abs(delta)
                steps = max(1, math.ceil(length_bound / (grid.resolution / 4)))
                # The drift bound covers the whole interval, including between samples.
                drift = length_bound / (2 * steps)
                for step in range(steps):
                    t = (step + 0.5) / steps
                    hit = blocked((a[0] + t * dx, a[1] + t * dy, a[2] + t * delta), drift)
                    if hit:
                        return {"interval": i, "subinterval": step, **hit}
                if retained is not None:
                    retained.intersection_update(initial)
            if retained is not None:
                initial.intersection_update(retained)
                hit = blocked(b)
                if hit:
                    return {"path_pose": i + 1, **hit}
        if initial:
            return {"path_pose": len(poses) - 1, "cell": list(min(initial)), "occupancy": -1}
        return None


def candidates(grid, footprint, limit=12):
    """Find straight, known-free candidate corridors before asking NavFn."""
    corridors = []
    for vertical in (False, True):
        outer, inner = (grid.width, grid.height) if vertical else (grid.height, grid.width)
        def center(line, offset):
            cell = (line, offset) if vertical else (offset, line)
            return (*grid.center(*cell), 0.0)

        for line in range(outer):
            begin = None
            for offset in range(inner + 1):
                cell = (line, offset) if vertical else (offset, line)
                if (offset < inner and grid.cell(*cell) == 0
                        and footprint.blocked(grid, center(line, offset)) is None):
                    if begin is None:
                        begin = offset
                elif begin is not None:
                    if offset - begin >= 3:
                        corridors.append((offset - begin, center(line, begin), center(line, offset - 1)))
                    begin = None
    result = []
    for _, start, goal in sorted(corridors, reverse=True):
        if footprint.sweep(grid, [start, goal]) is None:
            result.append((start, goal))
            if len(result) == limit:
                break
    return result


def negative_goals(grid, start):
    result = {}
    for name, test in (("occupied", lambda value: value == 100), ("unknown", lambda value: value == -1)):
        cells = ((i % grid.width, i // grid.width) for i, value in enumerate(grid.data) if test(value))
        closest = min(cells, key=lambda cell: math.dist(grid.center(*cell), start[:2]), default=None)
        if closest is not None:
            result[name] = (*grid.center(*closest), 0.0)
    result["out_of_bounds"] = (grid.origin[0] - grid.resolution / 2, start[1], 0.0)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--geometry", type=Path)
    args = parser.parse_args()
    grid, raw, _ = verified_grid(args.directory)
    result = {"source": SOURCE, "sha256": sha256(raw), "shape": [grid.width, grid.height],
              "resolution_m": grid.resolution, "origin": grid.origin, "orientation_xyzw": grid.orientation}
    if args.geometry:
        grid.require_axis_aligned_costmap()
        polygon = json.loads(args.geometry.read_text())["physical_footprint"]["vertices_xy_m"]
        result["candidate_pairs"] = candidates(grid, Footprint(polygon))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
