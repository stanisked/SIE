"""Offline planning evidence and swept geometry regressions without ROS or hardware."""
import json
import math
from xml.etree import ElementTree

import pytest

from tools.diagnostics.step75_6b import recorded_grid as approach
from tools.diagnostics.step75_6b.review_plot import render

POLYGON = [[0.034, 0.160], [-0.2645, 0.160], [-0.2645, -0.160], [0.034, -0.160]]


def grid_data(n=60, resolution=0.02):
    return {
        "width": n, "height": n, "resolution_m": resolution, "frame": "map", "header_stamp_ns": 1234,
        "origin": {"position_m": [-(n * resolution / 2), -(n * resolution / 2), 0.0],
                   "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]},
        "data": [0] * (n * n),
    }


def mark(grid, x, y, value):
    ix, iy = grid.index(x, y)
    grid.data[iy * grid.width + ix] = value


def test_verified_map_checks_both_manifest_and_source_bytes(tmp_path, monkeypatch):
    content = json.dumps(grid_data()).encode()
    manifest = f"{approach.sha256(content)}  {approach.GRID_NAME}\n".encode()
    monkeypatch.setattr(approach, "MANIFEST_SHA256", approach.sha256(manifest))
    (tmp_path / "SHA256SUMS.txt").write_bytes(manifest)
    grid_path = tmp_path / approach.GRID_NAME
    grid_path.write_bytes(content)
    grid, raw, source_manifest = approach.verified_grid(tmp_path)
    assert raw == content and source_manifest == manifest
    assert grid.orientation == [0, 0, 0, 1] and grid.stamp == 1234
    grid_path.write_bytes(content + b" ")
    with pytest.raises(ValueError, match="FILE_SHA256_MISMATCH"):
        approach.verified_grid(tmp_path)
    (tmp_path / "SHA256SUMS.txt").write_bytes(manifest + b" ")
    with pytest.raises(ValueError, match="MANIFEST_SHA256_MISMATCH"):
        approach.verified_grid(tmp_path)


def test_origin_orientation_is_preserved_but_rotated_costmap_is_refused():
    source = grid_data()
    source["origin"]["orientation_xyzw"] = [0, 0, math.sin(0.2), math.cos(0.2)]
    grid = approach.Grid(source)
    assert grid.orientation == source["origin"]["orientation_xyzw"]
    with pytest.raises(ValueError, match="ORIGIN_UNSUPPORTED"):
        grid.require_axis_aligned_costmap()


def test_raw_costmap_conversion_preserves_unknown_and_graded_costs():
    source = grid_data(n=2)
    source["data"] = [-1, 0, 50, 100]
    assert approach.Grid(source).expected_costs() == [255, 0, 127, 254]


@pytest.mark.parametrize("value", [-1, 100, 50])
def test_footprint_rejects_nonfree_cells_in_its_interior(value):
    grid = approach.Grid(grid_data())
    mark(grid, -0.12, 0.03, value)
    hit = approach.Footprint(POLYGON).blocked(grid, (0, 0, 0))
    assert hit and hit["occupancy"] == value


def test_translation_checks_between_free_endpoints():
    grid = approach.Grid(grid_data(n=100))
    mark(grid, 0.0, 0.02, 100)
    f = approach.Footprint(POLYGON)
    a, b = (-0.35, 0, 0), (0.35, 0, 0)
    assert f.blocked(grid, a) is None and f.blocked(grid, b) is None
    assert f.sweep(grid, [a, b])["occupancy"] == 100


def test_rotation_checks_sweep_between_clear_orientations():
    grid = approach.Grid(grid_data())
    mark(grid, -0.183, -0.183, -1)
    f = approach.Footprint(POLYGON)
    a, b = (0, 0, 0), (0, 0, math.pi / 2)
    assert f.blocked(grid, a) is None and f.blocked(grid, b) is None
    assert f.sweep(grid, [a, b])["occupancy"] == -1


def test_map_boundary_and_narrow_unknown_corridor_are_refused():
    grid = approach.Grid(grid_data())
    f = approach.Footprint(POLYGON)
    x, y = grid.center(1, 30)
    assert f.blocked(grid, (x, y, 0))["occupancy"] is None
    for i in range(len(grid.data)):
        if not 28 <= i // grid.width <= 32:
            grid.data[i] = -1
    assert approach.candidates(grid, f) == []


def test_candidates_and_negative_goal_cells_come_from_grid():
    grid = approach.Grid(grid_data(n=50))
    mark(grid, 0.2, 0.2, 100)
    mark(grid, 0.3, 0.25, -1)
    f = approach.Footprint(POLYGON)
    start, goal = approach.candidates(grid, f)[0]
    assert f.sweep(grid, [start, goal]) is None
    negative = approach.negative_goals(grid, start)
    assert {name: grid.cell(*grid.index(*pose[:2])) for name, pose in negative.items()} == {
        "occupied": 100, "unknown": -1, "out_of_bounds": None,
    }


def test_svg_includes_map_costmap_and_path(tmp_path):
    grid = approach.Grid(grid_data(n=3))
    output = tmp_path / "review.svg"
    render(output, grid, grid.expected_costs(), [(0, 0.01, 0), (0.01, 0.02, 0)], "PASS")
    root = ElementTree.parse(output).getroot()
    assert "Nav2 raw global costmap" in "".join(root.itertext())
    assert len(root.findall(".//{*}polyline")) == 2
