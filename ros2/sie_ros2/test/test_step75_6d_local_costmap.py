"""Offline cell comparisons and an opt-in standalone Nav2 synthetic smoke test."""
import json
import os
from pathlib import Path
from xml.etree import ElementTree

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs.msg")

from tools.diagnostics.step75_6b.review_plot import render_costmap_stages
from tools.diagnostics.step75_6d import local_costmap, shutdown_probe

FOOTPRINT = [[.034, .16], [-.2645, .16], [-.2645, -.16], [.034, -.16]]


def test_marks_and_clears_same_known_cell_only(tmp_path):
    before = dict(frame="odom", width=3, height=1, data=[0, 255, 0], origin_m=[0., 0., 0.],
                  orientation_xyzw=[0., 0., 0., 1.], resolution_m=.05)
    placed = dict(before, data=[254, 254, 254])
    removed = dict(before, data=[0, 0, 255])
    marked = local_costmap.changed_cells(before, placed, 0, 254)
    assert marked == [0, 2]
    assert local_costmap.changed_cells(placed, removed, 254, 0, candidates=marked) == [0]
    with pytest.raises(ValueError, match="STATIONARY_COSTMAP_GEOMETRY_CHANGED"):
        local_costmap.changed_cells(placed, dict(removed, origin_m=[.05, 0., 0.]), 254, 0)
    svg = tmp_path / "stages.svg"
    render_costmap_stages(svg, {"baseline": before, "placed": placed, "removed": removed}, (0., 0., 0.), marked, [0])
    document = ElementTree.parse(svg)
    assert document.getroot().tag == "{http://www.w3.org/2000/svg}svg"
    assert 'stroke="#e29627"' in svg.read_text()
    assert 'stroke="#17866c"' in svg.read_text()


def test_effective_config_preserves_unknown_and_actual_footprint(tmp_path):
    params, _ = local_costmap.config(tmp_path, FOOTPRINT)
    assert params["global_frame"] == "odom"
    assert params["robot_base_frame"] == "base_link"
    assert params["rolling_window"] is True
    assert params["track_unknown_space"] is True
    assert params["obstacle_layer.ld19.inf_is_valid"] is False
    assert params["obstacle_layer.footprint_clearing_enabled"] is False
    assert params["obstacle_layer.ld19.min_obstacle_height"] < .430 < params["obstacle_layer.ld19.max_obstacle_height"]
    assert params["plugins"] == ["obstacle_layer"]
    assert json.loads(params["footprint"]) == FOOTPRINT


@pytest.mark.parametrize(("signals", "status"), [
    (["SIGINT"], -2), (["SIGINT"], -11), (["SIGINT", "SIGTERM"], 0),
    (["SIGINT", "SIGTERM", "SIGKILL"], -9), ([], 0),
])
def test_rejects_unclean_process_exit(signals, status):
    assert not local_costmap.costmap_shutdown_clean({"signals": signals, "exit_code": status})


@pytest.mark.skipif(os.environ.get("SIE_TEST_LOCAL_COSTMAP") != "1", reason="requires standalone Nav2 and isolated ROS")
def test_standalone_nav2_marks_clears_and_exits_cleanly(tmp_path):
    profile = json.loads((Path(__file__).resolve().parents[3] / shutdown_probe.PROFILE).read_text())
    report = shutdown_probe.run_fixture(tmp_path, os.environ["SIE_LOCAL_COSTMAP_EXECUTABLE"], profile)
    assert report["result"] == "PASS", report
    assert report["final_graph"] == "EMPTY"
    assert report["shutdown"] == {"signals": ["SIGINT"], "exit_code": 0}
