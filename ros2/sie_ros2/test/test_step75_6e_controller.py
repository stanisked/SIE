"""Recorder isolation, freshness and the standalone Nav2 closed-loop fixture."""
import json
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs.msg")

from tools.diagnostics.step75_6e import controller, synthetic


@pytest.mark.parametrize(("receipt", "stamp", "expected"), [
    (9.9, 900_000_000, True),
    (9.0, 900_000_000, False),
    (9.9, 500_000_000, False),
    (9.9, 1_001_000_000, False),
    (9.9, 0, False),
])
def test_input_freshness_requires_current_receipt_and_source_stamp(receipt, stamp, expected):
    assert controller.input_is_fresh(receipt, stamp, 10., 1_000_000_000) == expected


@pytest.mark.parametrize("foreign", ["none", "publisher", "subscriber", "duplicate"])
def test_private_velocity_graph_refuses_routes_to_other_nodes(monkeypatch, foreign):
    endpoint = {"owner": controller.OWNER, "type": "geometry_msgs/msg/TwistStamped"}
    graph = {"publishers": {controller.VELOCITY: [endpoint]}, "subscribers": {controller.VELOCITY: ["/recorder"]}}
    if foreign == "publisher":
        graph["publishers"]["/other/cmd_vel"] = [endpoint]
    if foreign == "subscriber":
        graph["subscribers"][controller.VELOCITY].append("/other")
    if foreign == "duplicate":
        graph["publishers"][controller.VELOCITY].append(endpoint)
    recorder = SimpleNamespace(node=SimpleNamespace(get_fully_qualified_name=lambda: "/recorder"))
    monkeypatch.setattr(controller.nav2, "graph", lambda node: graph)
    if foreign == "none":
        assert controller.verify_velocity_graph(recorder) == graph
    else:
        with pytest.raises(RuntimeError, match="VELOCITY"):
            controller.verify_velocity_graph(recorder)


@pytest.mark.parametrize(("values", "expected"), [([0., .2, 0.], True), ([0., .2], False), ([0.], False)])
def test_stop_requires_zero_after_motion(values, expected):
    assert synthetic.stop_observed([dict(linear_x=v, angular_z=0.) for v in values]) == expected


@pytest.mark.skipif(os.environ.get("SIE_TEST_CONTROLLER") != "1", reason="requires Nav2 in a dedicated local ROS domain")
def test_follow_path_closed_loop(tmp_path):
    profile = json.loads((Path(__file__).resolve().parents[3] / synthetic.PROFILE).read_text())
    report = synthetic.run(tmp_path, profile)
    assert report["result"] == "PASS", report
    assert report["final_graph"] == "EMPTY"
    assert report["shutdown"]["controller"] == {"signals": ["SIGINT"], "exit_code": 0}
    assert [row["case"] for row in report["cases"]] == ["goal", "cancel", "loss_odom", "loss_scan"]
    assert all(row["terminal_zero"] for row in report["cases"])
