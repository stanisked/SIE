"""Offline cell comparisons and an opt-in standalone Nav2 synthetic smoke test."""
import json
import os
import signal
from collections import Counter
import time
from xml.etree import ElementTree

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs.msg")

from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State, Transition
from nav2_msgs.msg import Costmap
from rclpy.qos import DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

from tools.diagnostics.step75_5a_slam import Processes, full_name
from tools.diagnostics.step75_6b.diagnostic import graph, raw_costmap, transition, verify_node_parameters, verify_tf_listener_helper
from tools.diagnostics.step75_6b.review_plot import render_costmap_stages
from tools.diagnostics.step75_6d import local_costmap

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


@pytest.mark.skipif(os.environ.get("SIE_TEST_LOCAL_COSTMAP") != "1", reason="requires standalone Nav2 and isolated ROS")
def test_standalone_nav2_marks_and_only_finite_background_clears(tmp_path, record_property):
    rclpy.init()
    node = rclpy.create_node("sie_local_costmap_synthetic")
    publisher = node.create_publisher(LaserScan, "/sie/lidar/scan_raw", qos_profile_sensor_data)
    tf = StaticTransformBroadcaster(node)
    transforms = []
    for parent, child, x, z in (("odom", "base_link", 0., 0.), ("base_link", "ld19_sensor", -.225, .430)):
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.transform.translation.x, msg.transform.translation.z = x, z
        msg.transform.rotation.w = 1.
        transforms.append(msg)
    tf.sendTransform(transforms)
    grids = []
    subscription = node.create_subscription(
        Costmap, local_costmap.TOPIC, lambda msg: grids.append(raw_costmap(msg)),
        QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
    )

    beam = 1.9

    def publish_scan():
        scan = LaserScan()
        scan.header.stamp = node.get_clock().now().to_msg()
        scan.header.frame_id = "ld19_sensor"
        scan.angle_min, scan.angle_max, scan.angle_increment = -.1, .1, .05
        scan.scan_time, scan.range_min, scan.range_max = .1, .05, 12.
        scan.ranges = [float("nan"), float("nan"), beam, float("nan"), float("nan")]
        publisher.publish(scan)

    timer = node.create_timer(.05, publish_scan)
    processes = Processes(tmp_path)
    owner = local_costmap.OWNER
    journal = []
    params, yaml_path = local_costmap.config(tmp_path, FOOTPRINT)

    def cell(grid, x, y):
        col = int((x - grid["origin_m"][0]) / grid["resolution_m"])
        row = int((y - grid["origin_m"][1]) / grid["resolution_m"])
        return grid["data"][row * grid["width"] + col]

    def observe(predicate, elapsed=5.):
        deadline = time.monotonic() + elapsed
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if grids and predicate(grids[-1]):
                return grids[-1]
        profile = (grids[-1]["origin_m"], Counter(grids[-1]["data"]),
                   [(i % grids[-1]["width"], i // grids[-1]["width"], v)
                    for i, v in enumerate(grids[-1]["data"]) if v != 255][:65]) if grids else None
        pytest.fail(f"Expected costmap observation: grids={len(grids)}, {profile}, "
                    f"graph={node.get_topic_names_and_types()}")

    try:
        processes.start("costmap", local_costmap.costmap_command(yaml_path))
        transition(node, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, journal, owner=owner)
        transition(node, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, journal, owner=owner)
        verify_node_parameters(node, owner, params)
        baseline = observe(lambda grid: cell(grid, .775, .025) == 0)
        assert cell(baseline, .775, -.525) == 255
        snapshot = graph(node)
        for name in set(snapshot["nodes"]) - {owner, node.get_fully_qualified_name()}:
            verify_tf_listener_helper(snapshot, name)
        for name in (local_costmap.TOPIC, "/local_costmap/costmap", "/local_costmap/published_footprint"):
            assert [entry["owner"] for entry in snapshot["publishers"][name]] == [owner]
        (sub,) = node.get_subscriptions_info_by_topic("/sie/lidar/scan_raw")
        assert full_name(sub) == owner
        (pub,) = node.get_publishers_info_by_topic("/sie/lidar/scan_raw")
        compatibility, reason = qos_check_compatible(pub.qos_profile, sub.qos_profile)
        assert compatibility == QoSCompatibility.OK, reason
        local_costmap.validate_grid(baseline, params)
        beam = 1.
        marked = observe(lambda grid: cell(grid, .775, .025) == 254)
        assert local_costmap.changed_cells(baseline, marked, 0, 254)
        for invalid in (float("inf"), float("nan")):
            beam = invalid
            count = len(grids)
            invalid_stage = observe(lambda _: len(grids) >= count + 4)
            assert cell(invalid_stage, .775, .025) == 254
            assert cell(invalid_stage, .775, -.525) == 255
        beam = 1.9
        removed = observe(lambda grid: cell(grid, .775, .025) == 0)
        assert local_costmap.changed_cells(marked, removed, 254, 0)
        assert cell(removed, .775, -.525) == 255
        transition(node, Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE, journal, owner=owner)
        transition(node, Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED, journal, owner=owner)
        transition(node, Transition.TRANSITION_UNCONFIGURED_SHUTDOWN, State.PRIMARY_STATE_FINALIZED, journal, owner=owner)
    finally:
        shutdown = processes.stop().get("costmap")
        if shutdown:
            record_property("standalone_shutdown", json.dumps(shutdown))
        if os.environ.get("ROS_DISTRO") == "jazzy" and shutdown:
            assert shutdown == {"signals": ["SIGINT"], "exit_code": 0} or shutdown == {
                "signals": ["SIGINT"], "exit_code": -signal.SIGINT,
            }
        node.destroy_timer(timer)
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()
