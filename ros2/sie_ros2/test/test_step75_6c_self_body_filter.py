"""Stationary filter decisions, replay equivalence and isolated ROS publishing."""
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
from step75_6c.self_body_filter import POLICY, load_filter


@pytest.fixture
def diagnostic():
    return load_filter(ROOT)


def record(angles_start, increment, ranges):
    return {
        "header": {"frame_id": "ld19_sensor", "stamp": {"sec": 5, "nanosec": 3}},
        "angle_min": math.radians(angles_start), "angle_increment": math.radians(increment),
        "range_min": 0.02, "range_max": 12.0, "ranges": ranges,
    }


def test_nominal_return_is_provisional_and_preserves_closer_and_distant_obstacles(diagnostic):
    sample = record(177.75, 0.5, [0.12, 0.222, 1.4, 0.23, "+Inf", "NaN", 20.0])
    before = json.dumps(sample)
    output, audit = diagnostic.evaluate(sample)
    assert output == [0.12, "NaN", 1.4, 0.23, "+Inf", "NaN", 20.0]
    assert json.dumps(sample) == before
    assert audit["source_header"] == sample["header"]
    assert audit["policy_sha256"] == diagnostic.digest
    assert audit["geometry_sha256"] == diagnostic.column.sha256
    assert audit["counts"]["RETAIN_NEARER_OBSTACLE"] == 1
    assert audit["counts"]["RETAIN_DISTANT_RETURN"] == 1
    assert audit["counts"]["RETAIN_NONFINITE"] == 2
    assert audit["counts"]["RETAIN_INVALID_RANGE"] == 1
    assert audit["sector_beams"][1]["decision"] == "SUPPRESSED_PROVISIONAL_SELF_BODY"
    assert audit["sector_beams"][1]["beam_index"] == 1


def test_angles_not_fixed_indices_and_overlapping_empirical_only_is_ambiguous(diagnostic):
    sample = record(-175, -1, [0.222] * 10)
    output, audit = diagnostic.evaluate(sample)
    assert output[5] == "NaN"  # -180 degrees on a reversed scan
    assert output[9] == 0.222  # -184 degrees, outside nominal circle
    assert audit["counts"]["AMBIGUOUS_NO_NOMINAL_INTERSECTION"] >= 1


@pytest.mark.parametrize(("angle", "reading", "reason"), [
    (180.5, 0.246, "AMBIGUOUS_OUTSIDE_FOOTPRINT"),
    (176.5, 0.222, "AMBIGUOUS_NO_NOMINAL_INTERSECTION"),
    (180.0, 0.213, "RETAIN_NEARER_OBSTACLE"),
    (180.0, 0.245, "AMBIGUOUS_OUTSIDE_FOOTPRINT"),
    (180.0, 0.232, "AMBIGUOUS_FARTHER_OR_SURFACE_UNCERTAINTY"),
    (181.6, 0.222, "RETAIN_OUTSIDE_CANDIDATE_DIRECTION"),
])
def test_ambiguous_or_unrelated_values_are_retained(diagnostic, angle, reading, reason):
    output, audit = diagnostic.evaluate(record(angle, 0.5, [reading]))
    assert output == [reading]
    assert audit["counts"] == {reason: 1}


def test_refuse_frame_or_geometry_digest_mismatch(diagnostic):
    scan = record(180, 1, [0.22])
    scan["header"]["frame_id"] = "base_link"
    with pytest.raises(ValueError, match="SELF_BODY_SCAN_FRAME_MISMATCH"):
        diagnostic.evaluate(scan)
    policy = json.loads(POLICY.read_bytes())
    policy["geometry_sha256"] = "0" * 64
    with pytest.raises(ValueError, match="SELF_BODY_FILTER_POLICY_MISMATCH"):
        load_filter(ROOT, policy_bytes=json.dumps(policy).encode())


def test_only_the_stationary_filter_publishes_a_separate_ros_scan(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import deserialize_message, serialize_message
    from sensor_msgs.msg import LaserScan
    from step75_5a_slam import Check, SCAN
    from step75_6c.self_body_filter import FILTERED_TOPIC
    from step75_6c.self_body_live import FilterSession

    rclpy.init(args=[])
    check = Check("self-body-filter", {}, tmp_path, "BOOT")
    peer = rclpy.create_node("sie_test_filtered_subscriber")
    received = []
    subscription = peer.create_subscription(LaserScan, FILTERED_TOPIC, received.append, qos_profile_sensor_data)
    session = FilterSession(check, ROOT)
    check.ld19_startup_gid = b"fixture"
    message = LaserScan()
    message.header.stamp = check.get_clock().now().to_msg()
    message.header.frame_id = "ld19_sensor"
    message.angle_min = math.pi
    message.angle_increment = 0.01
    message.range_min, message.range_max = 0.05, 12.0
    message.ranges = [0.221, 0.11, 2.0]
    message.intensities = [251.0, 100.0, 20.0]
    message = deserialize_message(serialize_message(message), LaserScan)
    try:
        assert all(pub.topic_name != SCAN for pub in check.publishers)
        for _ in range(20):
            if session.publisher.get_subscription_count() == 1:
                break
            rclpy.spin_once(peer, timeout_sec=0.05)
        assert session.publisher.get_subscription_count() == 1
        with pytest.raises(RuntimeError, match="SELF_BODY_RAW_AUTHORITY_UNVERIFIED"):
            session.publish(message, 12, b"another")
        session.publish(message, 12, b"fixture")
        for _ in range(20):
            if received:
                break
            rclpy.spin_once(peer, timeout_sec=0.05)
        output, = received
        assert output.header == message.header
        assert output.intensities == message.intensities
        assert output.angle_increment == message.angle_increment
        assert math.isnan(output.ranges[0])
        assert output.ranges[1:] == message.ranges[1:]
        assert math.isfinite(message.ranges[0])
        assert json.loads((tmp_path / "self_body_raw.jsonl").read_text())["ranges"][0] == message.ranges[0]
    finally:
        peer.destroy_subscription(subscription)
        peer.destroy_node()
        check.destroy_node()
        rclpy.try_shutdown()


def test_footprint_report_preserves_occupied_and_unknown_map_cells(diagnostic):
    from types import SimpleNamespace

    pytest.importorskip("rclpy")
    from step75_6c.self_body_live import FilterSession

    transform = SimpleNamespace(translation=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                rotation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    grid = {
        "frame": "map", "header_stamp_ns": 1, "width": 20, "height": 20, "resolution_m": 0.05,
        "origin": {"position_m": [-0.5, -0.5, 0.0], "orientation_xyzw": [0.0, 0.0, 0.0, 1.0]},
        "data": [0] * 400,
    }
    grid["data"][10 * 20 + 5] = 100
    grid["data"][10 * 20 + 6] = -1

    def lookup(target, source, stamp):
        assert (target, source, stamp.nanoseconds) == ("map", "base_link", 1)
        return SimpleNamespace(transform=transform)

    node = SimpleNamespace(tf_buffer=SimpleNamespace(lookup_transform=lookup))
    original = list(grid["data"])
    report = FilterSession.footprint_report(SimpleNamespace(last_map=grid, node=node, diagnostic=diagnostic))
    assert report["counts"]["100"] == report["counts"]["-1"] == 1
    assert grid["data"] == original
