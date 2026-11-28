"""Geometry evidence, immutable scans and strict native TF EOF reconciliation."""
from collections import defaultdict
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
from step75_6c.self_body_scan import FOOTPRINT_PATH, PROFILE, analyze, load_column, scan_comparison


@pytest.fixture
def column():
    return load_column(PROFILE.read_bytes(), (ROOT / FOOTPRINT_PATH).read_bytes())


def scan(ranges, *, frame="ld19_sensor"):
    return {
        "header": {"frame_id": frame, "stamp": {"sec": 1, "nanosec": 0}},
        "angle_min": math.pi - 0.04, "angle_increment": 0.02, "range_min": 0.02, "range_max": 12.0,
        "ranges": ranges,
    }


def test_measured_cylinder_geometry(column):
    assert column.intersection(math.pi) == pytest.approx(0.2105)
    assert column.intersection(-math.pi) == pytest.approx(0.2105)
    assert column.intersection(0.0) is None
    assert column.intersection(math.pi + column.half_angle + 0.00001) is None
    assert math.degrees(2 * column.half_angle) == pytest.approx(4.95, abs=0.003)


def test_scan_comparison_keeps_nearer_external_and_invalid_values(column):
    record = scan([0.14, "NaN", 0.2105, "+Inf", 0.35, 20.0])
    original = json.dumps(record)
    counts, rows = scan_comparison(record, column)
    assert counts["NEARER_THAN_NOMINAL_SURFACE"] == 1
    assert counts["NONFINITE_RANGE"] == 2
    assert counts["FARTHER_THAN_NOMINAL_SURFACE"] == 1
    assert counts["OUTSIDE_MESSAGE_RANGE_LIMITS"] == 1
    assert rows[0]["range_residual_m"] < 0
    assert rows[2]["range_residual_m"] == pytest.approx(0)
    assert rows[3]["range_residual_m"] is None
    assert rows[-1]["predicted_range_m"] is None  # Outside the nominal occlusion
    assert json.dumps(record) == original


def test_repeatability_reports_range_and_angular_residual_without_membership(column):
    result = analyze([scan([0.5, 0.5, value, 0.5, 0.5]) for value in (0.2105, 0.2125, 0.2085)], column)
    center = next(row for row in result["repeatability_by_beam"] if row["beam_index"] == 2)
    assert center["range_residual_m"]["count"] == 3
    assert center["range_residual_m"]["mad"] == pytest.approx(0.002)
    assert result["nearest_return_angular_offset_rad"]["median"] == pytest.approx(0)
    assert result["membership"] == "UNDETERMINED"
    assert result["matching_tolerances"] is None


def test_wrong_frame_and_stale_geometry_are_refused(column):
    with pytest.raises(ValueError, match="SCAN_FRAME_MISMATCH"):
        scan_comparison(scan([0.21], frame="base_link"), column)
    footprint = (ROOT / FOOTPRINT_PATH).read_bytes()
    with pytest.raises(ValueError, match="PROFILE_OR_QUALIFIED_MOUNT_MISMATCH"):
        load_column(PROFILE.read_bytes(), footprint + b" ")
    profile = json.loads(PROFILE.read_bytes())
    profile["objects"]["camera_mounting_column"]["center_in_body_xy_m"][0] = 0.245
    with pytest.raises(ValueError, match="COLUMN_GEOMETRY_MISMATCH"):
        load_column(json.dumps(profile).encode(), footprint)


@pytest.mark.parametrize(("ending", "error"), [
    (b"TF_DRAIN_COMPLETE 2 1\n", None),
    (b"TF_DRAIN_COMPLETE 3 1\n", "TF_JOURNAL_DRAIN_UNVERIFIED"),
    (b"TF_RECEIPT /tf", "TF_JOURNAL_PARTIAL_LINE:3"),
    (b"", "TF_JOURNAL_DRAIN_UNVERIFIED"),
])
def test_tf_eof_keeps_exact_unmatched_stamps(tmp_path, ending, error):
    pytest.importorskip("rclpy")
    from step75_5a_slam import Check, MAP_EDGE, MAPPER

    gid = "ab" * 16
    (tmp_path / "tf_receipts.txt").write_bytes(
        f'TF_RECEIPT /tf {gid} 100 "map" "odom"\nTF_RECEIPT /tf {gid} 102 "map" "odom"\n'.encode() + ending)
    refused = []
    check = SimpleNamespace(
        evidence=tmp_path, tf_endpoints={"/tf": {gid: MAPPER}}, tf_conflicted_endpoints=set(),
        edge_gids=defaultdict(set), tf_pending_receipts=defaultdict(set),
        tf_observed_stamps={MAP_EDGE: {100, 101, 103}}, tf_observer_receipts={
            MAP_EDGE: {101: {"phase": "RUNNING"}, 103: {"phase": "AFTER_NATIVE_DRAIN"}}},
        edge_owners=defaultdict(set), tf_attributed_stamps=defaultdict(set), refuse=refused.append,
    )
    check.attribute_tf = Check.attribute_tf.__get__(check)
    check.finish_tf_attribution = Check.finish_tf_attribution.__get__(check)
    if error:
        with pytest.raises(ValueError, match=error):
            Check.reconcile_native_tf(check, require_drain=True)
    else:
        Check.reconcile_native_tf(check, require_drain=True)
    report = json.loads((tmp_path / "tf_receipt_coverage.json").read_text())
    assert report["journal_error"] == error
    assert report["edges"][0]["missing_from_native"] == [
        {"stamp_ns": 101, "phase": "RUNNING"}, {"stamp_ns": 103, "phase": "AFTER_NATIVE_DRAIN"}]
    assert report["edges"][0]["native_only_stamps_ns"] == [102]
    assert refused == [f"TF_RECEIPT_COVERAGE_INCOMPLETE:{MAP_EDGE}"]


def test_bounded_raw_capture_reuses_the_observers_subscription(tmp_path, monkeypatch):
    rclpy = pytest.importorskip("rclpy")
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from step75_5a_slam import SCAN
    from step75_6c import self_body_capture

    monkeypatch.setattr(self_body_capture, "TARGET", 4)
    rclpy.init(args=[])
    check = self_body_capture.Capture(tmp_path)
    ld19 = rclpy.create_node("siee_ld19")
    publisher = ld19.create_publisher(LaserScan, SCAN, qos_profile_sensor_data)

    def publish():
        message = LaserScan()
        message.header.frame_id = "ld19_sensor"
        message.header.stamp = ld19.get_clock().now().to_msg()
        message.angle_min = math.pi
        message.angle_increment = 0.01
        message.range_min = 0.02
        message.range_max = 12.0
        message.ranges = [0.2105, math.inf, math.nan]
        message.intensities = [2.0, 1.0, 0.0]
        publisher.publish(message)

    check.create_timer(0.03, publish)
    try:
        check.capture()
        assert len(check.records) == 4
        assert check.records[0]["ranges"][0] == pytest.approx(0.2105)
        assert check.records[0]["ranges"][1:] == ["+Inf", "NaN"]
        assert check.records[0]["intensities"] == [2.0, 1.0, 0.0]
        assert check.records[0]["header"]["stamp"]["sec"] > 0
    finally:
        check.destroy_node()
        ld19.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("boot_changed", [False, True])
def test_capture_main_pins_read_only_status_boot(tmp_path, monkeypatch, boot_changed):
    pytest.importorskip("rclpy")
    from step75_6c import self_body_capture as capture

    boot = "7A7CCC47B809524B"
    status_calls = []

    def status(source, evidence, expected_boot=None):
        assert source == ROOT
        status_calls.append((evidence.name, expected_boot))
        if expected_boot and boot_changed:
            raise RuntimeError("STATUS_MISMATCH:boot_session_id")
        return None, {"boot_session_id": boot}

    class StubObserver:
        def __init__(self, _):
            self.records = []

        def capture(self):
            self.records.append(scan([0.5, 0.5, 0.2105, 0.5, 0.5]))

        def destroy_node(self):
            pass

    for key, value in (("ROS_DISTRO", "jazzy"), ("ROS_DOMAIN_ID", "196"),
                       ("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")):
        monkeypatch.setenv(key, value)
    monkeypatch.setattr(sys, "argv", ["scan-capture", str(ROOT), str(tmp_path)])
    monkeypatch.setattr(capture, "TARGET", 1)
    monkeypatch.setattr(capture, "verify_startup", status)
    monkeypatch.setattr(capture, "Capture", StubObserver)
    monkeypatch.setattr(capture.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(capture.rclpy, "ok", lambda: False)
    assert capture.main() == int(boot_changed)
    assert status_calls == [("status_before.json", None), ("status_after.json", boot)]
    qualification = json.loads((tmp_path / "qualification.json").read_text())
    assert qualification["boot_session_id"] == boot
    assert qualification["scans_recorded"] == 1
    assert ("POST_CAPTURE_STATUS:STATUS_MISMATCH:boot_session_id" in qualification["refusals"]) == boot_changed
    assert (tmp_path / "self_body_comparison.json").is_file()
    assert (tmp_path / "SHA256SUMS.txt").is_file()
