"""Revised LD19 geometry, raw repeatability, angular witnesses and isolation."""
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
from step75_4v2.qualification import (
    OPEN_SCANS, SECTOR_SCANS, SECTORS, beams, disposition, open_baseline, sector_result,
    target_placement, validate_profile, validate_survey,
)

CONFIG = ROOT / "ros2/sie_ros2/config/diagnostics"
SURVEY = {"top_height_m": .475, "window_height_m": .465, "axle_height_m": .035,
          "rearward_m": .225, "axis_to_front_m": .250, "lateral_m": 0,
          "dimension_uncertainty_m": .003, "pitch_deg": .15, "roll_deg": -.1,
          "level_uncertainty_deg": .1, "minimum_clear_radius_m": .45, "target_width_m": .45,
          "target_band_height_m": .04, "outside_objects_excluded_in_clear_radius": True,
          "installed_envelope_within_v1_polygon": True, "target_face_surveyed": True,
          "axle_and_heading_marked": True, "method": "measurement fixture"}


def profiles():
    baseline = (CONFIG / "robot_geometry_footprint_v1.json").read_bytes()
    profile = json.loads((CONFIG / "robot_geometry_footprint_v2.json").read_text())
    return profile, json.loads(baseline), baseline


def test_v2_tf_preserves_datum_and_polygon_blocks_application():
    profile, historical, baseline = profiles()
    assert validate_profile(profile, historical, baseline)["translation_xyz_m"] == [-.225, 0, .430]
    assert profile["compatibility"]["camera_lidar_mechanical_geometry_v1"].startswith("INCOMPATIBLE")
    assert profile["ld19_mount"]["scan_plane_height_above_floor_m"] - historical["ld19_mount"][
        "scan_plane_height_above_floor_m"] == pytest.approx(.243)
    profile["ld19_mount"]["candidate_static_tf"]["runtime_enabled"] = True
    with pytest.raises(ValueError, match="V2_PROFILE"):
        validate_profile(profile, historical, baseline)


@pytest.mark.parametrize("changed", [
    {"rearward_m": .025}, {"window_height_m": .222}, {"pitch_deg": 2},
    {"outside_objects_excluded_in_clear_radius": False}, {"installed_envelope_within_v1_polygon": False},
    {"target_band_height_m": .3},
])
def test_survey_blocks_inconsistent_mount_or_fixture(changed):
    assert validate_survey(SURVEY) == SURVEY
    with pytest.raises(ValueError, match="BLOCKED_V2"):
        validate_survey({**SURVEY, **changed})


def raw_scan(stamp, *, target_deg=None, yaw_error=0., near_deg=None, invalid_arc=None):
    count = 720
    step = math.tau / count
    ranges = ["+Inf"] * count
    for index in range(count):
        az = math.degrees(index * step)
        if target_deg is not None:
            deviation = math.remainder(az - target_deg - yaw_error, 360)
            if abs(deviation) <= math.degrees(math.atan2(.45 / 2, .65)):
                ranges[index] = .65 / math.cos(math.radians(deviation))
        if near_deg is not None and abs(math.remainder(az - near_deg, 360)) < .3:
            ranges[index] = .221
        if invalid_arc is not None and invalid_arc[0] <= az < invalid_arc[1]:
            ranges[index] = "NaN"
    return {"stamp_ns": stamp, "ranges": ranges, "angle_min": 0., "angle_increment": step,
            "range_min": .03, "range_max": 12.}


def sector_cases(**kwargs):
    return {s: sector_result([raw_scan(i, target_deg=s*30, **kwargs) for i in range(SECTOR_SCANS)],
                             s, (.65, .465, 0), .45) for s in range(SECTORS)}


def test_360_witnesses_and_unknown_no_returns():
    raw = [raw_scan(i) for i in range(OPEN_SCANS)]
    baseline = open_baseline(raw)
    assert baseline["missing_or_invalid_beams_unknown"] == OPEN_SCANS * 720
    assert raw[0]["ranges"][0] == "+Inf"
    sectors = sector_cases()
    assert disposition([baseline, baseline], sectors).startswith("PASS")
    assert sum(len(row["bin_target_hit_scans"]) for row in sectors.values()) == 72


def test_repeatability_across_zero_versus_sparse_returns():
    raw = [raw_scan(i, near_deg=359.5 if i % 2 else 0.) for i in range(OPEN_SCANS)]
    baseline = open_baseline(raw)
    assert baseline["persistent_windows"]["359"] == 40
    assert disposition([baseline, baseline], sector_cases()) == "FAIL_PERSISTENT_NEAR_RETURN"
    intermittent = open_baseline([raw_scan(i, near_deg=180 if i == 0 else None) for i in range(OPEN_SCANS)])
    assert intermittent["near_returns"] and not intermittent["persistent_windows"]


def test_unknown_arc_and_wrong_orientation_do_not_pass():
    baseline = open_baseline([raw_scan(i) for i in range(OPEN_SCANS)])
    incomplete = sector_cases(invalid_arc=(37, 43))
    assert not incomplete[1]["qualified"]
    assert disposition([baseline, baseline], incomplete).startswith("INCONCLUSIVE")
    bad_yaw = sector_cases(yaw_error=4)
    assert bad_yaw[0]["cardinal_orientation_check"] is False
    assert disposition([baseline, baseline], bad_yaw) == "INCONCLUSIVE_CARDINAL_ORIENTATION"


def test_partial_sweep_and_out_of_band_target_are_refused():
    row = raw_scan(1)
    row["ranges"] = row["ranges"][:500]
    with pytest.raises(ValueError, match="INCOMPLETE"):
        list(beams(row))
    with pytest.raises(ValueError, match="BLOCKED_TARGET"):
        target_placement((.65, .41, 0))


@pytest.mark.parametrize("script", ["launch-live-from-laptop.sh", "live-on-pi.sh"])
def test_previous_mount_launcher_refuses_before_hardware(script):
    path = ROOT / "tools/diagnostics/step75_5a_tf_audit" / script
    result = subprocess.run(["bash", path, "self-body-attribution"], capture_output=True, text=True, timeout=3)
    assert result.returncode == 2 and "previous LD19 mount only" in result.stderr


def test_isolated_static_tf_and_raw_recorder_reject_duplicate(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster

    from step75_4v2.capture import Recorder
    from step75_5a_slam import Processes, SCAN, wait_for_ld19

    rclpy.init(args=[])
    profile, old, data = profiles()
    recorder = Recorder(validate_profile(profile, old, data), tmp_path)
    driver = rclpy.create_node("siee_ld19")
    authority = rclpy.create_node(recorder.authority.lstrip("/"))
    duplicate = None
    try:
        publisher = driver.create_publisher(LaserScan, SCAN, qos_profile_sensor_data)
        def publish():
            msg = LaserScan()
            msg.header.frame_id = "ld19_sensor"
            msg.header.stamp = driver.get_clock().now().to_msg()
            msg.ranges = [.65, math.inf]
            msg.intensities = [32., 0.]
            publisher.publish(msg)
        recorder.create_timer(.02, publish)
        processes = Processes(tmp_path)
        wait_for_ld19(recorder, processes, seconds=2)
        static = StaticTransformBroadcaster(authority)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "base_link", "ld19_sensor"
        tf.header.stamp = authority.get_clock().now().to_msg()
        tf.transform.translation.x = -.225
        tf.transform.translation.z = .430
        tf.transform.rotation.w = 1.
        static.sendTransform(tf)
        recorder.pump(processes, 2, lambda: bool(recorder.tf_receipts), "STATIC_TIMEOUT", startup=True)
        rows = recorder.acquire(processes, "A", 2)
        assert len(rows) == 2 and rows[0]["ranges"][1] == "+Inf"
        assert rows[0]["stamp_ns"] < rows[1]["stamp_ns"]
        duplicate = rclpy.create_node("foreign_static")
        _duplicate_broadcaster = StaticTransformBroadcaster(duplicate)
        deadline = time.monotonic() + 2
        while len(recorder.endpoints("/tf_static")) < 2 and time.monotonic() < deadline:
            rclpy.spin_once(recorder, timeout_sec=.02)
        with pytest.raises(RuntimeError, match="STATIC_TF_AUTHORITY_CONFLICT"):
            recorder.verify_graph(static_required=True)
    finally:
        if duplicate is not None:
            duplicate.destroy_node()
        authority.destroy_node()
        driver.destroy_node()
        recorder.destroy_node()
        rclpy.try_shutdown()
