"""Revised LD19 geometry, raw repeatability, angular witnesses and isolation."""
import json
import math
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
from step75_4v2.qualification import (
    OPEN_SCANS, SECTOR_SCANS, SECTORS, beams, disposition, open_baseline, sector_result,
    target_angular_support, target_placement, validate_profile, validate_survey,
)
from step75_4v2.review_sweep import render

CONFIG = ROOT / "ros2/sie_ros2/config/diagnostics"
SURVEY = {"top_height_m": .475, "window_height_m": .465, "axle_height_m": .035,
          "rearward_m": .225, "axis_to_front_m": .250, "lateral_m": 0,
          "dimension_uncertainty_m": None, "pitch_deg": None, "roll_deg": None,
          "level_uncertainty_deg": None, "horizontal_alignment_checked_with_water_level": True,
          "minimum_clear_radius_m": .45, "target_width_m": .4, "target_height_m": 1.,
          "target_width_uncertainty_m": None, "target_height_uncertainty_m": None,
          "sector_range_uncertainty_m": None,
          "sector_bearing_uncertainty_deg": None, "target_face_spans_window_height": True,
          "outside_objects_excluded_in_clear_radius": True,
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


def test_v2_mapper_uses_versioned_candidate_and_explicit_native_authority(tmp_path, monkeypatch):
    pytest.importorskip("rclpy")
    import yaml
    from tools.diagnostics import step75_5a_slam as slam

    package = tmp_path / "installed_slam"
    (package / "config").mkdir(parents=True)
    (package / "config/mapper_params_online_async.yaml").write_text(
        "slam_toolbox:\n  ros__parameters:\n    transform_timeout: 0.2\n    map_update_interval: 5.0\n")
    (package / "package.xml").write_text("<package><version>2.8.5</version></package>")
    monkeypatch.setattr(slam, "get_package_share_path", lambda _name: package)
    monkeypatch.setattr(slam, "get_package_prefix", lambda _name: "/opt/ros/jazzy")
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    config, _, tf, _ = slam.config(ROOT, tmp_path, mount_v2=True)
    params = yaml.safe_load(config.read_text())["slam_toolbox"]["ros__parameters"]
    assert params["scan_topic"] == slam.SCAN and not params["use_sim_time"]
    assert tf["translation_xyz_m"] == [-.225, 0., .430] and tf["rpy_rad"] == [0., 0., 0.]
    assert slam.mount_command(tf)[-1] == "__node:=sie_ld19_mount_v2_candidate_tf"
    assert (tmp_path / "robot_geometry_footprint_v2.json").read_bytes() == (
        CONFIG / "robot_geometry_footprint_v2.json").read_bytes()


@pytest.mark.parametrize("owner", ["/sie_ld19_mount_v2_candidate_tf", "/sie_step754_ld19_candidate_tf"])
def test_v2_mapper_rejects_old_static_tf_authority(tmp_path, owner):
    rclpy = pytest.importorskip("rclpy")
    from tools.diagnostics import step75_5a_slam as slam

    rclpy.init(args=[])
    mount = slam.load_mount(ROOT, tmp_path, mount_v2=True)
    check = slam.Check(slam.MOUNT_V2_MAP, mount, tmp_path, None, native_tf_audit=True)
    try:
        assert check.manual.free_route
        assert check.scan_topic == slam.SCAN and slam.FILTERED_SCAN in check.inventory()
        gid = "ab" * 16
        check.tf_endpoints["/tf_static"][gid] = owner
        check.attribute_tf("/tf_static", slam.MOUNT_EDGE, 1, gid)
        if owner == slam.STATIC:
            assert check.failure.startswith("UNEXPECTED_TF_AUTHORITY:")
        else:
            assert not check.failure and check.edge_owners[slam.MOUNT_EDGE] == {owner}
    finally:
        check.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize("changed", [
    {"rearward_m": .025}, {"window_height_m": .222}, {"pitch_deg": 2},
    {"outside_objects_excluded_in_clear_radius": False}, {"installed_envelope_within_v1_polygon": False},
    {"target_height_m": 0}, {"horizontal_alignment_checked_with_water_level": False},
])
def test_survey_blocks_inconsistent_mount_or_fixture(changed):
    assert validate_survey(SURVEY) == SURVEY
    with pytest.raises(ValueError, match="BLOCKED_V2"):
        validate_survey({**SURVEY, **changed})


def raw_scan(stamp, *, target_deg=None, yaw_error=0., near_deg=None, invalid_arc=None, distance=.65, count=720):
    step = math.tau / count
    ranges = ["+Inf"] * count
    for index in range(count):
        az = math.degrees(index * step)
        if target_deg is not None:
            deviation = math.remainder(az - target_deg - yaw_error, 360)
            if abs(deviation) <= math.degrees(math.atan2(.4 / 2, distance)):
                ranges[index] = distance / math.cos(math.radians(deviation))
        if near_deg is not None and abs(math.remainder(az - near_deg, 360)) < .3:
            ranges[index] = .221
        if invalid_arc is not None and invalid_arc[0] <= az < invalid_arc[1]:
            ranges[index] = "NaN"
    return {"stamp_ns": stamp, "ranges": ranges, "angle_min": 0., "angle_increment": step,
            "range_min": .03, "range_max": 12.}


def sector_cases(**kwargs):
    return {s: sector_result([raw_scan(i, target_deg=s*30, **kwargs) for i in range(SECTOR_SCANS)],
                             s, (kwargs.get("distance", .65), None), SURVEY) for s in range(SECTORS)}


def test_360_witnesses_and_unknown_no_returns():
    raw = [raw_scan(i) for i in range(OPEN_SCANS)]
    baseline = open_baseline(raw)
    assert baseline["missing_or_invalid_beams_unknown"] == OPEN_SCANS * 720
    assert raw[0]["ranges"][0] == "+Inf"
    sectors = sector_cases()
    assert disposition([baseline, baseline], sectors).startswith("PASS")
    assert sum(len(row["bin_target_hit_scans"]) for row in sectors.values()) == 72
    assert sectors[0]["surveyed_target"]["bearing_error_deg"] is None
    assert disposition([baseline, baseline], sector_cases(distance=.67, count=501)).startswith("PASS")


def test_target_support_uses_actual_width_and_reports_unknown_uncertainty():
    assert validate_survey(SURVEY)["level_uncertainty_deg"] is None
    assert target_angular_support((.67, 1), SURVEY) == pytest.approx(16.6213, abs=.001)
    assert validate_survey({**SURVEY, "pitch_deg": .15, "roll_deg": -.1, "level_uncertainty_deg": .1})[
        "level_uncertainty_deg"] == .1
    with pytest.raises(ValueError, match="CANNOT_COVER"):
        target_angular_support((.67, 1), {**SURVEY, "target_width_uncertainty_m": .03})
    with pytest.raises(ValueError, match="CANNOT_COVER"):
        target_angular_support((.67, 1), {**SURVEY, "target_width_m": .35})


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
        target_placement((.74, None))


@pytest.mark.parametrize("cancel", [b"\x03", b"ABORT\n"])
def test_survey_cancellation_on_a_real_pseudo_terminal(tmp_path, cancel):
    destination = tmp_path / "survey.json"
    terminal, slave = pty.openpty()
    # Give the subprocess a controlling terminal without running Python
    # after a fork in the test process, which may have ROS threads.
    attach = ("import os, fcntl, termios, sys; os.setsid(); fcntl.ioctl(0, termios.TIOCSCTTY, 0); "
              "os.execv(sys.executable, [sys.executable, *sys.argv[1:]])")
    env = {**os.environ, "PYTHONPATH": str(ROOT / "tools/diagnostics")}
    child = subprocess.Popen([sys.executable, "-c", attach, "-m", "step75_4v2.qualification", str(destination)],
                             stdin=slave, stdout=slave, stderr=slave, cwd=ROOT, env=env)
    os.close(slave)
    output = bytearray()
    try:
        deadline = time.monotonic() + 5
        while b"or enter ABORT" not in output and time.monotonic() < deadline:
            if select.select([terminal], [], [], .1)[0]:
                output.extend(os.read(terminal, 4096))
        assert b"or enter ABORT" in output
        os.write(terminal, cancel)
        assert child.wait(timeout=5) == 130
        assert not destination.exists()
    finally:
        os.close(terminal)
        if child.poll() is None:
            child.kill()
            child.wait(timeout=3)


@pytest.mark.parametrize("sweep", [False, True])
def test_capture_ctrl_c_reaps_static_and_preserves_cancellation_evidence(tmp_path, monkeypatch, sweep):
    pytest.importorskip("rclpy")
    from step75_4v2 import capture

    survey = tmp_path / "survey.json"
    survey.write_text(json.dumps(SURVEY))
    monkeypatch.setenv("ROS_DISTRO", "jazzy")
    monkeypatch.setenv("ROS_DOMAIN_ID", "196")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setattr(sys.stdin, "isatty", lambda: True)
    monkeypatch.setattr(sys, "argv", ["capture", str(ROOT), str(tmp_path),
                                     str(CONFIG / "robot_geometry_footprint_v2.json"),
                                     "--sweep" if sweep else str(survey)])
    boot_checks = []

    def status(_source, _evidence, expected=None):
        boot_checks.append(expected)
        return None, {"boot_session_id": "76543210FEDCBA98"}

    child = None

    def interrupt(_recorder, processes, _survey, _summary):
        nonlocal child
        processes.start("static", [sys.executable, "-c", "import time; time.sleep(30)"])
        child = processes.children[0][1]
        signal.raise_signal(signal.SIGINT)

    monkeypatch.setattr(capture, "verify_startup", status)
    monkeypatch.setattr(capture, "run", interrupt)
    monkeypatch.setattr(capture.rclpy, "init", lambda **_: None)
    monkeypatch.setattr(capture.rclpy, "ok", lambda: False)
    monkeypatch.setattr(capture, "Recorder", lambda *_: type(
        "FakeRecorder", (), {"tf_receipts": [], "scan_count": 0, "destroy_node": lambda self: None})())
    handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        assert capture.main() == 130
        assert child.poll() is not None
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        if child is not None and child.poll() is None:
            child.kill()
            child.wait(timeout=3)
    report = json.loads((tmp_path / "qualification.json").read_text())
    assert report["result"] == "CANCELLED"
    assert report["shutdown"]["static"]["signals"] == ["SIGINT"]
    assert report["optical_plane_height_independently_verified"] is False
    if sweep:
        assert report["esp32_status"] == "NOT_USED_RAW_LD19_ONLY"
        assert not boot_checks
    else:
        assert report["horizontal_alignment_evidence"]["uncertainty_deg"] is None
        assert boot_checks == [None, "76543210FEDCBA98"]
    assert "qualification.json" in (tmp_path / "SHA256SUMS.txt").read_text()


def test_sweep_plot_from_raw_endpoints_preserves_missing_returns(tmp_path):
    raw = tmp_path / "scan_raw.jsonl"
    data = {"ranges": [1., "NaN", 3., "+Inf"], "range_min": .05, "range_max": 12.,
            "angle_min": 0., "angle_increment": math.pi / 2}
    original = json.dumps(data) + "\n"
    raw.write_text(original)
    destination = tmp_path / "raw_scan_sweep.svg"
    render(raw, destination)
    svg = destination.read_text()
    assert "1 scans · 2 plotted endpoints · 2 invalid or missing beams" in svg
    assert "Overview · radius 3.00 m" in svg and "Close view · radius 2.00 m" in svg
    assert svg.count('stroke-width="1.4"') == 2
    assert ET.parse(destination).getroot().tag.endswith("svg")
    assert raw.read_text() == original


@pytest.mark.parametrize("script", ["launch-live-from-laptop.sh", "live-on-pi.sh"])
def test_previous_mount_launcher_refuses_before_hardware(script):
    path = ROOT / "tools/diagnostics/step75_5a_tf_audit" / script
    result = subprocess.run(["bash", path, "self-body-attribution"], capture_output=True, text=True, timeout=3)
    assert result.returncode == 2 and "previous LD19 mount only" in result.stderr


def test_isolated_static_tf_and_raw_recorder_reject_duplicate(tmp_path, monkeypatch):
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

        def sweep_operator(processes, message, *, timeout_s):
            assert timeout_s is None
            if "START" in message:
                assert recorder.phase is None
                return "START"
            assert recorder.phase == "SWEEP"
            recorder.pump(processes, 2, lambda: recorder.scan_count == 4, "TEST_SCAN_TIMEOUT")
            return "STOP"

        monkeypatch.setattr(recorder, "prompt", sweep_operator)
        recorder.sweep(processes)
        assert recorder.phase is None and recorder.scan_count == 4 and not recorder.records
        phases = [json.loads(line)["phase"] for line in (tmp_path / "scan_raw.jsonl").read_text().splitlines()]
        assert phases == ["A", "A", "SWEEP", "SWEEP"]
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
