"""Bounded, stationary LD19 capture. No wheel adapter, mapper, planner or publisher."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import rclpy

from step75_5a_slam import (
    Check, Processes, SCAN, json_file, ld19_endpoint_status, startup_graph, wait_for_ld19,
)
from step75_5b_startup import verify_startup
from .self_body_scan import FOOTPRINT_PATH, PROFILE, analyze, json_number, load_column

TARGET = 60
CAPTURE_TIMEOUT_S = 12
MAX_BEAMS = 8192


class Capture(Check):
    def __init__(self, evidence):
        super().__init__("scan-capture", None, evidence, None)
        self.capturing = False
        self.records = []

    def on_scan(self, message):
        if not self.capturing:
            super().on_scan(message)
            return
        if len(self.records) >= TARGET or self.failure:
            return
        if max(len(message.ranges), len(message.intensities)) > MAX_BEAMS:
            self.refuse("LD19_SCAN_OVERSIZED")
            return
        record = {
            "header": {"frame_id": message.header.frame_id,
                       "stamp": {"sec": message.header.stamp.sec, "nanosec": message.header.stamp.nanosec}},
            "receipt_ros_ns": self.get_clock().now().nanoseconds, "receipt_monotonic_ns": time.monotonic_ns(),
            "ranges": [json_number(value) for value in message.ranges],
            "intensities": [json_number(value) for value in message.intensities],
        }
        for field in ("angle_min", "angle_max", "angle_increment", "time_increment", "scan_time",
                      "range_min", "range_max"):
            record[field] = json_number(getattr(message, field))
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        prior = self.records[-1]["header"]["stamp"] if self.records else None
        self.records.append(record)
        if prior is not None and stamp <= (prior["sec"], prior["nanosec"]):
            self.refuse("LD19_NON_INCREASING_SCAN_HEADER")
        elif stamp <= (0, 0):
            self.refuse("LD19_INVALID_SCAN_HEADER")

    def capture(self):
        wait_for_ld19(self, Processes(self.evidence))
        deadline = time.monotonic() + CAPTURE_TIMEOUT_S
        self.capturing = True
        try:
            while True:
                phase, gid, _ = ld19_endpoint_status(self, self.get_publishers_info_by_topic(SCAN))
                if phase != "PUBLISHER_VERIFIED" or gid != self.ld19_startup_gid:
                    raise RuntimeError(f"LD19_CAPTURE_AUTHORITY_UNVERIFIED:{phase}")
                if self.failure:
                    raise RuntimeError(self.failure)
                if len(self.records) == TARGET:
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError("LD19_CAPTURE_TIMEOUT")
                rclpy.spin_once(self, timeout_sec=min(0.05, remaining))
        finally:
            self.capturing = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    if (os.environ.get("ROS_DISTRO") != "jazzy" or os.environ.get("ROS_DOMAIN_ID") != "196"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        parser.error("Use the isolated Jazzy scan-capture launcher")
    evidence = args.evidence
    check = None
    boot = None
    profile = None
    summary = {
        "mode": "STATIONARY_LD19_RAW_SCAN_CAPTURE", "topic": SCAN, "target_scans": TARGET,
        "capture_timeout_s": CAPTURE_TIMEOUT_S, "navigation_admitted": False, "powered_motion_authorized": False,
        "physical_ld19_acquisition_time": "UNKNOWN", "header_provenance": "DRIVER_CONVERSION_HOST_ROS_TIME",
        "refusals": [],
    }
    try:
        geometry = PROFILE.read_bytes()
        profile = load_column(geometry, (args.source / FOOTPRINT_PATH).read_bytes())
        (evidence / PROFILE.name).write_bytes(geometry)
        summary.update(profile_id=profile.profile_id, geometry_sha256=profile.sha256)
        _, status = verify_startup(args.source, evidence / "status_before.json")
        boot = status["boot_session_id"]
        summary["boot_session_id"] = boot
        rclpy.init(args=[])
        check = Capture(evidence)
        check.capture()
    except (Exception, KeyboardInterrupt) as exc:
        summary["refusals"].append(str(exc) or type(exc).__name__)
    finally:
        records = check.records if check is not None else []
        if check is not None:
            try:
                if rclpy.ok():
                    json_file(evidence / "graph_capture_end.json", startup_graph(check))
            except Exception as exc:
                summary["refusals"].append(f"LD19_FINAL_GRAPH_UNVERIFIED:{exc}")
            finally:
                check.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        if boot is not None:
            try:
                verify_startup(args.source, evidence / "status_after.json", boot)
                summary["boot_session_unchanged"] = True
            except (Exception, KeyboardInterrupt) as exc:
                summary["refusals"].append(f"POST_CAPTURE_STATUS:{exc}")
        with (evidence / "scan_raw.jsonl").open("w") as journal:
            for record in records:
                journal.write(json.dumps(record, allow_nan=False) + "\n")
        if profile is not None and records:
            try:
                json_file(evidence / "self_body_comparison.json", analyze(records, profile))
            except (KeyError, TypeError, ValueError) as exc:
                summary["refusals"].append(f"COLLECTION_ANALYSIS_REFUSED:{exc}")
        summary["scans_recorded"] = len(records)
        summary["result"] = "CAPTURE_COMPLETE" if not summary["refusals"] else "REFUSED"
        json_file(evidence / "qualification.json", summary)
        with (evidence / "SHA256SUMS.txt").open("w") as manifest:
            for path in sorted(evidence.glob("*")):
                if path.is_file() and path.name != "SHA256SUMS.txt":
                    manifest.write(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.name}\n")
        print(json.dumps(summary), flush=True)
    return int(bool(summary["refusals"]))


if __name__ == "__main__":
    raise SystemExit(main())
