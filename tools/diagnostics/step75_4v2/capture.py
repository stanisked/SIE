"""Isolated mounted LD19 motor-off qualification. Raw scans and one diagnostic static TF."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import select
import signal
import sys
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time

from step75_5a_slam import (
    Check, LD19, MOUNT_EDGE, Processes, SCAN, json_file, ld19_endpoint_status, mount_command, resolved_owner,
    stamp_ns, startup_graph, wait_for_ld19,
)
from step75_5b_startup import verify_startup
from step75_6c.self_body_scan import FOOTPRINT_PATH, scan_record

from .qualification import (
    HISTORICAL_PROFILE, OPEN_SCANS, PROFILE, SECTOR_SCANS, SECTORS, disposition,
    open_baseline, sector_result, target_angular_support, target_placement, validate_profile, validate_survey,
)

PROMPT_TIMEOUT_S = 45
CAPTURE_TIMEOUT_S = 12


class Recorder(Check):
    def __init__(self, mount, evidence):
        super().__init__("ld19-mount-v2", mount, evidence, None)
        self.authority = "/" + mount["proposed_diagnostic_authority_node"]
        self.tf_gid = None
        self.tf_receipts = []
        self.phase = None
        self.phase_stamp_ns = 0
        self.records = []
        self.phase_limit = 0
        self.scan_count = 0
        self.previous_stamp = 0

    def on_static(self, message, info):
        if (len(message.transforms) != 1 or
                (message.transforms[0].header.frame_id, message.transforms[0].child_frame_id) != MOUNT_EDGE):
            self.refuse("UNEXPECTED_STATIC_TF_EDGE")
            return
        t = message.transforms[0].transform
        actual = [t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]
        expected = [*self.mount["translation_xyz_m"], 0, 0, 0, 1]
        if not all(math.isclose(a, b, rel_tol=0, abs_tol=1e-9) for a, b in zip(actual, expected)):
            self.refuse("STATIC_TF_VALUE_MISMATCH")
        self.tf_receipts.append({"stamp_ns": stamp_ns(message.transforms[0].header.stamp),
                                 "receipt_monotonic_ns": time.monotonic_ns(), "xyz_quaternion": actual})

    def on_tf(self, message, info):
        self.refuse("UNEXPECTED_DYNAMIC_TF")

    def on_scan(self, message):
        if self.phase is None:
            super().on_scan(message)
            return
        if self.failure or (self.phase_limit is not None and len(self.records) >= self.phase_limit):
            return
        ns = stamp_ns(message.header.stamp)
        now = self.get_clock().now().nanoseconds
        if ns < self.phase_stamp_ns:
            return
        if (message.header.frame_id != MOUNT_EDGE[1] or ns <= self.previous_stamp or abs(now - ns) > 2_000_000_000
                or not 0 < len(message.ranges) <= 8192 or len(message.intensities) not in (0, len(message.ranges))):
            self.refuse("INVALID_MOUNT_V2_SCAN_HEADER_OR_BEAM_SHAPE")
            return
        self.previous_stamp = ns
        raw = scan_record(message, now, time.monotonic_ns())
        row = {"phase": self.phase, "stamp_ns": ns, "publisher_gid": self.ld19_startup_gid.hex(), **raw}
        with (self.evidence / "scan_raw.jsonl").open("a") as journal:
            journal.write(json.dumps(row, allow_nan=False) + "\n")
        self.scan_count += 1
        if self.phase_limit is not None:
            self.records.append(row)

    def verify_graph(self, *, static_required):
        phase, gid, _ = ld19_endpoint_status(self, self.get_publishers_info_by_topic(SCAN))
        if phase != "PUBLISHER_VERIFIED" or gid != self.ld19_startup_gid:
            raise RuntimeError(f"LD19_CAPTURE_AUTHORITY_UNVERIFIED:{phase}")
        for topic in ("/tf", "/map", "/odom", "/cmd_vel", "/sie/lidar/scan_environment"):
            if self.endpoints(topic):
                raise RuntimeError(f"FORBIDDEN_PUBLISHER:{topic}")
        static = self.endpoints("/tf_static")
        if not static and not static_required:
            return False
        if not static_required and len(static) == 1 and not resolved_owner(static[0]):
            return False
        if len(static) != 1 or self.names("/tf_static") != [self.authority]:
            raise RuntimeError("STATIC_TF_AUTHORITY_CONFLICT")
        candidate = bytes(static[0].endpoint_gid)
        if not any(candidate) or (self.tf_gid is not None and self.tf_gid != candidate):
            raise RuntimeError("STATIC_TF_AUTHORITY_CHANGED_OR_UNKNOWN")
        self.tf_gid = candidate
        nodes = {ns.rstrip("/") + "/" + name for name, ns in self.get_node_names_and_namespaces()}
        if nodes - {LD19, self.authority, self.get_fully_qualified_name()}:
            raise RuntimeError("UNEXPECTED_NODE_IN_MOUNT_V2_DOMAIN")
        return True

    def pump(self, processes, duration, condition, timeout, *, startup=False):
        deadline = None if duration is None else time.monotonic() + duration
        while deadline is None or time.monotonic() < deadline:
            processes.check()
            if self.failure:
                raise RuntimeError(self.failure)
            connected = self.verify_graph(static_required=not startup)
            if connected and condition():
                return
            wait = .05 if deadline is None else max(0, min(.05, deadline - time.monotonic()))
            rclpy.spin_once(self, timeout_sec=wait)
        if timeout:
            raise RuntimeError(timeout)

    def prompt(self, processes, message, *, timeout_s=PROMPT_TIMEOUT_S):
        print(message, flush=True)
        response = None

        def ready():
            nonlocal response
            if select.select([sys.stdin], [], [], 0)[0]:
                response = sys.stdin.readline(1024).strip()
                return True
            return False

        self.pump(processes, timeout_s, ready, "MOUNT_V2_OPERATOR_TIMEOUT" if timeout_s is not None else None)
        if not response or response == "ABORT":
            raise KeyboardInterrupt("MOUNT_V2_OPERATOR_ABORTED")
        return response

    def acquire(self, processes, label, count, placement=None):
        self.pump(processes, 1, lambda: False, None)
        self.records = []
        self.phase_limit = count
        self.phase_stamp_ns = self.get_clock().now().nanoseconds
        self.phase = label
        with (self.evidence / "phase_events.jsonl").open("a") as journal:
            journal.write(json.dumps({"phase": label, "target_placement": placement,
                                      "start_ros_ns": self.phase_stamp_ns, "start_monotonic_ns": time.monotonic_ns()}) + "\n")
        try:
            self.pump(processes, CAPTURE_TIMEOUT_S, lambda: len(self.records) == count, "MOUNT_V2_SCAN_TIMEOUT")
            return self.records
        finally:
            self.phase = None

    def sweep(self, processes):
        if self.prompt(processes, "Place the target at your starting point. Type START to record.",
                       timeout_s=None) != "START":
            raise ValueError("EXPECTED_START")
        self.phase_limit = None
        self.records = []
        self.phase_stamp_ns = self.get_clock().now().nanoseconds
        self.phase = "SWEEP"
        (self.evidence / "scan_raw.jsonl").touch()
        try:
            if self.prompt(processes, "Recording. Move the target all the way around the stationary robot. Type STOP to finish.",
                           timeout_s=None) != "STOP":
                raise ValueError("EXPECTED_STOP")
        finally:
            self.phase = None


def run(recorder, processes, survey, summary):
    wait_for_ld19(recorder, processes)
    if recorder.names("/tf") or recorder.names("/tf_static"):
        raise RuntimeError("TF_DOMAIN_ALREADY_OCCUPIED")
    command = mount_command(recorder.mount)
    command[-1] = f"__node:={recorder.authority.lstrip('/')}"
    processes.start("static", command)
    recorder.pump(processes, 8, lambda: bool(recorder.tf_receipts) and all(
        recorder.tf_buffer.can_transform(target, source, Time()) for target, source in
        (MOUNT_EDGE, MOUNT_EDGE[::-1])), "CANDIDATE_TF_NOT_CONNECTED", startup=True)
    for target, source in (MOUNT_EDGE, MOUNT_EDGE[::-1]):
        transform = recorder.tf_buffer.lookup_transform(target, source, Time()).transform
        xyz = transform.translation
        want = recorder.mount["translation_xyz_m"]
        expected = want if target == MOUNT_EDGE[0] else [-value for value in want]
        if not all(math.isclose(a, b, rel_tol=0, abs_tol=1e-9) for a, b in zip((xyz.x, xyz.y, xyz.z), expected)):
            raise RuntimeError("CANDIDATE_TF_LOOKUP_VALUE_MISMATCH")
    summary["static_tf_authority"] = {"node": recorder.authority, "gid": recorder.tf_gid.hex(),
                                      "verified_edges": [MOUNT_EDGE, MOUNT_EDGE[::-1]]}
    json_file(recorder.evidence / "graph_active.json", startup_graph(recorder))
    if survey is None:
        recorder.sweep(processes)
        return
    baselines, sectors = summary["open_baselines"], summary["sectors"]
    if recorder.prompt(processes, "Remove the target, clear the surveyed ring and enter A (or ABORT).") != "A":
        raise ValueError("EXPECTED_PHASE_A")
    baselines.append(open_baseline(recorder.acquire(processes, "A", OPEN_SCANS)))
    for sector in range(SECTORS):
        response = recorder.prompt(processes, f"Place target at {sector * 30}° and step clear. Enter "
                                   f"{sector} RANGE_M BEARING_ERROR_DEG_OR_UNKNOWN (or ABORT).")
        index, *values = response.split()
        if index != str(sector) or len(values) != 2:
            raise ValueError("EXPECTED_SECTOR_AND_SURVEYED_PLACEMENT")
        bearing = None if values[1].upper() == "UNKNOWN" else float(values[1])
        placement = target_placement((float(values[0]), bearing))
        target_angular_support(placement, survey)
        sectors[sector] = sector_result(recorder.acquire(processes, f"S{sector:02d}", SECTOR_SCANS, placement),
                                        sector, placement, survey)
    if recorder.prompt(processes, "Remove the target, clear the surveyed ring and enter A2 (or ABORT).") != "A2":
        raise ValueError("EXPECTED_PHASE_A2")
    baselines.append(open_baseline(recorder.acquire(processes, "A2", OPEN_SCANS)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("source", "evidence", "profile"):
        parser.add_argument(name, type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("survey", type=Path, nargs="?")
    mode.add_argument("--sweep", action="store_true")
    args = parser.parse_args()
    if (os.environ.get("ROS_DISTRO") != "jazzy" or os.environ.get("ROS_DOMAIN_ID") != "196"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or not sys.stdin.isatty()):
        parser.error("Use the isolated interactive Jazzy mount-v2 launcher")
    processes = Processes(args.evidence)
    summary = {"mode": "LD19_MOUNT_V2_RAW_SWEEP" if args.sweep else "LD19_MOUNT_V2_MOTOR_OFF",
               "topic": SCAN,
               "physical_ld19_acquisition_time": "UNKNOWN", "missing_returns": "UNKNOWN",
               "suppression_enabled": False, "navigation_admitted": False, "powered_motion_authorized": False,
               "refusals": []}
    recorder, boot = None, None
    cancelled = False

    def cancel(signum, _frame):
        raise KeyboardInterrupt(signal.Signals(signum).name)

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, cancel)
    try:
        data = args.profile.read_bytes()
        previous = (args.source / FOOTPRINT_PATH.with_name(HISTORICAL_PROFILE)).read_bytes()
        mount = validate_profile(json.loads(data), json.loads(previous), previous)
        (args.evidence / PROFILE).write_bytes(data)
        summary["profile_sha256"] = hashlib.sha256(data).hexdigest()
        survey = None
        if not args.sweep:
            survey = validate_survey(json.loads(args.survey.read_text()))
            json_file(args.evidence / "physical_survey.json", survey)
            summary.update(open_baselines=[], sectors={}, horizontal_alignment_evidence={
                "source": "OPERATOR_WATER_LEVEL_CHECK", "pitch_deg": survey["pitch_deg"],
                "roll_deg": survey["roll_deg"], "uncertainty_deg": survey["level_uncertainty_deg"],
            })
        summary["angular_coverage_evidence"] = "TALL_TARGET_RAW_SCAN"
        summary["optical_plane_height_independently_verified"] = False
        if args.sweep:
            summary["esp32_status"] = "NOT_USED_RAW_LD19_ONLY"
        else:
            _, status = verify_startup(args.source, args.evidence / "status_before.json")
            boot = status["boot_session_id"]
            summary["boot_session_id"] = boot
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        recorder = Recorder(mount, args.evidence)
        run(recorder, processes, survey, summary)
    except KeyboardInterrupt as error:
        cancelled = True
        summary["refusals"].append(f"MOUNT_V2_CANCELLED:{error}")
    except Exception as error:
        summary["refusals"].append(f"{type(error).__name__}:{error}")
    finally:
        # Keep a repeated terminal interrupt from abandoning the bounded teardown.
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        if recorder is not None:
            summary["scans_recorded"] = recorder.scan_count
            try:
                json_file(args.evidence / "static_tf_receipts.json", recorder.tf_receipts)
                if rclpy.ok():
                    json_file(args.evidence / "graph_before_shutdown.json", startup_graph(recorder))
            except (Exception, KeyboardInterrupt) as error:
                summary["refusals"].append(f"FINAL_GRAPH_OR_RECEIPTS_UNVERIFIED:{error}")
            try:
                recorder.destroy_node()
            except (Exception, KeyboardInterrupt) as error:
                summary["refusals"].append(f"RECORDER_SHUTDOWN_UNVERIFIED:{error}")
        summary["shutdown"] = processes.stop()
        if any(result["signals"] != ["SIGINT"] or result["exit_code"] not in (0, -signal.SIGINT)
               for result in summary["shutdown"].values()):
            summary["refusals"].append("STATIC_TF_SHUTDOWN_UNVERIFIED")
        if rclpy.ok():
            rclpy.try_shutdown()
        if boot is not None:
            try:
                verify_startup(args.source, args.evidence / "status_after.json", boot)
                summary["boot_session_unchanged"] = True
            except (Exception, KeyboardInterrupt) as error:
                summary["refusals"].append(f"POST_CAPTURE_STATUS:{error}")
        success = "RECORDED" if args.sweep else "PASS_STATIC_MOTOR_OFF_MOUNT_DIAGNOSTIC"
        summary["result"] = ("CANCELLED" if cancelled else "BLOCKED" if summary["refusals"] else
                             success if args.sweep else disposition(summary["open_baselines"], summary["sectors"]))
        json_file(args.evidence / "qualification.json", summary)
        with (args.evidence / "SHA256SUMS.txt").open("w") as manifest:
            for path in sorted(args.evidence.glob("*")):
                if path.is_file() and path.name != "SHA256SUMS.txt":
                    with path.open("rb") as stream:
                        digest = hashlib.file_digest(stream, "sha256").hexdigest()
                    manifest.write(f"{digest}  {path.name}\n")
        print(json.dumps({"result": summary["result"], "evidence": str(args.evidence),
                          "refusals": summary["refusals"]}, sort_keys=True), flush=True)
    return 130 if cancelled else int(summary["result"] != success)


if __name__ == "__main__":
    raise SystemExit(main())
