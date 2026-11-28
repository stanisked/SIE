"""Opt-in stationary ROS adapter around the replaceable self-body classifier."""
from collections import Counter
from copy import deepcopy
import json
import math
import time

from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from step75_6b.recorded_grid import Grid, planar_yaw
from .self_body_filter import FILTERED_TOPIC, POLICY, load_filter
from .self_body_scan import PROFILE, scan_record

MAX_SCANS = 2048
MAX_BEAMS = 8192


class FilterSession:
    def __init__(self, node, source):
        self.node = node
        self.evidence = node.evidence
        self.diagnostic = load_filter(source)
        self.publisher = node.create_publisher(LaserScan, FILTERED_TOPIC, qos_profile_sensor_data)
        self.counts = Counter()
        self.received = 0
        self.last_stamp = 0
        self.last_map = None
        self.active = True
        for profile in (PROFILE, POLICY):
            (self.evidence / profile.name).write_bytes(profile.read_bytes())

    def publish(self, message, receipt_ros_ns, gid):
        if gid != self.node.ld19_startup_gid:
            raise RuntimeError("SELF_BODY_RAW_AUTHORITY_UNVERIFIED")
        if self.received >= MAX_SCANS or max(len(message.ranges), len(message.intensities)) > MAX_BEAMS:
            raise RuntimeError("SELF_BODY_DIAGNOSTIC_BUFFER_LIMIT")
        record = scan_record(message, receipt_ros_ns, time.monotonic_ns())
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if stamp <= self.last_stamp:
            raise ValueError("SELF_BODY_NON_INCREASING_SOURCE_STAMP")
        _, audit = self.diagnostic.evaluate(record)
        filtered = deepcopy(message)
        for entry in audit["sector_beams"]:
            if entry["decision"] == "SUPPRESSED_PROVISIONAL_SELF_BODY":
                filtered.ranges[entry["beam_index"]] = math.nan
        for name, row in (("self_body_raw.jsonl", record), ("self_body_decisions.jsonl", audit)):
            with (self.evidence / name).open("a") as journal:
                journal.write(json.dumps(row, allow_nan=False) + "\n")
        self.publisher.publish(filtered)
        self.counts.update(audit["counts"])
        self.received += 1
        self.last_stamp = stamp

    def observe_map(self, message, record):
        origin = message.info.origin
        self.last_map = {
            **record,
            "origin": {"position_m": [origin.position.x, origin.position.y, origin.position.z],
                       "orientation_xyzw": [origin.orientation.x, origin.orientation.y,
                                            origin.orientation.z, origin.orientation.w]},
            "data": list(message.data),
        }

    def footprint_report(self):
        grid = Grid(self.last_map)
        grid.require_axis_aligned_costmap()
        transform = self.node.tf_buffer.lookup_transform("map", "base_link", Time(nanoseconds=grid.stamp)).transform
        t, q = transform.translation, transform.rotation
        if not math.isfinite(t.z) or abs(t.z) > 1e-7:
            raise ValueError("SELF_BODY_MAP_POSE_NONPLANAR")
        yaw = planar_yaw([q.x, q.y, q.z, q.w])
        pose = [t.x, t.y, yaw]
        cells = list(self.diagnostic.footprint.covered_cells(grid, pose))
        for cell in cells:
            cell["center_map_xy_m"] = grid.center(*cell["cell"])
        return {"map_stamp_ns": grid.stamp, "pose_map_xy_yaw": pose,
                "counts": dict(Counter(str(cell["occupancy"]) for cell in cells)), "cells": cells}
