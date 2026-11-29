"""Bounded stationary attribution recorder for the existing motor-off SLAM launcher."""
from collections import Counter
import hashlib
import json
import math
import select
import struct
import subprocess
import sys
import time

from step75_6b.recorded_grid import Footprint, Grid
from .self_body_attribution import (
    PHASES, ROI_CENTER, ROI_HALF, attribution_result, check_raster, phase_result,
    reconcile, require_setup, source_stamp, survey_scan,
)
from .self_body_scan import scan_record

CAPTURE_S = 8
TRANSITION_S = 60
MAX_SCANS = 4096
PARAMETERS = ("minimum_travel_distance", "check_min_dist_and_heading_precisely",
              "minimum_time_interval", "throttle_scans", "min_pass_through", "occupancy_threshold", "resolution")


def write(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


class AttributionSession:
    def __init__(self, node, source, setup_path, executable):
        self.node = node
        self.evidence = node.evidence
        self.executable = executable
        self.setup = require_setup(json.loads(setup_path.read_text()), source)
        self.observations = {}
        self.phase_data = {p: [] for p in PHASES}
        self.markers = []
        self.last_map = None
        self.snapshot_inputs = None
        self.mark("A", "baseline_target_removed_in_survey")
        write(self.evidence / "attribution_setup.json", self.setup)

    def mark(self, phase, action=None):
        row = {"phase": phase, "start_ros_ns": self.node.get_clock().now().nanoseconds,
               "start_monotonic_ns": time.monotonic_ns(), "operator_action": action}
        self.markers.append(row)
        with (self.evidence / "attribution_phases.jsonl").open("a") as journal:
            journal.write(json.dumps(row) + "\n")

    def scan(self, message, receipt, gid):
        if gid != self.node.ld19_startup_gid or len(self.observations) >= MAX_SCANS:
            raise ValueError("ATTRIBUTION_RAW_AUTHORITY_OR_BUFFER_LIMIT")
        if not 0 < len(message.ranges) <= 8192 or len(message.intensities) not in (0, len(message.ranges)):
            raise ValueError("ATTRIBUTION_RAW_BEAM_SHAPE_INVALID")
        raw = scan_record(message, receipt, time.monotonic_ns())
        ns = source_stamp(raw)
        if ns <= next(reversed(self.observations), 0):
            raise ValueError("ATTRIBUTION_RAW_SOURCE_ORDER_INVALID")
        phase = next((marker["phase"] for marker in reversed(self.markers)
                      if ns >= marker["start_ros_ns"]), "PRESTART")
        beams = survey_scan(raw, self.setup) if phase in PHASES else []
        self.observations[ns] = {"raw": raw, "phase": phase}
        if phase in PHASES:
            self.phase_data[phase].append(beams)
        with (self.evidence / "attribution_raw.jsonl").open("a") as journal:
            journal.write(json.dumps({"phase": phase, "publisher_endpoint_gid": gid.hex(),
                                      "candidate_beams": beams, **raw}, allow_nan=False) + "\n")

    def observe_map(self, message, record):
        p, q = message.info.origin.position, message.info.origin.orientation
        self.last_map = {**record, "origin": {"position_m": [p.x, p.y, p.z],
                         "orientation_xyzw": [q.x, q.y, q.z, q.w]}, "data": list(message.data)}

    def acquire(self, pump):
        def response(phase, command):
            self.mark("TRANSITION")
            print(command + f"  Type {phase} once clear of the scan plane. Type ABORT to stop.", flush=True)

            def ready():
                if not select.select([sys.stdin], [], [], 0)[0]:
                    return False
                if sys.stdin.readline().strip() != phase:
                    raise RuntimeError("ATTRIBUTION_OPERATOR_ABORTED_OR_INVALID_LABEL")
                return True

            pump(TRANSITION_S, ready, f"ATTRIBUTION_OPERATOR_TIMEOUT:{phase}")
            self.mark("TRANSITION", f"operator_label:{phase}")
            pump(1, None, None)
            self.mark(phase)
            pump(CAPTURE_S, None, None)

        print("Phase A: target absent. Keep the cart stationary throughout.", flush=True)
        pump(CAPTURE_S, None, None)
        response("B", "Install only the independently surveyed target at its marked position.")
        response("A2", "Remove the target and leave the surroundings as in A.")
        self.mark("AFTER_A2")

    def service(self, type_, path, request, pump, failure):
        client = self.node.create_client(type_, path)
        try:
            pump(5, client.service_is_ready, f"{failure}_UNAVAILABLE")
            future = client.call_async(request)
            pump(8, future.done, f"{failure}_TIMEOUT")
            result = future.result()
            if result is None:
                raise RuntimeError(f"{failure}_EMPTY")
            return result
        finally:
            self.node.destroy_client(client)

    def snapshot(self, pump):
        from rcl_interfaces.srv import GetParameters
        from slam_toolbox.srv import SerializePoseGraph

        request = GetParameters.Request()
        request.names = list(PARAMETERS)
        values = self.service(GetParameters, "/slam_toolbox/get_parameters", request, pump,
                              "ATTRIBUTION_PARAMETER_READBACK").values
        if [v.type for v in values] != [3, 1, 3, 2, 2, 3, 3]:
            raise ValueError("ATTRIBUTION_PARAMETER_TYPES_UNVERIFIED")
        params = dict(zip(PARAMETERS, (values[0].double_value, values[1].bool_value,
                      values[2].double_value, values[3].integer_value, values[4].integer_value,
                      values[5].double_value, values[6].double_value), strict=True))
        write(self.evidence / "attribution_mapper_parameters.json", params)
        if (params["minimum_travel_distance"] != .5 or params["check_min_dist_and_heading_precisely"]
                or params["throttle_scans"] != 1 or params["min_pass_through"] != 2
                or params["occupancy_threshold"] != .1 or params["minimum_time_interval"] != .5
                or params["resolution"] != .05):
            raise ValueError("ATTRIBUTION_MAPPER_GATE_DIFFERS_FROM_CAPTURE_C")
        if self.last_map is None:
            raise RuntimeError("ATTRIBUTION_MAP_MISSING")
        map_before = self.last_map
        write(self.evidence / "attribution_map_before.json", map_before)
        prefix = self.evidence / "attribution_accepted"
        request = SerializePoseGraph.Request()
        request.filename = str(prefix)
        started = self.node.get_clock().now().nanoseconds
        result = self.service(SerializePoseGraph, "/slam_toolbox/serialize_map", request, pump,
                              "ATTRIBUTION_SERIALIZE")
        snapshot_done = self.node.get_clock().now().nanoseconds
        write(self.evidence / "attribution_snapshot.json",
              {"request_ros_ns": started, "response_ros_ns": snapshot_done, "mapper_service_result": result.result})
        if result.result != result.RESULT_SUCCESS:
            raise RuntimeError("ATTRIBUTION_SERIALIZE_FAILED")
        pump(7, lambda: self.last_map["header_stamp_ns"] > snapshot_done, "ATTRIBUTION_POST_SNAPSHOT_MAP_TIMEOUT")
        map_after = self.last_map
        write(self.evidence / "attribution_map_after.json", map_after)
        return prefix, map_before, map_after, params

    def analyze(self, prefix, before, after, settings):
        def native(arguments, filename, *, stdin=None):
            output = subprocess.run([str(self.executable), str(prefix), *map(str, arguments)],
                                    input=stdin, text=True, capture_output=True, timeout=20)
            (self.evidence / filename).write_text(output.stdout + output.stderr)
            output.check_returncode()
            return output.stdout

        description = native([], "attribution_native_accepted.txt")
        accepted = reconcile(description, self.observations)
        write(self.evidence / "attribution_accepted_scans.json", accepted)
        if accepted[0]["phase"] != "A":
            raise ValueError("ATTRIBUTION_ACCEPTED_BASELINE_NOT_LABELLED")
        if f'PARAM {settings["min_pass_through"]} {settings["occupancy_threshold"]:.17g}' not in description.splitlines():
            raise ValueError("ATTRIBUTION_ARCHIVE_PARAMETERS_DISAGREE")
        grid = Grid(after)
        grid.require_axis_aligned_costmap()
        resolution = settings["resolution"]
        if struct.unpack("f", struct.pack("f", resolution))[0] != grid.resolution:
            raise ValueError("ATTRIBUTION_RESOLUTION_READBACK_MISMATCH")
        report = {"accepted_total": len(accepted), "accepted_by_phase": dict(Counter(a["phase"] for a in accepted)),
                  "native_reader_sha256": hashlib.sha256(self.executable.read_bytes()).hexdigest(),
                  "scan_counts": {p: phase_result(rows) for p, rows in self.phase_data.items()}}
        report["after_startup_input_tf_available_observer_scans"] = sum(
            stamp - accepted[0]["source_stamp_ns"] >= settings["minimum_time_interval"] * 1e9
            and row["input_tf"] == "AVAILABLE" for stamp, row in self.node.scans.items()
        )
        report["external_attribution"] = attribution_result(report["scan_counts"])
        pose = accepted[0]["corrected_body_pose_map"]
        h = ROI_HALF
        sx, sy = ROI_CENTER
        region = Footprint([(sx+h, sy+h), (sx-h, sy+h), (sx-h, sy-h), (sx+h, sy-h)])
        cover = [tuple(row["cell"]) for row in region.covered_cells(
            grid, pose, self.setup["registration_uncertainty_m"])]
        if not cover or any(grid.cell(*cell) is None for cell in cover):
            raise ValueError("ATTRIBUTION_SURVEY_REGION_OUTSIDE_MAP")
        center = (pose[0] + math.cos(pose[2])*sx - math.sin(pose[2])*sy,
                  pose[1] + math.sin(pose[2])*sx + math.cos(pose[2])*sy)
        center_cell = grid.index(*center)
        native_center = tuple(round_away((p - o) / resolution) for p, o in zip(center, grid.origin[:2]))
        # Include the Karto lattice cell for the world point even if its
        # index differs from the ROS cell containing that same point.
        cells = sorted(set(cover) | {native_center})
        raster = native([grid.width, grid.height, *grid.origin[:2], resolution, len(cells)],
                        "attribution_native_rays.txt", stdin="".join(f"{x} {y}\n" for x, y in cells))
        rays, totals = check_raster(raster, accepted, cells)
        stable = all(before[key] == after[key] for key in ("width", "height", "resolution_m", "origin", "data"))
        rows = []
        min_passes = settings["min_pass_through"]
        for (x, y), (passes, hits, value) in sorted(totals.items()):
            rows.append({"cell": [x, y], "published_occupancy": grid.cell(x, y),
                         "regenerated_occupancy": value, "passes": passes, "hits": hits,
                         "ray_visits": passes - hits,
                         "per_scan_rays": [{"karto_scan_id": scan["karto_scan_id"],
                                            "ray_visits": rays[(scan["karto_scan_id"], x, y)][0],
                                            "hits": rays[(scan["karto_scan_id"], x, y)][1]} for scan in accepted]})
        matches = all(row["published_occupancy"] == row["regenerated_occupancy"] for row in rows)
        passes, hits, code = totals[center_cell]
        return {**report, "corrected_anchor_pose_map": pose, "historical_roi_center_base_m": ROI_CENTER,
                "historical_roi_center_new_map_m": center, "center_ros_index": center_cell,
                "center_karto_lattice_index": native_center, "map_stable_around_snapshot": stable,
                "published_matches_accepted_raster_at_roi": matches, "roi_cells": rows,
                "stationary_gain_gate_effective_distance_m": math.sqrt(.8) * settings["minimum_travel_distance"],
                "mapper_integration": (
                    "INCONCLUSIVE_RASTER_OR_MAP_CHANGED" if not (stable and matches)
                    else "STATIONARY_UNDERCOVERAGE_REPRODUCED" if len(accepted) == 1 and
                    report["after_startup_input_tf_available_observer_scans"] >= 20 and
                    0 < passes <= min_passes and hits == 0 and code == -1
                    else "ACCEPTED_SCAN_COVERAGE_MEASURED_HISTORIC_UNKNOWN_NOT_REPRODUCED")}


def round_away(value):
    return math.floor(value + .5) if value >= 0 else math.ceil(value - .5)
