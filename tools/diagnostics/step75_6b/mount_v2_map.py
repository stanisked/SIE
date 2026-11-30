"""Verify the Mount v2 recording and use its final map-frame axle pose."""
import hashlib
import json
import math
from pathlib import PurePosixPath
import re

if __package__:
    from .recorded_grid import GRID_NAME, Grid, planar_yaw, sha256
else:
    from recorded_grid import GRID_NAME, Grid, planar_yaw, sha256

SOURCE_V2 = "/home/elwis/.local/state/sie/evidence/step75_ld19_mount_v2_map_e5ggsg8p"
MAP_SHA256 = "beb80c7ca6626696a774f7b29d3364d0d8374bd773e54f05ce512ae608e29f3a"
FINAL = "final_stationary"
REQUIRED = {GRID_NAME, "qualification.json", "manual_map_trajectory.jsonl", "scan_timing.jsonl",
            "manual_phase_events.jsonl", "graph_shutdown.json"}


def verified_map(directory):
    raw = (directory / GRID_NAME).read_bytes()
    if sha256(raw) != MAP_SHA256:
        raise ValueError("V2_RECORDED_MAP_SHA256_MISMATCH")
    grid = Grid(json.loads(raw))
    grid.require_axis_aligned_costmap()
    return grid, raw


def verify_manifest(directory):
    data = (directory / "SHA256SUMS.txt").read_bytes()
    files = set()
    for line in data.decode().splitlines():
        match = re.fullmatch(r"([0-9a-f]{64})  (?:\./)?([A-Za-z0-9_.\-/]+)", line)
        if not match:
            raise ValueError("INVALID_V2_EVIDENCE_MANIFEST")
        digest, name = match.groups()
        relative = PurePosixPath(name)
        if (relative.is_absolute() or str(relative) != name or ".." in relative.parts
                or name in files or name == "SHA256SUMS.txt"
                or any((directory / part).is_symlink() for part in (relative, *relative.parents))
                or not (directory / relative).is_file()):
            raise ValueError(f"UNSAFE_OR_DUPLICATE_V2_MANIFEST_PATH:{name}")
        with (directory / relative).open("rb") as stream:
            if hashlib.file_digest(stream, "sha256").hexdigest() != digest:
                raise ValueError(f"V2_EVIDENCE_CHECKSUM_MISMATCH:{name}")
        files.add(name)
    if not REQUIRED <= files:
        raise ValueError("INCOMPLETE_V2_MAPPING_EVIDENCE")
    return data, len(files)


def rows(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def final_pose(directory, stamp):
    finish, = (row["last_odom_stamp_ns"] for row in rows(directory / "manual_phase_events.jsonl")
               if row["phase"] == FINAL and row["operator_action"] == "DONE")
    if type(finish) is not int or not 0 < finish < stamp:
        raise ValueError("V2_FINAL_GRID_NOT_AFTER_DONE")
    timings = set()
    for row in rows(directory / "scan_timing.jsonl"):
        map_tf = row.get("map_tf")
        if (row["phase"] == FINAL and row["input_tf"] == "AVAILABLE"
                and (map_tf is True or (type(map_tf) is int and map_tf == 1))):
            timings.add(row["header_stamp_ns"])
    candidates = [row for row in rows(directory / "manual_map_trajectory.jsonl")
                  if row["phase"] == FINAL and finish < row["scan_stamp_ns"] <= stamp
                  and row["scan_stamp_ns"] in timings]
    if not candidates:
        raise ValueError("V2_FINAL_MAP_FRAME_POSE_UNAVAILABLE")
    when = max(row["scan_stamp_ns"] for row in candidates)
    selected, = (row for row in candidates if row["scan_stamp_ns"] == when)
    position = selected["position_m"]
    if (selected["frame_id"] != "map" or selected["child_frame_id"] != "base_link"
            or len(position) != 3 or not all(map(math.isfinite, position)) or abs(position[2]) > 1e-7):
        raise ValueError("V2_FINAL_MAP_FRAME_POSE_INVALID")
    pose = (*position[:2], planar_yaw(selected["orientation_xyzw"]))
    return pose, {"frame_id": "map", "child_frame_id": "base_link", "pose_xy_yaw": pose,
                  "pose_stamp_ns": when, "map_stamp_ns": stamp, "map_minus_pose_ns": stamp - when,
                  "selection": ("EXACT_FINAL_MAP_STAMP" if when == stamp
                                else "LAST_TF_VERIFIED_FINAL_STATIONARY_POSE_AT_OR_BEFORE_MAP")}


def verify_release(deployment):
    graph = json.loads((deployment / "graph-after-ld19.json").read_text())
    owners = json.loads((deployment / "device-owners-after-shutdown.json").read_text())
    lidar = [name for name in owners if name.startswith("/dev/serial/by-id/")]
    if (graph["result"] != "EMPTY" or graph["foreign_nodes"] or graph["publishers"]
            or graph["effective_ros_domain_id"] != 196 or len(lidar) != 1
            or set(owners) != {"/dev/ttyAMA0", *lidar} or any(value != [] for value in owners.values())):
        raise ValueError("V2_FINAL_DRIVER_OR_DEVICE_RELEASE_UNVERIFIED")
    return {"status": "VERIFIED_FROM_OPERATOR_ASSOCIATED_DEPLOYMENT", "deployment": deployment.name,
            "device_owners": owners, "graph": graph["result"]}


def recorded_inputs(directory, deployment=None):
    grid, raw = verified_map(directory)
    manifest, count = verify_manifest(directory)
    summary = json.loads((directory / "qualification.json").read_text())
    graph = json.loads((directory / "graph_shutdown.json").read_text())
    if (summary["mode"] != "ld19-mount-v2-map" or summary["result"] != "PASS"
            or summary["manual_phases_complete"] is not True or summary["refusal_reasons"]
            or summary["navigation_admitted"] is not False or summary["powered_motion_authorized"] is not False
            or summary["uart_owners_after_shutdown"] != []
            or any(publishers for topic, publishers in graph.items() if topic != "/sie/lidar/scan_raw")
            or grid.source["phase_at_receipt"] != FINAL):
        raise ValueError("V2_MAPPING_OR_WHEEL_UART_SHUTDOWN_UNVERIFIED")
    pose, provenance = final_pose(directory, grid.stamp)
    provenance.update(manifest_sha256=sha256(manifest), checksummed_files=count,
                      release=verify_release(deployment) if deployment else {"status": "LD19_RELEASE_LOG_UNAVAILABLE"})
    return grid, raw, manifest, pose, provenance


def route_candidates(grid, footprint, start, limit=12):
    blocked = footprint.blocked(grid, start)
    if blocked:
        raise ValueError(f"V2_RECORDED_START_FOOTPRINT_BLOCKED:{blocked}")
    result = []
    for distance in (1.0, 0.75, 0.5, 1.25, 1.5):
        for degrees in (0, 15, -15, 30, -30, 60, -60, 90, -90, 135, -135, 180):
            yaw = math.remainder(start[2] + math.radians(degrees), math.tau)
            goal = (start[0] + distance * math.cos(yaw), start[1] + distance * math.sin(yaw), yaw)
            if footprint.sweep(grid, [start, goal]) is None:
                result.append((start, goal))
                if len(result) == limit:
                    return result
    return result
