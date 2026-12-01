"""Evidence and operator phases for the opt-in, motor-off mapping diagnostic."""
import json
import math
import select
import sys
import time

INITIAL = "initial_stationary"
FORWARD = "manual_forward"
TURNS = "manual_turns"
FREE_ROUTE = "manual_route"
FINAL = "final_stationary"
MOVING = (FORWARD, TURNS)
STATIONARY_WINDOW_NS = 2_000_000_000
ODOM_FRESHNESS_NS = 350_000_000


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def xyz(vector):
    return [vector.x, vector.y, vector.z]


def quaternion(rotation):
    return [rotation.x, rotation.y, rotation.z, rotation.w]


def pose_fields(position, orientation):
    return {"position_m": xyz(position), "orientation_xyzw": quaternion(orientation)}


def finite_pose(pose):
    rotation = pose["orientation_xyzw"]
    return (all(map(math.isfinite, pose["position_m"] + rotation))
            and math.isclose(math.hypot(*rotation), 1.0, abs_tol=1e-5))


class ManualEvidence:
    def __init__(self, evidence, *, free_route=False):
        self.evidence = evidence
        self.free_route = free_route
        self.phase = None
        self.odom = {}
        self.map_trajectory = {}
        self.mapper_poses = []
        self.maps = []
        self.events = []
        self.last_odom_receipt_ns = None
        self.zero_since_ns = None
        self.stationary_pose = None
        self.initial_grid = None
        self.latest_grid = None
        self.final_grid = None
        self.finish_cutoff_ns = None
        self.complete = False

    def enter(self, phase, operator_action):
        self.phase = phase
        self.zero_since_ns = None
        self.stationary_pose = None
        self.events.append({
            "phase": phase, "operator_action": operator_action,
            "host_monotonic_ns": time.monotonic_ns(),
            "host_realtime_ns": time.time_ns(),
            "last_odom_stamp_ns": next(reversed(self.odom), None),
        })

    def odometry(self, message, receipt_ns):
        pose = pose_fields(message.pose.pose.position, message.pose.pose.orientation)
        speed = xyz(message.twist.twist.linear)
        turn_rate = xyz(message.twist.twist.angular)
        stamp = stamp_ns(message.header.stamp)
        if (message.header.frame_id, message.child_frame_id) != ("odom", "base_link"):
            return "MANUAL_ODOMETRY_FRAME_INVALID"
        if stamp <= next(reversed(self.odom), 0):
            return "MANUAL_ODOMETRY_NOT_INCREASING"
        if not finite_pose(pose) or not all(map(math.isfinite, speed + turn_rate)):
            return "MANUAL_ODOMETRY_NONFINITE_OR_INVALID"
        if self.phase in (None, INITIAL, FINAL):
            moving = (speed != [0, 0, 0] or turn_rate != [0, 0, 0]
                      or self.stationary_pose is not None and self.stationary_pose != pose)
            if moving:
                if not self.free_route:
                    return "MANUAL_STATIONARY_PHASE_MOVEMENT"
                self.stationary_pose = self.zero_since_ns = None
                if self.phase == FINAL:
                    self.finish_cutoff_ns = stamp
                    self.final_grid = None
            elif self.stationary_pose is None:
                self.stationary_pose = pose
                self.zero_since_ns = receipt_ns
        self.odom[stamp] = {
            "stamp_ns": stamp, "frame_id": "odom", "child_frame_id": "base_link",
            "phase": self.phase, "receipt_monotonic_ns": receipt_ns, **pose,
            "linear_m_s": speed, "angular_rad_s": turn_rate,
        }
        self.last_odom_receipt_ns = receipt_ns
        return None

    def stationary_ready(self, now_ns):
        return (self.zero_since_ns is not None
                and self.last_odom_receipt_ns - self.zero_since_ns >= STATIONARY_WINDOW_NS
                and now_ns - self.last_odom_receipt_ns <= ODOM_FRESHNESS_NS)

    def mapper_pose(self, message):
        pose = pose_fields(message.pose.pose.position, message.pose.pose.orientation)
        if not finite_pose(pose) or not all(map(math.isfinite, message.pose.covariance)):
            return "MANUAL_MAPPER_POSE_INVALID"
        self.mapper_poses.append({
            "stamp_ns": stamp_ns(message.header.stamp), "frame_id": message.header.frame_id,
            "phase_at_receipt": self.phase, **pose, "covariance": list(message.pose.covariance),
        })
        return None

    def scanned_map_pose(self, stamp, phase, transform):
        pose = pose_fields(transform.translation, transform.rotation)
        if not finite_pose(pose):
            return "MANUAL_TF_MAP_POSE_INVALID"
        self.map_trajectory[stamp] = {
            "scan_stamp_ns": stamp, "frame_id": "map", "child_frame_id": "base_link",
            "phase": phase, **pose,
        }
        return None

    def occupancy_grid(self, message, metadata):
        origin = pose_fields(message.info.origin.position, message.info.origin.orientation)
        cells = sum(count for value, count in metadata["cells_by_occupancy"].items() if value >= 0)
        if (not finite_pose(origin) or not math.isfinite(metadata["resolution_m"])
                or any(not -1 <= value <= 100 for value in metadata["cells_by_occupancy"])):
            return "MANUAL_OCCUPANCY_GRID_INVALID"
        record = {
            **metadata, "origin": origin, "phase_at_receipt": self.phase, "known_cells": cells,
            "known_area_m2": cells * metadata["resolution_m"] ** 2,
        }
        self.maps.append(record)
        self.latest_grid = {**record, "data": list(message.data)}
        if (self.phase == FINAL and self.finish_cutoff_ns is not None
                and metadata["header_stamp_ns"] > self.finish_cutoff_ns):
            self.final_grid = self.latest_grid
        return None

    def baseline_map_ready(self):
        return self.latest_grid is not None and self.latest_grid["known_cells"] > 0

    def write(self, scans, refusal):
        def dump_jsonl(name, rows):
            with (self.evidence / name).open("w") as output:
                for row in rows:
                    output.write(json.dumps(row, allow_nan=False) + "\n")

        dump_jsonl("manual_phase_events.jsonl", self.events)
        dump_jsonl("manual_odom_trajectory.jsonl", self.odom.values())
        dump_jsonl("manual_map_trajectory.jsonl", (self.map_trajectory[stamp] for stamp in sorted(self.map_trajectory)))
        dump_jsonl("manual_mapper_poses.jsonl", self.mapper_poses)
        dump_jsonl("manual_map_evolution.jsonl", self.maps)
        for name, grid in (("initial", self.initial_grid), ("final", self.final_grid)):
            if grid is not None:
                (self.evidence / f"{name}_occupancy_grid.json").write_text(
                    json.dumps(grid, allow_nan=False) + "\n"
                )
        if self.final_grid is None and self.latest_grid is not None:
            (self.evidence / "last_observed_occupancy_grid.json").write_text(
                json.dumps(self.latest_grid, allow_nan=False) + "\n"
            )

        forward = sum(row["phase"] == FORWARD and row["linear_m_s"][0] > 0 for row in self.odom.values())
        turning = sum(row["phase"] == TURNS and row["angular_rad_s"][2] != 0 for row in self.odom.values())
        moving_phases = (FREE_ROUTE,) if self.free_route else MOVING
        route_motion = sum(row["phase"] == FREE_ROUTE and any(row["linear_m_s"] + row["angular_rad_s"])
                           for row in self.odom.values())
        localized = {
            row["stamp_ns"] for row in self.mapper_poses
            if row["stamp_ns"] in self.map_trajectory and scans[row["stamp_ns"]]["phase"] in moving_phases
        }
        known_cells_delta = None
        if (self.initial_grid is not None and self.final_grid is not None
                and self.initial_grid["resolution_m"] == self.final_grid["resolution_m"]):
            known_cells_delta = self.final_grid["known_cells"] - self.initial_grid["known_cells"]
        if not self.complete and not refusal:
            refusal.append("MANUAL_PHASES_INCOMPLETE")
        if self.complete:
            if self.free_route and not route_motion:
                refusal.append("MANUAL_ROUTE_MOVEMENT_NOT_OBSERVED")
            if not self.free_route and (not forward or not turning):
                refusal.append("MANUAL_FORWARD_OR_TURN_EVIDENCE_MISSING")
            if not localized:
                refusal.append("MANUAL_SCAN_STAMPED_LOCALIZATION_MISSING")
            if not self.free_route and (known_cells_delta is None or known_cells_delta <= 0):
                refusal.append("MANUAL_KNOWN_MAP_COVERAGE_INCREASE_NOT_OBSERVED")
        phase_lookups = {}
        for phase in (INITIAL, *moving_phases, FINAL):
            records = [row for row in scans.values() if row["phase"] == phase]
            phase_lookups[phase] = {
                "scans": len(records),
                "scan_time_input_tf_available": sum(row["input_tf"] == "AVAILABLE" for row in records),
                "scan_time_full_chain": sum(bool(row["map_tf"]) for row in records),
            }
        if self.complete and any(phase_lookups[phase]["scan_time_full_chain"] == 0 for phase in moving_phases):
            refusal.append("MANUAL_MOTION_PHASE_SCAN_TIME_TF_MISSING")
        return {
            "manual_phases_complete": self.complete,
            "manual_forward_samples": forward,
            "manual_turning_samples": turning,
            **({"manual_route_motion_samples": route_motion} if self.free_route else {}),
            "manual_odom_poses": len(self.odom),
            "manual_map_frame_poses": len(self.map_trajectory),
            "manual_verified_motion_slam_poses": len(localized),
            "manual_initial_known_cells": self.initial_grid["known_cells"] if self.initial_grid else None,
            "manual_final_known_cells": self.final_grid["known_cells"] if self.final_grid else None,
            "manual_known_cells_delta": known_cells_delta,
            "manual_scan_tf_by_phase": phase_lookups,
        }


def run_operator_phases(check, pump):
    """Keep the existing ROS verifier spinning while the operator controls the cart."""
    manual = check.manual

    def await_command(command):
        if not select.select([sys.stdin], [], [], 0)[0]:
            return False
        response = sys.stdin.readline()
        if response.strip() == command:
            return True
        raise RuntimeError("MANUAL_TRIAL_ABORTED_OR_UNEXPECTED_ACTION")

    manual.enter(INITIAL, "begin_stationary_capture")
    print("Keep the cart stationary while the initial map and pose are captured.", flush=True)
    pump(30, lambda: manual.stationary_ready(time.monotonic_ns()) and manual.baseline_map_ready()
         and bool(check.pose_stamps) and bool(manual.map_trajectory),
         "MANUAL_STATIONARY_BASELINE_TIMEOUT")
    if manual.free_route:
        manual.initial_grid = manual.latest_grid
        manual.enter(FREE_ROUTE, "initial_map_ready")
        print("Initial map recorded. Move the cart slowly by hand, then stop and type DONE.", flush=True)
        pump(None, lambda: await_command("DONE"), None)
    else:
        print("Type GO before manually rolling forward along the planned clear indoor segment.", flush=True)
        pump(60, lambda: await_command("GO"), "MANUAL_GO_TIMEOUT")
        if not manual.stationary_ready(time.monotonic_ns()):
            raise RuntimeError("MANUAL_STATIONARY_BASELINE_STALE")
        manual.initial_grid = manual.latest_grid
        manual.enter(FORWARD, "GO")
        print("Manually roll forward, then stop and type TURN.", flush=True)
        pump(90, lambda: await_command("TURN"), "MANUAL_FORWARD_TIMEOUT")
        manual.enter(TURNS, "TURN")
        print("Manually make the planned slow turns, then stop and type DONE.", flush=True)
        pump(90, lambda: await_command("DONE"), "MANUAL_TURNS_TIMEOUT")
    manual.enter(FINAL, "DONE")
    manual.finish_cutoff_ns = next(reversed(manual.odom), 0)
    print("Keep the cart stationary while the final map is captured.", flush=True)
    pump(20, lambda: manual.stationary_ready(time.monotonic_ns()) and manual.final_grid is not None,
         "MANUAL_STATIONARY_FINISH_TIMEOUT")
    manual.complete = True
