"""Run Nav2 Planner Server against the qualified stationary live graph."""
import json
import math
from pathlib import Path
import select
import sys
import time

from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.msg import State, Transition
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
import yaml

from step75_5a_slam import MAP_EDGE, MAPPER, MOUNT_EDGE, ODOM_EDGE, spin, stamp_ns
from step75_6b.diagnostic import (
    COSTMAP, COSTMAP_NODE, costmap_matches, effective_config, evaluate_path,
    graph, json_file, lifecycle_state, raw_costmap, submit, transition,
    verify_parameters, xyz, xyzw,
)
from step75_6b.recorded_grid import Footprint, Grid, planar_yaw, sha256
from step75_6b.review_plot import render
from .planning_evidence import NS, POSE_AGE_NS, fresh, localization_support, pose_change, stationary_goals


def grid_fingerprint(grid):
    fields = {name: grid.source[name] for name in ("width", "height", "resolution_m", "origin", "frame", "data")}
    return sha256(json.dumps(fields, separators=(",", ":"), sort_keys=True).encode())


def sole_publisher(node, topic, owner):
    endpoints = node.endpoints(topic)
    if (len(endpoints) != 1
            or endpoints[0].node_namespace.rstrip("/") + "/" + endpoints[0].node_name != owner
            or not any(endpoints[0].endpoint_gid)):
        raise RuntimeError(f"LIVE_PUBLISHER_AUTHORITY_UNVERIFIED:{topic}")
    return bytes(endpoints[0].endpoint_gid).hex()


def check_live_authorities(snapshot):
    for topic, endpoints in snapshot["publishers"].items():
        if endpoints and (topic in {"/map_updates", "/clock"}
                          or any(part.startswith("cmd_vel") for part in topic.split("/"))
                          or any(ep["type"] in ("geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped")
                                 for ep in endpoints)):
            raise RuntimeError(f"UNEXPECTED_LIVE_PUBLISHER:{topic}")


class LiveInputs:
    def __init__(self, check, map_interval):
        self.check = check
        self.map_age_ns = int((2 * map_interval + 2) * NS)
        self.grid = None
        self.map_gid = sole_publisher(check, "/map", MAPPER)
        self.map_info = None
        self.map_version = 0
        self.cost = None
        self.cost_receipt = 0
        self.cost_gid = None
        self.last_tf_checkpoint_ns = 0
        self.latched = QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        check.create_subscription(OccupancyGrid, "/map", self.receive_map, self.latched)

    def receive_map(self, message):
        try:
            if sole_publisher(self.check, "/map", MAPPER) != self.map_gid:
                raise RuntimeError("LIVE_MAP_PUBLISHER_CHANGED")
            stamp = stamp_ns(message.header.stamp)
            received = self.check.get_clock().now().nanoseconds
            if not fresh(received, stamp, self.map_age_ns):
                raise ValueError("MAP_STAMP_STALE_OR_FUTURE")
            grid = Grid({
                "width": message.info.width, "height": message.info.height, "resolution_m": message.info.resolution,
                "origin": {"position_m": xyz(message.info.origin.position),
                           "orientation_xyzw": xyzw(message.info.origin.orientation)},
                "frame": message.header.frame_id, "header_stamp_ns": stamp,
                "map_load_time_ns": stamp_ns(message.info.map_load_time), "data": list(message.data),
            })
            grid.require_axis_aligned_costmap()
            if self.grid is not None and grid.stamp < self.grid.stamp:
                raise ValueError("LIVE_MAP_STAMP_REGRESSED")
            digest = grid_fingerprint(grid)
            if self.map_info is None or digest != self.map_info["map_content_sha256"]:
                self.map_version += 1
            self.grid = grid
            self.map_info = {
                "publisher": MAPPER, "publisher_endpoint_gid": self.map_gid, "header_stamp_ns": stamp,
                "receipt_ros_ns": received, "receipt_monotonic_ns": time.monotonic_ns(),
                "map_content_sha256": digest, "observed_content_version": self.map_version,
            }
        except (RuntimeError, ValueError) as exc:
            self.check.refuse(f"LIVE_MAP_INVALID:{exc}")

    def receive_cost(self, message):
        self.cost = raw_costmap(message)
        self.cost_receipt = time.monotonic_ns()

    def matched_cost(self, *, after=0):
        if self.grid is None or self.cost_receipt <= after:
            return False
        now = self.check.get_clock().now().nanoseconds
        if (not fresh(now, self.grid.stamp, self.map_age_ns)
                or not fresh(time.monotonic_ns(), self.map_info["receipt_monotonic_ns"], self.map_age_ns)
                or not fresh(now, self.cost["stamp_ns"], 2 * NS)
                or not fresh(time.monotonic_ns(), self.cost_receipt, 2 * NS)):
            return False
        return costmap_matches(self.grid, self.cost)

    def authorities(self, *, planner):
        if sole_publisher(self.check, "/map", MAPPER) != self.map_gid:
            raise RuntimeError("LIVE_MAP_PUBLISHER_CHANGED")
        snapshot = graph(self.check)
        check_live_authorities(snapshot)
        if planner:
            gid = sole_publisher(self.check, COSTMAP, COSTMAP_NODE)
            if self.cost_gid and self.cost_gid != gid:
                raise RuntimeError("LIVE_COSTMAP_PUBLISHER_CHANGED")
            self.cost_gid = gid
            if snapshot["subscribers"].get("/map", []).count(COSTMAP_NODE) != 1:
                raise RuntimeError("LIVE_COSTMAP_MAP_SUBSCRIPTION_UNVERIFIED")
        return snapshot

    def localization(self):
        check = self.check
        now = check.get_clock().now().nanoseconds
        if not check.wheel_ready or not fresh(now, check.last_wheel_stamp, POSE_AGE_NS):
            return None
        monotonic = time.monotonic_ns()
        if monotonic - self.last_tf_checkpoint_ns >= 100_000_000:
            for topic in ("/tf", "/tf_static"):
                check.remember_tf_endpoints(topic)
            check.reconcile_native_tf(final=False)
            self.last_tf_checkpoint_ns = monotonic
        if check.failure:
            raise RuntimeError(check.failure)
        attributed = check.tf_attributed_stamps
        if MOUNT_EDGE not in check.edge_owners or not (check.pose_stamps & check.scans.keys()):
            return None
        scan = next((record for record in reversed(check.scans.values())
                     if record["input_tf"] == "AVAILABLE" and record["map_tf"]
                     and fresh(now, record["header_stamp_ns"], POSE_AGE_NS)), None)
        if scan is None:
            return None
        for when in sorted(check.tf_observed_stamps[ODOM_EDGE], reverse=True):
            if not fresh(now, when, POSE_AGE_NS):
                break
            bracket = localization_support(when, attributed[ODOM_EDGE],
                                           attributed[MAP_EDGE] & check.tf_observed_stamps[MAP_EDGE])
            at = Time(nanoseconds=when)
            if bracket is None or not check.tf_buffer.can_transform("map", "base_link", at):
                continue
            transform = check.tf_buffer.lookup_transform("map", "base_link", at)
            position = xyz(transform.transform.translation)
            if not all(map(math.isfinite, position)) or abs(position[2]) > 1e-7:
                raise ValueError("LIVE_LOCALIZATION_NONPLANAR_OR_INVALID")
            pose = (*position[:2], planar_yaw(xyzw(transform.transform.rotation)))
            return {"frame": "map", "pose_xy_yaw": pose, "stamp_ns": when,
                    "selection_ros_ns": now, "selection_monotonic_ns": time.monotonic_ns(),
                    "wheel_tf_stamp_ns": when, "map_tf_bracket_ns": bracket, "scan_support": scan,
                    "matched_mapper_pose_stamps_ns": sorted(check.pose_stamps & check.scans.keys()),
                    "tf_edge_publisher_gids": {"/".join(edge): sorted(check.edge_gids[edge])
                                               for edge in (MAP_EDGE, ODOM_EDGE, MOUNT_EDGE)}}
        return None


def reviewed_goal(candidates, start, pump):
    print("Current map pose [x m, y m, yaw rad]:", start, flush=True)
    for i, goal in enumerate(candidates, 1):
        print(f"{i}: " + " ".join(f"{value:.6f}" for value in goal), flush=True)
    print("Keep the cart stationary. Enter a candidate number, GOAL x y yaw (metres/radians in map), or STOP.", flush=True)
    pump(90, lambda: bool(select.select([sys.stdin], [], [], 0)[0]), "GOAL_REVIEW_TIMEOUT")
    line = sys.stdin.readline().strip()
    if line.isdecimal() and 0 < int(line) <= len(candidates):
        return candidates[int(line) - 1], {"kind": "OPERATOR_REVIEWED_CANDIDATE", "response": line}
    parts = line.split()
    if len(parts) == 4 and parts[0] == "GOAL":
        pose = tuple(map(float, parts[1:]))
        if all(map(math.isfinite, pose)) and -math.pi <= pose[2] <= math.pi:
            return pose, {"kind": "OPERATOR_SPECIFIED_MAP_POSE", "response": line}
    raise RuntimeError("GOAL_REVIEW_STOPPED_OR_INVALID")


def run_live(check, processes, source, mapping, tick, mapper_yaml):
    evidence = check.evidence
    mapper = yaml.safe_load(mapper_yaml.read_text())["slam_toolbox"]["ros__parameters"]
    profile_path = source / "ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json"
    footprint = Footprint(json.loads(profile_path.read_text())["physical_footprint"]["vertices_xy_m"])
    commit_path = Path(__file__).resolve().parents[3] / "diagnostic-commit.txt"
    report = {"scope": "LIVE_STATIONARY_MOTOR_OFF", "map_topic": "/map", "navigation_admitted": False,
              "powered_motion_authorized": False, "physical_ld19_acquisition_time": "UNKNOWN",
              "footprint_xy_m": footprint.polygon, "geometry_profile_sha256": sha256(profile_path.read_bytes()),
              "padding_m": 0.0, "inflation": False, "result": "FAIL",
              "diagnostic_commit": commit_path.read_text().strip() if commit_path.is_file() else None}
    inputs = pose = planned = plot_cost = None
    lifecycle = []
    action = None
    started = False

    def pump(seconds, condition, reason):
        deadline = time.monotonic() + seconds
        while (remaining := deadline - time.monotonic()) > 0:
            check.check_graph(mapping)
            if spin(check, processes, min(0.8, remaining), condition=condition, tick=tick):
                return
        raise RuntimeError(reason)

    try:
        inputs = LiveInputs(check, mapper["map_update_interval"])
        pump(2 * mapper["map_update_interval"] + 5, lambda: inputs.grid is not None, "LIVE_MAP_UNAVAILABLE")
        def locate():
            nonlocal pose
            pose = inputs.localization()
            return pose is not None

        pump(8, locate, "FRESH_AUDITED_LOCALIZATION_UNAVAILABLE")
        start = pose["pose_xy_yaw"]
        json_file(evidence / "graph_before_planner.json", inputs.authorities(planner=False))
        report["goal_offer_localization"] = pose
        report["goal_offer_map"] = inputs.map_info
        json_file(evidence / "live_goal_review_map.json", inputs.grid.source)
        if footprint.blocked(inputs.grid, start):
            raise RuntimeError("CURRENT_FOOTPRINT_NOT_OBSERVED_FREE")
        goals = stationary_goals(inputs.grid, footprint, start)
        report["candidate_goals"] = goals
        if not goals:
            raise RuntimeError("NO_STRAIGHT_ROUTE_CANDIDATE_FROM_STATIONARY_POSE")
        render(evidence / "live_goal_review.svg", inputs.grid, None, None, "GOAL REVIEW",
               live=True, robot=start)
        goal, review = reviewed_goal(goals, start, pump)
        report["goal_review"] = {**review, "goal_xy_yaw": goal, "host_monotonic_ns": time.monotonic_ns()}
        if inputs.map_version != report["goal_offer_map"]["observed_content_version"]:
            raise RuntimeError("LIVE_MAP_CHANGED_AFTER_GOAL_OFFER")
        configuration, param_path = effective_config(evidence, inputs.grid, footprint)
        check.create_subscription(Costmap, COSTMAP, inputs.receive_cost, inputs.latched)
        executable = Path(get_package_prefix("nav2_planner")) / "lib/nav2_planner/planner_server"
        processes.start("planner", [str(executable), "--ros-args", "--params-file", str(param_path)])
        started = True
        transition(check, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, lifecycle)
        transition(check, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, lifecycle)
        json_file(evidence / "planner_parameter_readback.json", verify_parameters(check, configuration))
        pump(12, inputs.matched_cost, "LIVE_MAP_COSTMAP_INGESTION_UNVERIFIED")
        json_file(evidence / "graph_with_planner.json", inputs.authorities(planner=True))
        action = ActionClient(check, ComputePathToPose, "/compute_path_to_pose")
        if not action.wait_for_server(timeout_sec=4):
            raise RuntimeError("COMPUTE_PATH_TO_POSE_UNAVAILABLE")
        pump(3, lambda: inputs.matched_cost() and locate(), "PLANNING_INPUTS_STALE_OR_INCONSISTENT")
        grid, map_info = inputs.grid, inputs.map_info
        start_pose = pose
        start = pose["pose_xy_yaw"]
        if (map_info["observed_content_version"] != report["goal_offer_map"]["observed_content_version"]
                or pose_change(report["goal_offer_localization"]["pose_xy_yaw"], start, grid.resolution)):
            raise RuntimeError("LIVE_MAP_OR_POSE_CHANGED_AFTER_GOAL_REVIEW")
        if math.dist(start[:2], goal[:2]) < grid.resolution:
            raise RuntimeError("LIVE_GOAL_TOO_CLOSE_TO_CURRENT_POSITION")
        if footprint.blocked(grid, start) or footprint.blocked(grid, goal):
            raise RuntimeError("START_OR_GOAL_FOOTPRINT_NOT_OBSERVED_FREE")
        json_file(evidence / "live_request_map.json", grid.source)
        json_file(evidence / "live_request_costmap.json", inputs.cost)
        report["request_map"] = map_info
        report["request_localization"] = start_pose
        report["request_costmap"] = {"stamp_ns": inputs.cost["stamp_ns"], "receipt_monotonic_ns": inputs.cost_receipt,
                                     "publisher_endpoint_gid": inputs.cost_gid}
        row = submit(check, action, start, goal, "live_stationary", start_stamp=Time(nanoseconds=pose["stamp_ns"]).to_msg())
        planned = evaluate_path(row, grid, footprint)
        json_file(evidence / "live_planning_action.json", row)
        if planned is None:
            raise RuntimeError(f"LIVE_PATH_REFUSED:{row['validation']}")
        if row["goal_error_m"] > 1e-6 or row["path_length_m"] <= 0:
            raise RuntimeError("LIVE_GOAL_ENDPOINT_MISMATCH_OR_EMPTY_TRAVEL")
        finished = time.monotonic_ns()
        pump(4, lambda: inputs.matched_cost(after=finished) and locate(), "POST_PLAN_INPUTS_UNVERIFIED")
        inputs.authorities(planner=True)
        if (inputs.map_version != map_info["observed_content_version"]
                or pose_change(start, pose["pose_xy_yaw"], grid.resolution)
                or footprint.sweep(grid, [pose["pose_xy_yaw"], *planned])):
            raise RuntimeError("LIVE_MAP_OR_LOCALIZATION_CHANGED_DURING_PLANNING")
        json_file(evidence / "live_post_costmap.json", inputs.cost)
        plot_cost = inputs.cost["data"]
        report.update(result="PASS", path_length_m=row["path_length_m"], planning_time_ns=row["planning_time_ns"],
                      post_localization=pose, post_map=inputs.map_info, costmap_ingestion_verified=True)
    except (Exception, KeyboardInterrupt) as exc:
        report["refusal"] = str(exc) or type(exc).__name__
        raise
    finally:
        plot_grid = inputs.grid if inputs is not None else None
        if action is not None:
            action.destroy()
        if started and rclpy.ok():
            try:
                state = lifecycle_state(check)
                if state == State.PRIMARY_STATE_ACTIVE:
                    transition(check, Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE, lifecycle)
                    state = State.PRIMARY_STATE_INACTIVE
                if state == State.PRIMARY_STATE_INACTIVE:
                    transition(check, Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED, lifecycle)
                    state = State.PRIMARY_STATE_UNCONFIGURED
                if state != State.PRIMARY_STATE_UNCONFIGURED:
                    raise RuntimeError(f"UNEXPECTED_PLANNER_LIFECYCLE_STATE:{state}")
                transition(check, Transition.TRANSITION_UNCONFIGURED_SHUTDOWN, State.PRIMARY_STATE_FINALIZED, lifecycle)
            except (Exception, KeyboardInterrupt) as exc:
                report.update(result="FAIL", planner_lifecycle_refusal=str(exc) or type(exc).__name__)
                check.refuse("PLANNER_LIFECYCLE_SHUTDOWN_UNVERIFIED")
        json_file(evidence / "planner_lifecycle.json", lifecycle)
        json_file(evidence / "live_planning.json", report)
        if plot_grid is not None:
            current = pose["pose_xy_yaw"] if pose else None
            render(evidence / "live_map_costmap_path.svg", plot_grid, plot_cost,
                   planned if report["result"] == "PASS" else None, report["result"], live=True, robot=current)
