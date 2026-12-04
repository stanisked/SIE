"""Jazzy Nav2 planner-only diagnostic using verified Step 75.5c map evidence."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix, get_package_share_path
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster
import yaml

if __package__:
    from .mount_v2_map import SOURCE_V2, recorded_inputs, route_candidates
    from .recorded_grid import (
        GRID_NAME, MANIFEST_SHA256, SOURCE, Footprint, candidates, negative_goals, planar_yaw, sha256, verified_grid,
    )
    from .review_plot import render
else:
    from mount_v2_map import SOURCE_V2, recorded_inputs, route_candidates
    from recorded_grid import (
        GRID_NAME, MANIFEST_SHA256, SOURCE, Footprint, candidates, negative_goals, planar_yaw, sha256, verified_grid,
    )
    from review_plot import render

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(HERE.parent))
from step75_5b_graph_probe import inspect_domain

COSTMAP_NODE = "/global_costmap/global_costmap"
COSTMAP = "/global_costmap/costmap_raw"
FIXTURE = "/sie_step756b_offline_fixture"
PLANNER = "/planner_server"
ALLOWED = {FIXTURE, PLANNER, COSTMAP_NODE}
NEGATIVE_ERRORS = {
    "occupied": {ComputePathToPose.Result.GOAL_OCCUPIED, ComputePathToPose.Result.NO_VALID_PATH},
    "unknown": {ComputePathToPose.Result.NO_VALID_PATH},
    "out_of_bounds": {ComputePathToPose.Result.GOAL_OUTSIDE_MAP},
}


def json_file(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def xyz(value):
    return [value.x, value.y, value.z]


def xyzw(value):
    return [value.x, value.y, value.z, value.w]


def set_position(message, values):
    message.x, message.y, message.z = values


def set_orientation(message, values):
    message.x, message.y, message.z, message.w = values


def quaternion(yaw):
    return [0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]


def set_stamp(message, ns):
    message.sec, message.nanosec = divmod(ns, 1_000_000_000)


def occupancy_message(grid):
    message = OccupancyGrid()
    message.header.frame_id = grid.frame
    set_stamp(message.header.stamp, grid.stamp)
    message.info.width = grid.width
    message.info.height = grid.height
    message.info.resolution = grid.resolution
    set_position(message.info.origin.position, grid.origin)
    set_orientation(message.info.origin.orientation, grid.orientation)
    message.data = grid.data
    return message


def raw_costmap(msg):
    return {
        "frame": msg.header.frame_id,
        "stamp_ns": msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec,
        "width": msg.metadata.size_x, "height": msg.metadata.size_y, "resolution_m": msg.metadata.resolution,
        "origin_m": xyz(msg.metadata.origin.position), "orientation_xyzw": xyzw(msg.metadata.origin.orientation),
        "data": list(msg.data),
    }


def costmap_matches(grid, cost):
    return (bool(cost) and (cost["frame"], cost["width"], cost["height"]) == (grid.frame, grid.width, grid.height)
            and math.isclose(cost["resolution_m"], grid.resolution, abs_tol=1e-8)
            and all(math.isclose(a, b, abs_tol=1e-8) for a, b in zip(cost["origin_m"], grid.origin))
            and abs(planar_yaw(cost["orientation_xyzw"]) - grid.yaw) < 1e-7
            and cost["data"] == grid.expected_costs())


def full_name(name, namespace):
    return namespace.rstrip("/") + "/" + name


def graph(node):
    nodes = sorted(full_name(name, ns) for name, ns in node.get_node_names_and_namespaces())
    topics, subscribers = {}, {}
    for topic, _ in node.get_topic_names_and_types():
        topics[topic] = [
            {"owner": full_name(ep.node_name, ep.node_namespace), "type": ep.topic_type,
             "gid": bytes(ep.endpoint_gid).hex(), "reliability": ep.qos_profile.reliability.name,
             "durability": ep.qos_profile.durability.name}
            for ep in node.get_publishers_info_by_topic(topic)
        ]
        subscribers[topic] = [full_name(ep.node_name, ep.node_namespace)
                              for ep in node.get_subscriptions_info_by_topic(topic)]
    return {"nodes": nodes, "publishers": topics, "subscribers": subscribers}


def assert_isolated(snapshot, *, active):
    nodes = set(snapshot["nodes"])
    extras = nodes - ALLOWED
    publishers = snapshot["publishers"]
    # Nav2's TF2 listener can own a private node. Verify its graph role.
    if len(snapshot["nodes"]) != len(nodes) or len(extras) > 1:
        raise RuntimeError("FOREIGN_OR_DUPLICATE_NODE")
    for helper in extras:
        verify_tf_listener_helper(snapshot, helper)
    for topic, endpoints in publishers.items():
        if endpoints and (any(token.startswith("cmd_vel") for token in topic.split("/"))
                          or topic in {"/tf", "/odom", "/clock", "/sie/lidar/scan_raw"}
                          or any(ep["type"] in ("geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped")
                                 or ep["owner"] not in nodes for ep in endpoints)):
            raise RuntimeError(f"UNEXPECTED_PUBLISHER:{topic}")
    if active:
        if not ALLOWED <= nodes:
            raise RuntimeError("MISSING_PLANNER_OR_COSTMAP_NODE")
        for topic, owner in (("/map", FIXTURE), ("/tf_static", FIXTURE), (COSTMAP, COSTMAP_NODE)):
            if [ep["owner"] for ep in publishers.get(topic, [])] != [owner]:
                raise RuntimeError(f"UNEXPECTED_TOPIC_AUTHORITY:{topic}")


def verify_tf_listener_helper(snapshot, helper):
    inputs = {topic for topic, owners in snapshot["subscribers"].items() if helper in owners}
    outputs = {topic for topic, endpoints in snapshot["publishers"].items()
               if any(ep["owner"] == helper for ep in endpoints)}
    if (not re.fullmatch(r"/transform_listener_impl_[0-9a-f]+", helper)
            or not {"/tf", "/tf_static"} <= inputs or inputs - {"/tf", "/tf_static", "/parameter_events"}
            or outputs - {"/rosout", "/parameter_events"}):
        raise RuntimeError(f"UNEXPECTED_GRAPH_HELPER:{helper}")


def await_future(node, future, seconds, phase):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise RuntimeError(f"TIMEOUT:{phase}")
    return future.result()


def service(node, kind, name, request, seconds=5, *, pump=None):
    client = node.create_client(kind, name)
    try:
        if pump is not None:
            if not pump(seconds, client.service_is_ready):
                raise RuntimeError(f"SERVICE_UNAVAILABLE:{name}")
            future = client.call_async(request)
            if not pump(seconds, future.done):
                raise RuntimeError(f"TIMEOUT:{name}")
            return future.result()
        if not client.wait_for_service(timeout_sec=seconds):
            raise RuntimeError(f"SERVICE_UNAVAILABLE:{name}")
        return await_future(node, client.call_async(request), seconds, name)
    finally:
        node.destroy_client(client)


def lifecycle_state(node, *, owner=PLANNER, pump=None):
    return service(node, GetState, owner + "/get_state", GetState.Request(), pump=pump).current_state.id


def transition(node, transition_id, expected_state, journal, *, owner=PLANNER, pump=None):
    request = ChangeState.Request()
    request.transition.id = transition_id
    changed = service(node, ChangeState, owner + "/change_state", request, seconds=12, pump=pump).success
    state = lifecycle_state(node, owner=owner, pump=pump)
    journal.append({"transition_id": transition_id, "success": changed, "state": state})
    if not changed or state != expected_state:
        raise RuntimeError(f"LIFECYCLE_TRANSITION_REFUSED:{transition_id}:{state}")


def fixture_transforms(node, start):
    messages = []
    for parent, child, pose in (("map", "odom", (0.0, 0.0, 0.0)), ("odom", "base_link", start)):
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.header.stamp = node.get_clock().now().to_msg()
        set_position(msg.transform.translation, [pose[0], pose[1], 0.0])
        set_orientation(msg.transform.rotation, quaternion(pose[2]))
        messages.append(msg)
    return messages


def pose_message(stamp, pose):
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = stamp
    set_position(msg.pose.position, [pose[0], pose[1], 0.0])
    set_orientation(msg.pose.orientation, quaternion(pose[2]))
    return msg


ACTION_COMMUNICATION_S = 5
ACTION_CLEANUP_S = 3
TERMINAL_ACTION_STATES = {GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                          GoalStatus.STATUS_CANCELED}


def finish_action(node, request, handle=None, result=None):
    """Cancel a live request and verify its terminal state before reuse."""
    if request is None:
        return True, None
    if handle is None:
        rclpy.spin_until_future_complete(node, request, timeout_sec=ACTION_CLEANUP_S)
        if not request.done():
            # The caller must fence the session and shut the server down.
            # Meanwhile, cancel any acceptance received during teardown.
            def cancel_late(future):
                try:
                    late = future.result()
                    if late.accepted:
                        late.cancel_goal_async()
                except Exception:
                    # Termination is still unverified and the session is fenced.
                    return

            request.add_done_callback(cancel_late)
            return False, None
        handle = request.result()
    if not handle.accepted:
        return True, None
    if result is None:
        result = handle.get_result_async()
    acknowledged = None
    if not result.done():
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=ACTION_CLEANUP_S)
        try:
            acknowledged = bool(cancel.done() and cancel.result().goals_canceling)
        except (RuntimeError, ValueError):
            acknowledged = False
        # Rejection or timeout of cancel can race with a terminal result.
        if not result.done():
            rclpy.spin_until_future_complete(node, result, timeout_sec=ACTION_CLEANUP_S)
    return result.done() and result.result().status in TERMINAL_ACTION_STATES, acknowledged


def submit(node, action, start, goal, kind, *, start_stamp=None, pump=None, on_path=None, live=False):
    def wait(future, seconds, phase):
        if pump is None:
            return await_future(node, future, seconds, phase)
        if not pump(seconds, future.done):
            raise RuntimeError(f"TIMEOUT:{phase}")
        return future.result()

    request = ComputePathToPose.Goal()
    stamp = node.get_clock().now().to_msg()
    request.start = pose_message(start_stamp or stamp, start)
    request.goal = pose_message(stamp, goal)
    request.use_start = True
    request.planner_id = "GridBased"
    sent = action.send_goal_async(request)
    handle = None
    result_future = None
    try:
        handle = wait(sent, ACTION_COMMUNICATION_S, kind + "_goal_response")
        if handle.accepted:
            result_future = handle.get_result_async()
            if live:
                # The slice keeps callbacks and operator cancellation live.
                # A healthy planner has no host-imposed compute deadline.
                while not pump(ACTION_COMMUNICATION_S, result_future.done):
                    if not action.server_is_ready():
                        raise RuntimeError(f"TIMEOUT:{kind}_server_lost")
                response = result_future.result()
            else:
                response = wait(result_future, 10, kind + "_result")
            if response.status not in TERMINAL_ACTION_STATES:
                raise RuntimeError("PLAN_RESULT_NOT_TERMINAL")
    except (Exception, KeyboardInterrupt) as exc:
        terminated, _ = finish_action(node, sent, handle, result_future)
        if not terminated:
            raise RuntimeError("PLANNER_ACTION_TERMINATION_UNVERIFIED") from exc
        raise
    row = {"kind": kind, "accepted": handle.accepted, "start": start, "goal": goal,
           "request_stamp_ns": stamp.sec * 1_000_000_000 + stamp.nanosec, "planner_id": request.planner_id}
    if start_stamp is not None:
        row["start_stamp_ns"] = start_stamp.sec * 1_000_000_000 + start_stamp.nanosec
    if not handle.accepted:
        return row
    result = response.result
    if on_path is not None:
        on_path(result.path)
    row.update(status=response.status, error_code=result.error_code, error_msg=result.error_msg,
               planning_time_ns=result.planning_time.sec * 1_000_000_000 + result.planning_time.nanosec,
               path_frame=result.path.header.frame_id,
               path_stamp_ns=result.path.header.stamp.sec * 1_000_000_000 + result.path.header.stamp.nanosec,
               path=[{"frame_id": p.header.frame_id, "position_m": xyz(p.pose.position),
                      "orientation_xyzw": xyzw(p.pose.orientation),
                      "stamp_ns": p.header.stamp.sec * 1_000_000_000 + p.header.stamp.nanosec}
                     for p in result.path.poses])
    return row


def evaluate_path(row, grid, footprint):
    if (row.get("status") != GoalStatus.STATUS_SUCCEEDED
            or row.get("error_code") != ComputePathToPose.Result.NONE):
        row["validation"] = "ACTION_DID_NOT_SUCCEED"
        return None
    if row["path_frame"] != "map" or not row["path"] or any(p["frame_id"] != "map" for p in row["path"]):
        row["validation"] = "INVALID_PATH_FRAME_OR_EMPTY"
        return None
    try:
        if any(not all(map(math.isfinite, p["position_m"])) or abs(p["position_m"][2]) > 1e-7 for p in row["path"]):
            raise ValueError("INVALID_PLANAR_PATH_POSITION")
        poses = [(*p["position_m"][:2], planar_yaw(p["orientation_xyzw"])) for p in row["path"]]
    except ValueError as exc:
        row["validation"] = str(exc)
        return None
    row.update(path_length_m=sum(math.dist(a[:2], b[:2]) for a, b in zip(poses, poses[1:])),
               path_start=poses[0], path_end=poses[-1],
               start_error_m=math.dist(row["start"][:2], poses[0][:2]),
               goal_error_m=math.dist(row["goal"][:2], poses[-1][:2]))
    if max(row["start_error_m"], row["goal_error_m"]) > grid.resolution * math.sqrt(2) + 1e-8:
        row["validation"] = "PATH_ENDPOINT_OUTSIDE_CELL_SCALE"
        return None
    swept = [row["start"], *poses, row["goal"]]
    row["swept_footprint_collision"] = footprint.sweep(grid, swept)
    row["validation"] = "SWEPT_FOOTPRINT_BLOCKED" if row["swept_footprint_collision"] else "PASS"
    return swept if row["validation"] == "PASS" else None


def effective_config(evidence, grid, footprint):
    configuration = yaml.safe_load((HERE / "planner.yaml").read_text())
    params = configuration["global_costmap"]["global_costmap"]["ros__parameters"]
    params["footprint"] = json.dumps(footprint.polygon)
    params["resolution"] = grid.resolution
    path = evidence / "effective_parameters.yaml"
    path.write_text(yaml.safe_dump(configuration))
    return configuration, path


def verify_parameters(node, configuration):
    recorded = {}
    for owner, expected in (
        (PLANNER, configuration["planner_server"]["ros__parameters"]),
        (COSTMAP_NODE, configuration["global_costmap"]["global_costmap"]["ros__parameters"]),
    ):
        values = {}
        for key, item in expected.items():
            if isinstance(item, dict):
                values.update({f"{key}.{subkey}": value for subkey, value in item.items()})
            else:
                values[key] = item
        recorded[owner] = verify_node_parameters(node, owner, values)
    return recorded


def verify_node_parameters(node, owner, values):
    request = GetParameters.Request(names=list(values))
    response = service(node, GetParameters, owner + "/get_parameters", request)
    actual = dict(zip(values, map(parameter_value_to_python, response.values)))
    if actual != values:
        differences = sorted(key for key, value in values.items() if actual.get(key) != value)
        raise RuntimeError(f"EFFECTIVE_PARAMETERS_MISMATCH:{owner}:{differences}")
    return actual


def run_trial(node, evidence, grid, footprint, routes, cost, rows, lifecycle, configuration, param_path,
              *, recorded_start=None):
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(OccupancyGrid, "/map", latched)
    node.create_subscription(Costmap, COSTMAP, lambda msg: cost.update(raw_costmap(msg)), latched)
    tf = StaticTransformBroadcaster(node)
    start = recorded_start
    if start is None:
        start = routes[0][0] if routes else (*grid.center(grid.width // 2, grid.height // 2), 0.0)
    tf.sendTransform(fixture_transforms(node, start))
    json_file(evidence / "fixture_transforms.json", {
        "kind": "OFFLINE_FIXTURE", "map_to_odom": [0.0, 0.0, 0.0], "odom_to_base_link_xy_yaw": start,
        "action_start_policy": "EXPLICIT_START",
    })
    publisher.publish(occupancy_message(grid))
    action = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
    executable = Path(get_package_prefix("nav2_planner")) / "lib/nav2_planner/planner_server"
    failures = []
    planned = None
    with (evidence / "planner.log").open("w") as log:
        process = subprocess.Popen([str(executable), "--ros-args", "--params-file", str(param_path)],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            transition(node, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, lifecycle)
            transition(node, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, lifecycle)
            deadline = time.monotonic() + 12
            while not cost or not costmap_matches(grid, cost):
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError("RECORDED_MAP_COSTMAP_INGESTION_UNVERIFIED")
                rclpy.spin_once(node, timeout_sec=0.1)
            snapshot = graph(node)
            json_file(evidence / "graph_active.json", snapshot)
            assert_isolated(snapshot, active=True)
            json_file(evidence / "effective_parameter_readback.json", verify_parameters(node, configuration))
            if not routes:
                failures.append("NO_FOOTPRINT_CLEAR_CANDIDATE_CORRIDOR_IN_RECORDED_MAP")
            elif not action.wait_for_server(timeout_sec=5):
                failures.append("COMPUTE_PATH_TO_POSE_UNAVAILABLE")
            else:
                for start, goal in routes:
                    assert_isolated(graph(node), active=True)
                    row = submit(node, action, start, goal, "known_free")
                    rows.append(row)
                    planned = evaluate_path(row, grid, footprint)
                    if planned:
                        break
                if planned is None:
                    failures.append("NO_NAVFN_PATH_PASSED_SWEPT_FOOTPRINT_FOR_TESTED_CANDIDATES")
                    start = routes[0][0]
                goals = negative_goals(grid, start) if recorded_start is None else {}
                for name, allowed in (NEGATIVE_ERRORS.items() if recorded_start is None else ()):
                    if name not in goals:
                        failures.append(f"NEGATIVE_GOAL_UNAVAILABLE:{name}")
                        continue
                    assert_isolated(graph(node), active=True)
                    row = submit(node, action, start, goals[name], name)
                    rows.append(row)
                    ok = (row.get("status") == GoalStatus.STATUS_ABORTED
                          and row.get("error_code") in allowed and not row.get("path"))
                    row["validation"] = "PASS" if ok else "EXPECTED_NEGATIVE_RESULT_NOT_OBSERVED"
                    if not ok:
                        failures.append(f"EXPECTED_NEGATIVE_RESULT_NOT_OBSERVED:{name}")
            if not costmap_matches(grid, cost):
                failures.append("COSTMAP_CHANGED_DURING_PLANNING")
        except (Exception, KeyboardInterrupt) as exc:
            failures.append(f"{type(exc).__name__}:{exc}")
        finally:
            try:
                if process.poll() is None and rclpy.ok():
                    state = lifecycle_state(node)
                    if state == State.PRIMARY_STATE_ACTIVE:
                        transition(node, Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE, lifecycle)
                        state = State.PRIMARY_STATE_INACTIVE
                    if state == State.PRIMARY_STATE_INACTIVE:
                        transition(node, Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED, lifecycle)
                    transition(node, Transition.TRANSITION_UNCONFIGURED_SHUTDOWN, State.PRIMARY_STATE_FINALIZED, lifecycle)
                else:
                    failures.append("PLANNER_LIFECYCLE_SHUTDOWN_UNVERIFIED")
            except Exception as exc:
                failures.append(f"PLANNER_LIFECYCLE_SHUTDOWN_UNVERIFIED:{exc}")
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    failures.append("PLANNER_SHUTDOWN_TIMEOUT")
                    process.kill()
                    process.wait(timeout=3)
            lifecycle.append({"planner_exit_code": process.returncode})
            if process.returncode not in (0, -signal.SIGINT):
                failures.append("PLANNER_EXIT_UNEXPECTED")
            action.destroy()
            node.destroy_publisher(publisher)
    return planned, failures


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recorded-dir", type=Path)
    parser.add_argument("--ld19-mount-v2", action="store_true")
    parser.add_argument("--deployment", type=Path, help="associated mapping deployment with final device release")
    parser.add_argument("--output", type=Path, default=Path.home() / ".local/state/sie/evidence")
    args = parser.parse_args()
    if args.deployment and not args.ld19_mount_v2:
        parser.error("--deployment requires --ld19-mount-v2")
    if os.environ.get("ROS_DISTRO") != "jazzy":
        parser.error("Jazzy environment required")
    if (os.environ.get("ROS_DOMAIN_ID") != "196"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or any(os.environ.get(key) for key in (
                "ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "CYCLONEDDS_URI",
                "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
            ))):
        parser.error("Use the isolated localhost-only offline launcher")
    os.umask(0o077)
    args.output.mkdir(parents=True, exist_ok=True)
    evidence = Path(tempfile.mkdtemp(prefix="step75_6c_v2_recorded_" if args.ld19_mount_v2 else
                                    "step75_6b_offline_", dir=args.output))
    print(f"Evidence directory: {evidence}", flush=True)
    rows, lifecycle, failures, cost = [], [], [], {}
    source = SOURCE_V2 if args.ld19_mount_v2 else SOURCE
    directory = args.recorded_dir or Path(source)
    summary = {"test_scope": "OFFLINE_LD19_MOUNT_V2_RECORDED_MAP" if args.ld19_mount_v2 else
               "OFFLINE_RECORDED_MAP", "source_evidence": source, "navigation_admitted": False,
               "powered_motion_authorized": False}
    node = grid = planned = None
    recorded_start = None
    try:
        versions = {
            pkg: ET.parse(get_package_share_path(pkg) / "package.xml").findtext("version")
            for pkg in ("nav2_planner", "nav2_navfn_planner", "nav2_costmap_2d", "nav2_msgs")
        }
        summary["nav2_versions"] = versions
        if set(versions.values()) != {"1.3.14"}:
            raise ValueError("NAV2_VERSION_OUTSIDE_QUALIFIED_BASELINE")
        commit = ROOT / "diagnostic-commit.txt"
        if commit.is_file():
            summary["diagnostic_commit"] = commit.read_text().strip()
        if args.ld19_mount_v2:
            grid, raw, manifest, recorded_start, provenance = recorded_inputs(directory, args.deployment)
            summary["recorded_final_pose"] = provenance
            json_file(evidence / "recorded_final_pose.json", provenance)
        else:
            grid, raw, manifest = verified_grid(directory)
        summary["source_manifest_sha256"] = sha256(manifest)
        summary["recorded_map_sha256"] = sha256(raw)
        (evidence / GRID_NAME).write_bytes(raw)
        (evidence / "source_SHA256SUMS.txt").write_bytes(manifest)
        grid.require_axis_aligned_costmap()
        geometry = ROOT / "ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json"
        profile = json.loads(geometry.read_text())
        if (profile["status"] != "ROBOT_GEOMETRY_AND_FOOTPRINT_MOTOR_OFF_QUALIFIED"
                or profile["physical_footprint"]["frame_id"] != "base_link"
                or profile["navigation_admitted"] or profile["powered_motion_authorized"]):
            raise ValueError("QUALIFIED_DIAGNOSTIC_FOOTPRINT_REQUIRED")
        footprint = Footprint(profile["physical_footprint"]["vertices_xy_m"])
        summary.update(footprint_xy_m=footprint.polygon, footprint_padding_m=0.0, inflation_enabled=False,
                       geometry_profile_sha256=sha256(geometry.read_bytes()))
        configuration, param_path = effective_config(evidence, grid, footprint)
        routes = (route_candidates(grid, footprint, recorded_start) if args.ld19_mount_v2
                  else candidates(grid, footprint))
        json_file(evidence / "candidate_pairs.json", routes)
        rclpy.init(args=[])
        preflight = inspect_domain()
        json_file(evidence / "graph_preflight.json", preflight)
        if preflight["result"] != "EMPTY":
            raise RuntimeError("OFFLINE_DOMAIN_OCCUPIED_OR_UNVERIFIED")
        node = rclpy.create_node(FIXTURE.lstrip("/"))
        planned, errors = run_trial(node, evidence, grid, footprint, routes, cost, rows, lifecycle,
                                    configuration, param_path, recorded_start=recorded_start)
        failures.extend(errors)
    except (Exception, KeyboardInterrupt) as exc:
        failures.append(f"{type(exc).__name__}:{exc}")
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                try:
                    postflight = inspect_domain()
                    json_file(evidence / "graph_shutdown.json", postflight)
                    if postflight["result"] != "EMPTY":
                        failures.append("GRAPH_SHUTDOWN_NOT_EMPTY")
                except (RuntimeError, KeyboardInterrupt) as exc:
                    failures.append(f"GRAPH_SHUTDOWN_UNVERIFIED:{exc}")
            else:
                failures.append("GRAPH_SHUTDOWN_UNVERIFIED")
        if rclpy.ok():
            rclpy.try_shutdown()
    if cost:
        json_file(evidence / "raw_global_costmap.json", cost)
    json_file(evidence / "planning_actions.json", rows)
    json_file(evidence / "lifecycle.json", lifecycle)
    if not failures and (not planned or not rows):
        failures.append("NO_VALIDATED_PLAN")
    status = "PASS" if not failures else ("FAIL" if node is not None else "BLOCKED")
    if args.ld19_mount_v2 and planned:
        accepted = next(row for row in rows if row["validation"] == "PASS")
        summary["validated_route"] = {key: accepted[key] for key in (
            "start", "goal", "path_length_m", "planning_time_ns", "swept_footprint_collision")}
    if grid is not None:
        render(evidence / "recorded_map_costmap_path.svg", grid, cost.get("data"), planned, status,
               robot=recorded_start, goal=planned[-1] if args.ld19_mount_v2 and planned else None,
               title="SIE 75.6c · LD19 Mount v2 recorded map" if args.ld19_mount_v2 else None)
    summary.update(result=status, refusal_reasons=failures, evidence=str(evidence),
                   actions=len(rows), costmap_ingestion_verified=bool(cost and costmap_matches(grid, cost)),
                   action_status_counts=dict(Counter(str(row.get("status")) for row in rows)))
    json_file(evidence / "qualification.json", summary)
    with (evidence / "SHA256SUMS.txt").open("w") as output:
        for path in sorted(evidence.iterdir()):
            if path.is_file() and path.name != "SHA256SUMS.txt":
                output.write(f"{sha256(path.read_bytes())}  {path.name}\n")
    print(json.dumps(summary, indent=2), flush=True)
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
