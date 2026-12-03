"""Supervised goal selection and Nav2 action orchestration on the Step 77.3 owner."""

import math
import select
import sys
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, FollowPath
import rclpy
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import TransformException

from . import step75_5a_slam as slam
from .step75_6b import diagnostic as planner
from .step75_6b.recorded_grid import Grid
from .step75_6d import local_costmap
from .step75_6e import controller
from .step76.motor_off_v16 import record, require

FOLLOW_PATH = "/sie/diagnostics/step77_4/follow_path"


class OperatorCancel(RuntimeError):
    pass


class GoalRefused(ValueError):
    """The operator may choose another goal while the stack stays disarmed."""


def operator_line():
    if not select.select([sys.stdin], [], [], 0)[0]:
        return None
    line = sys.stdin.readline()
    if not line or line.strip() in {"STOP", "CANCEL"}:
        raise OperatorCancel("OPERATOR_CANCELLED")
    return line.strip()


def read_operator(pump, prompt):
    print(prompt, flush=True)
    line = None

    def received():
        nonlocal line
        line = operator_line()
        return line is not None

    while not pump(.2, received):
        pass
    return line


def localization(check):
    stamp = check.last_encoder_stamp
    now = check.get_clock().now().nanoseconds
    if stamp is None or not 0 <= now - stamp <= controller.INPUT_MAX_AGE_S * slam.NS:
        return None
    try:
        pose = check.tf_buffer.lookup_transform("map", "base_link", Time(nanoseconds=stamp)).transform
    except TransformException:
        return None
    position = planner.xyz(pose.translation)
    if not all(map(math.isfinite, position)) or abs(position[2]) > 1e-7:
        raise ValueError("LIVE_LOCALIZATION_NONPLANAR_OR_INVALID")
    return (*position[:2], planner.planar_yaw(planner.xyzw(pose.rotation))), stamp


def live_inputs(check):
    now, now_ros = time.monotonic(), check.get_clock().now().nanoseconds
    local = check.grids.get(local_costmap.TOPIC)
    if not local or not controller.input_is_fresh(check.grid_receipt_s[local_costmap.TOPIC],
                                                 local["stamp_ns"], now, now_ros,
                                                 controller.COSTMAP_MAX_AGE_S):
        return False
    for stamp, row in reversed(check.scans.items()):
        if now_ros - stamp > controller.INPUT_MAX_AGE_S * slam.NS:
            break
        if row["input_tf"] == "AVAILABLE" and controller.input_is_fresh(
                row["receipt_monotonic_ns"] / slam.NS, stamp, now, now_ros):
            return localization(check) is not None
    return False


def tangent_route(route):
    # NavFn does not necessarily encode tangent yaw on intermediate poses.
    # Include direction changes and final yaw when validating the footprint.
    tangents = [route[0]]
    for a, b in zip(route, route[1:]):
        if a[:2] != b[:2]:
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            tangents.extend([(*a[:2], yaw), (*b[:2], yaw)])
    tangents.append(route[-1])
    return tangents


def validate_path(row, grid, footprint):
    route = planner.evaluate_path(row, grid, footprint, validate_sweep=False)
    if route is None:
        raise GoalRefused(f"LIVE_PATH_REFUSED:{row['validation']}")
    tangents = tangent_route(route)
    hit = footprint.sweep(grid, tangents, allow_initial_unknown=True)
    row.update(swept_footprint_collision=hit, validation="SWEPT_FOOTPRINT_BLOCKED" if hit else "PASS")
    if hit:
        raise GoalRefused(f"LIVE_PATH_TANGENT_SWEEP_BLOCKED:{hit}")
    return route, tangents


def admit_footprints(grid, footprint, start, goal, attempt):
    start_hits = list(footprint.covered_cells(grid, start, only_nonfree=True))
    goal_hits = list(footprint.covered_cells(grid, goal, only_nonfree=True))
    attempt.update(start_nonfree_cells=start_hits, goal_nonfree_cells=goal_hits)
    require(all(hit["occupancy"] == -1 for hit in start_hits),
            "START_FOOTPRINT_OCCUPIED_OR_OUTSIDE_MAP")
    if goal_hits:
        raise GoalRefused(f"GOAL_FOOTPRINT_NOT_OBSERVED_FREE:{goal_hits}")


def wait_future(pump, future, seconds, reason):
    require(pump(seconds, future.done), reason)
    return future.result()


def settle(owner, pump):
    next_check_ns = 0

    def ready():
        nonlocal next_check_ns
        if owner.now() < next_check_ns:
            return False
        mode = owner.status()
        next_check_ns = owner.now() + owner.period_ns
        require(mode["mode"] in {"BRAKING", "COAST_SETTLING", "STOPPED"}
                and all(mode[f"{side}_{value}"] == 0 for side in ("left", "right")
                        for value in ("target_ticks_s", "requested_pwm", "applied_pwm")),
                "UNEXPECTED_OUTPUT_WHILE_SETTLING")
        return mode["mode"] == "STOPPED" and owner.quiet_feedback()

    # This is the existing stopping qualification observation budget,
    # independent of the duration of a navigation goal.
    require(pump(1.8, ready), "ENCODER_SETTLE_UNVERIFIED")
    return owner.last_status


def verify_tf_owners(check):
    check.reconcile_native_tf(final=False)
    require(not check.failure and all(set(check.edge_owners[pair]) == {source}
                for edges in check.tf_authorities.values() for pair, source in edges.items()),
            "NATIVE_TF_OWNERSHIP_UNVERIFIED")


def execute_follow_path(check, owner, pump, report, action, path, guard):
    """Keep stepping the existing owner while waiting on Nav2 actions."""
    handle = result = request = None
    stop_reason = "FOLLOW_PATH_INTERRUPTED"
    try:
        require(pump(5, action.server_is_ready), "FOLLOW_PATH_UNAVAILABLE")
        if owner.mode == "LEGACY":
            require(owner.quiet_feedback(), "CLAIM_REQUIRES_FRESH_QUIET_FEEDBACK")
            owner.claim()
            settle(owner, pump)
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "goal_checker"
        if hasattr(goal, "progress_checker_id"):
            goal.progress_checker_id = "progress_checker"
        check.last_disarmed_velocity = None
        request = action.send_goal_async(goal)
        report["submitted_goals"] += 1
        handle = wait_future(pump, request, 5, "FOLLOW_PATH_GOAL_RESPONSE_TIMEOUT")
        require(handle.accepted, "FOLLOW_PATH_REJECTED")
        result = handle.get_result_async()

        def nav2_ready():
            if result.done():
                raise RuntimeError("FOLLOW_PATH_TERMINATED_BEFORE_ARM")
            velocity = check.last_disarmed_velocity
            return (velocity is not None and (velocity.linear_x, velocity.angular_z) != (0, 0)
                    and owner.now() < velocity.deadline() and owner.quiet_feedback())

        require(pump(5, nav2_ready), "FRESH_NAV2_COMMAND_OR_QUIET_FEEDBACK_MISSING")
        guard()
        require(owner.rearm(), "CONTINUOUS_ARM_NOT_READY")
        report["armed_epoch"] = owner.epoch
        while not result.done():
            # The next wire slot remains under the existing owner. The 50 ms
            # windows only return control to the safety/terminal supervisor.
            guard()
            require(owner.armed or owner.transition, f"DRIVE_DISARMED:{owner.stop_reason}")
            pump(.05, result.done)
        response = result.result()
        report["follow_path"] = {"status": response.status, "error_code": response.result.error_code,
                                 "error_msg": getattr(response.result, "error_msg", "")}
        require(response.status == GoalStatus.STATUS_SUCCEEDED and response.result.error_code == 0,
                "FOLLOW_PATH_DID_NOT_SUCCEED")
        stop_reason = "FOLLOW_PATH_SUCCEEDED"
    except (OperatorCancel, KeyboardInterrupt):
        stop_reason = "OPERATOR_STOP"
        raise
    finally:
        # STOP takes precedence over waiting for an action server or result.
        # Attempt action cancellation even if the UART stop pathway fails.
        try:
            if owner.claim_attempted:
                report["stop_request_reason"] = stop_reason
                owner.request_stop(stop_reason)
                owner.step()
                report["priority_stop_verified"] = owner.stop_reason == stop_reason
        finally:
            if stop_reason == "FOLLOW_PATH_INTERRUPTED":
                print("Motion interrupted. Use the independent traction cutoff now.", flush=True)
            if handle is None and request is not None and not request.done():
                rclpy.spin_until_future_complete(check, request, timeout_sec=3)
            if handle is None and request is not None and request.done():
                handle = request.result()
            if handle is not None and handle.accepted and (result is None or not result.done()):
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(check, cancel, timeout_sec=3)
                report["follow_path_cancel_acknowledged"] = bool(cancel.done() and cancel.result().goals_canceling)
    require(report.get("priority_stop_verified"), "PRIORITY_STOP_UNVERIFIED")


def route_refusal(grid, footprint, pose, route):
    grid.require_axis_aligned_costmap()
    if math.dist(pose[:2], route[0][:2]) > grid.resolution:
        return "REVIEWED_ROUTE_START_SHIFTED"
    hit = footprint.sweep(grid, tangent_route([pose, *route[1:]]), allow_initial_unknown=True)
    if hit:
        return f"REVIEWED_ROUTE_NO_LONGER_VALID:{hit}"
    return None


def select_route(check, pump, footprint, preflight):
    require(pump(5, lambda: check.live_map is not None and live_inputs(check)), "LIVE_INPUTS_UNVERIFIED")
    # Verify native message-level TF ownership before exposing a motion prompt.
    verify_tf_owners(check)
    grid = Grid(check.live_map)
    grid.require_axis_aligned_costmap()
    start, _ = localization(check)
    review_map = check.evidence / "goal_review.svg"
    planner.render(review_map, grid, None, None, "REVIEW", live=True, robot=start,
                   title="SIE Step 77.4 · Live goal selection")
    print(f"Live map: {review_map}\nRobot [x m, y m, yaw rad]: {start}", flush=True)
    print(f"Map bottom-left [x m, y m]: {grid.origin[:2]}; "
          f"size {grid.width} × {grid.height} cells at {grid.resolution:.4g} m per cell.", flush=True)
    plan = ActionClient(check, ComputePathToPose, "/compute_path_to_pose")
    try:
        require(pump(5, plan.server_is_ready), "COMPUTE_PATH_TO_POSE_UNAVAILABLE")
        with (check.evidence / "goal_attempts.jsonl").open("x") as journal:
            index = 0
            while True:
                line = read_operator(pump, "Enter GOAL x y yaw in map metres/radians, or CANCEL.")
                parts = line.split()
                try:
                    if len(parts) != 4 or parts[0] != "GOAL":
                        raise ValueError("INVALID_GOAL")
                    goal = tuple(map(float, parts[1:]))
                    require(all(map(math.isfinite, goal)), "INVALID_GOAL")
                except ValueError:
                    print("Invalid goal. Enter GOAL x y yaw again.", flush=True)
                    continue
                index += 1
                prefix = f"goal_attempt_{index}"
                require(pump(5, lambda: live_inputs(check) and planner.costmap_matches(
                    Grid(check.live_map), check.grids.get(planner.COSTMAP))), "LIVE_MAP_COSTMAP_INGESTION_UNVERIFIED")
                grid = Grid(check.live_map)
                grid.require_axis_aligned_costmap()
                start, stamp = localization(check)
                map_name, cost_name = prefix + "_map.json", prefix + "_costmap.json"
                planner.json_file(check.evidence / map_name, grid.source)
                planner.json_file(check.evidence / cost_name, check.grids[planner.COSTMAP])
                attempt = {"attempt": index, "start": start, "goal": goal, "start_stamp_ns": stamp,
                           "map_stamp_ns": grid.stamp, "map": map_name, "costmap": cost_name}
                path = []
                try:
                    admit_footprints(grid, footprint, start, goal, attempt)
                    row = planner.submit(check, plan, start, goal, "step77_4",
                                         start_stamp=Time(nanoseconds=stamp).to_msg(), pump=pump, on_path=path.append)
                    action_name = prefix + "_action.json"
                    attempt["action_result"] = action_name
                    try:
                        route, _ = validate_path(row, grid, footprint)
                    finally:
                        planner.json_file(check.evidence / action_name, row)
                except GoalRefused as exc:
                    attempt["refusal"] = str(exc)
                    print(f"{exc}. Choose another goal or CANCEL.", flush=True)
                    continue
                except (ValueError, RuntimeError) as exc:
                    attempt["refusal"] = str(exc)
                    raise
                finally:
                    record(journal, attempt)

                preview = check.evidence / "reviewed_path.svg"
                planner.render(preview, grid, None, route, "VALIDATED", live=True, robot=start, goal=goal,
                               title="SIE Step 77.4 · Operator route review")
                print(f"Validated Nav2 path: {preview} ({row['path_length_m']:.3f} m)", flush=True)
                decision = read_operator(pump, "Review the route. Clear the full test area, including obstacles "
                                         "below the LD19 plane, and keep the independent traction cutoff in reach. "
                                         "Type DRIVE to authorize this route, RETRY to select again, or CANCEL.")
                if decision == "RETRY":
                    continue
                require(decision == "DRIVE", "MOTION_NOT_AUTHORIZED")
                preflight()
                current = Grid(check.live_map)
                pose, stamp = localization(check)
                map_name, cost_name = prefix + "_pre_arm_map.json", prefix + "_pre_arm_costmap.json"
                planner.json_file(check.evidence / map_name, current.source)
                planner.json_file(check.evidence / cost_name, check.grids[planner.COSTMAP])
                refusal = route_refusal(current, footprint, pose, route)
                record(journal, {"attempt": index, "event": "PRE_ARM_REVALIDATION", "start": pose,
                                 "goal": goal, "start_stamp_ns": stamp, "map_stamp_ns": current.stamp,
                                 "map": map_name, "costmap": cost_name, "refusal": refusal})
                if refusal:
                    print(f"{refusal}. Choose another goal or CANCEL.", flush=True)
                    continue
                return path[0], route
    finally:
        plan.destroy()


def exercise(check, owner, pump, report, footprint, verify_graph):
    require(sys.stdin.isatty(), "SUPERVISED_TRIAL_REQUIRES_OPERATOR_TERMINAL")

    def preflight():
        require(pump(5, lambda: live_inputs(check) and owner.quiet_feedback()
                     and planner.costmap_matches(Grid(check.live_map), check.grids.get(planner.COSTMAP))
                     and verify_graph(check) is not None), "SUPERVISED_MOTION_PREFLIGHT_UNVERIFIED")
        verify_tf_owners(check)

    path, route = select_route(check, pump, footprint, preflight)
    report["operator_route_and_cutoff_attested"] = True
    report["authorized_goal_map_xy_yaw"] = route[-1]
    report["pre_motion_localization"] = localization(check)
    print("CANCEL + Enter or Ctrl+C requests STOP. Use the independent cutoff if safety is in doubt.", flush=True)
    action = ActionClient(check, FollowPath, FOLLOW_PATH)
    next_graph_check = 0

    def guard():
        nonlocal next_graph_check
        if operator_line() is not None:
            raise OperatorCancel("UNEXPECTED_INPUT_WHILE_SUPERVISING")
        require(not check.failure and live_inputs(check), "MOTION_INPUTS_LOST")
        if "armed_epoch" not in report:
            pose, _ = localization(check)
            refusal = route_refusal(Grid(check.live_map), footprint, pose, route)
            require(refusal is None, refusal)
        now = time.monotonic_ns()
        if now >= next_graph_check:
            require(verify_graph(check) is not None, "MOTION_GRAPH_AUTHORITY_LOST")
            next_graph_check = now + slam.NS

    try:
        outcome = "SUCCEEDED"
        try:
            # Poll cancellation also while waiting for an action handshake.
            def active_pump(seconds, ready):
                def poll():
                    if operator_line() is not None:
                        raise OperatorCancel("UNEXPECTED_INPUT_WHILE_SUPERVISING")
                    return ready()
                return pump(seconds, poll)

            execute_follow_path(check, owner, active_pump, report, action, path, guard)
        except (OperatorCancel, KeyboardInterrupt):
            outcome = "OPERATOR_CANCELLED"
            require(report.get("priority_stop_verified"), "CANCEL_STOP_UNVERIFIED")
            require(report.get("follow_path_cancel_acknowledged") is not False, "FOLLOW_PATH_CANCEL_UNVERIFIED")
        report["motion_outcome"] = outcome
        report["post_stop_controller"] = settle(owner, pump)
        report["post_stop_encoder_totals"] = owner.totals
        report["post_stop_localization"] = localization(check)
        print("Disconnect traction power now. Observe the cart independently.", flush=True)
        require(read_operator(pump, "Type STOPPED only after verifying physical rest and traction cutoff, "
                                   "or CANCEL.") == "STOPPED", "OPERATOR_STOP_OBSERVATION_UNCONFIRMED")
        report["physical_stop_observation"] = "OPERATOR_ATTESTED_REST_AND_CUTOFF"
        if outcome == "SUCCEEDED":
            require(report["nonzero_velocity_commands"] > 0 and report["moving_encoder_estimates"] > 0,
                    "LIVE_MOTION_NOT_DEMONSTRATED")
    finally:
        action.destroy()
