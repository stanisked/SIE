"""Session-authorized Nav2 goals on the existing UnifiedUart owner."""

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
from .step75_6d import local_costmap
from .step75_6e import controller
from .step76.motor_off_v16 import record, require

FOLLOW_PATH = "/sie/diagnostics/step77_4/follow_path"


class OperatorCancel(RuntimeError):
    pass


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
    report.pop("priority_stop_verified", None)
    report.pop("follow_path_cancel_acknowledged", None)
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
        if handle.accepted:
            result = handle.get_result_async()

        def nav2_ready():
            if result.done():
                return True
            velocity = check.last_disarmed_velocity
            return (velocity is not None and (velocity.linear_x, velocity.angular_z) != (0, 0)
                    and owner.now() < velocity.deadline() and owner.quiet_feedback())

        if result is None:
            report["follow_path"] = {"accepted": False}
            stop_reason = "FOLLOW_PATH_REJECTED"
        else:
            require(pump(5, nav2_ready), "FRESH_NAV2_COMMAND_OR_QUIET_FEEDBACK_MISSING")
            if not result.done():
                guard()
                require(owner.rearm(), "CONTINUOUS_ARM_NOT_READY")
                report["armed_epoch"] = owner.epoch
            while not result.done():
                guard()
                require(owner.armed or owner.transition, f"DRIVE_DISARMED:{owner.stop_reason}")
                pump(.05, result.done)
            response = result.result()
            report["follow_path"] = {"status": response.status, "error_code": response.result.error_code,
                                     "error_msg": getattr(response.result, "error_msg", "")}
            stop_reason = ("FOLLOW_PATH_SUCCEEDED" if response.status == GoalStatus.STATUS_SUCCEEDED
                           and response.result.error_code == 0 else "FOLLOW_PATH_FAILED")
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
    return stop_reason


def exercise(check, owner, pump, report, verify_graph):
    require(sys.stdin.isatty(), "NAVIGATION_SESSION_REQUIRES_OPERATOR_TERMINAL")
    try:
        require(read_operator(pump, "Clear the test area, including obstacles below the LD19 plane. "
                              "Keep the independent traction cutoff in reach. "
                              "Type START to authorize the session or CANCEL.") == "START",
                "SESSION_NOT_AUTHORIZED")
    except OperatorCancel:
        report["motion_outcome"] = "OPERATOR_CANCELLED"
        return
    report["operator_session_authorized"] = True
    plan = ActionClient(check, ComputePathToPose, "/compute_path_to_pose")
    action = ActionClient(check, FollowPath, FOLLOW_PATH)
    next_graph_check = 0

    def guard():
        nonlocal next_graph_check
        require(not check.failure and live_inputs(check), "MOTION_INPUTS_LOST")
        now = time.monotonic_ns()
        if now >= next_graph_check:
            require(verify_graph(check) is not None, "MOTION_GRAPH_AUTHORITY_LOST")
            next_graph_check = now + slam.NS

    def active_pump(seconds, ready):
        def poll():
            operator_line()  # STOP, CANCEL and EOF interrupt even during action handshakes.
            return ready()
        return pump(seconds, poll)

    try:
        require(active_pump(5, plan.server_is_ready), "COMPUTE_PATH_TO_POSE_UNAVAILABLE")
        with (check.evidence / "navigation_goals.jsonl").open("x") as journal:
            while True:
                parts = read_operator(pump, "Enter GOAL x y yaw (map metres/radians) or CANCEL.").split()
                try:
                    if len(parts) != 4 or parts[0] != "GOAL":
                        raise ValueError("INVALID_GOAL")
                    goal = tuple(map(float, parts[1:]))
                    require(all(map(math.isfinite, goal)), "INVALID_GOAL")
                except ValueError:
                    print("Enter GOAL x y yaw or CANCEL.", flush=True)
                    continue
                require(active_pump(5, lambda: live_inputs(check)), "LIVE_INPUTS_UNVERIFIED")
                verify_tf_owners(check)
                guard()
                start, stamp = localization(check)
                paths = []
                row = planner.submit(check, plan, start, goal, "step77_5",
                                     start_stamp=Time(nanoseconds=stamp).to_msg(),
                                     pump=active_pump, on_path=paths.append)
                record(journal, {"event": "PLAN_RESULT", **row})
                if row.get("status") != GoalStatus.STATUS_SUCCEEDED or row.get("error_code") != 0:
                    print(f"Nav2 planning refused goal: {row.get('error_code')}. Choose another goal.", flush=True)
                    continue
                require(paths and paths[0].header.frame_id == "map" and paths[0].poses,
                        "INVALID_NAV2_PATH_PAYLOAD")
                report.pop("follow_path", None)
                outcome = execute_follow_path(check, owner, active_pump, report, action, paths[0], guard)
                report["post_stop_controller"] = settle(owner, active_pump)
                record(journal, {"event": "FOLLOW_PATH_RESULT", "goal": goal, "outcome": outcome,
                                 "action": report["follow_path"], "stop": report["post_stop_controller"]})
                print(f"{outcome}. Choose another goal or CANCEL.", flush=True)
    except OperatorCancel:
        report["motion_outcome"] = "OPERATOR_CANCELLED"
        if owner.claim_attempted:
            require(report.get("priority_stop_verified"), "CANCEL_STOP_UNVERIFIED")
            require(report.get("follow_path_cancel_acknowledged") is not False, "FOLLOW_PATH_CANCEL_UNVERIFIED")
            report["post_stop_controller"] = settle(owner, pump)
    finally:
        print("Session ended. Disconnect traction power with the independent cutoff.", flush=True)
        action.destroy()
        plan.destroy()
