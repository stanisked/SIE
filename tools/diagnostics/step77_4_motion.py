"""Session-authorized Nav2 goals on the existing UnifiedUart owner."""

import math
import os
import select
import sys
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, FollowPath, Spin
from rclpy.action import ActionClient
from rclpy.time import Time
from tf2_ros import TransformException

from . import step75_5a_slam as slam
from .step75_6b import diagnostic as planner
from .step75_6e import controller
from .step76.motor_off_v16 import require

from .step76.unified_uart import REVERSAL_REASON

FOLLOW_PATH = "/sie/diagnostics/step77_4/follow_path"
RECOVERABLE_STOPS = {"ENCODER_ODOMETRY_STALE", "COMMAND_LEASE_STALE", "REVERSAL_SOURCE_EXPIRED",
                     "MANEUVER_CONTINUATION_WRONG_DIRECTION"}


class OperatorCancel(RuntimeError):
    pass


class MissionComplete(Exception):
    """An autonomous provider determined that the mission has finished."""


class LineCommands:
    """One explicitly authorized input channel, including a pipe or PTY."""

    def __init__(self, fd):
        self.fd = fd
        self.pending = b""

    def poll(self):
        if b"\n" not in self.pending:
            if not select.select([self.fd], [], [], 0)[0]:
                return None
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise OperatorCancel("OPERATOR_CANCELLED")
            self.pending += chunk
        raw, separator, pending = self.pending.partition(b"\n")
        if not separator:
            return None
        self.pending = pending
        line = raw.decode("utf-8", errors="replace").strip()
        if line in {"STOP", "CANCEL"}:
            raise OperatorCancel("OPERATOR_CANCELLED")
        return line

    def read(self, pump, prompt):
        print(prompt, flush=True)
        line = None

        def received():
            nonlocal line
            line = self.poll()
            return line is not None

        while not pump(.2, received):
            pass
        return line


def localization(check):
    spatial = getattr(check, "coherent_spatial", None)
    if spatial is not None:
        now = check.get_clock().now().nanoseconds

        def lookup(stamp):
            poses = []
            at = Time(nanoseconds=stamp)
            for frame in ("map", "odom"):
                try:
                    pose = check.tf_buffer.lookup_transform(frame, "base_link", at).transform
                except TransformException:
                    return None, None, f"{frame.upper()}_TF_UNAVAILABLE"
                position = planner.xyz(pose.translation)
                if not all(map(math.isfinite, position)) or abs(position[2]) > 1e-7:
                    raise ValueError("LIVE_LOCALIZATION_NONPLANAR_OR_INVALID")
                poses.append((*position[:2], planner.planar_yaw(planner.xyzw(pose.rotation))))
            return *poses, None

        worker = check.uart_worker
        selected = spatial.select(now, time.monotonic_ns(), lookup,
                                  authority_valid=not (getattr(check, "failure", None)
                                                       or worker.failure or worker.fatal))
        receipt = getattr(check, "spatial_status_journal", None)
        if selected.predicate is not None and receipt is not None:
            key = selected.predicate, selected.latest.stamp_ns if selected.latest else None
            if key != getattr(check, "last_spatial_status", None):
                receipt({"event": "COHERENT_SPATIAL_SELECTION", **selected.evidence(), "ros_now_ns": now})
                check.last_spatial_status = key
        if selected.pair is None:
            check.localization_unavailable_reason = selected.predicate
            return None
        if (not worker.armed and not worker.transition
                and (selected.distance_m > 0. or selected.heading_rad > 0.)):
            if receipt is not None:
                receipt({"event": "COHERENT_SPATIAL_SELECTION", **selected.evidence(),
                         "predicate": "STOPPED_POSE_PENDING_AT_LATEST_POSITION", "ros_now_ns": now})
            check.localization_unavailable_reason = "STOPPED_POSE_PENDING_AT_LATEST_POSITION"
            return None
        check.localization_unavailable_reason = None
        return selected.pair.mapped, selected.pair.encoder.stamp_ns

    stamp = check.last_encoder_stamp
    now = check.get_clock().now().nanoseconds
    if stamp is None:
        check.localization_unavailable_reason = "WAITING_FOR_ENCODER_FEEDBACK"
        return None
    if not 0 <= now - stamp <= controller.INPUT_MAX_AGE_S * slam.NS:
        check.localization_unavailable_reason = "WAITING_FOR_FRESH_ENCODER_FEEDBACK"
        return None
    try:
        pose = check.tf_buffer.lookup_transform("map", "base_link", Time(nanoseconds=stamp)).transform
    except TransformException:
        check.localization_unavailable_reason = "WAITING_FOR_MAP_POSE_AT_ENCODER_STAMP"
        return None
    check.localization_unavailable_reason = None
    position = planner.xyz(pose.translation)
    if not all(map(math.isfinite, position)) or abs(position[2]) > 1e-7:
        raise ValueError("LIVE_LOCALIZATION_NONPLANAR_OR_INVALID")
    return (*position[:2], planner.planar_yaw(planner.xyzw(pose.rotation))), stamp


def trace_stopped_pose(check, goal_index, goal, state, *, collect=False):
    trace = getattr(check, "motion_trace", None)
    if trace is None and not collect:
        return
    stamp = getattr(check, "last_encoder_stamp", None)
    frames = {}
    for frame in ("odom", "map"):
        if stamp is None:
            frames[frame] = {"unavailable": "NO_ENCODER_STAMP"}
            continue
        try:
            row = check.tf_buffer.lookup_transform(frame, "base_link", Time(nanoseconds=stamp))
        except TransformException as exc:
            frames[frame] = {"unavailable": str(exc)}
            continue
        resolution = "ENCODER_STAMP"
        frames[frame] = {"resolution": resolution, "stamp_ns": slam.stamp_ns(row.header.stamp),
                         "position_m": planner.xyz(row.transform.translation),
                         "orientation_xyzw": planner.xyzw(row.transform.rotation)}
    if trace is not None:
        trace.emit("post_stop_pose", goal_index=goal_index, requested_goal_map=goal,
                   expected_encoder_stamp_ns=stamp, boot_session_id=state.get("boot_session_id"),
                   stop_epoch=state.get("epoch"), poses=frames)
    return frames


def settle(owner, pump, *, recovery=False):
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
        return (mode["mode"] == "STOPPED" and owner.quiet_feedback() and
                (not recovery or mode["arm_ready"] and mode["encoder_sample_valid"] and
                 all(mode[f"{side}_applied_mode"] == "COAST" for side in ("left", "right"))))

    # This is the existing stopping qualification observation budget,
    # independent of the duration of a navigation goal.
    require(pump(1.8, ready), "ENCODER_SETTLE_UNVERIFIED")
    return owner.last_status


def execute_follow_path(check, owner, pump, report, action, path, guard, *, recovery_epoch=None, spin_goal=None, spin_check=None, continuation_direction=None, completion_check=None, start_check=None):
    """Keep stepping the existing owner while waiting on Nav2 actions."""
    handle = result = request = None
    worker_stopped = False
    previous_block = getattr(owner, "motion_blocked", None)
    label = "SPIN" if spin_goal is not None else "FOLLOW_PATH"
    interrupted = f"{label}_INTERRUPTED"
    stop_reason = interrupted
    if not pump(planner.ACTION_COMMUNICATION_S, action.server_is_ready):
        return f"{label}_UNAVAILABLE"
    if owner.mode == "LEGACY" and not pump(planner.ACTION_COMMUNICATION_S, owner.quiet_feedback):
        report["follow_path"] = {"submitted": False, "reason": "FRESH_QUIET_FEEDBACK_MISSING"}
        return "FRESH_QUIET_FEEDBACK_MISSING"
    report.pop("priority_stop_verified", None)
    report.pop("follow_path_cancel_acknowledged", None)
    report.pop("follow_path_terminated", None)
    try:
        if owner.mode == "LEGACY":
            owner.claim()
            settle(owner, pump)
        goal = spin_goal
        if goal is None:
            goal = FollowPath.Goal()
            goal.path = path
            goal.controller_id = "FollowPath"
            goal.goal_checker_id = "goal_checker"
            if hasattr(goal, "progress_checker_id"):
                goal.progress_checker_id = "progress_checker"
        check.last_disarmed_velocity = None
        request = action.send_goal_async(goal)
        report["submitted_goals"] += 1
        if not pump(planner.ACTION_COMMUNICATION_S, request.done):
            stop_reason = f"{label}_GOAL_RESPONSE_TIMEOUT"
        else:
            handle = request.result()
        if handle is not None and handle.accepted:
            result = handle.get_result_async()

        def nav2_ready():
            if result.done():
                return True
            velocity = check.last_disarmed_velocity
            return (velocity is not None and (velocity.linear_x, velocity.angular_z) != (0, 0)
                    and owner.now() < velocity.deadline() and owner.quiet_feedback())

        if result is None:
            report["follow_path"] = {"accepted": False}
            if handle is not None:
                stop_reason = f"{label}_REJECTED"
        else:
            ready = pump(5, nav2_ready)
            if not ready:
                velocity = check.last_disarmed_velocity
                if velocity is None or (velocity.linear_x, velocity.angular_z) == (0, 0):
                    stop_reason = "NO_NONZERO_NAV2_COMMAND"
                elif owner.now() >= velocity.deadline():
                    stop_reason = "NAV2_COMMAND_EXPIRED_BEFORE_ARM"
                else:
                    stop_reason = "ENCODER_QUIET_FEEDBACK_UNAVAILABLE_BEFORE_ARM"
            elif not result.done():
                guard()
                prearm = spin_check or start_check
                if prearm is not None:
                    refusal = prearm()
                    if refusal:
                        stop_reason = refusal
                        ready = False
                if ready and continuation_direction is not None:
                    velocity = check.last_disarmed_velocity
                    sign = 1 if continuation_direction == "FORWARD" else -1
                    report["continuation_first_command"] = {
                        "linear_x": velocity.linear_x, "angular_z": velocity.angular_z,
                        "source_stamp_ns": velocity.stamp_ros_ns}
                    if sign * velocity.linear_x <= 0:
                        stop_reason = "MANEUVER_CONTINUATION_WRONG_DIRECTION"
                        ready = False
            if ready and not result.done():
                if recovery_epoch is None:
                    ready = owner.rearm()
                elif localization(check) is None:
                    ready = False
                    stop_reason = "RECOVERY_LOCALIZATION_UNAVAILABLE_BEFORE_ARM"
                else:
                    ready = owner.rearm(recovery_epoch=recovery_epoch)
                if ready:
                    report["armed_epoch"] = owner.epoch
                elif stop_reason == interrupted:
                    stop_reason = "CONTINUOUS_ARM_NOT_READY"
            while ready and not result.done():
                guard()
                if spin_check is not None:
                    refusal = spin_check()
                    if refusal:
                        stop_reason = refusal
                        break
                state, reason = owner.drive_state()
                if state != "ACTIVE" and not (state == "STOPPING" and reason == REVERSAL_REASON):
                    worker_stopped = True
                    stop_reason = reason
                    break
                if completion_check is not None and completion_check():
                    stop_reason = "MANEUVER_TRANSITION_REACHED"
                    break
                pump(.05, result.done)
            if result.done():
                response = result.result()
                report["follow_path"] = {"status": response.status, "error_code": response.result.error_code,
                                         "error_msg": getattr(response.result, "error_msg", "")}
                if spin_goal is None and response.result.error_code == FollowPath.Result.NO_VALID_CONTROL:
                    capture = getattr(check, "record_collision_context", None)
                    if capture is not None:
                        try:
                            capture(path, response.result.error_code)
                        except (OSError, ValueError, TypeError, KeyError) as exc:
                            report["collision_context_error"] = str(exc)
                if stop_reason == interrupted:
                    if spin_goal is None and response.result.error_code == FollowPath.Result.CONTROLLER_TIMED_OUT:
                        stop_reason = "NAV2_LOCAL_COSTMAP_UPDATE_TIMEOUT"
                    elif spin_goal is not None and response.result.error_code == Spin.Result.COLLISION_AHEAD:
                        stop_reason = "MANEUVER_DEPARTURE_BLOCKED"
                    elif spin_goal is not None and response.result.error_code == Spin.Result.TF_ERROR:
                        stop_reason = "MANEUVER_LOCALIZATION_UNAVAILABLE"
                    else:
                        stop_reason = (f"{label}_SUCCEEDED" if response.status == GoalStatus.STATUS_SUCCEEDED
                                       and response.result.error_code == 0 else f"{label}_FAILED")
    except (OperatorCancel, KeyboardInterrupt):
        stop_reason = "OPERATOR_STOP"
        raise
    finally:
        # STOP takes precedence over waiting for an action server or result.
        # Attempt action cancellation even if the UART stop pathway fails.
        try:
            if owner.claim_attempted:
                # A failed worker RPC must invalidate the preceding goal's
                # stop proof before this attempt propagates its exception.
                report["priority_stop_verified"] = False
                selected_reason = owner.request_stop(stop_reason, reuse_confirmed=True)
                report["stop_request_reason"] = selected_reason
                try:
                    owner.step()
                except (ValueError, RuntimeError, OSError):
                    # The normal RPC rejects a failed worker. Its existing
                    # emergency cleanup path can still issue priority STOP
                    # and read the latched controller state on the same UART.
                    report["emergency_stop_acknowledged"] = owner.cleanup()
                    state = owner.last_status
                    if state is not None and state["mode"] == "FAULT":
                        report["terminal_controller_fault"] = state
                    raise
                report["priority_stop_verified"] = owner.drive_state() == ("STOPPED", selected_reason)
        finally:
            if stop_reason == interrupted:
                print("Motion interrupted. Use the independent traction cutoff now.", flush=True)
            terminated, acknowledged = planner.finish_action(check, request, handle, result)
            if acknowledged is not None:
                report["follow_path_cancel_acknowledged"] = acknowledged
            report["follow_path_terminated"] = terminated
    if owner.claim_attempted:
        require(report.get("priority_stop_verified"), "PRIORITY_STOP_UNVERIFIED")
    require(report.get("follow_path_terminated") is not False, "FOLLOW_PATH_TERMINATION_UNVERIFIED")
    block = getattr(owner, "motion_blocked", None)
    if block is not None and block is not previous_block:
        require(report.get("priority_stop_verified") and report.get("follow_path_terminated") is True,
                "MOTION_BLOCK_RECOVERY_AUTHORITY_UNVERIFIED")
        report["motion_block"] = block
        return "MOTION_BLOCKED"
    require(not worker_stopped or stop_reason in RECOVERABLE_STOPS, f"DRIVE_DISARMED:{stop_reason}")
    return stop_reason


def execute_maneuver_route(check, owner, pump, attempt, action, path, guard, start,
                           tolerances, departure, recovery, *, rotation=None, terminal_goal=None):
    from .step81_route import UnsupportedRoute, reached_transition, run_segments, segments

    try:
        parts = segments(path, start, allow_rotation=rotation is not None)
    except UnsupportedRoute as exc:
        return f"MANEUVER_{exc}"

    def move(part, index, current, continuation):
        step = {"submitted_goals": attempt["submitted_goals"], "maneuver_segment_start": current,
                "maneuver_segment_path": [(p.pose.position.x, p.pose.position.y) for p in part.path.poses]}
        # Clear the preceding segment's completion proof before new ownership.
        attempt.clear()
        attempt.update(step)
        totals_before = getattr(owner, "totals", None)
        try:
            if part.direction == "ROTATION":
                outcome = rotation.execute(check, owner, pump, step, part, guard, departure, tolerances,
                                           recovery if index == 0 else {})
            else:
                direction = part.direction if continuation is not None else None
                binding = rotation.binding if rotation is not None else getattr(check, "binding", None)
                if direction is not None and binding is not None:
                    binding.continuation_sign = 1 if direction == "FORWARD" else -1

                def crossing():
                    observed = localization(check)
                    return observed is not None and reached_transition(part, current, observed[0])

                completion = ({"completion_check": crossing} if index < len(parts) - 1 and departure is not None
                              else {})
                try:
                    outcome = execute_follow_path(check, owner, pump, step, action, part.path, guard,
                                                  continuation_direction=direction,
                                                  **completion, **(recovery if index == 0 else {}))
                finally:
                    if direction is not None and binding is not None:
                        binding.continuation_sign = None
        finally:
            attempt.update(step)
            if step.get("priority_stop_verified"):
                stopped = settle(owner, pump, recovery=bool(step.get("motion_block")))
                step["post_stop_controller"] = attempt["post_stop_controller"] = stopped
                if totals_before is not None and owner.totals is not None and part.direction != "ROTATION":
                    ticks = tuple(b - a for a, b in zip(totals_before, owner.totals))
                    step["translation_encoder_m"] = sum(owner.engine.geometry.wheel_displacements(*ticks)) / 2
                if "rotation_start" in step:
                    initial, totals, requested = step["rotation_start"]
                    if owner.totals is not None:
                        step["rotation_encoder"] = (initial, tuple(b - a for a, b in zip(totals, owner.totals)),
                                                    requested)
        return outcome, step

    def observe():
        current = None
        stopped_after = check.get_clock().now().nanoseconds

        def fresh():
            nonlocal current
            current = localization(check)
            return current is not None and current[1] > stopped_after

        if not pump(controller.INPUT_MAX_AGE_S, fresh):
            return None
        pose, stamp = current
        spatial = getattr(check, "coherent_spatial", None)
        if spatial is not None and spatial.last.pair and spatial.last.pair.encoder.stamp_ns == stamp:
            return pose, stamp, spatial.last.pair.odom
        return current

    def recheck(part, expected, stopped_stamp):
        reason = None
        def ready():
            nonlocal reason
            reason = departure(part, expected, stopped_stamp, tolerances)
            return reason not in {"MANEUVER_OBSERVATION_UNAVAILABLE", "MANEUVER_LOCALIZATION_UNAVAILABLE"}

        pump(controller.COSTMAP_MAX_AGE_S, ready)
        return reason

    outcome, proof = run_segments(parts, start, move, observe,
                                  observe_departure=recheck if departure is not None else None,
                                  xy_tolerance=tolerances[0], yaw_tolerance=tolerances[1],
                                  geometry=rotation.geometry if rotation is not None else None,
                                  terminal_goal=terminal_goal)
    attempt["maneuvers"] = proof
    return outcome


def exercise(check, owner, pump, report, *, read_command=None, poll_command=None, journal=None,
             on_outcome=None, orient_path=None, recovery_epoch=None, recovery_path_is_new=None,
             approach_is_new=None, maneuver_config=None, maneuver_departure=None, rotation=None, native_departure=None):
    """Run an explicitly authorized session using the supplied command source."""
    if read_command is None or poll_command is None:
        commands = LineCommands(sys.stdin.fileno())
        read_command = read_command or commands.read
        poll_command = poll_command or commands.poll
    def log(row):
        if on_outcome is not None:
            on_outcome(row)
        if journal is None:
            return
        try:
            journal(row)
        except (OSError, ValueError, TypeError) as exc:
            report["navigation_goal_evidence_error"] = str(exc)
    try:
        require(read_command(pump, "Clear the test area, including obstacles below the LD19 plane. "
                              "Keep the independent traction cutoff in reach. "
                              "Type START to authorize the session or CANCEL.") == "START",
                "SESSION_NOT_AUTHORIZED")
    except OperatorCancel:
        report["motion_outcome"] = "OPERATOR_CANCELLED"
        return
    report["operator_session_authorized"] = True
    plan = ActionClient(check, ComputePathToPose, "/compute_path_to_pose")
    action = ActionClient(check, FollowPath, FOLLOW_PATH)
    def guard():
        require(not check.failure, "MOTION_INPUT_AUTHORITY_FAILURE")

    def active_pump(seconds, ready):
        def poll():
            poll_command()  # STOP, CANCEL and EOF interrupt even during action handshakes.
            return ready()
        return pump(seconds, poll)

    def idle_pump(seconds, ready):
        def checked():
            guard()
            return ready()
        return pump(seconds, checked)

    goal_index = 0
    try:
        while True:
            parts = read_command(idle_pump, "Enter GOAL x y yaw (map metres/radians) or CANCEL.").split()
            try:
                if len(parts) != 4 or parts[0] != "GOAL":
                    raise ValueError("INVALID_GOAL")
                goal = tuple(map(float, parts[1:]))
                require(all(map(math.isfinite, goal)), "INVALID_GOAL")
            except ValueError:
                print("Enter GOAL x y yaw or CANCEL.", flush=True)
                continue
            current = None
            def localized():
                nonlocal current
                current = localization(check)
                return current is not None
            if not active_pump(5, localized):
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": "LOCALIZATION_UNAVAILABLE"})
                print("Localization unavailable. Submit a new goal when localization recovers.", flush=True)
                continue
            guard()
            start, stamp = current
            block_pending = getattr(owner, "motion_blocked", None) is not None
            planned_recovery_epoch = recovery_epoch(stamp) if block_pending and recovery_epoch is not None else None
            if block_pending and planned_recovery_epoch is None:
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": "RECOVERY_PLAN_CONTEXT_UNAVAILABLE"})
                continue
            paths = []
            if not active_pump(5, plan.server_is_ready) or not active_pump(5, action.server_is_ready):
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": "NAV2_ACTION_UNAVAILABLE"})
                print("Nav2 action unavailable. Choose a new goal when it returns.", flush=True)
                continue
            try:
                row = planner.submit(check, plan, start, goal, "step77_5",
                                     start_stamp=Time(nanoseconds=stamp).to_msg(),
                                     pump=active_pump, on_path=paths.append, live=True)
            except RuntimeError as exc:
                if not str(exc).startswith("TIMEOUT:"):
                    raise
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": str(exc)})
                continue
            log({"event": "PLAN_RESULT", "start_stamp_ns": stamp, **row})
            if row.get("status") != GoalStatus.STATUS_SUCCEEDED or row.get("error_code") != 0:
                print(f"Nav2 planning refused goal: {row.get('error_code')}. Choose another goal.", flush=True)
                continue
            require(paths and paths[0].header.frame_id == "map" and paths[0].poses,
                    "INVALID_NAV2_PATH_PAYLOAD")
            if recovery_path_is_new is not None and not recovery_path_is_new(paths[0]):
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": "RECOVERY_PATH_REPEATS_BLOCKED_ROUTE"})
                continue
            if approach_is_new is not None and not approach_is_new(paths[0], start):
                reason = ("APPROACH_REPEATS_FAILED_DEPARTURE" if maneuver_config is not None
                          else "APPROACH_REPEATS_NO_VALID_CONTROL")
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": reason})
                continue
            if native_departure is not None and native_departure(paths[0], history_only=True) == "APPROACH_REPEATS_FAILED_DEPARTURE":
                log({"event": "GOAL_DEFERRED", "goal": goal, "reason": "APPROACH_REPEATS_FAILED_DEPARTURE"})
                continue
            if orient_path is not None:
                arrival_yaw = orient_path(paths[0])
                if arrival_yaw is not None:
                    log({"event": "AUTONOMOUS_ARRIVAL_HEADING", "goal": goal,
                         "path_arrival_yaw_rad": arrival_yaw,
                         "path_end_xy_m": [paths[0].poses[-1].pose.position.x,
                                           paths[0].poses[-1].pose.position.y]})
            attempt = {"submitted_goals": report["submitted_goals"]}
            report.pop("maneuver_departure", None)
            goal_index += 1
            trace = getattr(check, "motion_trace", None)
            if trace is not None:
                trace.emit("follow_path_trace_start", goal_index=goal_index, requested_goal_map=goal,
                           initial_pose_map=start, initial_pose_stamp_ns=stamp,
                           path_stamp_ns=slam.stamp_ns(paths[0].header.stamp))
            delivered_before = report.get("nonzero_velocity_commands")
            stopped_poses = None
            try:
                recovery = {"recovery_epoch": planned_recovery_epoch} if block_pending else {}
                if maneuver_config is None:
                    if native_departure is not None:
                        recovery["start_check"] = lambda: native_departure(paths[0])
                    outcome = execute_follow_path(check, owner, active_pump, attempt, action, paths[0], guard,
                                                  **recovery)
                else:
                    outcome = execute_maneuver_route(
                        check, owner, active_pump, attempt, action, paths[0], guard, start,
                        maneuver_config, maneuver_departure, recovery, rotation=rotation, terminal_goal=goal)
            except (ValueError, RuntimeError, OSError) as exc:
                log({"event": "FOLLOW_PATH_INTERRUPTED", "goal": goal, "reason": str(exc),
                                 "stop_reason": attempt.get("stop_request_reason"),
                                 "controller_fault": attempt.get("terminal_controller_fault"),
                                 "armed_epoch": attempt.get("armed_epoch")})
                raise
            finally:
                # Keep the last execution proof for session shutdown. Goal
                # evidence comes exclusively from this invocation.
                if "priority_stop_verified" in attempt:
                    for key in ("post_stop_controller", "follow_path", "follow_path_cancel_acknowledged",
                                "follow_path_terminated", "armed_epoch", "stop_request_reason", "motion_block"):
                        report.pop(key, None)
                report.update(attempt)
                if attempt.get("priority_stop_verified"):
                    stopped = settle(owner, pump, recovery=True) if attempt.get("motion_block") else settle(owner, pump)
                    report["post_stop_controller"] = attempt["post_stop_controller"] = stopped
                    if on_outcome is not None:
                        stopped_poses = trace_stopped_pose(check, goal_index, goal, stopped, collect=True)
                    else:
                        trace_stopped_pose(check, goal_index, goal, stopped)
            if outcome == "MOTION_BLOCKED":
                # A post-settle ROS time is a lower bound for the next localization
                # observation, even if no map transform exists at this instant.
                log({"event": "MOTION_BLOCK_STOPPED", "goal": goal,
                     "start": attempt.get("maneuver_segment_start", start),
                     "block": attempt["motion_block"], "stop": stopped,
                     "path_xy": attempt.get("maneuver_segment_path") or
                         [(pose.pose.position.x, pose.pose.position.y) for pose in paths[0].poses],
                     "pose_after_ns": check.get_clock().now().nanoseconds})
            log({"event": "FOLLOW_PATH_RESULT", "goal": goal, "outcome": outcome,
                             "action": attempt.get("follow_path"), "stop": attempt.get("post_stop_controller"),
                             "armed_epoch": attempt.get("armed_epoch"),
                             "action_terminated": attempt.get("follow_path_terminated"),
                             "maneuvers": attempt.get("maneuvers"),
                             "departure_observation": report.get("maneuver_departure"),
                             "stopped_poses": stopped_poses,
                             "accepted_nonzero_commands": (report["nonzero_velocity_commands"] - delivered_before
                                                           if delivered_before is not None else None)})
            print(f"{outcome}. Choose another goal or CANCEL.", flush=True)
    except (OperatorCancel, MissionComplete) as exc:
        report["motion_outcome"] = "EXPLORATION_COMPLETE" if isinstance(exc, MissionComplete) else "OPERATOR_CANCELLED"
        if owner.claim_attempted:
            require(report.get("priority_stop_verified"), "CANCEL_STOP_UNVERIFIED")
            require(report.get("follow_path_terminated") is not False, "FOLLOW_PATH_TERMINATION_UNVERIFIED")
            if report.get("post_stop_controller") is None:
                report["post_stop_controller"] = settle(owner, pump)
    finally:
        print("Session ended. Disconnect traction power with the independent cutoff.", flush=True)
        action.destroy()
        plan.destroy()
