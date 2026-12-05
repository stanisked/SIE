"""Optional native Spin action on the existing navigation command authority."""

import math

from nav2_msgs.action import Spin
from rclpy.action import ActionClient

from .step81_route import rotation_target

OWNER = "/behavior_server"
TOPIC = "/sie/navigation/spin_cmd_vel"
ACTION = "/sie/navigation/spin"


def parameters(controller, costmap):
    rpp = controller["FollowPath"]
    return {OWNER: {"ros__parameters": {
        "behavior_plugins": ["spin"],
        "spin.plugin": "nav2_behaviors::Spin",
        "enable_stamped_cmd_vel": True,
        "local_frame": costmap["global_frame"],
        "robot_base_frame": costmap["robot_base_frame"],
        "transform_tolerance": costmap["transform_tolerance"],
        "cycle_frequency": float(controller["controller_frequency"]),
        "max_rotational_vel": rpp["rotate_to_heading_angular_vel"],
        "rotational_acc_lim": rpp.get("max_angular_accel", 3.2),
        # Let native Spin decelerate for short rotations without its 0.4 rad/s floor.
        "min_rotational_vel": 0.0,
    }}}


REMAPS = ("-r", f"cmd_vel:={TOPIC}", "-r", f"spin:={ACTION}")


class NativeRotation:
    def __init__(self, check, binding, geometry):
        self.geometry = geometry
        self.binding = binding
        self.subscription = binding.add_velocity_source(TOPIC, OWNER)
        self.action = ActionClient(check, Spin, ACTION)

    def execute(self, check, owner, pump, report, part, guard, departure, tolerances, recovery):
        from .step77_4_motion import execute_follow_path, localization
        from .step75_6b.diagnostic import ACTION_COMMUNICATION_S

        if departure is None:
            return "MANEUVER_OBSERVATION_UNAVAILABLE"
        if not pump(ACTION_COMMUNICATION_S, self.action.server_is_ready):
            return "SPIN_UNAVAILABLE"
        if not pump(ACTION_COMMUNICATION_S, owner.quiet_feedback):
            return "FRESH_QUIET_FEEDBACK_MISSING"
        localized = localization(check)
        if localized is None or owner.totals is None:
            return "MANEUVER_LOCALIZATION_UNAVAILABLE"
        start, stamp = localized
        requested = math.remainder(rotation_target(start, part)[2] - start[2], math.tau)
        quantum = sum(self.geometry.wheel_displacements(1, 1)) / self.geometry.track_width_m
        if abs(requested) <= quantum:
            # The required heading is indistinguishable from the current one.
            # Verify the original sweep and leave traction disarmed.
            refusal = departure(part, start, None, tolerances)
            if refusal:
                return refusal
            report["rotation_already_resolved"] = dict(pose=start, stamp_ns=stamp, residual_rad=requested,
                                                        encoder_yaw_quantum_rad=quantum)
            return "SPIN_ALREADY_RESOLVED"
        if part.rotation_rad * requested < 0:
            return "MANEUVER_CONTINUATION_WRONG_DIRECTION"

        def verify_sweep():
            return departure(part, None, None, tolerances)

        refusal = verify_sweep()
        if refusal:
            return refusal
        goal = Spin.Goal()
        goal.target_yaw = requested
        # A zero allowance disables Spin's elapsed-time limit on Jazzy.
        report.update(action_kind="SPIN", rotation_start=(start, owner.totals, requested),
                      rotation_start_stamp_ns=stamp)
        previous = self.binding.velocity_source
        self.binding.select_velocity_source((TOPIC, OWNER))
        try:
            return execute_follow_path(check, owner, pump, report, self.action, part.path, guard,
                                       spin_goal=goal, spin_check=verify_sweep, **recovery)
        finally:
            self.binding.select_velocity_source(previous)


def fixture_accepted(row, *, original):
    """Check execution and ownership evidence, in addition to action results."""
    run = row["mock_execution"]
    parts = run.get("maneuvers", ())
    expected = ["ROTATION", "REVERSE", "FORWARD"] if original else ["FORWARD", "REVERSE"]
    if ([p["direction"] for p in parts] != expected or row["outcome"] != "FOLLOW_PATH_SUCCEEDED"
            or row["executed_sweep_first_nonfree"] is not None or not run["stop_spatial_proof"]):
        return False
    if original:
        rotation, reverse = parts[:2]
        continuation = rotation.get("continuation") or {}
        if (not rotation.get("rotation_proof", {}).get("measurement_valid") or not row["start_spatial_proof"]
                or not continuation.get("departure_supported")
                or continuation["from_pose"] != rotation["stopped_pose"]
                or continuation["stamp_ns"] != rotation["stopped_stamp_ns"]
                or (reverse.get("continuation_first_command") or {}).get("linear_x", 0) >= 0):
            return False
    epochs = []
    signs = []
    for part in parts:
        stop = part.get("post_stop_controller") or {}
        epoch = part.get("armed_epoch")
        if (epoch is None or not part.get("priority_stop_verified") or not part.get("follow_path_terminated")
                or stop.get("mode") != "STOPPED" or not stop.get("encoder_sample_valid")
                or not all(stop.get(f"{side}_applied_pwm") == 0 for side in ("left", "right"))
                or not part.get("stopped_stamp_ns") or stop["epoch"] <= epoch
                or epochs and epochs[-1] >= epoch):
            return False
        epochs.append(epoch)
        if part["direction"] == "ROTATION":
            sign = math.copysign(1, part["rotation_proof"]["requested_rad"])
            signs.append((sign, -sign))
        else:
            sign = 1 if part["direction"] == "FORWARD" else -1
            signs.append((sign, sign))
    if epochs != run["target_epochs"]:
        return False
    return all(
        any(packet_epoch == epoch and r * right > 0 and l * left > 0
            for packet_epoch, (r, l) in zip(run["accepted_target_epochs"], run["accepted_targets"]))
        and all(r * right >= 0 and l * left >= 0
                for packet_epoch, (r, l) in zip(run["accepted_target_epochs"], run["accepted_targets"])
                if packet_epoch == epoch)
        for epoch, (right, left) in zip(epochs, signs))
