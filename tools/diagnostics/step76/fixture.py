"""Deterministic mock exercise and capture of the stationary real odometry input."""
from dataclasses import asdict, fields
import json
import time
from pathlib import Path

import yaml

from .execution import MAX_AGE_NS, Recorder, Velocity

ODOMETRY_CONFIG = Path("ros2/sie_ros2/config/wheel_odometry_v1.yaml")


def geometry_from_checkout(source):
    from sie_ros2.wheel_odometry import WheelGeometry

    values = yaml.safe_load((source / ODOMETRY_CONFIG).read_text())["sie_wheel_odometry"]["ros__parameters"]
    return WheelGeometry(**{key.name: values[key.name] for key in fields(WheelGeometry)})


def verify(geometry):
    # All timestamps and commands in this fixture are fabricated. No ROS command
    # publisher or hardware transport is constructed.
    origin = 1_000_000_000

    def sample(v=0., w=0., offset=0):
        now = origin + offset
        return Velocity(v, w, now, now, now)

    results = {}
    for case in ("steer_zero_stop", "command_expiry", "feedback_expiry", "link_loss"):
        drive = Recorder(geometry)
        if not drive.observe_encoder_odometry(sample()):
            raise RuntimeError("MOCK_ENCODER_FIXTURE_REFUSED")
        if not drive.offer(sample(.20, .4)):
            raise RuntimeError("MOCK_COMMAND_FIXTURE_REFUSED")
        first = drive.tick(origin)
        if not 0 < first.wheel_targets.left_m_s < first.wheel_targets.right_m_s:
            raise RuntimeError("MOCK_STEERING_SIGN")
        if case == "steer_zero_stop":
            drive.offer(sample(offset=1))
            if drive.tick(origin + 1).intent != "ZERO":
                raise RuntimeError("MOCK_ZERO_DID_NOT_REPLACE_TARGET")
            drive.offer(sample(.2, -.4, 2))
            drive.stop()
            expected = "STOP_REQUESTED"
            stop_time = origin + 2
        elif case == "command_expiry":
            drive.observe_encoder_odometry(sample(offset=MAX_AGE_NS))
            expected = "COMMAND_EXPIRED"
            stop_time = origin + MAX_AGE_NS
        elif case == "feedback_expiry":
            drive.offer(sample(.2, offset=MAX_AGE_NS))
            expected = "ENCODER_ODOMETRY_EXPIRED_OR_MISSING"
            stop_time = origin + MAX_AGE_NS
        else:
            drive.link_up = False
            expected = "MOCK_LINK_LOST"
            stop_time = origin + 1
        stopped = drive.tick(stop_time)
        if stopped.intent != "STOP" or stopped.reason != expected or stopped.mock_delivered != drive.link_up:
            raise RuntimeError(f"MOCK_STOP_UNVERIFIED:{case}")
        drive.link_up = True
        if drive.offer(sample(.2, .4, stop_time - origin + 1)):
            raise RuntimeError("MOCK_REARM_UNEXPECTED")
        recovered = drive.tick(stop_time + 1)
        if recovered.intent != "STOP" or not recovered.mock_delivered or recovered.physical_stop_verified:
            raise RuntimeError("MOCK_RECOVERY_STOP_UNVERIFIED")
        results[case] = [asdict(record) for record in drive.records]
    return results


def record_live(evidence, source, velocity_recorder):
    """Use one real encoder-derived odometry sample with a synthetic command."""
    if velocity_recorder.latest_odometry is None:
        raise RuntimeError("MOTOR_OFF_ODOMETRY_FEEDBACK_MISSING")
    observed = Velocity(*velocity_recorder.latest_odometry)
    if observed.linear_x != 0. or observed.angular_z != 0.:
        raise RuntimeError("MOTOR_OFF_ODOMETRY_NOT_STATIONARY")
    geometry = geometry_from_checkout(source)
    model = Recorder(geometry)
    if not model.observe_encoder_odometry(observed):
        raise RuntimeError("MOTOR_OFF_ODOMETRY_FEEDBACK_INVALID")
    now_ros = velocity_recorder.node.get_clock().now().nanoseconds
    now = time.monotonic_ns()
    command = Velocity(.20, .4, now_ros, now_ros, now)
    if not model.offer(command):
        raise RuntimeError("MOTOR_OFF_MOCK_REQUEST_INVALID")
    snapshot = model.tick(now)
    if (snapshot.intent != "WHEEL_TARGET" or snapshot.encoder_derived_wheel_rates is None
            or not snapshot.wheel_targets.right_m_s > snapshot.wheel_targets.left_m_s > 0.):
        raise RuntimeError("MOTOR_OFF_MOCK_TARGET_UNVERIFIED")
    model.stop()
    stopped = model.tick(time.monotonic_ns())
    if stopped.intent != "STOP" or not stopped.mock_delivered:
        raise RuntimeError("MOTOR_OFF_MOCK_STOP_UNVERIFIED")
    if not velocity_recorder.records:
        raise RuntimeError("CONTROLLER_ZERO_MISSING")
    row = velocity_recorder.records[-1]
    if row["header_frame_id"] != "base_link":
        raise RuntimeError("CONTROLLER_ZERO_FRAME_INVALID")
    controller_zero = Velocity(row["linear_x"], row["angular_z"], row["header_stamp_ns"],
                               row["receipt_ros_ns"], row["receipt_monotonic_ns"])
    idle = Recorder(geometry)
    if not idle.offer(controller_zero):
        raise RuntimeError("CONTROLLER_ZERO_STAMP_INVALID")
    zero = idle.tick(controller_zero.receipt_monotonic_ns)
    if zero.intent != "ZERO":
        raise RuntimeError("CONTROLLER_ZERO_MOCK_UNVERIFIED")
    report = {
        "result": "PASS", "transport": "IN_MEMORY_ONLY", "geometry": asdict(geometry),
        "navigation_admitted": False, "powered_motion_authorized": False, "physical_stop_verified": False,
        "odometry_input": "LIVE_ENCODER_DERIVED_ODOM", "observed_odometry": asdict(observed),
        "request_input": "SYNTHETIC_OFF_ROS", "synthetic_request": asdict(command),
        "controller_zero_replay": {"source": asdict(controller_zero), "receipt_time_model": asdict(zero)},
        "motor_off_trace": [asdict(snapshot), asdict(stopped)], "synthetic_cases": verify(geometry),
    }
    (evidence / "step76_mock_execution.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
