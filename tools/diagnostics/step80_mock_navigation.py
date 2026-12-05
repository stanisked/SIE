"""Isolated native navigation binding backed by the existing CRC mock ESP32."""

from dataclasses import asdict, is_dataclass
import statistics
import time
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
from sie_ros2.wheel_odometry_node import Covariance, ReceiptClock

from .step75_5a_slam import SCAN
from .step75_6e.synthetic import planar_rotation, room_scan
from .step76 import motor_off_v16 as wire
from .step76.nav2 import Nav2UnifiedUart, UartWorker
from .step77_4_motion import execute_follow_path, localization, settle
from .step80_experience import relative, transform


def device_for_fixture():
    # The committed fixture is supplied on PYTHONPATH by the Jazzy launcher.
    from test_step76_4_supervised import MovingDevice
    from test_step76_unified_uart import ManualRecoveryDevice

    class ClockedDevice(MovingDevice, ManualRecoveryDevice):
        def __init__(self):
            super().__init__()
            self.build = wire.uart.V16_SUPERVISED_BUILD
            self.wall = time.monotonic()

        def advance(self, seconds):
            # Preserve the mock's encoded wire airtime, while the actual host
            # scheduler uses real monotonic time and the DDS clock.
            if seconds:
                time.sleep(seconds)
            now = time.monotonic()
            super().advance(now - self.wall)
            self.wall = now

        def exchange(self, fd, timeout, request, attempt, receipt_clock=None):
            assert fd is None
            self.advance(0)
            start = time.monotonic_ns()
            reply = super().exchange(fd, timeout, request, attempt, receipt_clock)
            attempt.started_ns = start
            attempt.received_ns = time.monotonic_ns()
            return reply

    return ClockedDevice()


class MockNavigation:
    def __init__(self, node, recorder, mount, geometry, stack):
        self.node = node
        self.recorder = recorder
        self.mount = mount["translation_xyz_m"]
        self.odom = None
        self.map_from_odom = (0., 0., 0.)
        self.last_scan_stamp = None
        self.events = []
        self.trajectory = []
        self.failure = None
        self.device = device_for_fixture()
        stack.enter_context(patch.object(wire.uart, "exchange_frame", self.device.exchange))
        node.tf_buffer = Buffer()
        self.listener = TransformListener(node.tf_buffer, node)
        node.last_disarmed_velocity = None
        node.last_encoder_stamp = None
        self.static = StaticTransformBroadcaster(node)
        self.static.sendTransform(self.static_transform("base_link", "ld19_sensor",
                                                       (*self.mount[:2], mount["rpy_rad"][2]),
                                                       self.mount[2]))
        self.scan = node.create_publisher(LaserScan, SCAN, qos_profile_sensor_data)
        self.timer = node.create_timer(.02, self.publish_scan)
        binding = Nav2UnifiedUart(
            node, wire.Session(None, None, record_attempt=self.on_attempt), geometry,
            covariance=Covariance(), timing=ReceiptClock(.35, .1),
            acquisition_hz=10, max_interval_us=350000, emit=self.on_event,
            command_topic=recorder.velocity_topic)
        binding.owner.manual_recovery = True
        self.worker = UartWorker(binding.owner, lambda: rclpy.spin_once(node, timeout_sec=.005))
        stack.callback(self.worker.close)
        stack.callback(self.worker.cleanup)
        self.boot = self.worker.initialize()

    def on_attempt(self, row):
        self.recorder.write("uart_attempts.jsonl", {"scenario": self.recorder.phase, **row})

    def on_event(self, event, **items):
        if event == "sample":
            estimate = items["update"].estimate
            self.node.last_encoder_stamp = items["attempt"].ros_receipt_ns if estimate else None
            if estimate:
                pose = estimate.pose
                self.odom = ((pose.x, pose.y, pose.yaw), self.node.last_encoder_stamp)
        elif event == "nav2_velocity_not_offered":
            self.node.last_disarmed_velocity = items["source"]
        elif event == "nav2_integration_refused":
            self.failure = items["reason"]
        if event in {"sample", "target_delivered", "stop_selected", "stop_observed",
                     "motion_blocked", "reversal_rearmed", "nav2_integration_refused"}:
            row = {"event": event, "scenario": self.recorder.phase,
                   **{key: asdict(value) if is_dataclass(value) else value for key, value in items.items()}}
            self.events.append(row)
            self.recorder.write("mock_execution.jsonl", row)

    def static_transform(self, parent, child, pose, height=0.):
        message = TransformStamped()
        message.header.frame_id, message.child_frame_id = parent, child
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.transform.translation.x, message.transform.translation.y = pose[:2]
        message.transform.translation.z = height
        planar_rotation(message.transform.rotation, pose[2])
        return message

    def place(self, pose, pump):
        # Reset only the test map relation between independent cases.
        # Wheel totals, odometry and the transport epoch stay continuous.
        if not pump(3, lambda: self.odom is not None and self.worker.quiet_feedback()):
            raise RuntimeError("MOCK_STATIONARY_FEEDBACK_MISSING")
        current, _ = self.odom
        self.map_from_odom = transform(pose, relative(current, (0., 0., 0.)))
        self.static.sendTransform(self.static_transform("map", "odom", self.map_from_odom))

    def prepare_startup(self, pump, timeout):
        self.place((0., 0., 0.), pump)

        def ready():
            stamp = self.node.last_encoder_stamp
            return (stamp is not None and self.worker.quiet_feedback()
                    and self.node.tf_buffer.can_transform("map", "ld19_sensor", Time(nanoseconds=stamp)))

        if not pump(timeout, ready):
            raise RuntimeError("MOCK_STARTUP_SCAN_TF_CHAIN_UNAVAILABLE")

    def publish_scan(self):
        sample = self.odom
        if sample is None or sample[1] == self.last_scan_stamp:
            return
        odom, stamp = sample
        pose = transform(self.map_from_odom, odom)
        self.scan.publish(room_scan(Time(nanoseconds=stamp), pose, self.mount))
        self.trajectory.append(pose)
        self.recorder.write("synthetic_pose.jsonl", dict(stamp_ns=stamp, map_pose=pose, odom_pose=odom))
        self.last_scan_stamp = stamp

    def check(self):
        if self.failure:
            raise RuntimeError(f"MOCK_NAVIGATION_AUTHORITY:{self.failure}")
        if self.worker.failure is not None:
            raise self.worker.failure

    def follow(self, action, path, pump):
        report = {"submitted_goals": 0}
        begin = len(self.events)
        from .step77_4_motion import OperatorCancel

        begin_pose = len(self.trajectory)
        deadline = time.monotonic() + 35.

        def fixture_pump(seconds, ready):
            if time.monotonic() >= deadline:
                raise OperatorCancel()
            return pump(seconds, ready)

        try:
            outcome = execute_follow_path(self.node, self.worker, fixture_pump, report, action, path, self.check)
        except OperatorCancel:
            if not (report.get("priority_stop_verified") and report.get("follow_path_terminated")):
                raise
            outcome = "FIXTURE_EXECUTION_BUDGET_EXPIRED"
        if report.get("priority_stop_verified"):
            report["post_stop_controller"] = settle(self.worker, pump, recovery=True)
        proof = localization(self.node)
        delivered = [row for row in self.events[begin:] if row["event"] == "target_delivered"]
        ack_ms = [(row["attempt"]["ros_receipt_ns"] - row["source"]["stamp_ros_ns"]) / 1e6
                  for row in delivered]
        latency = {"median": statistics.median(ack_ms), "max": max(ack_ms)} if ack_ms else None
        report.update(outcome=outcome, accepted_targets=[row["targets"] for row in delivered],
                      target_epochs=list(dict.fromkeys(row["epoch"] for row in delivered)),
                      reversal_rearms=sum(row["event"] == "reversal_rearmed" for row in self.events[begin:]),
                      stop_requests=[row["reason"] for row in self.events[begin:] if row["event"] == "stop_selected"],
                      settled_pose=proof, mock_boot=self.boot,
                      observed_map_trajectory=self.trajectory[begin_pose:],
                      source_stamp_to_mock_ack_ms=latency)
        return report
