"""Isolated native navigation binding backed by the existing CRC mock ESP32."""

from dataclasses import asdict, dataclass, is_dataclass
import math
import statistics
import time
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener
from sie_ros2.wheel_odometry_node import Covariance, ReceiptClock

from .step75_5a_slam import SCAN
from .step75_6e.synthetic import planar_rotation, room_scan
from .step76 import motor_off_v16 as wire
from .step76.execution import MAX_AGE_NS
from .step76.nav2 import Nav2UnifiedUart, UartWorker
from .step77_4_motion import execute_follow_path, settle
from .step80_experience import relative, transform
from .step75_6b.recorded_grid import Footprint, planar_yaw
from .step76.nav2 import endpoint_owner
from .step76.unified_uart import TARGET_LIMIT
from .step80_experience import cost_grid, pose_of
from .step81_route import departure_hits, rotation_target


class InvalidFixture(RuntimeError):
    pass


def agrees(a, b):
    return math.dist(a[:2], b[:2]) <= 1e-6 and abs(math.remainder(a[2] - b[2], math.tau)) <= 1e-6



@dataclass(frozen=True)
class EncoderPose:
    odom: tuple
    stamp: int
    wire_start: int
    receipt: int
    continuity: int


@dataclass(frozen=True)
class SpatialSnapshot:
    encoder: EncoderPose
    mapped: tuple
    placement: int


def tf_pose(buffer, frame, stamp):
    row = buffer.lookup_transform(frame, "base_link", stamp)
    translation, rotation = row.transform.translation, row.transform.rotation
    return (translation.x, translation.y, planar_yaw((rotation.x, rotation.y, rotation.z, rotation.w)))


class FixtureDeparture:
    """Check current grids using an immutable, fresh synthetic SE(2) snapshot."""

    def __init__(self, mock, footprint, grid):
        self.mock = mock
        self.footprint = footprint
        self.grid = grid
        self.snapshot = None
        self.invalidated_through = 0
        self.previous = None

    def record(self, detail, refusal, **fields):
        key = self.mock.recorder.phase, detail, refusal
        if key != self.previous:
            self.mock.recorder.write("spatial_snapshot.jsonl",
                                     dict(scenario=key[0], detail=detail, refusal=refusal, **fields))
            self.previous = key
        return refusal

    def invalidate(self, stamp=0):
        if self.snapshot is not None:
            stamp = max(stamp, self.snapshot.encoder.stamp)
        self.snapshot = None
        self.invalidated_through = max(self.invalidated_through, stamp)

    @staticmethod
    def fresh(now, stamp):
        return 0 <= now - stamp < MAX_AGE_NS

    def __call__(self, part, expected, stopped_stamp, tolerances):
        mock = self.mock
        latest = mock.encoder
        now = mock.worker.now()
        ros_now = mock.node.get_clock().now().nanoseconds
        refuse = "MANEUVER_LOCALIZATION_UNAVAILABLE"
        if (latest is None or mock.worker.failure is not None
                or not self.fresh(now, latest.receipt) or not self.fresh(ros_now, latest.stamp)):
            self.invalidate(latest.stamp if latest is not None else 0)
            return self.record("ENCODER_FEEDBACK_INVALID", refuse,
                               encoder_stamp_ns=latest.stamp if latest is not None else None)
        if not mock.localization_authority():
            self.invalidate(latest.stamp)
            return self.record("LOCALIZATION_AUTHORITY_LOST", refuse)

        def current_placement(snapshot):
            return (snapshot is not None and snapshot.placement == mock.placement
                    and snapshot.encoder.continuity == latest.continuity)

        if not current_placement(self.snapshot):
            self.snapshot = None
        candidate = mock.map_sample
        detail = "SNAPSHOT_TIMESTAMP_MISMATCH"
        if current_placement(candidate):
            observed = candidate.encoder
            if (self.invalidated_through < observed.stamp <= latest.stamp
                    and (self.snapshot is None or self.snapshot.encoder.stamp <= observed.stamp)
                    and self.fresh(now, observed.receipt) and self.fresh(ros_now, observed.stamp)):
                at = Time(nanoseconds=observed.stamp)
                try:
                    mapped = tf_pose(mock.node.tf_buffer, "map", at)
                    odom = tf_pose(mock.node.tf_buffer, "odom", at)
                except TransformException:
                    detail = "TF_UNAVAILABLE"
                else:
                    if not (agrees(candidate.mapped, mapped) and agrees(observed.odom, odom)):
                        self.invalidate(latest.stamp)
                        return self.record("LOCALIZATION_AUTHORITY_INCONSISTENT", refuse,
                                           encoder_stamp_ns=latest.stamp, map_sample_stamp_ns=observed.stamp)
                    self.snapshot = candidate
                    if observed == latest:
                        detail = "COHERENT"
        snapshot = self.snapshot
        fields = dict(encoder_stamp_ns=latest.stamp, snapshot_stamp_ns=snapshot.encoder.stamp if snapshot else None,
                      map_sample_stamp_ns=candidate.encoder.stamp if candidate else None,
                      localization_state=detail)
        if snapshot is None:
            return self.record(detail, refuse, **fields)
        if (not self.fresh(now, snapshot.encoder.receipt)
                or not self.fresh(ros_now, snapshot.encoder.stamp)):
            self.snapshot = None
            return self.record("SNAPSHOT_EXPIRED", refuse, **fields)

        rotating = part.direction == "ROTATION"
        if (snapshot.encoder != latest and not (rotating and expected is None)
                or stopped_stamp is not None and snapshot.encoder.stamp < stopped_stamp):
            return self.record(detail, refuse, **fields)
        recorder = mock.recorder
        if (recorder.stale() or recorder.grid is None or recorder.grid["frame"] != "odom"
                or stopped_stamp is not None and recorder.grid["stamp_ns"] <= stopped_stamp):
            return self.record("OBSTACLE_OBSERVATION_UNAVAILABLE", "MANEUVER_OBSERVATION_UNAVAILABLE", **fields)

        body = self.footprint
        current = snapshot.mapped
        if rotating and expected is None:
            # ClockedDevice integrates signed wheel targets, bounded by the
            # existing UART target cap. Start at the wire request (before
            # capture), and include one tick per wheel for quantization.
            elapsed = (now - snapshot.encoder.wire_start) / 1e9
            tick_bound = TARGET_LIMIT * elapsed + 1
            total_travel = sum(mock.geometry.wheel_displacements(tick_bound, tick_bound))
            margin = total_travel / 2 + body.radius * total_travel / mock.geometry.track_width_m
            body = Footprint([(x + math.copysign(margin, x), y + math.copysign(margin, y))
                              for x, y in body.polygon])
            fields["motion_margin_m"] = margin
        points = ([rotation_target(current, part)] if rotating else [pose_of(p.pose) for p in part.path.poses])
        hits = departure_hits(body, self.grid, cost_grid(recorder.grid), current, snapshot.encoder.odom, points)
        if any(hits.values()):
            return self.record("SPATIAL_DEPARTURE_BLOCKED", "MANEUVER_DEPARTURE_BLOCKED", hits=hits, **fields)
        # The worker may invalidate feedback while the sweep is computed.
        feedback = mock.encoder
        if (feedback is None or feedback.continuity != latest.continuity
                or mock.worker.failure is not None or not self.fresh(mock.worker.now(), feedback.receipt)):
            self.invalidate(feedback.stamp if feedback is not None else latest.stamp)
            return self.record("ENCODER_FEEDBACK_INVALID", refuse, **fields)
        if not self.fresh(mock.worker.now(), snapshot.encoder.receipt):
            self.snapshot = None
            return self.record("SNAPSHOT_EXPIRED", refuse, **fields)
        return self.record(detail, None, **fields)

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
        self.geometry = geometry
        self.encoder = None
        self.encoder_continuity = 0
        self.map_from_odom = (0., 0., 0.)
        self.last_scan_stamp = None
        self.placement_stamp = None
        self.placement = 0
        self.map_sample = None
        self.events = []
        self.trajectory = []
        self.failure = None
        self.device = device_for_fixture()
        stack.enter_context(patch.object(wire.uart, "exchange_frame", self.device.exchange))
        node.tf_buffer = Buffer()
        self.listener = TransformListener(node.tf_buffer, node)
        self.pose_buffer = Buffer()
        self.pose_listener = TransformListener(self.pose_buffer, node)
        self.dynamic = TransformBroadcaster(node)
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
        self.binding = binding
        binding.owner.manual_recovery = True
        self.worker = UartWorker(binding.owner, lambda: rclpy.spin_once(node, timeout_sec=.005))
        stack.callback(self.worker.close)
        stack.callback(self.worker.cleanup)
        self.boot = self.worker.initialize()

    @property
    def odom(self):
        sample = self.encoder
        return (sample.odom, sample.stamp) if sample is not None else None

    def localization_authority(self):
        owner = self.node.get_fully_qualified_name()
        # The fixture owns both dynamic broadcasters on the same node.
        local_tf = [ep for ep in self.node.get_publishers_info_by_topic("/tf")
                    if endpoint_owner(ep) == owner and ep.topic_type == "tf2_msgs/msg/TFMessage"]
        return not self.failure and len(local_tf) == 2 and not self.binding.odom_contested()

    def on_attempt(self, row):
        self.recorder.write("uart_attempts.jsonl", {"scenario": self.recorder.phase, **row})

    def on_event(self, event, **items):
        if event == "sample":
            spatial = getattr(self.node, "coherent_spatial", None)
            if spatial is not None:
                spatial.feedback(items["attempt"], items["update"])
            estimate = items["update"].estimate
            attempt = items["attempt"]
            if estimate is None:
                self.encoder_continuity += 1
                self.encoder = None
                self.node.last_encoder_stamp = None
            else:
                pose = estimate.pose
                self.encoder = EncoderPose((pose.x, pose.y, pose.yaw), attempt.ros_receipt_ns,
                                           attempt.started_ns, attempt.received_ns, self.encoder_continuity)
                self.node.last_encoder_stamp = self.encoder.stamp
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
            raise InvalidFixture("MOCK_STATIONARY_FEEDBACK_MISSING")
        current, stamp = self.odom
        self.map_from_odom = transform(pose, relative(current, (0., 0., 0.)))
        self.placement_stamp = stamp
        self.placement += 1
        self.map_sample = None

    def spatial_proof(self, pump, *, start=None):
        proof = None

        def ready():
            nonlocal proof
            sample = self.map_sample
            if sample is None or self.placement_stamp is None:
                return False
            odom, mapped, stamp = sample.encoder.odom, sample.mapped, sample.encoder.stamp
            if self.encoder is None or sample.encoder.continuity != self.encoder.continuity:
                return False
            age = self.node.get_clock().now().nanoseconds - stamp
            if not self.worker.quiet_feedback() or not 0 <= age < MAX_AGE_NS:
                return False
            at = Time(nanoseconds=stamp)

            try:
                tf_odom = tf_pose(self.node.tf_buffer, "odom", at)
                tf_map = tf_pose(self.node.tf_buffer, "map", at)
                observed = tf_pose(self.pose_buffer, "map", at)
                latest = tf_pose(self.pose_buffer, "map", Time())
            except TransformException:
                return False
            if not (agrees(odom, tf_odom) and all(agrees(mapped, x) for x in (tf_map, observed, latest))
                    and (start is None or agrees(mapped, start))):
                return False
            proof = dict(stamp_ns=stamp, map_pose=mapped, odom_pose=odom, requested_start=start,
                         tf_map_pose=tf_map, independent_tf_map_pose=observed, latest_tf_map_pose=latest)
            return True

        if not pump(3, ready):
            raise InvalidFixture("SE2_POSE_CONSISTENCY_UNVERIFIED")
        return proof

    def prepare_startup(self, pump, timeout):
        self.place((0., 0., 0.), pump)
        self.spatial_proof(pump, start=(0., 0., 0.))

        def ready():
            stamp = self.node.last_encoder_stamp
            return (stamp is not None and self.worker.quiet_feedback()
                    and self.node.tf_buffer.can_transform("map", "ld19_sensor", Time(nanoseconds=stamp)))

        if not pump(timeout, ready):
            raise InvalidFixture("MOCK_STARTUP_SCAN_TF_CHAIN_UNAVAILABLE")

    def publish_scan(self):
        sample = self.encoder
        if (sample is None or (self.placement_stamp is not None and sample.stamp <= self.placement_stamp)
                or sample.stamp == self.last_scan_stamp):
            return
        odom, stamp = sample.odom, sample.stamp
        pose = transform(self.map_from_odom, odom)
        at = Time(nanoseconds=stamp)
        if self.placement_stamp is not None:
            edge = self.static_transform("map", "odom", self.map_from_odom)
            edge.header.stamp = at.to_msg()
            self.dynamic.sendTransform(edge)
        self.scan.publish(room_scan(at, pose, self.mount))
        self.map_sample = SpatialSnapshot(sample, pose, self.placement)
        self.trajectory.append(pose)
        self.recorder.write("synthetic_pose.jsonl", dict(stamp_ns=stamp, map_pose=pose, odom_pose=odom))
        self.last_scan_stamp = stamp

    def check(self):
        if self.failure:
            raise RuntimeError(f"MOCK_NAVIGATION_AUTHORITY:{self.failure}")
        if self.worker.failure is not None:
            raise self.worker.failure

    def follow(self, action, path, pump, *, start=None, maneuver_config=None, rotation=None, departure=None, start_check=None):
        report = {"submitted_goals": 0}
        report["start_spatial_proof"] = self.spatial_proof(pump, start=start)
        begin = len(self.events)
        from .step77_4_motion import OperatorCancel

        begin_pose = len(self.trajectory)
        deadline = time.monotonic() + 35.

        def fixture_pump(seconds, ready):
            if time.monotonic() >= deadline:
                raise OperatorCancel()
            return pump(seconds, ready)

        try:
            if maneuver_config is None:
                outcome = execute_follow_path(self.node, self.worker, fixture_pump, report, action, path, self.check,
                                              start_check=start_check)
            else:
                from .step77_4_motion import execute_maneuver_route

                first_proof = report["start_spatial_proof"]
                outcome = execute_maneuver_route(self.node, self.worker, fixture_pump, report, action, path,
                                                 self.check, start, maneuver_config, departure, {}, rotation=rotation)
                report["start_spatial_proof"] = first_proof
        except OperatorCancel:
            if not (report.get("priority_stop_verified") and report.get("follow_path_terminated")):
                raise
            outcome = "FIXTURE_EXECUTION_BUDGET_EXPIRED"
        if report.get("priority_stop_verified"):
            report["post_stop_controller"] = settle(self.worker, pump, recovery=True)
        try:
            proof = self.spatial_proof(pump)
        except InvalidFixture as exc:
            proof = None
            report["native_outcome"] = outcome
            report["fixture_error"] = str(exc)
            outcome = "INVALID_FIXTURE"
        report["stop_spatial_proof"] = proof
        delivered = [row for row in self.events[begin:] if row["event"] == "target_delivered"]
        ack_ms = [(row["attempt"]["ros_receipt_ns"] - row["source"]["stamp_ros_ns"]) / 1e6
                  for row in delivered]
        latency = {"median": statistics.median(ack_ms), "max": max(ack_ms)} if ack_ms else None
        report.update(outcome=outcome, accepted_targets=[row["targets"] for row in delivered],
                      target_epochs=list(dict.fromkeys(row["epoch"] for row in delivered)),
                      accepted_target_epochs=[row["epoch"] for row in delivered],
                      reversal_rearms=sum(row["event"] == "reversal_rearmed" for row in self.events[begin:]),
                      stop_requests=[row["reason"] for row in self.events[begin:] if row["event"] == "stop_selected"],
                      settled_pose=(proof["map_pose"], proof["stamp_ns"]) if proof else None, mock_boot=self.boot,
                      observed_map_trajectory=self.trajectory[begin_pose:],
                      source_stamp_to_mock_ack_ms=latency)
        return report
