"""Exercise the ROS-facing adapter through the existing CRC/framing fixture."""
from dataclasses import asdict, is_dataclass
from io import StringIO
import json
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sie_ros2.wheel_odometry import WheelGeometry
from sie_ros2.wheel_odometry_node import Covariance, ReceiptClock
from tf2_msgs.msg import TFMessage

from test_step76_4_supervised import MovingDevice
from tools.diagnostics.step76 import motor_off_v16 as wire
from tools.diagnostics.step76.nav2 import Nav2UnifiedUart
from tools.diagnostics.step76.unified_uart import MS, REVERSAL_REASON


def endpoint(name, topic_type, gid):
    return SimpleNamespace(node_namespace="/", node_name=name, topic_type=topic_type, endpoint_gid=gid)


class FixtureNode:
    def __init__(self):
        self.command = endpoint("controller_server", "geometry_msgs/msg/TwistStamped", b"nav2")
        self.endpoints = {
            "/planner_command": [self.command],
            "/tf": [endpoint("slam_toolbox", "tf2_msgs/msg/TFMessage", b"map")],
            "/tf_static": [endpoint("ld19_mount", "tf2_msgs/msg/TFMessage", b"mount")],
        }
        self.published = {}

    def resolve_topic_name(self, topic, **_):
        return "/planner_command" if topic == "cmd_vel" else topic

    def get_fully_qualified_name(self):
        return "/unified"

    def get_publishers_info_by_topic(self, topic):
        return self.endpoints.get(topic, [])

    def create_publisher(self, message_type, topic, qos, **_):
        self.endpoints.setdefault(topic, []).append(
            endpoint("unified", f"{message_type.__module__.split('.')[0]}/msg/{message_type.__name__}",
                     topic.encode()))
        messages = self.published[topic] = []
        return SimpleNamespace(publish=messages.append)

    def create_subscription(self, message_type, topic, callback, qos):
        assert message_type is TwistStamped and topic == "cmd_vel"
        self.callback = callback
        return object()

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=self.ros_ns()))


class Fixture:
    def __init__(self, monkeypatch, node=None, *, device=None, recovery=False):
        self.device = device if device is not None else MovingDevice()
        self.device.build = wire.uart.V16_SUPERVISED_BUILD
        self.device.mode = "STOPPED"
        self.device.reason = "STOP_REQUESTED"
        self.journal = StringIO()
        self.events = []
        self.node = node or FixtureNode()
        self.node.ros_ns = self.ros_ns
        monkeypatch.setattr(wire.uart, "exchange_frame", self.device.exchange)
        binding = Nav2UnifiedUart(self.node, wire.Session(100, self.journal), WheelGeometry(),
                                  covariance=Covariance(), timing=ReceiptClock(.35, .1),
                                  acquisition_hz=10, max_interval_us=350000,
                                  emit=self.emit, now=self.now)
        self.owner = binding.owner
        self.owner.manual_recovery = recovery
        self.owner.initialize()
        self.owner.step()
        self.device.advance(.10)
        self.owner.step()

    def now(self):
        return int(self.device.now * MS)

    def ros_ns(self):
        return 2_000_000_000 + self.now()

    def emit(self, event, **data):
        self.events.append(dict(event=event,
                                **{k: asdict(v) if is_dataclass(v) else v for k, v in data.items()}))

    def command(self, v=.08, w=0., *, age_ns=0, frame="base_link", linear_y=0., info=None):
        message = TwistStamped()
        message.header.frame_id = frame
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(self.ros_ns() - age_ns, 10**9)
        message.twist.linear.x = v
        message.twist.linear.y = linear_y
        message.twist.angular.z = w
        self.node.callback(message, {} if info is None else info)
        return message

    def deliver(self):
        previous = self.device.operations.count("CVEL_V1")
        for _ in range(35):
            self.step(.002)
            if self.device.operations.count("CVEL_V1") > previous:
                return
        pytest.fail("No wire target was delivered")

    def step(self, elapsed):
        self.owner.step()
        self.device.advance(elapsed)


def test_stamped_command_uses_one_wire_and_publishes_matched_odometry_tf(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.command()  # A packet is not an arm grant.
    fx.step(.002)
    assert "CARM_V1" not in fx.device.operations and "CVEL_V1" not in fx.device.operations
    assert fx.owner.rearm()
    fx.device.advance(.030)
    receipt_ns, ros_ns = fx.now(), fx.ros_ns()
    fx.command(.25, .6666666666666664, age_ns=25 * MS, info={"publisher_gid": {"data": b"nav2"}})
    fx.deliver()
    target = next(row for row in fx.events if row["event"] == "target_delivered")
    assert target["source"]["stamp_ros_ns"] == ros_ns - 25 * MS
    assert target["source"]["receipt_ros_ns"] == ros_ns
    assert target["source"]["receipt_monotonic_ns"] == receipt_ns
    assert target["source_deadline_ns"] == receipt_ns + 325 * MS
    assert target["targets"] == fx.device.targets == (300, 132)
    assert not any(op.startswith("CPWM_") for op in fx.device.operations)
    fx.step(.105)
    fx.step(.002)
    assert fx.node.published["/odom"][-1].pose.pose.position.x > 0
    for odom, tf in zip(fx.node.published["/odom"], fx.node.published["/tf"], strict=True):
        assert isinstance(odom, Odometry) and isinstance(tf, TFMessage)
        transform, = tf.transforms
        assert (transform.header.frame_id, transform.child_frame_id) == ("odom", "base_link")
        assert odom.header == transform.header and odom.child_frame_id == transform.child_frame_id
    assert len(fx.node.endpoints["/tf"]) == 2  # Unified odom and SLAM map transform.
    assert len(fx.node.endpoints["/tf_static"]) == 1
    transactions = [json.loads(row) for row in fx.journal.getvalue().splitlines()]
    assert len({row["request_id"] for row in transactions}) == len(transactions)
    assert {"CVEL_V1", "WHEEL_ENCODERS_V1"} <= {row["operation"] for row in transactions}


def test_queued_pre_arm_command_does_not_cross_explicit_rearm(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.command()
    fx.deliver()
    fx.owner.request_stop()
    fx.step(.002)
    for _ in range(25):
        fx.step(.02)
        if fx.device.mode == "STOPPED":
            break
    assert fx.device.mode == "STOPPED"
    # This distinct stamp was generated with the device disarmed.
    queued_stamp = fx.ros_ns()
    assert fx.owner.rearm()
    fx.command(age_ns=fx.ros_ns() - queued_stamp)
    assert fx.owner.pending is None
    assert fx.events[-1]["event"] == "nav2_velocity_before_arm"
    assert fx.device.operations.count("CVEL_V1") == 1
    assert fx.device.operations.count("STOP") == 1
    fx.device.advance(.002)
    fx.command()
    fx.deliver()
    assert fx.device.operations.count("CVEL_V1") == 2
    assert fx.device.targets == (81, 80)


@pytest.mark.parametrize(("changes", "reason"), [
    ({"frame": "map"}, "NAV2_VELOCITY_FRAME_MISMATCH"),
    ({"linear_y": .1}, "NAV2_INVALID_DIFFERENTIAL_DRIVE_TWIST"),
    ({"w": float("nan")}, "NAV2_INVALID_DIFFERENTIAL_DRIVE_TWIST"),
    ({"age_ns": -1}, "SOURCE_VELOCITY_STALE_OR_FUTURE"),
    ({"age_ns": 350 * MS}, "SOURCE_VELOCITY_STALE_OR_FUTURE"),
    ({"info": {"publisher_gid": {"data": b"other"}}}, "NAV2_VELOCITY_PUBLISHER_GID_MISMATCH"),
])
def test_invalid_packet_clears_pending_through_priority_stop(monkeypatch, changes, reason):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.command()
    fx.device.advance(.002)
    fx.command(**changes)
    assert fx.owner.pending is None
    fx.step(.002)
    assert fx.owner.stop_reason == reason
    assert "STOP" in fx.device.operations and "CVEL_V1" not in fx.device.operations


def test_foreign_publisher_cannot_submit_velocity(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.node.endpoints["/planner_command"].append(
        endpoint("teleop", "geometry_msgs/msg/TwistStamped", b"foreign"))
    fx.command()
    fx.step(.002)
    assert fx.owner.stop_reason == "NAV2_VELOCITY_AUTHORITY_MISMATCH"
    assert "CVEL_V1" not in fx.device.operations


def test_existing_odometry_authority_blocks_even_when_mapper_is_allowed(monkeypatch):
    node = FixtureNode()
    node.endpoints["/odom"] = [endpoint("old_wheel_node", "nav_msgs/msg/Odometry", b"old")]
    with pytest.raises(RuntimeError, match="NAV2_ODOMETRY_ALREADY_OWNED"):
        Fixture(monkeypatch, node)
    assert not node.published


def test_new_odometry_authority_stops_and_suppresses_duplicate_output(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    before = len(fx.node.published["/odom"])
    fx.node.endpoints["/odom"].append(endpoint("old_wheel_node", "nav_msgs/msg/Odometry", b"old"))
    fx.device.advance(.10)
    fx.step(.002)
    fx.step(.002)
    assert len(fx.node.published["/odom"]) == before
    assert fx.owner.stop_reason == "NAV2_ODOMETRY_AUTHORITY_CHANGED"


def test_fresh_zero_and_command_loss_use_existing_safety_paths(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.command()
    fx.deliver()
    fx.command(0.)
    fx.deliver()
    assert fx.owner.armed and fx.device.targets == (0, 0)
    assert "STOP" not in fx.device.operations
    for _ in range(125):
        fx.step(.002)
        if not fx.owner.armed:
            break
    assert fx.owner.stop_reason == "COMMAND_LEASE_STALE"
    assert fx.device.targets == (0, 0)
    fx.command()
    assert fx.owner.pending is None
    assert fx.device.operations.count("CARM_V1") == 1


def test_device_watchdog_can_win_during_host_pause(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.command()
    fx.deliver()
    fx.device.advance(.26)
    assert fx.device.reason == "COMMAND_WATCHDOG" and fx.device.targets == (0, 0)
    # STOP still goes to the wire. The unexpected epoch is terminal for the
    # host, including when it results from a watchdog before that STOP.
    with pytest.raises(ValueError, match="CONTINUOUS_EPOCH_CHANGED"):
        fx.owner.step()
    assert fx.owner.fatal and fx.owner.cleanup()
    fx.command()
    assert fx.owner.pending is None
    assert fx.device.operations.count("CARM_V1") == 1


def test_stamped_reversal_ignores_pre_settle_command(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.command()
    fx.deliver()
    fx.command(0., .35)
    fx.step(.002)
    assert fx.owner.transition and fx.owner.stop_reason == REVERSAL_REASON
    for _ in range(40):
        fx.command(0., .35)
        fx.step(.02)
        if fx.owner.transition_ready_ns is not None:
            break
    ready = fx.owner.transition_ready_ns
    assert ready is not None
    fx.command(0., .35, age_ns=fx.now() - ready + 1)
    assert fx.owner.pending is None
    assert fx.device.operations.count("CARM_V1") == 1
    fx.device.advance(.002)
    fx.command(0., .35)
    fx.deliver()
    assert fx.device.targets[0] > 0 > fx.device.targets[1]
    assert fx.device.operations.count("CARM_V1") == 2


@pytest.mark.parametrize("stop_during_read", [False, True])
def test_slow_uart_keeps_callback_latest_wins_and_stop_priority(monkeypatch, stop_during_read):
    from threading import Event, get_ident
    from time import monotonic, sleep

    from tools.diagnostics.step76.nav2 import UartWorker

    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.device.advance(.105)  # Make the next encoder poll due.
    entered, release = Event(), Event()
    stop_entered, stop_release = Event(), Event()
    called = []
    original = fx.owner.session.request

    def request(phase, operation, *args):
        called.append((operation, get_ident()))
        if operation == "WHEEL_ENCODERS_V1" and not entered.is_set():
            entered.set()
            assert release.wait(2)
        if stop_during_read and operation == "STOP":
            stop_entered.set()
            assert stop_release.wait(2)
        return original(phase, operation, *args)

    monkeypatch.setattr(fx.owner.session, "request", request)
    assert not fx.owner.pending
    worker = UartWorker(fx.owner, lambda: sleep(.001))
    try:
        worker.started = True  # Fixture initialized the owner before the test handoff.
        assert entered.wait(1)
        for velocity in (.08, .10, .12):
            fx.device.advance(.003)
            fx.command(velocity)
            assert not release.is_set()
        assert fx.owner.superseded == 2
        assert fx.owner.pending[0].linear_x == .12
        if stop_during_read:
            fx.owner.request_stop("OPERATOR_STOP")
            fx.device.advance(.003)
            fx.command(.14)
            assert fx.owner.pending is None
        release.set()
        if stop_during_read:
            assert stop_entered.wait(1)
            assert fx.owner.drive_state() == ("STOPPING", "OPERATOR_STOP")
            assert fx.owner.request_stop("FOLLOW_PATH_INTERRUPTED", reuse_confirmed=True) == "OPERATOR_STOP"
            assert fx.owner.stop_pending is None
            stop_release.set()
        deadline = monotonic() + 1
        operation = "STOP" if stop_during_read else "CVEL_V1"
        while operation not in fx.device.operations and monotonic() < deadline:
            sleep(.002)
        worker.status()  # Synchronize with the operation and its response.
        assert [op for op, _ in called[:2]] == ["WHEEL_ENCODERS_V1", operation]
        assert {tid for _, tid in called} == {worker.thread.ident}
        if stop_during_read:
            assert "CVEL_V1" not in fx.device.operations and not fx.owner.armed
            assert fx.device.operations.count("STOP") == 1
        else:
            delivered = [row for row in fx.events if row["event"] == "target_delivered"]
            assert [row["source"]["linear_x"] for row in delivered] == [.12]
            fx.owner.request_stop("OPERATOR_STOP")
            worker.step()
            assert fx.owner.stop_reason == "OPERATOR_STOP"
    finally:
        release.set()
        stop_release.set()
        worker.close()


def test_runtime_trace_records_native_publisher_and_counts_overflow(tmp_path, monkeypatch):
    from collections import deque
    from tools.diagnostics.step76 import nav2

    datagrams = deque()

    def recv(_):
        if not datagrams:
            raise BlockingIOError
        return datagrams.popleft()

    monkeypatch.setattr(nav2.socket, "socket", lambda *args: SimpleNamespace(
        bind=lambda _: None, recv=recv, close=lambda: None))
    path = tmp_path / "trace.jsonl"
    trace = nav2.CommandTrace(path, capacity=2, goal_checker_frame="odom")
    try:
        # Simulate contention with the writer: the producer must return.
        with trace.lock:
            trace.emit("lost")
        datagrams.append(b'{"event":"nav2_publication","trace_sequence":2}')
        datagrams.append(b'{"event":"nav2_goal_check","trace_sequence":1,"reached":true}')
        trace.emit("nav2_callback", source_stamp_ns=123)
    finally:
        trace.close()
    assert trace.drops == 1 and trace.publisher_drops == 1
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    assert {row["event"] for row in rows} == {"nav2_publication", "nav2_callback", "nav2_goal_check"}
    assert next(row for row in rows if row["event"] == "nav2_goal_check")["frame"] == "odom"


def test_continuous_commands_leave_slots_for_status_and_due_feedback(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.device.advance(.003)
    fx.command()
    fx.deliver()
    fx.owner.last_audit_ns = fx.now() - 500 * MS
    fx.owner.next_sample_ns = fx.now() + 50 * MS
    fx.device.advance(.003)
    fx.command(.10)
    fx.owner.step()
    assert fx.device.operations[-1] == "CSTATUS_V1"
    assert fx.owner.pending[0].linear_x == .10
    fx.device.advance(.003)
    fx.command(.12)
    fx.owner.next_sample_ns = fx.now()
    fx.owner.step()
    assert fx.device.operations[-1] == "WHEEL_ENCODERS_V1"
    fx.owner.step()
    assert fx.device.operations[-1] == "CVEL_V1"
    assert fx.events[-1]["source"]["linear_x"] == .12


def test_zfwtpi_prefers_refresh_to_audit_with_only_106ms_of_lease(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.device.advance(.003)
    fx.command()
    fx.deliver()
    owner = fx.owner
    # zfwtpi: poll 0x28C ended immediately before audit selection, leaving
    # 106 ms. The old 80 ms guard admitted audit plus the following poll.
    fx.device.advance(.106)
    owner.step()
    assert fx.device.operations[-1] == "WHEEL_ENCODERS_V1"
    owner.device_deadline = fx.device.deadline = owner.clock.bounds(fx.now())[1] + 106
    owner.last_audit_ns = fx.now() - 531 * MS
    fx.command(.118)
    assert owner.pending and owner.next_sample_ns > fx.now()
    assert 69.193 + 37.682 > 106
    beginning = len(fx.device.operations)
    owner.step()
    assert fx.device.operations[beginning:] == ["CVEL_V1"]
    assert owner.device_deadline > owner.clock.bounds(fx.now())[1] + 145

    # The renewed lease now fits the audit and feedback slots.
    fx.device.advance(.003)
    fx.command(.120)
    audit_start = fx.now()
    owner.step()
    assert fx.device.operations[-1] == "CSTATUS_V1"
    assert owner.last_audit_ns >= fx.now() - MS
    fx.device.advance(max(0, .069193 - (fx.now() - audit_start) / 1e9))
    if fx.now() < owner.next_sample_ns:
        fx.device.advance((owner.next_sample_ns - fx.now()) / 1e9 + .001)
    sample_start = fx.now()
    owner.step()
    assert fx.device.operations[-1] == "WHEEL_ENCODERS_V1"
    assert fx.now() - owner.feedback_ns < MS
    fx.device.advance(max(0, .037682 - (fx.now() - sample_start) / 1e9))
    fx.command(.122)
    owner.step()
    assert fx.device.operations[beginning:] == ["CVEL_V1", "CSTATUS_V1", "WHEEL_ENCODERS_V1", "CVEL_V1"]
    assert owner.armed and owner.stop_reason is None


@pytest.mark.parametrize("feedback_remaining_ms", [50, 200])
def test_due_encoder_only_yields_to_refresh_with_feedback_margin(monkeypatch, feedback_remaining_ms):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.device.advance(.003)
    fx.command()
    fx.deliver()
    owner = fx.owner
    owner.next_sample_ns = fx.now()
    owner.feedback_ns = fx.now() - (350 - feedback_remaining_ms) * MS
    owner.device_deadline = fx.device.deadline = owner.clock.bounds(fx.now())[1] + 62
    fx.command(.12)
    start = len(fx.device.operations)
    owner.step()
    if feedback_remaining_ms == 50:
        assert fx.device.operations[start:] == ["WHEEL_ENCODERS_V1"]
    else:
        owner.step()
        assert fx.device.operations[start:] == ["CVEL_V1", "WHEEL_ENCODERS_V1"]


def test_transient_missing_command_endpoint_does_not_extend_or_stop_lease(monkeypatch):
    fx = Fixture(monkeypatch)
    assert fx.owner.rearm()
    fx.command()
    fx.deliver()
    before = fx.owner.source_deadline
    publisher = fx.node.endpoints["/planner_command"].pop()
    fx.device.advance(.005)
    fx.command()
    assert fx.owner.source_deadline == before and not fx.owner.stop_pending
    assert fx.owner.pending is None
    fx.node.endpoints["/planner_command"].append(publisher)
    fx.command()
    assert fx.owner.pending is not None
