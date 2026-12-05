"""ROS wiring for the existing UnifiedUart owner in a shared navigation graph."""
from concurrent.futures import Future
from collections import deque
import json
import socket
from tempfile import TemporaryDirectory
from math import isfinite
from queue import Empty, SimpleQueue
from threading import Event, Lock, Thread, get_ident
from time import monotonic_ns

from .execution import MAX_AGE_NS, Velocity
from .unified_uart import UnifiedUart

TWIST_STAMPED = "geometry_msgs/msg/TwistStamped"
ODOMETRY = "nav_msgs/msg/Odometry"
NS = 1_000_000_000


class CommandTrace:
    """Bounded handoff to a background JSONL writer. Trace loss is harmless."""

    def __init__(self, path, capacity=4096, *, goal_checker_frame=None):
        self.items = deque()
        self.capacity = capacity
        self.lock = Lock()
        self.done = Event()
        self.drops = 0
        self.error = None
        self.publisher_error = None
        self.goal_checker_frame = goal_checker_frame
        self.goal_check_sequence = self.goal_check_drops = 0
        self.publisher_sequence = self.publisher_drops = 0
        self.address = None
        self.directory = None
        self.socket = None
        try:
            self.directory = TemporaryDirectory(prefix="sie-navtrace-", dir="/tmp")
            self.address = self.directory.name + "/publisher"
            self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM | socket.SOCK_NONBLOCK)
            self.socket.bind(self.address)
        except OSError as exc:
            self.publisher_error = str(exc)
            if self.socket:
                self.socket.close()
                self.socket = None
        self.thread = Thread(target=self.write, args=(path,), name="sie-command-trace")
        self.thread.start()

    def emit(self, event, **fields):
        if not self.lock.acquire(blocking=False):
            self.drops += 1
            return
        try:
            if len(self.items) >= self.capacity or self.error or self.done.is_set():
                self.drops += 1
            else:
                self.items.append({"event": event, "monotonic_ns": monotonic_ns(), **fields})
        finally:
            self.lock.release()

    def write(self, path):
        try:
            with path.open("x") as handle:
                while True:
                    closing = self.done.is_set()
                    with self.lock:
                        batch, self.items = self.items, deque()
                    for row in batch:
                        handle.write(json.dumps(row, allow_nan=False) + "\n")
                    if self.socket is not None:
                        for _ in range(self.capacity):
                            try:
                                raw = self.socket.recv(1024)
                            except BlockingIOError:
                                break
                            try:
                                row = json.loads(raw)
                                seq = row["trace_sequence"]
                                event = row["event"]
                                if event not in {"nav2_publication", "nav2_goal_check"} or type(seq) is not int:
                                    continue
                            except (ValueError, KeyError, TypeError):
                                continue
                            if event == "nav2_publication" and seq > self.publisher_sequence:
                                self.publisher_drops += seq - self.publisher_sequence - 1
                                self.publisher_sequence = seq
                            elif event == "nav2_goal_check":
                                row["frame"] = self.goal_checker_frame
                                # The Jazzy GoalChecker call takes headerless Pose arguments.
                                row["pose_stamp_provenance"] = "HEADERS_NOT_PASSED_BY_NAV2"
                                if seq > self.goal_check_sequence:
                                    self.goal_check_drops += seq - self.goal_check_sequence - 1
                                    self.goal_check_sequence = seq
                            handle.write(json.dumps(row) + "\n")
                    if closing:
                        break
                    self.done.wait(.05)
        except (OSError, ValueError) as exc:
            self.error = str(exc)

    def close(self):
        self.done.set()
        self.thread.join(timeout=1)
        if self.thread.is_alive():
            self.error = self.error or "TRACE_WRITER_DRAIN_TIMEOUT"
            return
        if self.socket:
            self.socket.close()
        if self.directory:
            self.directory.cleanup()


class UartWorker:
    """Runs the existing UART scheduler. ROS-side RPC waits keep spinning."""

    def __init__(self, owner, spin):
        self.core = owner
        self.spin = spin
        self.calls = SimpleQueue()
        self.done = Event()
        self.failure = None
        self.started = False
        self.thread = Thread(target=self.run, name="sie-unified-uart")
        self.thread.start()

    def run(self):
        self.core.owner = get_ident()
        while not self.done.is_set():
            try:
                try:
                    method, kwargs, future = self.calls.get(timeout=.002)
                except Empty:
                    if self.started and not self.failure:
                        self.core.step()
                    continue
                # A queued lifecycle request must yield to STOP already in the mailbox.
                with self.core.lock:
                    stop_pending = self.core.stop_pending is not None
                if stop_pending and self.started and not self.failure:
                    try:
                        self.core.step()
                    except Exception as exc:
                        self.failure = exc
                if self.failure is not None and method != "cleanup":
                    future.set_exception(self.failure)
                    continue
                try:
                    result = getattr(self.core, method)(**kwargs)
                    if method == "initialize":
                        self.started = True
                    future.set_result(result)
                except Exception as exc:
                    future.set_exception(exc)
            except Exception as exc:
                self.failure = exc

    def call(self, method, **kwargs):
        if self.failure is not None and method != "cleanup":
            raise self.failure
        future = Future()
        self.calls.put((method, kwargs, future))
        while not future.done():
            self.spin()
        return future.result()

    def __getattr__(self, name):
        return getattr(self.core, name)

    def initialize(self):
        return self.call("initialize")

    def status(self):
        return self.call("status")

    def claim(self):
        return self.call("claim")

    def rearm(self, **kwargs):
        return self.call("rearm", **kwargs)

    def step(self):
        return self.call("step")

    def cleanup(self):
        return self.call("cleanup")

    def close(self):
        self.done.set()
        self.thread.join()


def stamped_velocity(message, receipt_ros_ns, receipt_monotonic_ns):
    from sie_ros2.wheel_odometry_node import CHILD

    if message.header.frame_id != CHILD:
        raise ValueError("NAV2_VELOCITY_FRAME_MISMATCH")
    twist = message.twist
    linear, angular = twist.linear, twist.angular
    if (not isfinite(linear.x) or not isfinite(angular.z)
            or any(value != 0.0 for value in (linear.y, linear.z, angular.x, angular.y))):
        raise ValueError("NAV2_INVALID_DIFFERENTIAL_DRIVE_TWIST")
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        raise ValueError("NAV2_INVALID_HEADER_STAMP")
    return Velocity(linear.x, angular.z, stamp.sec * NS + stamp.nanosec,
                    receipt_ros_ns, receipt_monotonic_ns)


def endpoint_owner(endpoint):
    return f"{endpoint.node_namespace.rstrip('/')}/{endpoint.node_name}"


def message_gid(info):
    gid = info.get("publisher_gid")
    if isinstance(gid, dict):
        gid = gid.get("data")
    return bytes(gid) if gid is not None else b""


class Nav2UnifiedUart:
    """Bind a caller-owned ROS node and an already leased UART session.

    The caller keeps lifecycle and execution authorization and uses the existing STOP/cleanup path
    before releasing the UART. Receiving a TwistStamped never grants an arm.
    """

    def __init__(self, node, session, geometry, *, covariance, timing, acquisition_hz,
                 max_interval_us, emit, command_topic="cmd_vel", controller="/controller_server",
                 now=monotonic_ns, trace=None):
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from tf2_ros import TransformBroadcaster

        self.trace = trace
        self.node = node
        self.timing = timing
        self.covariance = covariance
        self.controller = controller
        self.odom_topic = node.resolve_topic_name("/odom")
        self.command_topic = node.resolve_topic_name(command_topic)
        self.velocity_source = (self.command_topic, controller)
        self.velocity_source_after_ns = None
        self.continuation_sign = None
        if node.get_publishers_info_by_topic(self.odom_topic):
            raise RuntimeError("NAV2_ODOMETRY_ALREADY_OWNED")
        # /tf is shared with SLAM Toolbox. This owner only publishes
        # odom -> base_link, paired with the encoder-derived /odom sample.
        self.odom = node.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(node)
        session.ros_now_ns = self.ros_now
        self.owner = UnifiedUart(session, geometry, acquisition_hz=acquisition_hz,
                                 max_interval_us=max_interval_us, timing_check=timing.check,
                                 emit=emit, publish=self.publish, supervised_drive=True, now=now, trace=trace)
        self.subscription = node.create_subscription(TwistStamped, command_topic, self.on_command, 1)

    def add_velocity_source(self, topic, publisher):
        from geometry_msgs.msg import TwistStamped

        resolved = self.node.resolve_topic_name(topic)
        return self.node.create_subscription(
            TwistStamped, resolved, lambda message, info: self.receive_velocity(message, info, (resolved, publisher)), 1)

    def select_velocity_source(self, source):
        self.velocity_source_after_ns = self.ros_now()
        self.velocity_source = source

    def ros_now(self):
        return self.node.get_clock().now().nanoseconds

    def refuse(self, reason):
        if self.owner.armed or self.owner.transition:
            self.owner.request_stop(reason)
        self.owner.emit("nav2_integration_refused", reason=reason)

    def odom_contested(self):
        publishers = self.node.get_publishers_info_by_topic(self.odom_topic)
        return len(publishers) > 1 or any(
            endpoint_owner(ep) != self.node.get_fully_qualified_name() or ep.topic_type != ODOMETRY
            for ep in publishers)

    def on_command(self, message, info):
        self.receive_velocity(message, info, (self.command_topic, self.controller))

    def receive_velocity(self, message, info, source):
        topic, publisher = source
        if (topic, publisher) != self.velocity_source:
            return
        stamp = message.header.stamp
        if self.velocity_source_after_ns is not None and stamp.sec * NS + stamp.nanosec <= self.velocity_source_after_ns:
            return
        received_ns = self.owner.now()
        ros_ns = self.ros_now()
        if self.trace:
            self.trace("nav2_callback", source_stamp_ns=stamp.sec * NS + stamp.nanosec,
                       callback_ns=received_ns, receipt_ros_ns=ros_ns,
                       dds_source_ns=info.get("source_timestamp"),
                       dds_received_ns=info.get("received_timestamp"),
                       publication_sequence=info.get("publication_sequence_number"),
                       publisher_gid=message_gid(info).hex())
        if self.odom_contested():
            self.refuse("NAV2_ODOMETRY_AUTHORITY_CHANGED")
            return
        endpoints = self.node.get_publishers_info_by_topic(topic)
        if (not endpoints or (len(endpoints) == 1 and
                             endpoints[0].node_name in {"", "_NODE_NAME_UNKNOWN_"})):
            # An absent discovery entry cannot authenticate a new command.
            # Preserve the last accepted deadline and let its lease expire.
            return
        if (len(endpoints) != 1 or endpoint_owner(endpoints[0]) != publisher
                or endpoints[0].topic_type != TWIST_STAMPED):
            self.refuse("NAV2_VELOCITY_AUTHORITY_MISMATCH")
            return
        # Jazzy may omit publisher GID in rclpy. Its graph still has to
        # report the one explicitly bound Controller Server publisher.
        gid = message_gid(info)
        if any(gid) and gid != bytes(endpoints[0].endpoint_gid):
            self.refuse("NAV2_VELOCITY_PUBLISHER_GID_MISMATCH")
            return
        try:
            velocity = stamped_velocity(message, ros_ns, received_ns)
        except ValueError as exc:
            self.refuse(str(exc))
            return
        # A queued ROS packet may arrive only after an explicit arm. Do not
        # extend the new authorization to commands issued before that arm.
        # The owner still handles expired/future stamps and planned reversal.
        age_ns = ros_ns - velocity.stamp_ros_ns
        if (self.owner.armed and velocity.stamp_ros_ns > 0 and 0 <= age_ns < MAX_AGE_NS
                and received_ns - age_ns < self.owner.armed_at):
            self.owner.emit("nav2_velocity_before_arm", source=velocity)
            return
        sign = self.continuation_sign
        options = {} if sign is None else {"continuation_sign": sign}
        if not self.owner.offer(velocity, enforce_arm_stamp=True, **options):
            self.owner.emit("nav2_velocity_not_offered", source=velocity)

    def publish(self, estimate, stamp):
        from sie_ros2.wheel_odometry_node import ros_messages

        if self.odom_contested():
            self.refuse("NAV2_ODOMETRY_AUTHORITY_CHANGED")
            return
        if stamp is None or self.owner.now() - self.owner.session.last_attempt.received_ns > self.timing.max_age_ns:
            self.refuse("ODOMETRY_PUBLICATION_STALE")
            return
        odometry, transform = ros_messages(estimate, stamp, self.covariance)
        self.odom.publish(odometry)
        self.tf.sendTransform(transform)
