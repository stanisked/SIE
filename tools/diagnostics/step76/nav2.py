"""ROS wiring for the existing UnifiedUart owner in a shared navigation graph."""
from math import isfinite
from time import monotonic_ns

from .execution import MAX_AGE_NS, Velocity
from .unified_uart import UnifiedUart

TWIST_STAMPED = "geometry_msgs/msg/TwistStamped"
ODOMETRY = "nav_msgs/msg/Odometry"
NS = 1_000_000_000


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

    The caller keeps lifecycle and execution authorization. It spins the node
    and steps owner on the same thread, and uses the existing STOP/cleanup path
    before releasing the UART. Receiving a TwistStamped never grants an arm.
    """

    def __init__(self, node, session, geometry, *, covariance, timing, acquisition_hz,
                 max_interval_us, emit, command_topic="cmd_vel", controller="/controller_server",
                 now=monotonic_ns):
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from tf2_ros import TransformBroadcaster

        self.node = node
        self.timing = timing
        self.covariance = covariance
        self.controller = controller
        self.odom_topic = node.resolve_topic_name("/odom")
        self.command_topic = node.resolve_topic_name(command_topic)
        if node.get_publishers_info_by_topic(self.odom_topic):
            raise RuntimeError("NAV2_ODOMETRY_ALREADY_OWNED")
        # /tf is shared with SLAM Toolbox. This owner only publishes
        # odom -> base_link, paired with the encoder-derived /odom sample.
        self.odom = node.create_publisher(Odometry, "/odom", 10)
        self.tf = TransformBroadcaster(node)
        session.ros_now_ns = self.ros_now
        self.owner = UnifiedUart(session, geometry, acquisition_hz=acquisition_hz,
                                 max_interval_us=max_interval_us, timing_check=timing.check,
                                 emit=emit, publish=self.publish, supervised_drive=True, now=now)
        self.subscription = node.create_subscription(TwistStamped, command_topic, self.on_command, 1)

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
        received_ns = self.owner.now()
        ros_ns = self.ros_now()
        if self.odom_contested():
            self.refuse("NAV2_ODOMETRY_AUTHORITY_CHANGED")
            return
        endpoints = self.node.get_publishers_info_by_topic(self.command_topic)
        if (len(endpoints) != 1 or endpoint_owner(endpoints[0]) != self.controller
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
        if not self.owner.offer(velocity):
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
