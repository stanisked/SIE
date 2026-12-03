"""Recorder-only Controller Server. The velocity subscriber never publishes commands."""
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TwistStamped
from lifecycle_msgs.msg import State, Transition
from rclpy.action.graph import get_action_names_and_types
from nav_msgs.msg import Odometry
from nav2_msgs.msg import Costmap
from rclpy.qos import DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import yaml

if "." in __package__:
    from .. import step75_5a_slam as slam
    from ..step75_6b import diagnostic as nav2
    from ..step75_6d import local_costmap
else:
    import step75_5a_slam as slam
    from step75_6b import diagnostic as nav2
    from step75_6d import local_costmap

OWNER = "/controller_server"
ACTION = "/follow_path"
VELOCITY = slam.CONTROLLER_VELOCITY
INPUT_MAX_AGE_S = 0.35
COSTMAP_MAX_AGE_S = 0.65  # Three 5 Hz periods plus scheduling slack.


def settings(evidence, profile, *, ld19_expected_update_s=None, progress_angle_rad=None):
    _, costmap_yaml = local_costmap.config(evidence, profile["physical_footprint"]["vertices_xy_m"],
                                          ld19_expected_update_s=ld19_expected_update_s)
    config = yaml.safe_load(Path(__file__).with_name("controller.yaml").read_text())
    if progress_angle_rad is not None:
        progress = config[OWNER]["ros__parameters"]["progress_checker"]
        progress.update(plugin="nav2_controller::PoseProgressChecker",
                        required_movement_angle=progress_angle_rad)
    config.update(yaml.safe_load(costmap_yaml.read_text()))
    path = evidence / "effective_controller.yaml"
    path.write_text(yaml.safe_dump(config))
    return config, path


def flatten(params, prefix=""):
    for key, value in params.items():
        name = f"{prefix}{key}"
        if isinstance(value, dict):
            yield from flatten(value, name + ".")
        else:
            yield name, value


def input_is_fresh(receipt, stamp, now_monotonic, now_ros, max_age_s=INPUT_MAX_AGE_S):
    age = (now_ros - stamp) / 1e9
    return stamp > 0 and 0 <= age <= max_age_s and 0 <= now_monotonic - receipt <= max_age_s


class Recorder:
    def __init__(self, node, evidence):
        self.node = node
        self.evidence = evidence
        self.records = []
        self.inputs = {}
        self.grid = None
        self.latest_odometry = None
        self.error = None
        self.phase = "startup"
        self.subscriptions = [
            node.create_subscription(TwistStamped, VELOCITY, self.on_velocity, 30),
            node.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data),
            node.create_subscription(LaserScan, slam.SCAN, self.on_scan, qos_profile_sensor_data),
            node.create_subscription(Costmap, local_costmap.TOPIC, self.on_grid,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        ]

    def on_velocity(self, message):
        twist = message.twist
        v, w = twist.linear.x, twist.angular.z
        other = (twist.linear.y, twist.linear.z, twist.angular.x, twist.angular.y)
        if not (math.isfinite(v) and math.isfinite(w) and all(x == 0 for x in other)):
            self.error = "INVALID_DIFFERENTIAL_DRIVE_TWIST"
            return
        row = dict(phase=self.phase, linear_x=v, angular_z=w, header_frame_id=message.header.frame_id,
                   header_stamp_ns=slam.stamp_ns(message.header.stamp), receipt_monotonic_ns=time.monotonic_ns(),
                   receipt_ros_ns=self.node.get_clock().now().nanoseconds)
        self.records.append(row)
        self.write("controller_velocity.jsonl", row)

    def write(self, name, row):
        with (self.evidence / name).open("a") as log:
            log.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

    def on_odom(self, message):
        if (message.header.frame_id, message.child_frame_id) == ("odom", "base_link"):
            receipt = time.monotonic_ns()
            stamp = slam.stamp_ns(message.header.stamp)
            self.inputs["odom"] = receipt / 1e9, stamp
            twist = message.twist.twist
            self.latest_odometry = (twist.linear.x, twist.angular.z, stamp,
                                    self.node.get_clock().now().nanoseconds, receipt)

    def on_scan(self, message):
        if message.header.frame_id == "ld19_sensor" and message.ranges:
            self.inputs["scan"] = time.monotonic(), slam.stamp_ns(message.header.stamp)

    def on_grid(self, message):
        self.grid = nav2.raw_costmap(message)
        self.inputs["costmap"] = time.monotonic(), self.grid["stamp_ns"]

    def stale(self):
        now_monotonic = time.monotonic()
        now_ros = self.node.get_clock().now().nanoseconds
        return [key for key in ("odom", "scan", "costmap")
                if not input_is_fresh(*self.inputs.get(key, (0, 0)), now_monotonic, now_ros,
                                      COSTMAP_MAX_AGE_S if key == "costmap" else INPUT_MAX_AGE_S)]

    def close(self):
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)


def verify_velocity_graph(recorder):
    node = recorder.node
    snapshot = nav2.graph(node)
    owners = snapshot["publishers"]
    for topic, endpoints in owners.items():
        if not endpoints:
            continue
        if topic == VELOCITY:
            if [(entry["owner"], entry["type"]) for entry in endpoints] != [
                (OWNER, "geometry_msgs/msg/TwistStamped")
            ]:
                raise RuntimeError("PRIVATE_VELOCITY_PUBLISHER_MISMATCH")
        elif (any(segment.startswith("cmd_vel") for segment in topic.split("/"))
              or any(ep["type"] in {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}
                     for ep in endpoints)):
            raise RuntimeError(f"FORBIDDEN_VELOCITY_PUBLISHER:{topic}")
    if not owners.get(VELOCITY):
        raise RuntimeError("PRIVATE_VELOCITY_PUBLISHER_MISSING")
    if snapshot["subscribers"].get(VELOCITY) != [node.get_fully_qualified_name()]:
        raise RuntimeError("PRIVATE_VELOCITY_SUBSCRIBER_MISMATCH")
    return snapshot


def verify_sensor_graph(snapshot, node, input_owner, expected_odom):
    for topic, owners in ((slam.SCAN, [input_owner]), ("/odom", [expected_odom]),
                          (local_costmap.TOPIC, [local_costmap.OWNER])):
        pubs = node.get_publishers_info_by_topic(topic)
        if [slam.full_name(ep) for ep in pubs] != owners:
            raise RuntimeError(f"CONTROLLER_INPUT_AUTHORITY:{topic}")
        expected = local_costmap.OWNER if topic == slam.SCAN else OWNER
        if topic == local_costmap.TOPIC:
            continue
        subs = [ep for ep in node.get_subscriptions_info_by_topic(topic) if slam.full_name(ep) == expected]
        if (len(subs) != 1 or subs[0].topic_type != pubs[0].topic_type
                or qos_check_compatible(pubs[0].qos_profile, subs[0].qos_profile)[0] != QoSCompatibility.OK):
            raise RuntimeError(f"CONTROLLER_INPUT_QOS:{topic}")
    # nav2.graph includes the action and diagnostic topics already discovered by DDS.
    if snapshot["publishers"].get("/map") or snapshot["publishers"].get("/clock"):
        raise RuntimeError("CONTROLLER_UNEXPECTED_MAP_OR_CLOCK")


def start(node, processes, recorder, profile, journal, pump, input_owner, odom_owner):
    params, path = settings(recorder.evidence, profile)
    executable = Path(get_package_prefix("nav2_controller")) / "lib/nav2_controller/controller_server"
    processes.start("controller", [str(executable), "--ros-args", "-r", f"cmd_vel:={VELOCITY}",
                                   "--params-file", str(path)])
    nav2.transition(node, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, journal, owner=OWNER)
    nav2.transition(node, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, journal, owner=OWNER)
    action_names = getattr(node, "get_action_names_and_types", None)

    def actions():
        return sorted(action_names() if action_names else get_action_names_and_types(node))

    pump(lambda: not recorder.stale() and node.count_publishers(VELOCITY) > 0
         and any(name == ACTION for name, _ in actions()), 8, "CONTROLLER_INPUT_READINESS")
    snapshot = verify_velocity_graph(recorder)
    verify_sensor_graph(snapshot, node, input_owner, odom_owner)
    snapshot["actions"] = actions()
    if snapshot["actions"] != [(ACTION, ["nav2_msgs/action/FollowPath"])]:
        raise RuntimeError(f"CONTROLLER_UNEXPECTED_ACTIONS:{snapshot['actions']}")
    nav2.json_file(recorder.evidence / "controller_graph_active.json", snapshot)
    actual = {name: nav2.verify_node_parameters(node, name, dict(flatten(entry["ros__parameters"])))
              for name, entry in params.items()}
    nav2.json_file(recorder.evidence / "controller_parameters.json", actual)


def finalize(node, journal):
    local_costmap.finalize_costmap(node, journal, owner=OWNER)


def run_live(check, processes, expected, timeout, *, mock_source=None):
    """Stationary live input/readiness check. No FollowPath goal is submitted."""
    evidence = check.evidence
    profile = json.loads((evidence / "robot_geometry_footprint_v2.json").read_text())
    recorder = Recorder(check, evidence)
    report = dict(input="LIVE_MOTOR_OFF_STATIONARY", submitted_goals=0, lifecycle=[], inputs_verified=False,
                  navigation_admitted=False, powered_motion_authorized=False)

    def pump(condition, seconds, reason):
        if not slam.spin(check, processes, seconds, condition, tick=lambda: check.update_scan_tf(timeout)):
            raise RuntimeError(reason)

    try:
        check.collect = True
        start(check, processes, recorder, profile, report["lifecycle"], pump, slam.LD19, slam.WHEEL)
        expected[local_costmap.TOPIC] = [local_costmap.OWNER]
        expected[VELOCITY] = [OWNER]
        check.check_graph(expected)
        recorder.phase = "live_idle"
        deadline = time.monotonic() + 3.

        def review():
            if recorder.error or recorder.stale():
                raise RuntimeError(recorder.error or f"CONTROLLER_LIVE_STALE:{recorder.stale()}")
            if any(row["linear_x"] or row["angular_z"] for row in recorder.records):
                raise RuntimeError("CONTROLLER_UNREQUESTED_MOTION_COMMAND")
            return time.monotonic() >= deadline

        pump(review, 4, "CONTROLLER_LIVE_OBSERVATION_TIMEOUT")
        verify_velocity_graph(recorder)
        check.check_graph(expected)
        report["inputs_verified"] = True
        nav2.json_file(evidence / "controller_live_costmap.json", recorder.grid)
    finally:
        check.collect = False
        recorder.phase = "live_shutdown"
        try:
            if processes.children and processes.children[-1][0] == "controller":
                finalize(check, report["lifecycle"])
            if mock_source is not None and report["inputs_verified"]:
                pump(lambda: bool(recorder.records), 1, "CONTROLLER_ZERO_MISSING")
            if recorder.error or any(row["linear_x"] or row["angular_z"] for row in recorder.records):
                raise RuntimeError(recorder.error or "CONTROLLER_UNREQUESTED_MOTION_COMMAND")
            if mock_source is not None and report["inputs_verified"]:
                if "." in __package__:
                    from ..step76.fixture import record_live
                else:
                    from step76.fixture import record_live
                record_live(evidence, mock_source, recorder)
        finally:
            report["recorded_commands"] = len(recorder.records)
            recorder.close()
            nav2.json_file(evidence / "controller_live_readiness.json", report)
