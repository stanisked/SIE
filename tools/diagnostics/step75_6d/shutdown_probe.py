"""Exercise the live costmap executable with synthetic scans and no device access."""
import argparse
import json
import os
from pathlib import Path
import time

from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State, Transition
from nav2_msgs.msg import Costmap
import rclpy
from rclpy.qos import DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

from ..step75_5a_slam import LD19, SCAN, Processes, full_name
from ..step75_5b_graph_probe import inspect_domain
from ..step75_6b import diagnostic as nav2
from . import local_costmap

PROFILE = "ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v2.json"


def run_fixture(evidence, executable, profile):
    name = LD19.lstrip("/")
    node = None
    processes = Processes(evidence)
    report = {"result": "FAIL", "lifecycle": [], "shutdown": {}, "checks": [], "refusal_reasons": [],
              "final_graph": "UNVERIFIED", "navigation_admitted": False, "powered_motion_authorized": False,
              "input": "SYNTHETIC", "ros_distro": os.environ.get("ROS_DISTRO")}
    params, yaml_path = local_costmap.config(evidence, profile["physical_footprint"]["vertices_xy_m"])
    mount = profile["ld19_mount"]["candidate_static_tf"]
    rclpy.init(args=[])
    try:
        report["ros_domain_id"] = rclpy.get_default_context().get_domain_id()
        preflight = inspect_domain()
        nav2.json_file(evidence / "graph_shutdown_probe_preflight.json", preflight)
        if preflight["result"] != "EMPTY":
            raise RuntimeError("SYNTHETIC_ROS_DOMAIN_NOT_EMPTY")
        node = rclpy.create_node(name)
        publisher = node.create_publisher(LaserScan, SCAN, qos_profile_sensor_data)
        broadcaster = StaticTransformBroadcaster(node)
        transforms = []
        for parent, child, translation in (("odom", "base_link", [0., 0., 0.]),
                                          ("base_link", "ld19_sensor", mount["translation_xyz_m"])):
            msg = TransformStamped()
            msg.header.frame_id, msg.child_frame_id = parent, child
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = translation
            msg.transform.rotation.w = 1.
            transforms.append(msg)
        broadcaster.sendTransform(transforms)
        grids = []
        node.create_subscription(Costmap, local_costmap.TOPIC, lambda msg: grids.append(nav2.raw_costmap(msg)),
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        beam = 1.9

        def publish_scan():
            scan = LaserScan()
            scan.header.stamp = node.get_clock().now().to_msg()
            scan.header.frame_id = "ld19_sensor"
            scan.angle_min, scan.angle_max, scan.angle_increment = -.1, .1, .05
            scan.scan_time, scan.range_min, scan.range_max = .1, .05, 12.
            scan.ranges = [float("nan"), float("nan"), beam, float("nan"), float("nan")]
            publisher.publish(scan)

        node.create_timer(.05, publish_scan)
        owner = local_costmap.OWNER

        def cell(grid, x, y):
            col = int((x - grid["origin_m"][0]) / grid["resolution_m"])
            row = int((y - grid["origin_m"][1]) / grid["resolution_m"])
            return grid["data"][row * grid["width"] + col]

        def observe(label, value, *, updates=1):
            count = len(grids)
            deadline = time.monotonic() + 5.
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
                if len(grids) < count + updates or cell(grids[-1], .775, .025) != value:
                    continue
                grid = grids[-1]
                local_costmap.validate_grid(grid, params)
                if cell(grid, .775, -.525) != 255:
                    raise RuntimeError(f"SYNTHETIC_UNKNOWN_CELL_CHANGED:{label}")
                report["checks"].append({"phase": label, "cost": value, "untouched_cost": 255,
                                         "stamp_ns": grid["stamp_ns"]})
                return
            raise RuntimeError(f"SYNTHETIC_OBSERVATION_TIMEOUT:{label}")

        processes.start("costmap", local_costmap.costmap_command(yaml_path, executable))
        nav2.transition(node, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE,
                        report["lifecycle"], owner=owner)
        nav2.transition(node, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE,
                        report["lifecycle"], owner=owner)
        nav2.verify_node_parameters(node, owner, params)
        observe("background", 0)
        snapshot = nav2.graph(node)
        nav2.json_file(evidence / "graph_shutdown_probe_active.json", snapshot)
        for helper in set(snapshot["nodes"]) - {owner, node.get_fully_qualified_name()}:
            nav2.verify_tf_listener_helper(snapshot, helper)
        for topic in (local_costmap.TOPIC, "/local_costmap/costmap", "/local_costmap/published_footprint"):
            if [entry["owner"] for entry in snapshot["publishers"].get(topic, [])] != [owner]:
                raise RuntimeError(f"SYNTHETIC_UNEXPECTED_PUBLISHERS:{topic}")
        (sub,) = node.get_subscriptions_info_by_topic(SCAN)
        (pub,) = node.get_publishers_info_by_topic(SCAN)
        if full_name(sub) != owner or qos_check_compatible(pub.qos_profile, sub.qos_profile)[0] != QoSCompatibility.OK:
            raise RuntimeError("SYNTHETIC_COSTMAP_SCAN_SUBSCRIPTION_UNVERIFIED")
        beam = 1.
        observe("obstacle", 254)
        for value in (float("inf"), float("nan")):
            beam = value
            observe(str(value), 254, updates=4)
        beam = 1.9
        observe("finite_clearing", 0)
        local_costmap.finalize_costmap(node, report["lifecycle"])
    except (Exception, KeyboardInterrupt) as exc:
        report["refusal_reasons"].append(f"{type(exc).__name__}:{exc}")
    finally:
        report["shutdown"] = processes.stop().get("costmap")
        if node is not None:
            node.destroy_node()
        try:
            final_graph = inspect_domain()
            nav2.json_file(evidence / "graph_shutdown_probe_final.json", final_graph)
            report["final_graph"] = final_graph["result"]
        except (Exception, KeyboardInterrupt) as exc:
            report["refusal_reasons"].append(f"FINAL_GRAPH_UNVERIFIED:{exc}")
        finally:
            rclpy.try_shutdown()

    if report["final_graph"] != "EMPTY":
        report["refusal_reasons"].append("FINAL_ROS_GRAPH_NOT_EMPTY_OR_UNVERIFIED")
    if not local_costmap.costmap_shutdown_clean(report["shutdown"]):
        report["refusal_reasons"].append("LOCAL_COSTMAP_SHUTDOWN_NOT_CLEAN")
    if not report["refusal_reasons"]:
        report["result"] = "PASS"
    nav2.json_file(evidence / "shutdown_probe.json", report)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    if os.environ.get("ROS_DISTRO") != "jazzy" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        parser.error("Use the isolated Jazzy launcher")
    root = Path(__file__).resolve().parents[3]
    profile = json.loads((root / PROFILE).read_text())
    report = run_fixture(args.evidence, root / "build-costmap/sie_local_costmap", profile)
    print(json.dumps(report, sort_keys=True))
    return int(report["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
