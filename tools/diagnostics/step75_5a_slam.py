"""Isolated SLAM Toolbox and local costmap diagnostics. Synthetic modes never access UART."""
import argparse
from collections import Counter, defaultdict
from contextlib import suppress
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_path
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.action.graph import get_action_names_and_types
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, QoSCompatibility, qos_check_compatible, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import get_rmw_implementation_identifier
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
import yaml

ROOT = Path(__file__).resolve().parents[2]
SCAN = "/sie/lidar/scan_raw"
FILTERED_SCAN = "/sie/lidar/scan_environment"
WHEEL_TF = "/sie/step75_5a/wheel_tf"
DIAG = "/sie/diagnostics/wheel_odometry"
UART = "/dev/ttyAMA0"
ODOM_EDGE = ("odom", "base_link")
MOUNT_EDGE = ("base_link", "ld19_sensor")
MAP_EDGE = ("map", "odom")
CHECK = "/sie_step755_check"
TF_AUDIT = "/sie_step755_tf_receipts"
STATIC = "/sie_step754_ld19_candidate_tf"
MAPPER = "/slam_toolbox"
WHEEL = "/sie_wheel_odometry"
LD19 = "/siee_ld19"
SCAN_TYPE = "sensor_msgs/msg/LaserScan"
LD19_READINESS_TIMEOUT_S = 12.0
TF_AUTHORITIES = {"/tf": {ODOM_EDGE: CHECK, MAP_EDGE: MAPPER}, "/tf_static": {MOUNT_EDGE: STATIC}}
NS = 1_000_000_000
# Broad domain/clock guard for a bounded smoke test, independent of acquisition age.
MAX_HEADER_OFFSET_NS = 2 * NS
MOUNT_V2_MAP = "ld19-mount-v2-map"
LOCAL_COSTMAP = "local-costmap-v2"
CONTROLLER_LIVE = "controller-live"
EXECUTION_MOCK_LIVE = "execution-mock-live"
CONTROLLER_LIVE_MODES = {CONTROLLER_LIVE, EXECUTION_MOCK_LIVE}
CONTROLLER_VELOCITY = "/sie/diagnostics/step75_6e/controller_velocity"
LOCAL_NAV_MODES = {LOCAL_COSTMAP} | CONTROLLER_LIVE_MODES
LOCAL_COSTMAP_TOPIC = "/local_costmap/costmap_raw"
LIVE_MODES = ("live", "manual", "global-plan", "self-body-filter", "self-body-attribution", MOUNT_V2_MAP, LOCAL_COSTMAP, CONTROLLER_LIVE, EXECUTION_MOCK_LIVE)
# Jazzy DDS can discover the endpoint GID before linking it to a ROS node.
DDS_UNRESOLVED = {"_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_", "_CREATED_BY_BARE_DDS_APP_"}


def stamp_ns(stamp):
    return stamp.sec * NS + stamp.nanosec


def edge(transform):
    return (transform.header.frame_id, transform.child_frame_id)


def full_name(endpoint):
    return endpoint.node_namespace.rstrip("/") + "/" + endpoint.node_name


def resolved_owner(endpoint):
    return (bool(endpoint.node_name) and endpoint.node_name not in DDS_UNRESOLVED
            and endpoint.node_namespace.startswith("/")
            and endpoint.node_namespace.strip("/") not in DDS_UNRESOLVED)


def endpoint_record(endpoint):
    qos = endpoint.qos_profile
    return {
        "node": full_name(endpoint), "type": endpoint.topic_type,
        "gid": bytes(endpoint.endpoint_gid).hex(),
        "reliability": qos.reliability.name, "durability": qos.durability.name,
        "history": qos.history.name, "depth": qos.depth, "liveliness": qos.liveliness.name,
        "deadline_ns": qos.deadline.nanoseconds, "lifespan_ns": qos.lifespan.nanoseconds,
        "liveliness_lease_duration_ns": qos.liveliness_lease_duration.nanoseconds,
    }


def startup_graph(check):
    topics = dict(check.get_topic_names_and_types())
    topics.setdefault(SCAN, [])
    action_names = getattr(check, "get_action_names_and_types", None)
    return {
        "nodes": sorted(check.get_node_names_and_namespaces()),
        "services": sorted(check.get_service_names_and_types()),
        "actions": sorted(action_names() if action_names else get_action_names_and_types(check)),
        "topics": {topic: {
            "types": types,
            "publishers": [endpoint_record(ep) for ep in check.get_publishers_info_by_topic(topic)],
            "subscriptions": [endpoint_record(ep) for ep in check.get_subscriptions_info_by_topic(topic)],
        } for topic, types in sorted(topics.items())},
    }


def json_file(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n")


def run_text(command, *, cwd=None):
    return subprocess.check_output(command, cwd=cwd, text=True, timeout=5).strip()


def load_mount(source, evidence, *, mount_v2=False):
    profile = source / "ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json"
    prior = profile.read_bytes()
    geometry = json.loads(prior)
    if mount_v2:
        if __package__:
            from .step75_4v2.qualification import PROFILE, validate_profile
        else:
            from step75_4v2.qualification import PROFILE, validate_profile
        candidate = (ROOT / profile.relative_to(source).with_name(PROFILE)).read_bytes()
        tf = validate_profile(json.loads(candidate), geometry, prior)
        (evidence / PROFILE).write_bytes(candidate)
        return tf
    if (geometry["status"] != "ROBOT_GEOMETRY_AND_FOOTPRINT_MOTOR_OFF_QUALIFIED"
            or geometry["navigation_admitted"] or geometry["powered_motion_authorized"]):
        raise ValueError("GEOMETRY_PROFILE_NOT_QUALIFIED_FOR_MOTOR_OFF")
    tf = geometry["ld19_mount"]["candidate_static_tf"]
    if (tf["parent_frame_id"], tf["child_frame_id"]) != MOUNT_EDGE:
        raise ValueError("UNEXPECTED_GEOMETRY_FRAMES")
    return tf


def config(source, evidence, *, scan_topic=SCAN, mount_v2=False, scan_queue_size=None):
    package = get_package_share_path("slam_toolbox")
    default_path = package / "config/mapper_params_online_async.yaml"
    baseline = yaml.safe_load(default_path.read_text())
    parameters = baseline["slam_toolbox"]["ros__parameters"]
    path = ROOT / "ros2/sie_ros2/config/diagnostics/slam_toolbox_async_v1.yaml"
    parameters.update(yaml.safe_load(path.read_text())["slam_toolbox"]["ros__parameters"])
    parameters["scan_topic"] = scan_topic
    if scan_queue_size is not None:
        parameters["scan_queue_size"] = scan_queue_size
    effective_path = evidence / "effective_mapper.yaml"
    effective_path.write_text(yaml.safe_dump(baseline))
    timeout = parameters["transform_timeout"]
    if not math.isfinite(timeout) or not 0 < timeout:
        raise ValueError("UNSUPPORTED_MAPPER_TF_TIMEOUT")
    interval = parameters["map_update_interval"]
    if not math.isfinite(interval) or not 0 < interval:
        raise ValueError("UNSUPPORTED_MAPPER_UPDATE_INTERVAL")
    tf = load_mount(source, evidence, mount_v2=mount_v2)
    deb_version = None
    distro = os.environ.get("ROS_DISTRO")
    if distro:
        with suppress(OSError, subprocess.TimeoutExpired):
            deb = subprocess.run(
                ["dpkg-query", "-W", "-f=${Version}", f"ros-{distro}-slam-toolbox"],
                capture_output=True, text=True, timeout=5,
            )
            if deb.returncode == 0:
                deb_version = deb.stdout
    upstream_version = None
    with suppress(OSError, ET.ParseError):
        upstream_version = ET.parse(package / "package.xml").findtext("version")
    version = {
        "upstream": upstream_version,
        "debian_installed": deb_version,
        "package_share": str(package),
    }
    return effective_path, float(timeout), tf, version


class Processes:
    def __init__(self, evidence):
        self.evidence = evidence
        self.children = []
        self.optional = set()

    def start(self, name, command, *, env=None, optional=False):
        with (self.evidence / f"{name}.log").open("w") as log:
            log.write(json.dumps(command) + "\n")
            log.flush()
            child = subprocess.Popen(command, env=env, stdout=log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True)
        self.children.append((name, child))
        if optional:
            self.optional.add(name)

    def check(self):
        for name, child in self.children:
            if name not in self.optional and child.poll() is not None:
                raise RuntimeError(f"{name.upper()}_EXITED:{child.returncode}")

    def stop(self, *, keep=()):
        results = {}
        for name, child in reversed(self.children):
            if name in keep:
                continue
            signals = []
            for sig, limit in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                if child.poll() is not None:
                    break
                with suppress(ProcessLookupError):
                    os.killpg(child.pid, sig)
                    signals.append(sig.name)
                try:
                    child.wait(timeout=limit)
                except subprocess.TimeoutExpired:
                    continue
            results[name] = {"signals": signals, "exit_code": child.poll()}
        self.children = [(name, child) for name, child in self.children if name in keep]
        return results

    def finish_native_audit(self, request):
        if not self.children:
            return {}, False
        name, child = self.children[0]
        if name != "tf_audit":
            raise RuntimeError("UNEXPECTED_PROCESS_AT_TF_DRAIN")
        if child.poll() is not None:
            return self.stop(), False
        request.touch(exist_ok=False)
        try:
            exit_code = child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            return self.stop(), False
        self.children.clear()
        return {name: {"signals": [], "exit_code": exit_code, "drain_requested": True}}, exit_code == 0


def static_owner(mount):
    return "/" + (mount or {}).get("proposed_diagnostic_authority_node", STATIC.lstrip("/"))


def audited_tf_edge(check, pair):
    authorities = getattr(check, "tf_authorities", None)
    if authorities is None:
        return True
    # In a shared graph, include every competing parent of a protected child.
    return any(pair[1] == edge[1] for edges in authorities.values() for edge in edges)


class Check(Node):
    def __init__(self, mode, mount, evidence, expected_boot, native_tf_audit=False, *, node_name=CHECK):
        super().__init__(node_name.lstrip("/"), parameter_overrides=[])
        self.mode = mode
        self.live = mode in LIVE_MODES
        self.manual = None
        self.self_body = None
        self.attribution = None
        self.scan_topic = FILTERED_SCAN if mode == "self-body-filter" else SCAN
        if mode in ("manual", MOUNT_V2_MAP):
            if __package__:
                from .step75_5c_manual import ManualEvidence
            else:
                from step75_5c_manual import ManualEvidence

            self.manual = ManualEvidence(evidence, free_route=mode == MOUNT_V2_MAP)
        self.evidence = evidence
        self.expected_boot = expected_boot
        self.mount = mount
        self.failure = None
        self.collect = False
        self.ld19_startup_gid = None
        self.ld19_first_header = None
        self.wheel_ready = False
        self.scans = {}
        self.pose_stamps = set()
        self.map_summaries = []
        self.native_tf_audit = native_tf_audit
        self.tf_endpoints = defaultdict(dict)
        self.tf_discovery_owners = {}
        self.tf_conflicted_endpoints = set()
        self.tf_pending_receipts = defaultdict(set)
        self.tf_observed_stamps = defaultdict(set)
        self.tf_observer_receipts = defaultdict(dict)
        self.tf_observer_callback_count = 0
        self.tf_receipt_phase = "RUNNING"
        self.tf_attributed_stamps = defaultdict(set)
        self.edge_owners = defaultdict(set)
        self.edge_gids = defaultdict(set)
        self.forwarded = 0
        self.last_wheel_stamp = 0
        self.stationary_pose = None
        self.relay = None
        self.tf_buffer = Buffer()
        self.listener = TransformListener(self.tf_buffer, self)
        latched = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(LaserScan, SCAN, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, "/pose", self.on_pose, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 30)
        self.create_subscription(TFMessage, "/tf_static", self.on_static, latched)
        if self.live:
            self.create_subscription(DiagnosticArray, DIAG, self.on_wheel_diagnostics, 10)
            self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.mapper_state = self.create_client(GetState, MAPPER + "/get_state")
        self.mapper_transition = self.create_client(ChangeState, MAPPER + "/change_state")

    def endpoints(self, topic):
        return list({bytes(ep.endpoint_gid): ep
                     for ep in self.get_publishers_info_by_topic(topic)}.values())

    def names(self, topic):
        return sorted(full_name(endpoint) for endpoint in self.endpoints(topic))

    def inventory(self):
        topics = (SCAN, "/odom", WHEEL_TF, "/tf", "/tf_static", "/map", "/pose", "/clock", "/cmd_vel")
        if self.scan_topic != SCAN:
            topics += (self.scan_topic,)
        elif self.mode in LOCAL_NAV_MODES | {MOUNT_V2_MAP}:
            topics += (FILTERED_SCAN,)
        if self.mode in LOCAL_NAV_MODES:
            topics += (LOCAL_COSTMAP_TOPIC, "/local_costmap/costmap", "/local_costmap/published_footprint")
        if self.mode in CONTROLLER_LIVE_MODES:
            topics += (CONTROLLER_VELOCITY,)
        return {topic: [{
            "node": full_name(ep), "type": ep.topic_type,
            "gid": bytes(ep.endpoint_gid).hex(),
            "reliability": ep.qos_profile.reliability.name,
            "durability": ep.qos_profile.durability.name,
        } for ep in self.endpoints(topic)] for topic in topics}

    def refuse(self, reason):
        if self.failure is None:
            self.failure = reason

    def on_scan(self, message):
        starting = not self.collect and self.ld19_startup_gid is not None and self.ld19_first_header is None
        filtering = self.self_body is not None and self.self_body.active
        if (filtering or self.attribution is not None) and self.failure:
            return
        if not (self.collect or starting or filtering or self.attribution is not None):
            return
        stamp = stamp_ns(message.header.stamp)
        receipt = self.get_clock().now().nanoseconds
        if message.header.frame_id != MOUNT_EDGE[1] or not 0 < stamp:
            self.refuse("INVALID_SCAN_HEADER")
        elif abs(receipt - stamp) > MAX_HEADER_OFFSET_NS:
            self.refuse("SCAN_CLOCK_DOMAIN_MISMATCH")
        elif starting:
            self.ld19_first_header = {
                "header_stamp_ns": stamp, "frame_id": message.header.frame_id, "beams": len(message.ranges),
                "receipt_ros_ns": receipt, "receipt_monotonic_ns": time.monotonic_ns(),
            }
            return
        elif filtering or self.attribution is not None:
            try:
                endpoints = self.get_publishers_info_by_topic(SCAN)
                phase, gid, _ = ld19_endpoint_status(self, endpoints)
                if phase != "PUBLISHER_VERIFIED":
                    raise RuntimeError(f"LD19_FILTER_INPUT_UNVERIFIED:{phase}")
                if self.attribution is not None:
                    self.attribution.scan(message, receipt, gid)
                else:
                    self.self_body.publish(message, receipt, gid)
            except (OSError, RuntimeError, ValueError) as exc:
                self.refuse(str(exc))
                return
        if self.failure or not self.collect:
            return
        if stamp in self.scans or (self.scans and stamp <= next(reversed(self.scans))):
            self.refuse("NON_INCREASING_SCAN_HEADER")
        else:
            self.scans[stamp] = {
                "header_stamp_ns": stamp, "frame_id": message.header.frame_id,
                "receipt_ros_ns": receipt, "receipt_monotonic_ns": time.monotonic_ns(),
                "beams": len(message.ranges), "input_tf": None, "map_tf": False,
            }
            if self.manual is not None:
                self.scans[stamp]["phase"] = self.manual.phase
            if self.mode in LOCAL_NAV_MODES:
                if __package__:
                    from .step75_6c.self_body_scan import scan_record
                else:
                    from step75_6c.self_body_scan import scan_record
                with (self.evidence / "scan_raw.jsonl").open("a") as journal:
                    record = scan_record(message, receipt, self.scans[stamp]["receipt_monotonic_ns"])
                    journal.write(json.dumps(record, separators=(",", ":"), allow_nan=False) + "\n")

    def on_pose(self, message):
        if self.collect:
            if message.header.frame_id != MAP_EDGE[0]:
                self.refuse("INVALID_SLAM_POSE_FRAME")
                return
            if self.manual is not None:
                reason = self.manual.mapper_pose(message)
                if reason:
                    self.refuse(reason)
                    return
            self.pose_stamps.add(stamp_ns(message.header.stamp))

    def on_map(self, message):
        if not self.collect or not message.info.width or not message.info.height:
            return
        size = message.info.width * message.info.height
        if message.header.frame_id != MAP_EDGE[0] or size != len(message.data) or message.info.resolution <= 0:
            self.refuse("INVALID_OCCUPANCY_GRID")
            return
        cells = Counter(message.data)
        record = {
            "header_stamp_ns": stamp_ns(message.header.stamp), "frame": message.header.frame_id,
            "resolution_m": message.info.resolution, "width": message.info.width,
            "height": message.info.height, "cells_by_occupancy": dict(cells),
        }
        if self.manual is not None:
            reason = self.manual.occupancy_grid(message, record)
            if reason:
                self.refuse(reason)
                return
        if not self.map_summaries:
            self.record_first_map({
                **record, "origin_xy_m": [message.info.origin.position.x, message.info.origin.position.y],
                "data": list(message.data),
            })
        if self.self_body is not None:
            self.self_body.observe_map(message, record)
        if self.attribution is not None:
            self.attribution.observe_map(message, record)
        self.map_summaries.append(record)

    def record_first_map(self, row):
        json_file(self.evidence / "first_occupancy_grid.json", row)

    def record_tf_discovery(self, row):
        with (self.evidence / "tf_endpoint_transitions.jsonl").open("a") as journal:
            journal.write(json.dumps(row) + "\n")

    def remember_tf_endpoints(self, topic):
        resolved = self.tf_endpoints[topic]
        current = {}
        for endpoint in self.get_publishers_info_by_topic(topic):
            gid = bytes(endpoint.endpoint_gid).hex()
            owner = full_name(endpoint)
            complete = resolved_owner(endpoint)
            key = (topic, gid)
            latest = (owner, complete)
            previous = self.tf_discovery_owners.get(key)
            accepted = resolved.get(gid)
            if latest != previous:
                record = {
                    "host_monotonic_ns": time.monotonic_ns(),
                    "host_realtime_ns": time.time_ns(),
                    "topic": topic,
                    "gid": gid,
                    "previous_owner": previous[0] if previous else None,
                    "previous_resolved": previous[1] if previous else None,
                    "current_owner": owner,
                    "current_resolved": complete,
                    "previous_resolved_owner": accepted,
                }
                self.record_tf_discovery(record)
                self.tf_discovery_owners[key] = latest
            if complete:
                if accepted is not None and owner != accepted:
                    self.tf_conflicted_endpoints.add(key)
                    if not hasattr(self, "tf_authorities"):
                        self.refuse(f"TF_ENDPOINT_IDENTITY_CONFLICT:{topic}:{gid}:{accepted}:{owner}")
                else:
                    resolved[gid] = owner
            current[gid] = resolved.get(gid)
        return current

    def attribute_tf(self, topic, pair, stamp, gid):
        if not audited_tf_edge(self, pair):
            return
        authorities = getattr(self, "tf_authorities", TF_AUTHORITIES)
        expected = (static_owner(self.mount) if (topic, pair) == ("/tf_static", MOUNT_EDGE)
                    else authorities.get(topic, {}).get(pair))
        if expected is None or (pair == MAP_EDGE and getattr(self, "mode", None) in LOCAL_NAV_MODES):
            self.refuse(f"UNEXPECTED_TF_EDGE:{topic}:{pair}")
            return
        if not gid or not any(bytes.fromhex(gid)):
            self.refuse(f"TF_PUBLISHER_GID_UNAVAILABLE:{topic}:{pair}")
            return
        self.edge_gids[pair].add(gid)
        if len(self.edge_gids[pair]) != 1:
            self.refuse(f"MULTIPLE_TF_AUTHORITIES:{pair}")
            return
        if (topic, gid) in self.tf_conflicted_endpoints:
            if hasattr(self, "tf_authorities"):
                self.refuse(f"TF_ENDPOINT_IDENTITY_CONFLICT:{topic}:{gid}")
            return
        owner = self.tf_endpoints[topic].get(gid)
        if owner is None:
            self.tf_pending_receipts[topic, pair, gid].add(stamp)
            return
        if owner != expected:
            self.refuse(f"UNEXPECTED_TF_AUTHORITY:{pair}:{owner}")
            return
        self.edge_owners[pair].add(owner)
        self.tf_attributed_stamps[pair].add(stamp)

    def observe_tf(self, message, info, topic):
        self.tf_observer_callback_count += 1
        self.remember_tf_endpoints(topic)
        # Lyrical supplies PublisherGID.data. Jazzy exposes no GID in
        # rclpy, so receipt attribution comes from the native subscriber.
        gid_info = info.get("publisher_gid")
        gid = bytes(gid_info["data"]).hex() if isinstance(gid_info, dict) else None
        for transform in message.transforms:
            pair = edge(transform)
            if not audited_tf_edge(self, pair):
                continue
            authorities = getattr(self, "tf_authorities", TF_AUTHORITIES)
            if pair not in authorities[topic] or (self.mode in LOCAL_NAV_MODES and pair == MAP_EDGE):
                self.refuse(f"UNEXPECTED_TF_EDGE:{topic}:{pair}")
                continue
            stamp = stamp_ns(transform.header.stamp)
            self.tf_observed_stamps[pair].add(stamp)
            self.tf_observer_receipts[pair].setdefault(stamp, {
                "phase": self.tf_receipt_phase, "receipt_monotonic_ns": time.monotonic_ns(),
            })
            if not self.native_tf_audit:
                self.attribute_tf(topic, pair, stamp, gid)

    def reconcile_native_tf(self, *, final=True, require_drain=False):
        # Final reconciliation starts only after the journal writer exits.
        native_stamps = defaultdict(set)
        footer = None
        receipt_count = 0
        error = None
        with (self.evidence / "tf_receipts.txt").open() as journal:
            for line_number, line in enumerate(journal, 1):
                if not line.endswith("\n"):
                    if final:
                        error = f"TF_JOURNAL_PARTIAL_LINE:{line_number}"
                    break
                try:
                    fields = shlex.split(line)
                except ValueError:
                    error = f"TF_JOURNAL_INVALID_RECORD:{line_number}"
                    break
                if footer is not None:
                    error = f"TF_JOURNAL_DATA_AFTER_FOOTER:{line_number}"
                    break
                if len(fields) == 3 and fields[0] in {"TF_DRAIN_COMPLETE", "TF_DRAIN_INCOMPLETE"}:
                    try:
                        footer = {"status": fields[0], "receipt_count": int(fields[1]),
                                  "drained_receipts": int(fields[2])}
                    except ValueError:
                        error = f"TF_JOURNAL_INVALID_FOOTER:{line_number}"
                        break
                elif len(fields) == 6 and fields[0] == "TF_RECEIPT":
                    _, topic, gid, stamp, parent, child = fields
                    try:
                        stamp = int(stamp)
                        pair = (parent, child)
                        self.attribute_tf(topic, pair, stamp, gid)
                    except ValueError:
                        error = f"TF_JOURNAL_INVALID_RECEIPT:{line_number}"
                        break
                    native_stamps[pair].add(stamp)
                    receipt_count += 1
                else:
                    error = f"TF_JOURNAL_INVALID_RECORD:{line_number}"
                    break
        if require_drain and (footer is None or footer["status"] != "TF_DRAIN_COMPLETE"
                              or footer["receipt_count"] != receipt_count
                              or not 0 <= footer["drained_receipts"] <= receipt_count):
            error = error or "TF_JOURNAL_DRAIN_UNVERIFIED"
        if not error or require_drain:
            self.finish_tf_attribution(final=final)
        if final and require_drain:
            report = {"footer": footer, "parsed_receipt_count": receipt_count, "journal_error": error,
                      "edges": []}
            for pair in sorted(set(self.tf_observed_stamps) | set(native_stamps)):
                seen = self.tf_observed_stamps[pair]
                native = native_stamps[pair]
                missing = sorted(seen - native)
                report["edges"].append({
                    "edge": pair, "observer_unique_stamp_count": len(seen), "native_unique_stamp_count": len(native),
                    "missing_from_native": [
                        {"stamp_ns": stamp, **self.tf_observer_receipts[pair].get(stamp, {})} for stamp in missing],
                    "native_only_stamps_ns": sorted(native - seen),
                    "observer_stamps_without_attribution_ns": sorted(seen - self.tf_attributed_stamps[pair]),
                    "first_native_stamp_ns": min(native, default=None), "last_native_stamp_ns": max(native, default=None),
                })
            json_file(self.evidence / "tf_receipt_coverage.json", report)
        if error:
            raise ValueError(error)

    def finish_tf_attribution(self, *, final=True):
        for (topic, pair, gid), stamps in self.tf_pending_receipts.items():
            if gid not in self.tf_endpoints[topic]:
                if final:
                    self.refuse(f"TF_PUBLISHER_IDENTITY_UNRESOLVED:{topic}:{pair}:{gid}")
                continue
            for stamp in sorted(stamps):
                self.attribute_tf(topic, pair, stamp, gid)
        for pair, observed in self.tf_observed_stamps.items():
            if final and observed - self.tf_attributed_stamps[pair]:
                self.refuse(f"TF_RECEIPT_COVERAGE_INCOMPLETE:{pair}")

    def on_tf(self, message, info):
        self.observe_tf(message, info, "/tf")

    def on_static(self, message, info):
        self.observe_tf(message, info, "/tf_static")
        for transform in message.transforms:
            if edge(transform) != MOUNT_EDGE:
                continue
            xyz = transform.transform.translation
            quat = transform.transform.rotation
            actual = (xyz.x, xyz.y, xyz.z, quat.x, quat.y, quat.z, quat.w)
            wanted = (*self.mount["translation_xyz_m"], 0, 0, 0, 1)
            if not all(math.isclose(a, b, abs_tol=1e-9) for a, b in zip(actual, wanted)):
                self.refuse("UNEXPECTED_LD19_MOUNT_TRANSFORM")

    def start_relay(self):
        self.relay = self.create_publisher(TFMessage, "/tf", 30)
        self.create_subscription(TFMessage, WHEEL_TF, self.on_wheel_tf, 30)

    def on_wheel_tf(self, message):
        if self.relay is None or self.failure or not self.wheel_ready:
            return
        expected = WHEEL if self.live else CHECK
        if self.names(WHEEL_TF) != [expected]:
            self.refuse("WHEEL_TF_SOURCE_NOT_EXCLUSIVE")
            return
        if len(message.transforms) != 1 or edge(message.transforms[0]) != ODOM_EDGE:
            self.refuse("UNEXPECTED_PRIVATE_WHEEL_TF")
            return
        stamp = stamp_ns(message.transforms[0].header.stamp)
        if stamp <= self.last_wheel_stamp:
            self.refuse("NON_INCREASING_WHEEL_TF")
            return
        t = message.transforms[0].transform
        if not all(map(math.isfinite, (t.translation.x, t.translation.y, t.translation.z,
                                 t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))):
            self.refuse("NON_FINITE_WHEEL_TF")
            return
        self.last_wheel_stamp = stamp
        self.forwarded += 1
        self.relay.publish(message)

    def on_odom(self, message):
        if self.manual is not None:
            reason = self.manual.odometry(message, time.monotonic_ns())
            if reason:
                self.refuse(reason)
            return
        pose = message.pose.pose
        twist = message.twist.twist
        if self.stationary_pose is None:
            self.stationary_pose = pose
        if (message.header.frame_id != ODOM_EDGE[0] or message.child_frame_id != ODOM_EDGE[1]
                or pose != self.stationary_pose or twist.linear.x != 0 or twist.angular.z != 0):
            self.refuse("WHEEL_ODOMETRY_NOT_STATIONARY")

    def on_wheel_diagnostics(self, message):
        for status in message.status:
            if status.name != "sie/wheel_odometry":
                continue
            values = {pair.key: pair.value for pair in status.values}
            if values.get("navigation_admitted") != "false" or values.get("motion_continuity_lost") != "false":
                self.refuse("WHEEL_ODOMETRY_ADMISSION_OR_CONTINUITY")
            boot = values.get("boot_session_id")
            if boot != self.expected_boot:
                self.refuse("WHEEL_ODOMETRY_BOOT_CHANGED_OR_UNVERIFIED")
            if values.get("telemetry_valid") == "true":
                self.wheel_ready = True
            elif self.wheel_ready or status.message not in {"BASELINE", "FIRMWARE_VERIFIED_AWAITING_SAMPLE"}:
                self.refuse(f"WHEEL_ODOMETRY_REFUSED:{status.message}")

    def check_graph(self, expected):
        for topic, owners in expected.items():
            if topic in TF_AUTHORITIES:
                deadline = time.monotonic() + 1.0
                endpoints = self.remember_tf_endpoints(topic)
                while owners and None in endpoints.values() and time.monotonic() < deadline and not self.failure:
                    rclpy.spin_once(self, timeout_sec=0.05)
                    endpoints = self.remember_tf_endpoints(topic)
                if self.failure:
                    raise RuntimeError(self.failure)
                if None in endpoints.values():
                    raise RuntimeError(f"TF_GRAPH_IDENTITY_UNRESOLVED:{topic}")
                actual = list(endpoints.values())
            else:
                actual = self.names(topic)
            # Some versions expose more than one endpoint for a mapper node.
            # Distinct endpoint IDs carrying the same TF edge are still refused.
            if topic == "/tf" and MAPPER in owners:
                actual = [name for name in actual if name != MAPPER] + ([MAPPER] if MAPPER in actual else [])
            if sorted(actual) != sorted(owners):
                raise RuntimeError(f"UNEXPECTED_GRAPH:{topic}:{actual}")
        pubs = self.endpoints(SCAN)
        if self.live and (len(pubs) != 1 or bytes(pubs[0].endpoint_gid) != self.ld19_startup_gid):
            raise RuntimeError("LD19_PUBLISHER_AUTHORITY_CHANGED")
        if self.scan_topic != SCAN:
            if any(full_name(ep) == MAPPER for ep in self.get_subscriptions_info_by_topic(SCAN)):
                raise RuntimeError("SELF_BODY_MAPPER_SUBSCRIBES_TO_RAW")
            pubs = self.endpoints(self.scan_topic)
        subs = [ep for ep in self.get_subscriptions_info_by_topic(self.scan_topic) if full_name(ep) == MAPPER]
        if self.self_body is not None and len(subs) != 1:
            raise RuntimeError("SELF_BODY_MAPPER_FILTERED_SUBSCRIPTION_UNVERIFIED")
        if subs and (len(pubs) != 1 or len(subs) != 1 or any(
            qos_check_compatible(pub.qos_profile, sub.qos_profile)[0] != QoSCompatibility.OK
            for pub in pubs for sub in subs
        )):
            raise RuntimeError("SLAM_SCAN_QOS_UNVERIFIED")

    def update_scan_tf(self, timeout):
        now = time.monotonic_ns()
        for stamp, record in reversed(self.scans.items()):
            age = (now - record["receipt_monotonic_ns"]) / NS
            # Keep the eventual scan-time chain separate from timely mapper input.
            if age > 2:
                break
            at = Time(nanoseconds=stamp)
            if record["input_tf"] is None:
                if age > timeout:
                    record["input_tf"] = "MISSING_WITHIN_TIMEOUT"
                elif self.tf_buffer.can_transform(ODOM_EDGE[0], MOUNT_EDGE[1], at):
                    record["input_tf"] = "AVAILABLE"
                    record["input_tf_observed_after_ms"] = age * 1000
            if self.mode not in LOCAL_NAV_MODES and not record["map_tf"]:
                self.observe_map_chain(stamp, record, at)

    def observe_map_chain(self, stamp, record, at):
        record["map_tf"] = self.tf_buffer.can_transform(MAP_EDGE[0], MOUNT_EDGE[1], at)
        if record["map_tf"] and self.manual is not None:
            body = self.tf_buffer.lookup_transform(MAP_EDGE[0], ODOM_EDGE[1], at)
            reason = self.manual.scanned_map_pose(stamp, record["phase"], body.transform)
            if reason:
                self.refuse(reason)


def spin(check, processes, seconds, condition=None, tick=None):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline and not check.failure:
        processes.check()
        if condition is not None and condition():
            return True
        if tick:
            tick()
        rclpy.spin_once(check, timeout_sec=0.01)
    if check.failure:
        raise RuntimeError(check.failure)
    return condition is None or condition()


def drain_tf_observer(check):
    deadline = time.monotonic() + 2.0
    quiet_since = time.monotonic()
    previous = check.tf_observer_callback_count
    while rclpy.ok():
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        rclpy.spin_once(check, timeout_sec=min(0.025, remaining))
        now = time.monotonic()
        if check.tf_observer_callback_count != previous:
            previous = check.tf_observer_callback_count
            quiet_since = now
        elif now - quiet_since >= 0.25:
            return True
    return False


def fixture_scan(stamp, x, mount):
    """A 501-beam scan of a fixed 6 × 4 m rectangle, from a translating fixture."""
    scan = LaserScan()
    scan.header.stamp = stamp.to_msg()
    scan.header.frame_id = MOUNT_EDGE[1]
    scan.angle_min, scan.angle_max = 0., 2 * math.pi
    scan.angle_increment = 2 * math.pi / 500
    scan.range_min, scan.range_max = 0.02, 12.
    scan.scan_time = 0.125
    ox, oy, _ = mount["translation_xyz_m"]
    origin_x = x + ox
    ranges = []
    for beam in range(501):
        angle = beam * scan.angle_increment
        dx, dy = math.cos(angle), math.sin(angle)
        tx = ((3 if dx > 0 else -3) - origin_x) / dx if abs(dx) > 1e-8 else math.inf
        ty = ((2 if dy > 0 else -2) - oy) / dy if abs(dy) > 1e-8 else math.inf
        ranges.append(min(tx, ty))
    scan.ranges = ranges
    return scan


def fixture_tf(stamp, x):
    message = TransformStamped()
    message.header.frame_id, message.child_frame_id = ODOM_EDGE
    message.header.stamp = stamp.to_msg()
    message.transform.translation.x = x
    message.transform.rotation.w = 1.
    return TFMessage(transforms=[message])


def mount_command(mount):
    xyz, rpy = mount["translation_xyz_m"], mount["rpy_rad"]
    command = [str(Path(get_package_prefix("tf2_ros")) / "lib/tf2_ros/static_transform_publisher")]
    for option, value in zip(("x", "y", "z", "roll", "pitch", "yaw"), [*xyz, *rpy]):
        command.extend([f"--{option}", str(value)])
    return command + ["--frame-id", MOUNT_EDGE[0], "--child-frame-id", MOUNT_EDGE[1],
                      "--ros-args", "-r", f"__node:={static_owner(mount).lstrip('/')}"]


def live_uart_status(source, evidence_path, expected_boot=None):
    if __package__:
        from .step75_5b_startup import verify_startup
    else:
        from step75_5b_startup import verify_startup

    return verify_startup(source, evidence_path, expected_boot)


def ld19_endpoint_status(check, endpoints, *, allow_qos_warning=False):
    if not endpoints:
        return "WAIT_PUBLISHER", None, None
    if len(endpoints) > 1:
        return "LD19_DUPLICATE_PUBLISHERS", None, None
    endpoint, = endpoints
    if not resolved_owner(endpoint):
        return "WAIT_PUBLISHER_IDENTITY", None, None
    if full_name(endpoint) != LD19:
        return "LD19_UNEXPECTED_PUBLISHER", None, None
    if endpoint.topic_type and endpoint.topic_type != SCAN_TYPE:
        return "LD19_UNEXPECTED_MESSAGE_TYPE", None, None
    if not endpoint.topic_type or not any(endpoint.endpoint_gid):
        return "WAIT_PUBLISHER_IDENTITY", None, None

    # Compare the DDS-resolved profiles; the input profile may use system defaults.
    own_subs = [sub for sub in check.get_subscriptions_info_by_topic(SCAN)
                if full_name(sub) == check.get_fully_qualified_name() and sub.topic_type == SCAN_TYPE]
    if len(own_subs) != 1:
        return "WAIT_SUBSCRIBER_QOS", None, None
    compatibility, reason = qos_check_compatible(endpoint.qos_profile, own_subs[0].qos_profile)
    if compatibility == QoSCompatibility.ERROR:
        return "LD19_INCOMPATIBLE_QOS", None, reason
    if compatibility != QoSCompatibility.OK and not allow_qos_warning:
        return "WAIT_QOS_VERIFICATION", None, reason
    return "PUBLISHER_VERIFIED", bytes(endpoint.endpoint_gid), reason


def wait_for_ld19(check, processes, seconds=LD19_READINESS_TIMEOUT_S, *, allow_rediscovery=False, report_sink=None):
    """Wait on the same subscription that the live diagnostic will use."""
    start = time.monotonic_ns()
    deadline = start + int(seconds * NS)
    state = None
    accepted_gid = None
    report = {
        "topic": SCAN, "expected_node": LD19, "expected_type": SCAN_TYPE, "timeout_s": seconds,
        "observer_domain_id": check.context.get_domain_id(),
        "observer_rmw": get_rmw_implementation_identifier(),
        "observer_environment": {name: os.environ.get(name) for name in (
            "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION", "ROS_AUTOMATIC_DISCOVERY_RANGE",
            "ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_NAMESPACE",
            "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
        )},
        "transitions": [],
    }
    try:
        while True:
            processes.check()
            endpoints = check.get_publishers_info_by_topic(SCAN)
            phase, gid, qos_reason = ld19_endpoint_status(
                check, endpoints, **({"allow_qos_warning": True} if allow_rediscovery else {}))
            if gid is None:
                check.ld19_startup_gid = None
                check.ld19_first_header = None
            elif accepted_gid is not None and gid != accepted_gid and not allow_rediscovery:
                phase = "LD19_PUBLISHER_AUTHORITY_CHANGED"
            else:
                if gid != accepted_gid:
                    check.ld19_first_header = None
                check.ld19_startup_gid = accepted_gid = gid
                phase = "READY" if check.ld19_first_header is not None else "WAIT_SCAN_HEADER"
            now = time.monotonic_ns()
            snapshot = {
                "state": phase, "qos_reason": qos_reason,
                "endpoints": [endpoint_record(ep) for ep in endpoints],
            }
            if snapshot != state:
                report["transitions"].append({
                    "elapsed_s": (now - start) / NS, "host_monotonic_ns": now,
                    "host_realtime_ns": time.time_ns(), **snapshot,
                })
                state = snapshot
            if phase.startswith("LD19_") or check.failure:
                raise RuntimeError(check.failure or phase)
            if now >= deadline:
                raise RuntimeError(f"LD19_READINESS_TIMEOUT:{phase}")
            if phase == "READY":
                report["first_header"] = check.ld19_first_header
                report["publisher_gid"] = accepted_gid.hex()
                return
            rclpy.spin_once(check, timeout_sec=min(0.05, (deadline - now) / NS))
    except (Exception, KeyboardInterrupt) as exc:
        report["refusal"] = str(exc) or type(exc).__name__
        raise
    finally:
        report.update(result="REFUSED" if "refusal" in report else "READY",
                      elapsed_s=(time.monotonic_ns() - start) / NS,
                      graph_inventory=startup_graph(check))
        if report_sink is None:
            json_file(check.evidence / "ld19_readiness.json", report)
        else:
            report_sink(report)


def run(mode, source, check, processes, mapper_yaml, timeout, *, attribution_setup=None, attribution_reader=None):
    live = mode in LIVE_MODES
    has_wheel_tf = mode != "missing-tf"
    empty = {topic: [] for topic in check.inventory()}
    if live:
        wait_for_ld19(check, processes)
    else:
        spin(check, processes, 1.5)

    def mapper_scan_subscribers():
        return [ep for ep in check.get_subscriptions_info_by_topic(check.scan_topic) if full_name(ep) == MAPPER]
    expected = {**empty, SCAN: [LD19] if live else []}
    json_file(check.evidence / "graph_preflight.json", check.inventory())
    check.check_graph(expected)
    if has_wheel_tf:
        check.start_relay()
    if live:
        wheel_yaml, _ = live_uart_status(source, check.evidence / "preflight_status.json", check.expected_boot)
        processes.start("wheel", [
            sys.executable, "-c", "from sie_ros2.wheel_odometry_node import main; main()",
            "--ros-args", "--params-file", str(wheel_yaml), "-p", "publish_tf:=true",
            "-p", "use_sim_time:=false", "-p", f"journal_path:={check.evidence / 'wheel_odometry.jsonl'}",
            "-r", f"/tf:={WHEEL_TF}",
        ])
        if not spin(check, processes, 8, lambda: check.wheel_ready and check.forwarded > 0):
            raise RuntimeError("WHEEL_ODOMETRY_STARTUP_TIMEOUT")
    else:
        synthetic_scan = check.create_publisher(LaserScan, SCAN, 10)
        if has_wheel_tf:
            synthetic_wheel = check.create_publisher(TFMessage, WHEEL_TF, 30)
            check.wheel_ready = True

    processes.start("static", mount_command(check.mount))
    if not spin(check, processes, 6, lambda: MOUNT_EDGE in check.tf_observed_stamps):
        raise RuntimeError("STATIC_TF_STARTUP_TIMEOUT")
    if mode in LOCAL_NAV_MODES:
        from step75_6d.local_costmap import OWNER
        expected.update({"/odom": [WHEEL], WHEEL_TF: [WHEEL], "/tf": [CHECK],
                         "/tf_static": [static_owner(check.mount)], "/local_costmap/costmap": [OWNER],
                         "/local_costmap/published_footprint": [OWNER]})
        if mode in CONTROLLER_LIVE_MODES:
            from step75_6e.controller import run_live
            run_live(check, processes, expected, timeout, mock_source=source if mode == EXECUTION_MOCK_LIVE else None)
        else:
            from step75_6d.local_costmap import run as run_local_costmap
            run_local_costmap(check, processes, expected, timeout)
        return
    if mode == "self-body-filter":
        from step75_6c.self_body_live import FilterSession
        check.self_body = FilterSession(check, source)
    if mode == "self-body-attribution":
        from step75_6c.attribution_session import AttributionSession
        check.attribution = AttributionSession(check, source, attribution_setup, attribution_reader)
        check.collect = True
    processes.start("mapper", [
        "ros2", "launch", "slam_toolbox", "online_async_launch.py",
        f"slam_params_file:={mapper_yaml}", "use_sim_time:=false",
        "autostart:=true", "use_lifecycle_manager:=false",
    ])
    if not spin(check, processes, 14, lambda: (
        check.names("/map") == [MAPPER] and check.names("/pose") == [MAPPER]
        and len(mapper_scan_subscribers()) == 1
    )):
        raise RuntimeError("MAPPER_STARTUP_TIMEOUT")

    mapping = {
        **empty, SCAN: [LD19 if live else CHECK], "/odom": [WHEEL] if live else [],
        WHEEL_TF: ([WHEEL if live else CHECK] if has_wheel_tf else []),
        "/tf": [CHECK, MAPPER] if has_wheel_tf else [MAPPER],
        "/tf_static": [static_owner(check.mount)], "/map": [MAPPER], "/pose": [MAPPER],
    }
    if mode == "self-body-filter":
        mapping[check.scan_topic] = [CHECK]
    json_file(check.evidence / "graph_active.json", check.inventory())
    check.check_graph(mapping)
    if not check.mapper_state.wait_for_service(timeout_sec=2):
        raise RuntimeError("MAPPER_LIFECYCLE_SERVICE_UNAVAILABLE")
    state = check.mapper_state.call_async(GetState.Request())
    if not spin(check, processes, 3, state.done) or state.result().current_state.id != State.PRIMARY_STATE_ACTIVE:
        raise RuntimeError("MAPPER_NOT_ACTIVE")
    json_file(check.evidence / "mapper_scan_subscription.json", [{
        "node": full_name(ep), "reliability": ep.qos_profile.reliability.name,
        "durability": ep.qos_profile.durability.name,
    } for ep in mapper_scan_subscribers()])

    check.collect = True

    def tick():
        check.update_scan_tf(timeout)

    if check.attribution is not None:
        def pump(seconds, condition, timeout_reason):
            deadline = time.monotonic() + seconds
            while (remaining := deadline - time.monotonic()) > 0:
                done = spin(check, processes, min(1.0, remaining), condition=condition, tick=tick)
                check.check_graph(mapping)
                if condition is not None and done:
                    return
            if condition is not None:
                raise RuntimeError(timeout_reason)

        check.attribution.acquire(pump)
        snapshot = check.attribution.snapshot(pump)
        # Native deserialization and tracing run once producers are stopped.
        check.attribution.snapshot_inputs = snapshot
    elif check.manual is not None:
        if __package__:
            from .step75_5c_manual import run_operator_phases
        else:
            from step75_5c_manual import run_operator_phases

        def pump(seconds, condition, timeout_reason):
            deadline = None if seconds is None else time.monotonic() + seconds
            while (remaining := 1.0 if deadline is None else deadline - time.monotonic()) > 0:
                if spin(check, processes, min(1.0, remaining), condition=condition, tick=tick):
                    check.check_graph(mapping)
                    return
                check.check_graph(mapping)
            raise RuntimeError(timeout_reason)

        run_operator_phases(check, pump)
    elif mode == "global-plan":
        from step75_6c.live_planner import run_live
        run_live(check, processes, source, mapping, tick, mapper_yaml)
    elif live:
        # The preflight physically limits this run to stationary smoke evidence.
        for _ in range(6):
            spin(check, processes, 5, tick=tick)
            check.check_graph(mapping)
    else:
        for i in range(64 if has_wheel_tf else 32):
            stamp = check.get_clock().now()
            x = min(i * 0.05, 1.6)
            if has_wheel_tf:
                synthetic_wheel.publish(fixture_tf(Time(nanoseconds=stamp.nanoseconds - 5_000_000), x))
                synthetic_wheel.publish(fixture_tf(Time(nanoseconds=stamp.nanoseconds + 5_000_000), x))
                if not spin(check, processes, 0.085, lambda: check.tf_buffer.can_transform(
                        ODOM_EDGE[0], MOUNT_EDGE[1], stamp)):
                    raise RuntimeError("SYNTHETIC_TF_DELIVERY_TIMEOUT")
                # DDS delivery to the mapper is independent of the observer.
                spin(check, processes, 0.04)
            synthetic_scan.publish(fixture_scan(stamp, x, check.mount))
            spin(check, processes, 0.11, tick=tick)
        # Allow the installed upstream map-update interval, plus discovery/QoS margin.
        parameters = yaml.safe_load(mapper_yaml.read_text())["slam_toolbox"]["ros__parameters"]
        spin(check, processes, float(parameters["map_update_interval"]) + 0.5, tick=tick)
    check.check_graph(mapping)
    check.collect = False
    if check.self_body is not None:
        session = check.self_body
        session.active = False
        if session.last_map is None:
            raise RuntimeError("SELF_BODY_FILTERED_MAP_UNVERIFIED")
        json_file(check.evidence / "self_body_final_map.json", session.last_map)
        at = Time(nanoseconds=session.last_map["header_stamp_ns"])
        if not spin(check, processes, 3, lambda: check.tf_buffer.can_transform("map", "base_link", at)):
            raise RuntimeError("SELF_BODY_FINAL_MAP_POSE_UNVERIFIED")
        footprint = session.footprint_report()
        json_file(check.evidence / "self_body_final_footprint.json", footprint)
        footprint_refusal = None
        if not session.counts["SUPPRESSED_PROVISIONAL_SELF_BODY"]:
            footprint_refusal = "SELF_BODY_SUPPRESSION_NOT_OBSERVED"
        elif not footprint["cells"] or any(cell["occupancy"] != 0 for cell in footprint["cells"]):
            footprint_refusal = "SELF_BODY_FILTERED_FOOTPRINT_REMAINS_BLOCKED"
    # Final TF classifications are based on original stamps. A live scan
    # arriving at the window boundary gets its full observation timeout.
    spin(check, processes, timeout + 0.08, tick=tick)
    for stamp, record in check.scans.items():
        if not record["map_tf"]:
            check.observe_map_chain(stamp, record, Time(nanoseconds=stamp))
    if check.self_body is not None and footprint_refusal:
        raise RuntimeError(footprint_refusal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("synthetic", "missing-tf", *LIVE_MODES))
    parser.add_argument("--domain", type=int, required=True, choices=range(1, 233), metavar="1..232")
    parser.add_argument("--source", type=Path, default=ROOT)
    parser.add_argument("--evidence-root", type=Path, default=Path.home() / ".local/state/sie/evidence")
    parser.add_argument("--expected-boot")
    parser.add_argument("--tf-audit-executable", type=Path, help="Native receipt subscriber, required on Jazzy")
    parser.add_argument("--attribution-setup", type=Path)
    parser.add_argument("--attribution-reader", type=Path)
    args = parser.parse_args()
    live = args.mode in LIVE_MODES
    local_costmap = args.mode == LOCAL_COSTMAP
    controller_live = args.mode in CONTROLLER_LIVE_MODES
    mount_v2 = args.mode in LOCAL_NAV_MODES | {MOUNT_V2_MAP}
    if live and not mount_v2:
        parser.error("Blocked for the revised LD19 mount: this live diagnostic embeds the historical v1 geometry")
    if mount_v2 and not sys.stdin.isatty():
        parser.error("This mode requires an interactive operator terminal")
    if os.environ.get("ROS_DISTRO") == "jazzy" and args.tf_audit_executable is None:
        parser.error("Jazzy requires --tf-audit-executable for message-level TF attribution")
    if live and (os.environ.get("ROS_DISTRO") != "jazzy" or
                 (args.expected_boot is not None and not re.fullmatch(r"[0-9A-F]{16}", args.expected_boot))):
        parser.error("Live mode requires Jazzy and a valid expected boot ID if one is supplied")
    if args.mode == "self-body-attribution":
        if (args.expected_boot is not None or args.attribution_setup is None or args.attribution_reader is None
                or not args.attribution_setup.is_file() or not os.access(args.attribution_reader, os.X_OK)):
            parser.error("Attribution requires reviewed setup and native reader with automatic boot pinning")
    elif args.attribution_setup is not None or args.attribution_reader is not None:
        parser.error("Attribution arguments require self-body-attribution mode")

    os.umask(0o077)
    args.evidence_root.mkdir(parents=True, exist_ok=True)
    prefix = ("step76_mock_live_" if args.mode == EXECUTION_MOCK_LIVE else
              "step75_6e_controller_live_" if controller_live else
              "step75_6d_local_costmap_" if local_costmap else
              "step75_ld19_mount_v2_map_" if mount_v2 else
              "step75_6c_attribution_" if args.mode == "self-body-attribution" else
              "step75_6c_" if args.mode in {"global-plan", "self-body-filter"} else "step75_5a_")
    evidence = Path(tempfile.mkdtemp(prefix=prefix, dir=args.evidence_root.resolve()))
    source = args.source.resolve()
    print(f"Evidence directory: {evidence}", flush=True)
    processes = Processes(evidence)
    check = None
    pinned_boot = args.expected_boot
    refusal = []
    uart_check_enabled = False
    summary = {
        "mode": args.mode, "ros_distro": os.environ.get("ROS_DISTRO"), "ros_domain_id": args.domain,
        "diagnostic_source_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        "tf_attribution": "RCLCPP_MESSAGE_INFO" if args.tf_audit_executable else "RCLPY_MESSAGE_INFO",
        "ros_clock": "SYSTEM_TIME", "physical_ld19_acquisition_time": "UNKNOWN",
        "ld19_header_provenance": ("DRIVER_CONVERSION_HOST_ROS_TIME" if live else "SYNTHETIC_SYSTEM_TIME"),
        "navigation_admitted": False, "powered_motion_authorized": False, "expected_boot": args.expected_boot,
    }
    if mount_v2:
        def cancel(signum, _frame):
            raise KeyboardInterrupt(signal.Signals(signum).name)

        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, cancel)
    try:
        for key in ("ROS_LOCALHOST_ONLY", "ROS_STATIC_PEERS", "ROS_DISCOVERY_SERVER", "ROS_NAMESPACE"):
            os.environ.pop(key, None)
        os.environ.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                          ROS_LOG_DIR=str(evidence / "ros_log"))
        if live and any(os.environ.get(key) for key in (
            "CYCLONEDDS_URI", "FASTRTPS_DEFAULT_PROFILES_FILE", "FASTDDS_DEFAULT_PROFILES_FILE",
        )):
            raise RuntimeError("CUSTOM_DDS_PROFILE_REQUIRES_REVIEW")
        summary["source_commit"] = run_text(["git", "rev-parse", "HEAD"], cwd=source)
        if live:
            clean_paths = ["ros2/sie_ros2/sie_ros2", "ros2/sie_ros2/config/wheel_odometry_v1.yaml",
                           "ros2/sie_ros2/config/diagnostics/robot_geometry_footprint_v1.json",
                           "firmware/esp32/tools", "vision_core/tools"]
            if run_text(["git", "status", "--porcelain", "--", *clean_paths], cwd=source):
                raise RuntimeError("PRODUCTION_SOURCE_OR_GEOMETRY_NOT_CLEAN")
            baseline = "2a00bd80348e8d10d4577e886f354d30e24057c1"
            checked = subprocess.run(["git", "diff", "--quiet", baseline, "HEAD", "--", *clean_paths],
                                     cwd=source, timeout=5)
            if checked.returncode:
                raise RuntimeError("PRODUCTION_SOURCE_OR_GEOMETRY_DIFFERS_FROM_STEP_75_4")
            wheel_runtime = Path(__file__).resolve().parents[2] / "ros2/sie_ros2"
            wheel_uart = wheel_runtime / "sie_ros2/wheel_odometry_uart.py"
            if not wheel_uart.is_file():
                wheel_runtime = source / "ros2/sie_ros2"
                wheel_uart = wheel_runtime / "sie_ros2/wheel_odometry_uart.py"
            summary["wheel_uart_source_sha256"] = hashlib.sha256(wheel_uart.read_bytes()).hexdigest()
            paths = [str(wheel_runtime), str(source / "ros2/sie_ros2"), str(source)]
            sys.path[:0] = paths
            os.environ["PYTHONPATH"] = os.pathsep.join([
                *paths, os.environ.get("PYTHONPATH", ""),
            ])
            uart_check_enabled = True
            _, status = live_uart_status(source, evidence / "boot_status.json", pinned_boot)
            pinned_boot = status["boot_session_id"]
            summary["expected_boot"] = pinned_boot
        scan_topic = FILTERED_SCAN if args.mode == "self-body-filter" else SCAN
        if args.mode in LOCAL_NAV_MODES:
            mapper_yaml, timeout = None, 0.3
            mount = load_mount(source, evidence, mount_v2=True)
            summary.update(costmap_scan_topic=SCAN, scan_time_tf_timeout_s=timeout)
        else:
            mapper_yaml, timeout, mount, summary["slam_toolbox"] = config(
                source, evidence, scan_topic=scan_topic, mount_v2=mount_v2)
            summary["mapper_scan_topic"] = scan_topic
            summary["mapper_tf_timeout_s"] = timeout
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO if mount_v2 else None)
        check = Check(args.mode, mount, evidence, pinned_boot, bool(args.tf_audit_executable))
        if args.tf_audit_executable:
            binary = args.tf_audit_executable.resolve(strict=True)
            with binary.open("rb") as stream:
                summary["tf_audit_executable_sha256"] = hashlib.file_digest(stream, "sha256").hexdigest()
            processes.start("tf_audit", [str(binary), str(evidence / "tf_receipts.txt")])
            if not spin(check, processes, 5, lambda: all(
                any(full_name(ep) == TF_AUDIT for ep in check.get_subscriptions_info_by_topic(topic))
                for topic in TF_AUTHORITIES
            )):
                raise RuntimeError("NATIVE_TF_RECEIPT_SUBSCRIBER_UNAVAILABLE")
        run(args.mode, source, check, processes, mapper_yaml, timeout,
            attribution_setup=args.attribution_setup, attribution_reader=args.attribution_reader)
    except (Exception, KeyboardInterrupt) as exc:
        refusal.append(f"{type(exc).__name__}:{exc}" if str(exc) else type(exc).__name__)
    finally:
        if mount_v2:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, signal.SIG_IGN)
        if check is not None:
            check.collect = False
            if check.self_body is not None:
                check.self_body.active = False
                summary["self_body_filter"] = {
                    "geometry_sha256": check.self_body.diagnostic.column.sha256,
                    "policy_sha256": check.self_body.diagnostic.digest, "safety_qualified": False,
                    "filtered_scans": check.self_body.received, "counts": dict(check.self_body.counts),
                }
            check.tf_receipt_phase = "PRODUCER_SHUTDOWN"
        if check is not None and rclpy.ok():
            # Capture any late node associations while the writers still exist.
            for topic in TF_AUTHORITIES:
                try:
                    check.remember_tf_endpoints(topic)
                except (OSError, RuntimeError) as exc:
                    refusal.append(f"TF_DISCOVERY_UNVERIFIED:{topic}:{exc}")
        if check is not None and rclpy.ok() and check.mapper_transition.service_is_ready():
            try:
                request = ChangeState.Request()
                request.transition.id = Transition.TRANSITION_ACTIVE_SHUTDOWN
                future = check.mapper_transition.call_async(request)
                rclpy.spin_until_future_complete(check, future, timeout_sec=3)
                summary["mapper_lifecycle_shutdown"] = bool(future.done() and future.result().success)
                if not summary["mapper_lifecycle_shutdown"]:
                    refusal.append("MAPPER_LIFECYCLE_SHUTDOWN_UNVERIFIED")
            except (Exception, KeyboardInterrupt) as exc:
                refusal.append(f"MAPPER_LIFECYCLE_SHUTDOWN_UNVERIFIED:{exc}")
        summary["shutdown"] = processes.stop(keep={"tf_audit"})
        if args.mode in LOCAL_NAV_MODES:
            from step75_6d.local_costmap import costmap_shutdown_clean
            name = "controller" if controller_live else "costmap"
            if name in summary["shutdown"] and not costmap_shutdown_clean(summary["shutdown"][name]):
                refusal.append(f"{name.upper()}_SHUTDOWN_NOT_CLEAN")
        if any(result["signals"] != ["SIGINT"] or result["exit_code"] not in (0, -signal.SIGINT)
               for name, result in summary["shutdown"].items() if name != "costmap" or not local_costmap):
            refusal.append("CHILD_SHUTDOWN_NOT_CLEAN")
        if check is not None:
            if check.relay is not None:
                check.destroy_publisher(check.relay)
                check.relay = None
            # Stop local input publishers too. Keep the node for graph inspection.
            for publisher in list(check.publishers):
                if publisher.topic_name in (SCAN, FILTERED_SCAN, WHEEL_TF):
                    check.destroy_publisher(publisher)
            if check.native_tf_audit and processes.children:
                check.tf_receipt_phase = "AFTER_PRODUCER_STOP"
                try:
                    summary["tf_observer_drained"] = drain_tf_observer(check)
                    if not summary["tf_observer_drained"]:
                        refusal.append("TF_OBSERVER_DRAIN_UNVERIFIED")
                    shutdown, complete = processes.finish_native_audit(evidence / "tf_receipts.txt.drain")
                    summary["shutdown"].update(shutdown)
                    if not complete:
                        refusal.append("NATIVE_TF_DRAIN_UNVERIFIED")
                except (Exception, KeyboardInterrupt) as exc:
                    refusal.append(f"NATIVE_TF_DRAIN_UNVERIFIED:{exc}")
                    summary["shutdown"].update(processes.stop())
                check.tf_receipt_phase = "AFTER_NATIVE_DRAIN"
            if rclpy.ok():
                for _ in range(40):
                    rclpy.spin_once(check, timeout_sec=0.05)
                after = check.inventory()
                json_file(evidence / "graph_shutdown.json", after)
                if any(endpoints for topic, endpoints in after.items() if topic != SCAN):
                    refusal.append("ORPHAN_GRAPH_PUBLISHER")
                if any(ep["node"] != LD19 or not live for ep in after[SCAN]):
                    refusal.append("ORPHAN_SCAN_PUBLISHER")
            else:
                refusal.append("GRAPH_SHUTDOWN_UNVERIFIED")
            if check.native_tf_audit and "tf_audit" in summary["shutdown"]:
                try:
                    check.reconcile_native_tf(require_drain=True)
                except (OSError, ValueError) as exc:
                    refusal.append(f"NATIVE_TF_RECEIPTS_UNVERIFIED:{exc}")
            elif not check.native_tf_audit:
                check.finish_tf_attribution()
            if check.failure and not any(check.failure in reason for reason in refusal):
                refusal.append(check.failure)
            check.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()
        if uart_check_enabled:
            try:
                from sie_ros2.wheel_odometry_uart import owners
                summary["uart_owners_after_shutdown"] = sorted(owners(Path(UART).resolve(strict=True)))
                if summary["uart_owners_after_shutdown"]:
                    refusal.append("UART_NOT_RELEASED")
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                refusal.append(f"UART_RELEASE_UNVERIFIED:{exc}")

    if check is not None:
        summary.update(summarize(check, evidence, refusal))
        if check.manual is not None:
            summary.update(check.manual.write(check.scans, refusal))
    live_planning = evidence / "live_planning.json"
    if args.mode == "global-plan" and live_planning.is_file():
        summary["live_planning"] = json.loads(live_planning.read_text())
    local_experiment = evidence / "local_costmap_experiment.json"
    if local_costmap and local_experiment.is_file():
        summary["local_costmap"] = json.loads(local_experiment.read_text())
    controller_experiment = evidence / "controller_live_readiness.json"
    if controller_live and controller_experiment.is_file():
        summary["controller_live"] = json.loads(controller_experiment.read_text())
    if args.mode == EXECUTION_MOCK_LIVE and not (evidence / "step76_mock_execution.json").is_file() and not refusal:
        refusal.append("STEP76_MOCK_EVIDENCE_MISSING")
    outcome = "PASS"
    if args.mode == "self-body-attribution" and check is not None and check.attribution is not None:
        session = check.attribution
        if session.snapshot_inputs is not None:
            try:
                report = session.analyze(*session.snapshot_inputs)
                json_file(evidence / "attribution_report.json", report)
                summary["attribution"] = report
                if report["external_attribution"].startswith("BLOCKED"):
                    outcome = "BLOCKED"
                elif (report["external_attribution"] != "EXTERNAL_TARGET_DISCRIMINATED_AT_CLEAR_CENTERLINES"
                      or report["mapper_integration"] != "STATIONARY_UNDERCOVERAGE_REPRODUCED"):
                    outcome = "INCONCLUSIVE"
            except (KeyError, OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
                refusal.append(f"ATTRIBUTION_ANALYSIS:{type(exc).__name__}:{exc}")
        elif not refusal:
            refusal.append("ATTRIBUTION_SNAPSHOT_MISSING")
    summary.update(result=outcome if not refusal else "FAIL" if summary["shutdown"] else "BLOCKED",
                   refusal_reasons=refusal, evidence=str(evidence))
    json_file(evidence / "qualification.json", summary)
    with (evidence / "SHA256SUMS.txt").open("w") as manifest:
        for path in sorted(evidence.rglob("*")):
            if path.is_file() and path != evidence / "SHA256SUMS.txt":
                with path.open("rb") as stream:
                    digest = hashlib.file_digest(stream, "sha256").hexdigest()
                manifest.write(f"{digest}  {path.relative_to(evidence)}\n")
    print(json.dumps(summary, sort_keys=True))
    return int(summary["result"] != "PASS")


def summarize(check, evidence, refusal):
    map_stamps = check.tf_attributed_stamps[MAP_EDGE]
    first_map_stamp = min(map_stamps, default=None)
    map_misses = []
    for stamp, record in check.scans.items():
        if check.mode not in LOCAL_NAV_MODES and not record["map_tf"]:
            before_map = first_map_stamp is not None and stamp < first_map_stamp
            reason = ("INPUT_TF_UNAVAILABLE" if record["input_tf"] != "AVAILABLE"
                      else "BEFORE_FIRST_ATTRIBUTED_MAP_TF" if before_map else "UNRESOLVED_MAP_TF")
            record["map_tf_miss_reason"] = reason
            map_misses.append({"scan_stamp_ns": stamp, "reason": reason})
    with (evidence / "scan_timing.jsonl").open("w") as journal:
        for stamp, record in check.scans.items():
            journal.write(json.dumps({**record, "matched_slam_pose": stamp in check.pose_stamps}) + "\n")
    received = set(check.scans)
    exact_poses = received & check.pose_stamps
    mapper_log = evidence / "mapper.log"
    lines = mapper_log.read_text(errors="replace").splitlines() if mapper_log.is_file() else []
    drops = Counter()
    for line in lines:
        if "Message Filter dropping message" in line:
            drops[line.partition("for reason")[2].strip(" '") or "UNCLASSIFIED_MESSAGE_FILTER_DROP"] += 1
    timing = Counter(record["input_tf"] or "UNRESOLVED" for record in check.scans.values())
    connected = sum(bool(record["map_tf"]) for record in check.scans.values())
    if not refusal:
        if not received or MOUNT_EDGE not in check.edge_owners:
            refusal.append("NO_SCAN_OR_MOUNT_EVIDENCE")
        elif check.mode in LOCAL_NAV_MODES:
            if not timing["AVAILABLE"] or ODOM_EDGE not in check.edge_owners:
                refusal.append("LOCAL_COSTMAP_SCAN_TIME_TF_NOT_DEMONSTRATED")
        elif check.mode == "missing-tf":
            if (len(received) != 32 or timing["MISSING_WITHIN_TIMEOUT"] != len(received) or check.map_summaries
                    or check.pose_stamps or MAP_EDGE in check.edge_owners or not drops):
                refusal.append("MISSING_TF_NEGATIVE_CASE_NOT_DEMONSTRATED")
        else:
            if (not exact_poses or not check.map_summaries or not connected
                    or ODOM_EDGE not in check.edge_owners or MAP_EDGE not in check.edge_owners):
                refusal.append("MAPPING_OR_SCAN_TIME_CONNECTIVITY_NOT_DEMONSTRATED")
            if check.mode == "synthetic" and (len(received) != 64 or timing["AVAILABLE"] != len(received)):
                refusal.append("SYNTHETIC_SCAN_COUNT_OR_TF_MISMATCH")
    return {
        "observer_received_scans": len(received), "observer_scan_time_input_tf": dict(timing),
        "observer_scan_time_map_chain_available": connected,
        "first_attributed_map_tf_stamp_ns": first_map_stamp,
        "map_chain_miss_counts": dict(Counter(row["reason"] for row in map_misses)),
        "first_map_chain_misses": map_misses[:8],
        "verified_mapper_pose_stamps": len(exact_poses),
        "observed_without_matching_pose": len(received - exact_poses),
        "mapper_message_filter_drop_log_counts": dict(drops),
        "last_map": check.map_summaries[-1] if check.map_summaries else None,
        "map_messages": len(check.map_summaries), "wheel_tf_forwarded": check.forwarded,
        "tf_edge_owners": {" -> ".join(pair): sorted(owners) for pair, owners in check.edge_owners.items()},
        "tf_edge_publisher_gids": {" -> ".join(pair): sorted(gids) for pair, gids in check.edge_gids.items()},
    }


if __name__ == "__main__":
    sys.exit(main())
