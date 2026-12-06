"""Motor-off Jazzy composition of the existing live navigation components."""

import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import asdict, fields, is_dataclass
from functools import partial
import json
import os
from queue import Empty, Full, Queue
from pathlib import Path
import signal
import sys
import time
from threading import Event, Thread
from types import SimpleNamespace

from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.msg import State, Transition
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Path as RosPath
import rclpy
from rclpy.action.graph import get_action_names_and_types
from rclpy.qos import DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import TransformException
import yaml

from sie_ros2 import wheel_odometry_uart as uart
from sie_ros2.wheel_odometry import WheelGeometry
from sie_ros2.wheel_odometry_node import Covariance, ReceiptClock
from . import slam_scan_geometry, step75_5a_slam as slam
from .step75_6b import diagnostic as planner
from .step75_6c.self_body_scan import json_number, scan_record
from .step75_6d import local_costmap as costmap
from .step75_6e import controller
from .step76.fixture import ODOMETRY_CONFIG, geometry_from_checkout
from .step76.motor_off_v16 import PORT, STATE_DIR, Session, record, require, sha256
from .step76.nav2 import CommandTrace, Nav2UnifiedUart, TWIST_STAMPED, UartWorker, message_gid
from .step76.tf_authority import NativeTfStream, TfAuthority

NODE = "/sie_step773_unified"
CMD = "/sie/diagnostics/step77_3/cmd_vel"
LD19_EXPECTED_UPDATE_S = 0.35
NAVIGATION_PROGRESS_ANGLE_RAD = 0.50

LD19_PORT = Path(os.environ.get(
    "SIE_LD19_PORT", "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"
))
DISARMED = {"LEGACY", "BRAKING", "COAST_SETTLING", "STOPPED"}
ERRORS = (OSError, RuntimeError, ValueError, KeyboardInterrupt)


def first_ld19_costmap_observation(grid):
    # The fresh rolling costmap has only the LD19 Obstacle Layer, starts
    # UNKNOWN and has footprint clearing disabled. A known cell proves that
    # this layer has applied an observation despite its activation grace.
    return grid is not None and any(value != 255 for value in grid["data"])



class EvidenceJournal:
    """Optional bounded disk writer. Producers never wait for the filesystem."""

    def __init__(self, path, capacity=4096):
        self.queue = Queue(maxsize=capacity)
        self.done = Event()
        self.dropped = 0
        self.error = None
        self.writer = Thread(target=self.write, args=(path,), daemon=True)
        self.writer.start()

    def offer(self, row):
        if self.error or self.done.is_set():
            self.dropped += 1
            return
        try:
            self.queue.put_nowait(row)
        except Full:
            self.dropped += 1

    def write(self, path):
        try:
            with path.open("x") as output:
                while not self.done.is_set() or not self.queue.empty():
                    try:
                        row = self.queue.get(timeout=.05)
                    except Empty:
                        continue
                    record(output, row)
        except (OSError, ValueError, TypeError) as exc:
            self.error = f"{type(exc).__name__}:{exc}"

    def finish(self):
        self.done.set()
        self.writer.join(timeout=1)
        return {"error": self.error, "dropped": self.dropped,
                "drained": not self.writer.is_alive() and self.queue.empty()}


class MotorOffSession(Session):
    """Keep the original framing and lease, with a motor-off wire allowlist."""

    def __init__(self, fd, journal):
        super().__init__(fd, journal)
        self.operations = Counter()

    def request(self, phase, operation, *args):
        require(operation in {"STATUS", "CSTATUS_V1", "WHEEL_ENCODERS_V1", "STOP"},
                f"MOTOR_OFF_UART_OPERATION_REFUSED:{operation}")
        self.operations[operation] += 1
        return super().request(phase, operation, *args)


def motion_transform(trace, row, edge, receipt_ns):
    trace.emit("spatial_tf", parent=edge[0], child=edge[1],
               stamp_ns=slam.stamp_ns(row.header.stamp), receipt_monotonic_ns=receipt_ns,
               translation_m=planner.xyz(row.transform.translation),
               rotation_xyzw=planner.xyzw(row.transform.rotation))


class Observer(slam.Check):
    def __init__(self, mount, evidence):
        super().__init__("step77_3", mount, evidence, None, native_tf_audit=True, node_name=NODE)
        self.tf_authorities = {"/tf": {slam.ODOM_EDGE: NODE, slam.MAP_EDGE: slam.MAPPER},
                               "/tf_static": {slam.MOUNT_EDGE: slam.static_owner(mount)}}
        self.operational_tf = None
        self.grids = {}
        self.grid_receipt_s = {}
        self.velocity = Counter()
        self.live_map = None
        self.last_disarmed_velocity = None
        self.last_encoder_stamp = None
        self.coherent_spatial = None
        self.motion_trace = None
        self.observation_journals = None
        self.slam_scan_publisher = None
        self.slam_scan_counts = Counter(published=0)
        self.latest_scan = None
        self.latest_collision_arc = None
        self.collision_journal = None
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in (costmap.TOPIC, planner.COSTMAP):
            self.create_subscription(Costmap, topic, partial(self.grid, topic), qos)

    def record_first_map(self, row):
        if self.observation_journals is None:
            super().record_first_map(row)
        else:
            self.observation_journals["first_occupancy_grid"](row)

    def record_tf_discovery(self, row):
        if self.observation_journals is None:
            super().record_tf_discovery(row)
        else:
            self.observation_journals["tf_endpoint_transitions"](row)

    def verify_input_publishers(self, topic, owner, kind):
        """Refuse competing input sources, not absent diagnostic metadata."""
        publishers = self.get_publishers_info_by_topic(topic)
        resolved = [ep for ep in publishers if slam.resolved_owner(ep)]
        if len(resolved) > 1 or any(slam.full_name(ep) != owner or
                                    (ep.topic_type and ep.topic_type != kind) for ep in resolved):
            self.refuse(f"INPUT_PUBLISHER_CONFLICT:{topic}")

    def on_scan(self, message):
        self.verify_input_publishers(slam.SCAN, slam.LD19, slam.SCAN_TYPE)
        super().on_scan(message)
        stamp = slam.stamp_ns(message.header.stamp)
        observation = self.scans.get(stamp)
        if self.slam_scan_publisher is not None and observation is not None and not self.failure:
            try:
                derived = slam_scan_geometry.slam_scan(message)
            except ValueError as exc:
                self.slam_scan_counts[str(exc)] += 1
            else:
                self.slam_scan_publisher.publish(derived)
                self.slam_scan_counts["published"] += 1
        if observation is not None and (self.slam_scan_publisher is not None or self.collision_journal is not None):
            observation["scan_geometry"] = {
                name: json_number(getattr(message, name))
                for name in ("angle_min", "angle_max", "angle_increment", "time_increment",
                             "scan_time", "range_min", "range_max")
            }
            if self.collision_journal is not None:
                self.latest_scan = message, stamp

    def observe_collision_arc(self, message):
        self.latest_collision_arc = message, time.monotonic_ns()

    def record_collision_context(self, path, error_code):
        if self.collision_journal is None:
            return
        scan = timing = arc = None
        if self.latest_scan is not None:
            message, stamp = self.latest_scan
            timing = dict(self.scans[stamp])
            scan = scan_record(message, timing["receipt_ros_ns"], timing["receipt_monotonic_ns"])
        if self.latest_collision_arc is not None:
            message, receipt_ns = self.latest_collision_arc
            arc = {"stamp_ns": slam.stamp_ns(message.header.stamp), "frame": message.header.frame_id,
                   "receipt_monotonic_ns": receipt_ns,
                   "positions_m": [planner.xyz(p.pose.position) for p in message.poses]}
        self.collision_journal({
            "event": "NO_VALID_CONTROL_CONTEXT", "error_code": error_code,
            "receipt_monotonic_ns": time.monotonic_ns(),
            "path_stamp_ns": slam.stamp_ns(path.header.stamp), "path_frame": path.header.frame_id,
            "path_endpoint_m": planner.xyz(path.poses[-1].pose.position) if path.poses else None,
            "provenance": "LATEST_OBSERVER_SAMPLES_NOT_INTERNAL_DECISION_SNAPSHOT",
            "scan": scan, "scan_timing": timing, "published_arc": arc,
            "local_costmap": self.grids.get(costmap.TOPIC),
            "local_costmap_receipt_monotonic_s": self.grid_receipt_s.get(costmap.TOPIC),
        })


    def current_tf_owners(self, topic):
        return {bytes(ep.endpoint_gid).hex(): slam.full_name(ep) if slam.resolved_owner(ep) else None
                for ep in self.get_publishers_info_by_topic(topic)}

    def inspect_tf_receipt(self, topic, pair, gid, owners):
        refusal = self.operational_tf.inspect(topic, pair, gid, owners)
        if refusal:
            self.refuse_tf_conflict(refusal)
        elif (getattr(self, "coherent_spatial", None) is not None and pair in {slam.MAP_EDGE, slam.ODOM_EDGE}
              and gid in owners and owners[gid] is not None):
            self.coherent_spatial.observe_writer(pair, gid)

    def refuse_tf_conflict(self, reason):
        if getattr(self, "coherent_spatial", None) is not None:
            self.coherent_spatial.invalidate()
        worker = getattr(self, "uart_worker", None)
        if worker is not None and (worker.armed or worker.transition):
            worker.request_stop(reason)
        self.refuse(reason)

    def refresh_tf_authority(self, topic):
        owners = self.current_tf_owners(topic)
        refusal = self.operational_tf.refresh(topic, owners)
        if refusal:
            self.refuse_tf_conflict(refusal)
        return owners

    def observe_tf(self, message, info, topic):
        super().observe_tf(message, info, topic)
        if self.operational_tf is None:
            return
        gid = message_gid(info).hex()
        if gid:
            owners = self.refresh_tf_authority(topic)
            for transform in message.transforms:
                self.inspect_tf_receipt(topic, slam.edge(transform), gid, owners)

    def on_tf(self, message, info):
        super().on_tf(message, info)
        if self.motion_trace is None:
            return
        receipt_ns = time.monotonic_ns()
        for row in message.transforms:
            edge = row.header.frame_id, row.child_frame_id
            if edge in (slam.MAP_EDGE, slam.ODOM_EDGE):
                motion_transform(self.motion_trace, row, edge, receipt_ns)

    def grid(self, topic, message):
        self.grids[topic] = planner.raw_costmap(message)
        self.grid_receipt_s[topic] = time.monotonic()

    def on_map(self, message):
        self.verify_input_publishers("/map", slam.MAPPER, "nav_msgs/msg/OccupancyGrid")
        count = len(self.map_summaries)
        super().on_map(message)
        if len(self.map_summaries) > count:
            self.live_map = {
                **self.map_summaries[-1], "data": list(message.data),
                "origin": {"position_m": planner.xyz(message.info.origin.position),
                           "orientation_xyzw": planner.xyzw(message.info.origin.orientation)},
            }
            mission = getattr(self, "exploration", None)
            if mission is not None:
                mission.world.observe_map(self.live_map)

    def update_scan_tf(self, timeout):
        now = time.monotonic_ns()
        for stamp, row in reversed(self.scans.items()):
            age = (now - row["receipt_monotonic_ns"]) / slam.NS
            if (age > max(2, timeout) and row["input_tf"] is not None
                    and (row["map_tf"] or row.get("map_tf_expired"))):
                break
            at = Time(nanoseconds=stamp)
            for key, target, horizon in (("input_tf", "odom", timeout), ("map_tf", "map", 2)):
                if row[key] == "AVAILABLE" or row[key] is True or row.get(key + "_expired"):
                    continue
                try:
                    self.tf_buffer.lookup_transform(target, "ld19_sensor", at)
                except TransformException as exc:
                    row[key + "_last_error"] = f"{type(exc).__name__}:{exc}"
                else:
                    if age <= horizon:
                        row[key] = "AVAILABLE" if key == "input_tf" else True
                        row[key + "_observed_after_ms"] = age * 1000
                        continue
                    row[key + "_lookup_available_after_timeout"] = True
                if age >= horizon:
                    if key == "input_tf":
                        row[key] = "MISSING_WITHIN_TIMEOUT"
                    row[key + "_expired"] = True


def graph_released(check, snapshot):
    protected = {slam.LD19, slam.MAPPER, slam.TF_AUDIT, slam.static_owner(check.mount),
                 planner.PLANNER, planner.COSTMAP_NODE, controller.OWNER, costmap.OWNER}
    return (not protected.intersection(snapshot["nodes"])
            and all(not snapshot["publishers"].get(topic)
                    for topic in (slam.SCAN, slam_scan_geometry.TOPIC, "/odom", "/map",
                                  costmap.TOPIC, planner.COSTMAP, CMD)))


def verify_disarmed(owner):
    state = owner.status()
    require(state["mode"] in DISARMED and not owner.armed and not owner.transition
            and not state["direct_pwm_mode"]
            and all(state[f"{side}_{value}"] == 0 for side in ("left", "right")
                    for value in ("target_ticks_s", "requested_pwm", "applied_pwm")),
            "STEP77_3_CONTROLLER_NOT_DISARMED")
    return state


def executable(package, name):
    path = Path(get_package_prefix(package)) / "lib" / package / name
    require(os.access(path, os.X_OK), f"EXECUTABLE_UNAVAILABLE:{path}")
    return str(path)


def ld19_command():
    return [executable("ldlidar_stl_ros2", "ldlidar_stl_ros2_node"), "--ros-args",
            "-r", "__node:=siee_ld19", "-p", "product_name:=LDLiDAR_LD19",
            "-p", f"port_name:={LD19_PORT}", "-p", "port_baudrate:=230400",
            "-p", "topic_name:=/sie/lidar/scan_raw", "-p", "frame_id:=ld19_sensor",
            "-p", "laser_scan_dir:=true", "-p", "enable_angle_crop_func:=false",
            "-p", "use_sim_time:=false"]


def verify_route(node, topic, owner, kind, subscriber=None):
    pubs = node.get_publishers_info_by_topic(topic)
    if not pubs or any(not slam.resolved_owner(ep) for ep in pubs):
        return None
    require(len(pubs) == 1 and slam.full_name(pubs[0]) == owner and pubs[0].topic_type == kind
            and any(pubs[0].endpoint_gid), f"ROUTE_PUBLISHER_CONFLICT:{topic}")
    info = {"publisher": slam.endpoint_record(pubs[0])}
    if subscriber is not None:
        subs = [ep for ep in node.get_subscriptions_info_by_topic(topic)
                if slam.full_name(ep) == subscriber]
        if not subs:
            return None
        require(len(subs) == 1 and subs[0].topic_type == kind, f"ROUTE_SUBSCRIBER_CONFLICT:{topic}")
        compatibility, detail = qos_check_compatible(pubs[0].qos_profile, subs[0].qos_profile)
        if compatibility == QoSCompatibility.WARNING:
            return None
        require(compatibility == QoSCompatibility.OK, f"ROUTE_QOS_INCOMPATIBLE:{topic}:{detail}")
        info["subscriber"] = slam.endpoint_record(subs[0])
    return info


def verify_graph(check):
    grid_type = "nav2_msgs/msg/Costmap"
    map_type = "nav_msgs/msg/OccupancyGrid"
    derived_scan = check.slam_scan_publisher is not None
    routes = {
        slam.SCAN: verify_route(check, slam.SCAN, slam.LD19, slam.SCAN_TYPE,
                                None if derived_scan else slam.MAPPER),
        "/local_scan": verify_route(check, slam.SCAN, slam.LD19, slam.SCAN_TYPE, costmap.OWNER),
        "/odom": verify_route(check, "/odom", NODE, "nav_msgs/msg/Odometry", controller.OWNER),
        "/map": verify_route(check, "/map", slam.MAPPER, map_type, planner.COSTMAP_NODE),
        costmap.TOPIC: verify_route(check, costmap.TOPIC, costmap.OWNER, grid_type, NODE),
        planner.COSTMAP: verify_route(check, planner.COSTMAP, planner.COSTMAP_NODE, grid_type, NODE),
        CMD: verify_route(check, CMD, controller.OWNER, TWIST_STAMPED, NODE),
    }
    if derived_scan:
        routes[slam_scan_geometry.TOPIC] = verify_route(
            check, slam_scan_geometry.TOPIC, NODE, slam.SCAN_TYPE, slam.MAPPER)
    if routes[slam.SCAN]:
        require(routes[slam.SCAN]["publisher"]["gid"] == check.ld19_startup_gid.hex(),
                "LD19_PUBLISHER_AUTHORITY_CHANGED")
    return routes if all(routes.values()) else None


def activate(check, processes, started, lifecycle, pump, label, owner, command):
    processes.start(label, command)
    started.append(owner)
    planner.transition(check, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE,
                       lifecycle[owner], owner=owner, pump=pump)
    planner.transition(check, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE,
                       lifecycle[owner], owner=owner, pump=pump)


def poll_operational_tf(check, live_tf, status):
    # Discovery can complete without another TF message arriving. Refresh
    # only topics with pending operational attribution.
    monitor = check.operational_tf
    snapshots = {topic: check.refresh_tf_authority(topic) for topic in monitor.pending_topics()}
    if live_tf is not None:
        try:
            for topic, pair, gid in live_tf.poll():
                if pair not in check.tf_authorities.get(topic, {}):
                    continue
                if topic not in snapshots:
                    snapshots[topic] = check.refresh_tf_authority(topic)
                check.inspect_tf_receipt(topic, pair, gid, snapshots[topic])
        except OSError as exc:
            live_tf.ended = True
            status["native_error"] = str(exc)
        status.update(native_received=live_tf.received, invalid=live_tf.invalid,
                      native_ended=live_tf.ended)
    status.update(delayed_attributions=monitor.delayed_attributions,
                  undiscovered_pending=len(monitor.undiscovered),
                  superseded_undiscovered=monitor.superseded_undiscovered)


def setup_and_run(check, processes, stack, started, report, mapper_yaml, tf_timeout, native, ld19,
                  *, supervised=False, native_live=None, explore=False):
    source, evidence = slam.ROOT, check.evidence
    def record_snapshot(name, value):
        try:
            slam.json_file(evidence / name, value)
        except OSError as exc:
            if not supervised:
                raise
            report["evidence_status"][name] = str(exc)

    wheel_path = source / ODOMETRY_CONFIG
    params = yaml.safe_load(wheel_path.read_text())["sie_wheel_odometry"]["ros__parameters"]
    require(params["uart_timeout_s"] == 0.25, "UART_TIMEOUT_CONFIG_MISMATCH")
    profile = yaml.safe_load((evidence / "robot_geometry_footprint_v2.json").read_text())
    footprint = planner.Footprint(profile["physical_footprint"]["vertices_xy_m"])
    controller_config, controller_yaml = controller.settings(
        evidence, profile,
        ld19_expected_update_s=LD19_EXPECTED_UPDATE_S if supervised else None,
        progress_angle_rad=NAVIGATION_PROGRESS_ANGLE_RAD if supervised else None)
    maneuver_profile = explore and os.environ.get("SIE_MANEUVER_EXECUTION") == "1"
    spin_profile = maneuver_profile and os.environ.get("SIE_ROTATION_PRIMITIVES") == "1"
    if maneuver_profile:
        from .step80_lattice import configure

        primitives = (Path(get_package_prefix("nav2_smac_planner")) / "share/nav2_smac_planner"
                      / "sample_primitives/5cm_resolution/0.5m_turning_radius/diff/output.json")
        _, controller_config, primitive_info = configure(
            {"planner_server": {"ros__parameters": {}}}, controller_config, primitives,
            controller_config[costmap.OWNER]["ros__parameters"]["resolution"], geometry_from_checkout(source))
        record_snapshot("maneuver_profile.json", primitive_info)
        controller_yaml.write_text(yaml.safe_dump(controller_config))
    for package, name in (("nav2_planner", "planner_server"), ("nav2_controller", "controller_server")):
        executable(package, name)
    require(all(port.is_char_device() for port in (PORT, LD19_PORT)) and PORT.resolve() != LD19_PORT.resolve(),
            "SENSOR_DEVICE_IDENTITY_INVALID")
    for port in (PORT, LD19_PORT):
        require(not uart.owners(port.resolve(strict=True)), f"DEVICE_ALREADY_OWNED:{port}")
    record_snapshot("graph_preflight.json", planner.graph(check))
    if not supervised:
        reserved = {NODE, slam.LD19, slam.MAPPER, slam.TF_AUDIT, slam.static_owner(check.mount),
                    planner.PLANNER, planner.COSTMAP_NODE, controller.OWNER, costmap.OWNER}
        names = planner.graph(check)["nodes"]
        require(not (reserved - {NODE}).intersection(names) and names.count(NODE) <= 1,
                "INTEGRATION_NODE_ALREADY_RUNNING")
    for topic in (slam.SCAN, "/odom", "/map", planner.COSTMAP, costmap.TOPIC, CMD):
        require(not check.endpoints(topic), f"INTEGRATION_TOPIC_ALREADY_OWNED:{topic}")

    def journal(name, suffix="jsonl"):
        writer = EvidenceJournal(evidence / f"{name}.{suffix}")

        def finish():
            report["evidence_status"][name] = writer.finish()

        stack.callback(finish)
        return writer.offer

    if supervised:
        attempts = journal("uart_attempts")
        write_event = journal("unified_uart")
        write_goal = journal("navigation_goals")
        check.collision_journal = journal("nav2_collision_context")
        check.create_subscription(RosPath, "/lookahead_collision_arc", check.observe_collision_arc, 1)
        check.observation_journals = {
            "first_occupancy_grid": journal("first_occupancy_grid", "json"),
            "tf_endpoint_transitions": journal("tf_endpoint_transitions"),
        }
    else:
        attempts = stack.enter_context((evidence / "uart_attempts.jsonl").open("x"))
        events = stack.enter_context((evidence / "unified_uart.jsonl").open("x"))
        write_event = lambda row: record(events, row)

    mapper_parameters = yaml.safe_load(mapper_yaml.read_text())["slam_toolbox"]["ros__parameters"]
    if explore:
        from .exploration_mission import ExplorationMission
        from .step80_experience import encoder_pose_margin
        from .step84_space import CoherentSpatialState
        from .step84_strategy import StrategyProcess, choose_frontier, compute_strategy

        footprint_strategy = maneuver_profile or os.environ.get("SIE_SPATIAL_EXPERIENCE") == "1"
        strategy_process = StrategyProcess(compute_strategy if footprint_strategy else choose_frontier)
        stack.callback(strategy_process.close)
        report["exploration_profile"] = "SE2_MANEUVER" if maneuver_profile else (
            "SPATIAL_EXPERIENCE" if footprint_strategy else "NATIVE_FRONTIER")
        check.coherent_spatial = CoherentSpatialState(round(controller.INPUT_MAX_AGE_S * 1e9))
        check.spatial_status_journal = write_goal
        rpp = controller_config[controller.OWNER]["ros__parameters"]["FollowPath"]
        local_parameters = controller_config[costmap.OWNER]["ros__parameters"]
        independent_ld19 = (local_parameters.get("track_unknown_space") is True
                            and local_parameters.get("obstacle_layer.footprint_clearing_enabled") is False
                            and local_parameters.get("obstacle_layer.observation_sources") == "ld19"
                            and local_parameters.get("obstacle_layer.ld19.topic") == slam.SCAN
                            and local_parameters.get("obstacle_layer.ld19.marking") is True
                            and local_parameters.get("obstacle_layer.ld19.clearing") is True
                            and local_parameters.get("obstacle_layer.ld19.inf_is_valid") is False)
        check.exploration = ExplorationMission(
            check, report, travel_reference=mapper_parameters["minimum_travel_distance"],
            lookahead=rpp["lookahead_dist"], approach_distance=rpp["approach_velocity_scaling_dist"],
            journal=write_goal,
            footprint=footprint,
            native_frontiers=not footprint_strategy,
            strategy_process=strategy_process,
            capability="lattice" if maneuver_profile else "navfn",
            pose_margin=(encoder_pose_margin(geometry_from_checkout(source), footprint)
                         if independent_ld19 else None),
            verified_strategies=({"FORWARD", "REVERSE", "ARC_LEFT", "FRONTIER_DEPARTURE", "RETURN"}
                                 if maneuver_profile else None))

    live_tf = None
    if supervised:
        check.operational_tf = TfAuthority(check.tf_authorities)
        live_status = {"source": "RCLPY_WHEN_AVAILABLE", "native_received": 0}
        report["operational_tf_identity"] = live_status
        if native_live is not None:
            try:
                live_tf = NativeTfStream(native_live)
            except OSError as exc:
                live_status["native_error"] = str(exc)
            else:
                live_status["source"] = "NATIVE_PIPE_AND_RCLPY_WHEN_AVAILABLE"
                stack.callback(live_tf.close)

    if native is None:
        report["evidence_status"]["native_tf"] = "UNAVAILABLE"
    if native is not None:
        try:
            processes.start("tf_audit", [str(native), str(evidence / "tf_receipts.txt")],
                            optional=supervised)
        except OSError as exc:
            if not supervised:
                raise
            report["evidence_status"]["native_tf_start_error"] = str(exc)
    if not supervised:
        require(slam.spin(check, processes, 5, lambda: all(
            any(slam.full_name(ep) == slam.TF_AUDIT for ep in check.get_subscriptions_info_by_topic(topic))
            for topic in check.tf_authorities)), "NATIVE_TF_RECEIPT_SUBSCRIBER_UNAVAILABLE")
    processes.start("ld19", ld19)
    if supervised:
        slam.wait_for_ld19(check, processes, allow_rediscovery=True,
                           report_sink=journal("ld19_readiness", "json"))
    else:
        slam.wait_for_ld19(check, processes)
    processes.start("static", slam.mount_command(check.mount))

    stack.enter_context(uart.lease(STATE_DIR / "odom_base_link_authority.lock"))
    trace = None
    if supervised:
        costmap_frame = controller_config[costmap.OWNER]["ros__parameters"]["global_frame"]
        trace = CommandTrace(evidence / "navigation_command_trace.jsonl", goal_checker_frame=costmap_frame)
        check.motion_trace = trace

    trace_library = os.environ.get("SIE_NAV2_TRACE_LIBRARY") if trace and trace.socket else None

    def close_trace():
        check.motion_trace = None
        trace.close()
        report["command_trace"] = {"dropped": trace.drops, "error": trace.error,
                                   "publisher_socket_error": trace.publisher_error,
                                   "publisher_sequence": trace.publisher_sequence,
                                   "publisher_sequence_gaps": trace.publisher_drops,
                                   "goal_check_sequence": trace.goal_check_sequence,
                                   "goal_check_sequence_gaps": trace.goal_check_drops,
                                   "publisher_evidence": "RCL_PUBLISH" if trace.publisher_sequence
                                   else "DDS_METADATA_FOR_RECEIVED_SAMPLES"}

    if trace:
        stack.callback(close_trace)

    fd = stack.enter_context(uart.open_uart(PORT, STATE_DIR))
    session = (Session(fd, None, record_attempt=attempts)
               if supervised else MotorOffSession(fd, attempts))
    if not supervised:
        report["uart_operations"] = session.operations
    report["uart_owners_active"] = sorted(uart.owners(PORT.resolve(strict=True)))
    require(report["uart_owners_active"] == [os.getpid()], "UNIFIED_UART_OWNERSHIP_UNVERIFIED")
    report["wheel_odometry_config_sha256"] = sha256(wheel_path)
    report["encoder_valid_estimates"] = 0
    report["odometry_continuity_epoch"] = 0

    def emit(event, **details):
        fields = {key: asdict(value) if is_dataclass(value) else value for key, value in details.items()}
        if trace and event.startswith("nav2_"):
            trace.emit(event, **fields)
        else:
            write_event({"event": event, **fields})
        if event == "sample":
            if check.coherent_spatial is not None:
                check.coherent_spatial.feedback(details["attempt"], details["update"])
            if not supervised:
                require(details["sample"].controller_state in {"READY", "BRAKING", "COASTING"},
                        "ENCODER_CONTINUOUS_STATE_NOT_DISARMED")
            report["encoder_valid_estimates"] += details["update"].estimate is not None
            if details["update"].reason not in {"VALID", "BASELINE", "RECOVERY_BASELINE"}:
                check.last_encoder_stamp = None
                report["odometry_continuity_epoch"] += 1
                report["last_encoder_refusal"] = {
                    "reason": details["update"].reason,
                    "sample_sequence": details["sample"].sample_sequence,
                    **{key: details[key] for key in ("sample_interval_us", "max_sample_interval_us",
                                                     "uart_elapsed_ns", "poll_lateness_ns")},
                }
            if details["update"].estimate is not None:
                check.last_encoder_stamp = details["attempt"].ros_receipt_ns
                estimate = details["update"].estimate
                if supervised and owner.armed and (estimate.linear_x or estimate.angular_z):
                    report["moving_encoder_estimates"] += 1
        if event == "nav2_velocity_not_offered":
            velocity = details["source"]
            check.last_disarmed_velocity = velocity
            check.velocity["zero" if (velocity.linear_x, velocity.angular_z) == (0, 0) else "nonzero"] += 1
            if not supervised and check.velocity["nonzero"]:
                check.refuse("UNEXPECTED_NONZERO_NAV2_OUTPUT")
        if event == "target_delivered":
            report["delivered_velocity_commands"] += 1
            if any(details["targets"]):
                report["nonzero_velocity_commands"] += 1
        if event == "nav2_integration_refused":
            check.refuse(details["reason"])

    binding = Nav2UnifiedUart(
        check, session, WheelGeometry(**{f.name: params[f.name] for f in fields(WheelGeometry)}),
        covariance=Covariance(**{f.name: params[f.name] for f in fields(Covariance)}),
        timing=ReceiptClock(params["max_host_age_s"], params["max_ros_offset_step_s"]),
        acquisition_hz=params["acquisition_hz"], max_interval_us=round(params["max_sample_interval_s"] * 1e6),
        emit=emit, command_topic=CMD, trace=trace.emit if trace else None)
    # The validated firmware token selects stop-and-settle on insufficient
    # progress. The session, not the token name, supplies recovery authority.
    binding.owner.manual_recovery = explore
    worker = UartWorker(binding.owner, lambda: rclpy.spin_once(check, timeout_sec=.005)) if supervised else None
    if worker:
        stack.callback(worker.close)
    owner = worker or binding.owner
    check.uart_worker = worker
    report["delivered_velocity_commands"] = 0
    report["nonzero_velocity_commands"] = 0
    report["moving_encoder_estimates"] = 0
    check.binding = binding
    report["boot_session_id"] = owner.initialize()
    report["controller_preflight"] = verify_disarmed(owner)
    if explore:
        report["motion_recovery_capability"] = owner.manual_recovery

    def tick():
        if worker:
            if worker.failure:
                raise worker.failure
        else:
            owner.step()
        if supervised:
            poll_operational_tf(check, live_tf, live_status)
        check.update_scan_tf(tf_timeout)

    def pump(seconds, condition):
        return slam.spin(check, processes, seconds, condition, tick=tick)

    require(pump(8, lambda: report["encoder_valid_estimates"] > 0
                 and bool(check.tf_observed_stamps[slam.MOUNT_EDGE])), "ODOMETRY_OR_MOUNT_NOT_READY")
    check.collect = True
    lifecycle = report["lifecycle"]
    activate(check, processes, started, lifecycle, pump, "mapper", slam.MAPPER,
             [executable("slam_toolbox", "async_slam_toolbox_node"), "--ros-args", "-r", "__node:=slam_toolbox",
              "--params-file", str(mapper_yaml), "-p", "use_lifecycle_manager:=false"])
    interval = mapper_parameters["map_update_interval"]
    map_observed = pump(interval + 10, lambda: bool(check.map_summaries))
    if check.slam_scan_publisher is not None:
        topic = slam_scan_geometry.TOPIC
        report["slam_scan_geometry"]["dds_publishers"] = [
            slam.endpoint_record(ep) for ep in check.get_publishers_info_by_topic(topic)]
        report["slam_scan_geometry"]["dds_subscribers"] = [
            slam.endpoint_record(ep) for ep in check.get_subscriptions_info_by_topic(topic)]
    require(map_observed, "LIVE_SLAM_MAP_NOT_OBSERVED")
    planner_config, planner_yaml = planner.effective_config(evidence,
                                               SimpleNamespace(resolution=check.map_summaries[-1]["resolution_m"]),
                                               footprint)
    if maneuver_profile:
        planner_config, _, _ = configure(
            planner_config, controller_config, primitives, check.map_summaries[-1]["resolution_m"],
            geometry_from_checkout(source))
        planner_yaml.write_text(yaml.safe_dump(planner_config))
    activate(check, processes, started, lifecycle, pump, "planner", planner.PLANNER,
             [executable("nav2_planner", "planner_server"), "--ros-args", "--params-file", str(planner_yaml)])
    follow_topic = controller.ACTION
    remap = []
    if supervised:
        from .step77_4_motion import FOLLOW_PATH
        follow_topic = FOLLOW_PATH
        remap = ["-r", f"follow_path:={follow_topic}"]
    controller_command = [executable("nav2_controller", "controller_server"), "--ros-args",
                          "-r", f"cmd_vel:={CMD}", *remap, "--params-file", str(controller_yaml)]
    if trace_library:
        preload = " ".join(filter(None, (trace_library, os.environ.get("LD_PRELOAD"))))
        controller_command[:0] = ["env", f"LD_PRELOAD={preload}", f"SIE_NAV2_TRACE_SOCKET={trace.address}"]
    activate(check, processes, started, lifecycle, pump, "controller", controller.OWNER, controller_command)

    rotation = None
    if spin_profile:
        from . import step81_spin

        spin_yaml = evidence / "effective_spin.yaml"
        spin_yaml.write_text(yaml.safe_dump(step81_spin.parameters(
            controller_config[controller.OWNER]["ros__parameters"],
            controller_config[costmap.OWNER]["ros__parameters"])))
        lifecycle[step81_spin.OWNER] = []
        activate(check, processes, started, lifecycle, pump, "rotation", step81_spin.OWNER,
                 [executable("nav2_behaviors", "behavior_server"), "--ros-args",
                  *step81_spin.REMAPS, "--params-file", str(spin_yaml)])
        rotation = step81_spin.NativeRotation(check, binding, geometry_from_checkout(source))

    def ready():
        actions = dict(get_action_names_and_types(check))
        local = check.grids.get(costmap.TOPIC)
        if not local or not controller.input_is_fresh(
                check.grid_receipt_s[costmap.TOPIC], local["stamp_ns"], time.monotonic(), binding.ros_now(),
                controller.COSTMAP_MAX_AGE_S):
            return False
        if not first_ld19_costmap_observation(local):
            return False
        if supervised:
            return (actions.get(follow_topic) == ["nav2_msgs/action/FollowPath"]
                    and actions.get("/compute_path_to_pose") == ["nav2_msgs/action/ComputePathToPose"])
        routes = verify_graph(check)
        if (routes is None or planner.COSTMAP not in check.grids
                or actions.get(follow_topic) != ["nav2_msgs/action/FollowPath"]
                or actions.get("/compute_path_to_pose") != ["nav2_msgs/action/ComputePathToPose"]
                or not any(row["map_tf"] and row["input_tf"] == "AVAILABLE" for row in check.scans.values())):
            return False
        report["verified_routes"] = routes
        report["actions"] = actions
        return True

    if not pump(12, ready):
        require(first_ld19_costmap_observation(check.grids.get(costmap.TOPIC)),
                "LD19_FIRST_OBSERVATION_NOT_APPLIED_TO_LOCAL_COSTMAP")
        raise ValueError("INTEGRATED_NAVIGATION_GRAPH_NOT_READY")
    local = check.grids[costmap.TOPIC]
    try:
        costmap.validate_grid(local, controller_config[costmap.OWNER]["ros__parameters"])
    except (ValueError, KeyError) as exc:
        if not supervised:
            raise
        report["evidence_status"]["local_costmap_readback"] = str(exc)
    report["first_ld19_observation_evidence"] = {"costmap_stamp_ns": local["stamp_ns"],
                                                 "source": "LD19_ONLY_LOCAL_COSTMAP_KNOWN_CELL"}
    record_snapshot("local_costmap.json", local)
    if planner.COSTMAP in check.grids:
        record_snapshot("global_costmap.json", check.grids[planner.COSTMAP])
    record_snapshot("graph_active.json", planner.graph(check))
    if supervised:
        from .step77_4_motion import exercise
        if explore:
            mission = check.exploration
            goal_check = controller_config[controller.OWNER]["ros__parameters"]["goal_checker"]
            exercise(check, owner, pump, report, read_command=mission.read,
                     poll_command=mission.poll, journal=write_goal, on_outcome=mission.observe_outcome,
                     orient_path=mission.orient_path, recovery_epoch=mission.recovery_epoch,
                     recovery_path_is_new=mission.recovery_path_is_new,
                     approach_is_new=None if mission.native_frontiers else mission.approach_is_new,
                     native_departure=mission.native_departure if mission.native_frontiers else None,
                     maneuver_config=((goal_check["xy_goal_tolerance"], goal_check["yaw_goal_tolerance"])
                                      if maneuver_profile else None),
                     maneuver_departure=mission.maneuver_departure if maneuver_profile else None, rotation=rotation)
            if report.get("motion_outcome") == "OPERATOR_CANCELLED":
                mission.status("OPERATOR_CANCELLED")
        else:
            exercise(check, owner, pump, report, journal=write_goal)
    check.collect = False
    # Resolve the trailing scans at their original timestamps while writers run.
    if not supervised:
        require(pump(max(2, tf_timeout) + 1, lambda: all(
            row["input_tf"] is not None and (row["map_tf"] or row.get("map_tf_expired"))
            for row in check.scans.values())), "SCAN_TF_TAIL_UNRESOLVED")
    report["controller_before_shutdown"] = verify_disarmed(owner)
    for topic in check.tf_authorities:
        check.remember_tf_endpoints(topic)


def extract_after_stop(evidence, report):
    from .step76.read_traction_trace import extract_trace

    devices = report.get("device_owners_after_shutdown", {})
    boot = report.get("boot_session_id")
    if report.get("cleanup_stop_observed") is not True:
        return {"result": "SKIPPED", "reason": "STOP_UNVERIFIED"}
    if str(PORT) not in devices or devices[str(PORT)]:
        return {"result": "SKIPPED", "reason": "UART_RELEASE_UNVERIFIED"}
    if not boot:
        return {"result": "SKIPPED", "reason": "BOOT_UNVERIFIED"}
    try:
        summary = extract_trace(evidence, PORT, expected_boot=boot)
        owners = sorted(uart.owners(PORT.resolve(strict=True)))
        result = "PASS"
        if owners:
            result = "FAIL"
        elif not summary["records"] or summary["overwritten"]:
            result = "INCOMPLETE"
        return {"result": result, **summary, "uart_owners_after_read": owners}
    except Exception as exc:
        return {"result": "FAIL", "reason": f"{type(exc).__name__}:{exc}"}


def run(evidence, native, *, traction_power_disconnected, supervised=False, traction_trace=False, native_live=None, explore=False):
    require(traction_power_disconnected != supervised, "TRACTION_POWER_DISCONNECT_NOT_CONFIRMED")
    report = {"result": "BLOCKED", "evidence": str(evidence), "navigation_admitted": False,
              "powered_motion_authorized": False, "supervised_physical_trial": supervised,
              "traction_power_disconnected_operator_attestation": traction_power_disconnected,
              "evidence_status": {}, "physical_ld19_acquisition_time": "UNKNOWN", "submitted_goals": 0, "lifecycle": {},
              "ld19_header_provenance": "DRIVER_CONVERSION_HOST_ROS_TIME",
              "tf_attribution": "RCLCPP_MESSAGE_INFO", "refusal_reasons": []}
    refusal = report["refusal_reasons"]
    check = None
    processes = slam.Processes(evidence)
    started = []
    try:
        derived_scan = explore or traction_power_disconnected
        mapper_yaml, timeout, mount, report["slam_toolbox"] = slam.config(
            slam.ROOT, evidence, mount_v2=True,
            scan_topic=slam_scan_geometry.TOPIC if derived_scan else slam.SCAN,
            scan_queue_size=slam_scan_geometry.TF_QUEUE_SIZE if derived_scan else None)
        report["self_body_filter"] = "NOT_APPLICABLE_TO_LD19_MOUNT_V2_RAW_SCAN"
        report["tf_audit_executable_sha256"] = sha256(native) if native else None
        report["mapper_tf_timeout_s"] = timeout
        report["ros_environment"] = {key: value for key, value in os.environ.items()
                                     if key.startswith(("ROS_", "RMW_", "CYCLONEDDS_", "FASTDDS_", "FASTRTPS_"))}
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        check = Observer(mount, evidence)
        if derived_scan:
            check.slam_scan_publisher = check.create_publisher(
                slam.LaserScan, slam_scan_geometry.TOPIC, qos_profile_sensor_data)
            report["slam_scan_geometry"] = {
                "input_topic": slam.SCAN, "mapper_topic": slam_scan_geometry.TOPIC,
                "beam_count": slam_scan_geometry.BEAM_COUNT, "counts": check.slam_scan_counts,
            }
        report["effective_ros_domain_id"] = check.context.get_domain_id()
        report["effective_rmw"] = slam.get_rmw_implementation_identifier()
        report["lifecycle"] = {name: [] for name in (slam.MAPPER, planner.PLANNER, controller.OWNER)}
        with ExitStack() as stack:
            try:
                setup_and_run(check, processes, stack, started, report, mapper_yaml, timeout, native, ld19_command(),
                              supervised=supervised, native_live=native_live, explore=explore)
            finally:
                check.collect = False
                for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                    signal.signal(sig, signal.SIG_IGN)
                binding = getattr(check, "binding", None)
                worker = getattr(check, "uart_worker", None)
                if binding is not None:
                    owner = worker or binding.owner
                    try:
                        if (report.get("emergency_stop_acknowledged")
                                or report.get("priority_stop_verified") and not owner.fatal
                                and not owner.armed and not owner.transition):
                            report["cleanup_stop_observed"] = True
                        elif owner.claim_attempted:
                            owner.request_stop("OPERATOR_STOP")
                            stopped = owner.cleanup()
                            # CSTATUS after priority STOP preserves the firmware
                            # latch reason. Keep it separate from a settled pose.
                            state = owner.last_status
                            if state is not None and state["mode"] == "FAULT":
                                report["terminal_controller_fault"] = state
                            require(stopped, "CONTINUOUS_CLEANUP_STOP_UNVERIFIED")
                            report["cleanup_stop_observed"] = True
                        else:
                            report["cleanup_stop_observed"] = "NOT_REQUIRED_WITHOUT_CONTINUOUS_CLAIM"
                    except ERRORS as exc:
                        refusal.append(str(exc))
                    if worker:
                        worker.close()
                for name in reversed(started):
                    try:
                        costmap.finalize_costmap(check, report["lifecycle"][name], owner=name)
                    except ERRORS as exc:
                        refusal.append(f"LIFECYCLE_SHUTDOWN:{name}:{exc}")
                if binding is not None:
                    check.destroy_publisher(binding.odom)
                    check.destroy_publisher(binding.tf.pub_tf)
    except (Exception, KeyboardInterrupt) as exc:
        refusal.append(f"{type(exc).__name__}:{exc}")
    finally:
        try:
            if check is not None and check.slam_scan_publisher is not None:
                check.destroy_publisher(check.slam_scan_publisher)
                check.slam_scan_publisher = None
            report["shutdown"] = processes.stop(keep={"tf_audit"})
            if any(row["signals"] != ["SIGINT"] or row["exit_code"] != 0
                   for row in report["shutdown"].values()):
                refusal.append("CHILD_SHUTDOWN_NOT_CLEAN")
            evidence_refusals = [] if supervised else refusal
            operational_failure = check.failure if check is not None else None
            if check is not None and processes.children:
                check.tf_receipt_phase = "AFTER_PRODUCER_STOP"
                try:
                    require(slam.drain_tf_observer(check), "TF_OBSERVER_DRAIN_UNVERIFIED")
                    shutdown, complete = processes.finish_native_audit(evidence / "tf_receipts.txt.drain")
                    report["shutdown"].update(shutdown)
                    require(complete, "NATIVE_TF_DRAIN_UNVERIFIED")
                    check.reconcile_native_tf(require_drain=True)
                except ERRORS as exc:
                    evidence_refusals.append(str(exc))
            if check is not None:
                report["twist_stamped_receipts"] = check.velocity
                if operational_failure and operational_failure not in refusal:
                    refusal.append(operational_failure)
                if check.failure and check.failure != operational_failure:
                    evidence_refusals.append(check.failure)
                report.update(slam.summarize(check, evidence, evidence_refusals))
                end = time.monotonic() + 2
                snapshot = planner.graph(check)
                while not graph_released(check, snapshot) and time.monotonic() < end:
                    rclpy.spin_once(check, timeout_sec=.05)
                    snapshot = planner.graph(check)
                slam.json_file(evidence / "graph_shutdown.json", snapshot)
                if not graph_released(check, snapshot):
                    evidence_refusals.append("INTEGRATION_GRAPH_NOT_RELEASED")
            report["evidence_status"]["diagnostic_refusals"] = evidence_refusals if supervised else []
        except ERRORS as exc:
            if supervised:
                report["evidence_status"]["shutdown_error"] = str(exc)
            else:
                refusal.append(f"SHUTDOWN_EVIDENCE:{exc}")
        finally:
            report.setdefault("shutdown", {}).update(processes.stop())
            if check is not None:
                check.destroy_node()
            rclpy.try_shutdown()
            try:
                report["device_owners_after_shutdown"] = {
                    str(port): sorted(uart.owners(port.resolve(strict=True))) for port in (PORT, LD19_PORT)}
                if any(report["device_owners_after_shutdown"].values()):
                    refusal.append("DEVICE_RELEASE_UNVERIFIED")
            except ERRORS as exc:
                refusal.append(f"DEVICE_RELEASE_UNVERIFIED:{exc}")
    report["result"] = "PASS" if not refusal else "FAIL" if report["shutdown"] else "BLOCKED"
    report["stop_verification"] = {
        "controller_stop_acknowledged": report.get("cleanup_stop_observed"),
        "encoder_settled_controller": report.get("post_stop_controller"),
        "physical_stop_independently_verified": False,
    }
    if supervised:
        with_evidence = report["evidence_status"].get("uart_attempts", {})
        if with_evidence.get("drained") and not with_evidence.get("error"):
            try:
                with (evidence / "uart_attempts.jsonl").open() as journal:
                    report["uart_operations"] = dict(Counter(json.loads(line)["operation"] for line in journal))
            except (OSError, ValueError, KeyError) as exc:
                report["evidence_status"]["uart_summary_error"] = str(exc)
    if refusal:
        encoder = report.get("last_encoder_refusal", {})
        encoder_reason = encoder.get("reason")
        matching_encoder = encoder_reason and any(
            row == f"ValueError:ENCODER_ODOMETRY_{encoder_reason}" for row in refusal)
        print(f"{report['result']} — evidence: {evidence}", flush=True)
        print("Failure: " + json.dumps({
            "subsystem": "encoder_odometry" if matching_encoder else "navigation_integration",
            "refusals": refusal,
            "measurement": encoder if matching_encoder else None,
            "controller_fault": report.get("terminal_controller_fault"),
            "cleanup": {"stop": report.get("cleanup_stop_observed"),
                        "processes": report["shutdown"],
                        "device_owners": report.get("device_owners_after_shutdown")},
        }), flush=True)
    mission = getattr(check, "exploration", None)
    if mission is not None:
        try:
            mission.save_map(evidence)
        except OSError as exc:
            report["mission_map_export_error"] = str(exc)
            print(f"Mission map export failed: {exc}", flush=True)
            if report.get("motion_outcome") == "EXPLORATION_COMPLETE":
                report["motion_outcome"] = "EXPLORATION_COMPLETE_MAP_EXPORT_FAILED"
                report["result"] = "FAIL"
    if traction_trace:
        report["traction_trace"] = extract_after_stop(evidence, report)
    try:
        slam.json_file(evidence / "qualification.json", report)
        files = sorted(path for path in evidence.rglob("*") if path.is_file() and path.name != "SHA256SUMS.txt")
        (evidence / "SHA256SUMS.txt").write_text(
            "".join(f"{sha256(path)}  {path.relative_to(evidence)}\n" for path in files))
    except OSError as exc:
        if not supervised:
            raise
        print(f"EVIDENCE_WRITE_FAILED: {exc}", file=sys.stderr, flush=True)
    if not refusal:
        print(f"{report['result']} — evidence: {evidence}", flush=True)
    return 0 if report["result"] == "PASS" else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("native_tf_audit", type=Path, nargs="?")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--traction-power-disconnected", action="store_true")
    mode.add_argument("--supervised-nav2-motion", action="store_true")
    parser.add_argument("--traction-trace", action="store_true")
    parser.add_argument("--explore-apartment", action="store_true")
    parser.add_argument("--native-live-tf", type=Path)
    args = parser.parse_args()
    if args.explore_apartment and not args.supervised_nav2_motion:
        parser.error("--explore-apartment requires --supervised-nav2-motion")
    if args.traction_trace and not args.supervised_nav2_motion:
        parser.error("--traction-trace requires --supervised-nav2-motion")
    if args.native_tf_audit is None and not args.supervised_nav2_motion:
        parser.error("motor-off qualification requires the native TF observer")

    def terminate(signum, _):
        raise KeyboardInterrupt(signal.Signals(signum).name)

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, terminate)
    return run(args.evidence.resolve(strict=True), args.native_tf_audit.resolve(strict=True) if args.native_tf_audit else None,
               traction_power_disconnected=args.traction_power_disconnected, supervised=args.supervised_nav2_motion,
               traction_trace=args.traction_trace, native_live=args.native_live_tf, explore=args.explore_apartment)


if __name__ == "__main__":
    sys.exit(main())
