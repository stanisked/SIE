"""Standalone motor-off LD19 obstacle marking and finite-ray clearing experiment."""
from collections import Counter
import json
import math
from pathlib import Path
import select
import sys
import time

from lifecycle_msgs.msg import State, Transition
from nav2_msgs.msg import Costmap
from rclpy.qos import DurabilityPolicy, QoSCompatibility, QoSProfile, qos_check_compatible
from rclpy.time import Time
import yaml

if "." in __package__:
    from .. import step75_5a_slam as slam
    from ..step75_6b import diagnostic as nav2
    from ..step75_6b.recorded_grid import Footprint, planar_yaw
    from ..step75_6b.review_plot import render_costmap_stages
else:
    import step75_5a_slam as slam
    from step75_6b import diagnostic as nav2
    from step75_6b.recorded_grid import Footprint, planar_yaw
    from step75_6b.review_plot import render_costmap_stages


OWNER = "/local_costmap/local_costmap"
TOPIC = slam.LOCAL_COSTMAP_TOPIC
SETTLE_TIMEOUT_S = 12.0
FREE, LETHAL = 0, 254


def config(evidence, polygon, *, ld19_expected_update_s=None):
    settings = yaml.safe_load(Path(__file__).with_name("local_costmap.yaml").read_text())
    params = settings[OWNER]["ros__parameters"]
    if ld19_expected_update_s is not None:
        params["obstacle_layer.ld19.expected_update_rate"] = ld19_expected_update_s
    params["footprint"] = json.dumps(Footprint(polygon).polygon)
    path = evidence / "effective_local_costmap.yaml"
    path.write_text(yaml.safe_dump(settings))
    return params, path


def validate_grid(row, params):
    width, height = (round(params[key] / params["resolution"]) for key in ("width", "height"))
    if (row["frame"] != "odom" or row["stamp_ns"] <= 0 or (row["width"], row["height"]) != (width, height)
            or len(row["data"]) != width * height or not all(map(math.isfinite, row["origin_m"]))
            or abs(row["origin_m"][2]) > 1e-7 or abs(planar_yaw(row["orientation_xyzw"])) > 1e-7
            or not math.isclose(row["resolution_m"], params["resolution"], abs_tol=1e-8)):
        raise ValueError("INVALID_LOCAL_COSTMAP")


def changed_cells(before, after, original, updated, *, candidates=None):
    # Compare the same odom coordinates. A shifted window would invalidate this stationary trial.
    keys = ("frame", "width", "height", "origin_m", "orientation_xyzw", "resolution_m")
    if any(before[key] != after[key] for key in keys):
        raise ValueError("STATIONARY_COSTMAP_GEOMETRY_CHANGED")
    indices = range(len(before["data"])) if candidates is None else candidates
    return [i for i in indices if before["data"][i] == original and after["data"][i] == updated]


def check_local_graph(check, expected):
    check.check_graph(expected)
    snapshot = nav2.graph(check)
    allowed = {slam.CHECK, slam.TF_AUDIT, slam.WHEEL, slam.LD19, slam.static_owner(check.mount), OWNER}
    nodes = snapshot["nodes"]
    if not allowed <= set(nodes) or len(nodes) != len(set(nodes)) or len(set(nodes) - allowed) > 1:
        raise RuntimeError("LOCAL_COSTMAP_FOREIGN_DUPLICATE_OR_MISSING_NODE")
    for helper in set(nodes) - allowed:
        nav2.verify_tf_listener_helper(snapshot, helper)
    for topic, endpoints in snapshot["publishers"].items():
        if endpoints and (any(ep["owner"] not in nodes for ep in endpoints)
                          or topic in {"/map_updates", slam.FILTERED_SCAN}
                          or any(part.startswith("cmd_vel") for part in topic.split("/"))
                          or any(ep["type"] in {"geometry_msgs/msg/Twist", "geometry_msgs/msg/TwistStamped"}
                                 for ep in endpoints)):
            raise RuntimeError(f"FORBIDDEN_LOCAL_COSTMAP_PUBLISHER:{topic}")
    scan_subs = [ep for ep in check.get_subscriptions_info_by_topic(slam.SCAN) if slam.full_name(ep) == OWNER]
    scan_pub = check.endpoints(slam.SCAN)[0]
    if (len(scan_subs) != 1 or scan_subs[0].topic_type != scan_pub.topic_type
            or qos_check_compatible(scan_pub.qos_profile, scan_subs[0].qos_profile)[0] != QoSCompatibility.OK):
        raise RuntimeError("LOCAL_COSTMAP_SCAN_SUBSCRIPTION_UNVERIFIED")
    (endpoint,) = snapshot["publishers"].get(TOPIC, [])
    if not endpoint["gid"] or not any(bytes.fromhex(endpoint["gid"])):
        raise RuntimeError("LOCAL_COSTMAP_PUBLISHER_GID_UNVERIFIED")
    return snapshot, endpoint["gid"]


def costmap_command(path, executable):
    executable = Path(executable).resolve(strict=True)
    return [str(executable), "--ros-args", "-r", "costmap:__node:=local_costmap", "-r",
            "local_costmap:__ns:=/local_costmap", "--params-file", str(path)]


def costmap_shutdown_clean(result):
    return result == {"signals": ["SIGINT"], "exit_code": 0}


def finalize_costmap(node, journal, *, owner=OWNER):
    state = nav2.lifecycle_state(node, owner=owner)
    if state == State.PRIMARY_STATE_ACTIVE:
        nav2.transition(node, Transition.TRANSITION_DEACTIVATE, State.PRIMARY_STATE_INACTIVE, journal, owner=owner)
        state = State.PRIMARY_STATE_INACTIVE
    if state == State.PRIMARY_STATE_INACTIVE:
        nav2.transition(node, Transition.TRANSITION_CLEANUP, State.PRIMARY_STATE_UNCONFIGURED, journal, owner=owner)
        state = State.PRIMARY_STATE_UNCONFIGURED
    if state == State.PRIMARY_STATE_UNCONFIGURED:
        nav2.transition(node, Transition.TRANSITION_UNCONFIGURED_SHUTDOWN, State.PRIMARY_STATE_FINALIZED,
                        journal, owner=owner)
    elif state != State.PRIMARY_STATE_FINALIZED:
        raise RuntimeError(f"LOCAL_COSTMAP_LIFECYCLE_SHUTDOWN_UNVERIFIED:{state}")


def run(check, processes, expected, timeout):
    profile = json.loads((check.evidence / "robot_geometry_footprint_v2.json").read_text())
    params, path = config(check.evidence, profile["physical_footprint"]["vertices_xy_m"])
    lifecycle, stages, reviews = [], {}, {}
    latest = None
    phase = "startup"
    gid = None
    robot = None

    def receive(message):
        nonlocal latest
        row = nav2.raw_costmap(message)
        validate_grid(row, params)
        if latest is not None and row["stamp_ns"] <= latest["stamp_ns"]:
            if row["stamp_ns"] != latest["stamp_ns"] or row["data"] != latest["data"]:
                raise ValueError("LOCAL_COSTMAP_STAMP_REGRESSED_OR_CONFLICTED")
            return
        row.update(phase=phase, receipt_ros_ns=check.get_clock().now().nanoseconds,
                   receipt_monotonic_ns=time.monotonic_ns())
        latest = row
        with (check.evidence / "local_costmaps.jsonl").open("a") as log:
            log.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")

    subscription = check.create_subscription(Costmap, TOPIC, receive,
                                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    processes.start("costmap", costmap_command(path, slam.ROOT / "build-costmap/sie_local_costmap"))

    def tick():
        check.update_scan_tf(timeout)

    def pump(condition, timeout_s, reason):
        deadline = None if timeout_s is None else time.monotonic() + timeout_s
        while deadline is None or time.monotonic() < deadline:
            snapshot, current_gid = check_local_graph(check, expected)
            if gid is not None and current_gid != gid:
                raise RuntimeError("LOCAL_COSTMAP_PUBLISHER_CHANGED")
            remaining = .5 if deadline is None else max(0, min(.5, deadline - time.monotonic()))
            if slam.spin(check, processes, remaining, condition, tick=tick):
                return
        raise RuntimeError(reason)

    def command(label, instruction):
        print(instruction, flush=True)

        def ready():
            if not select.select([sys.stdin], [], [], 0)[0]:
                return False
            if sys.stdin.readline().strip() != label:
                raise RuntimeError("LOCAL_COSTMAP_OPERATOR_ABORTED_OR_UNEXPECTED_INPUT")
            return True

        pump(ready, None, None)

    def observe(label, condition):
        nonlocal phase
        phase = label
        cutoff = check.get_clock().now().nanoseconds
        reviews[label] = {"phase_begin_ros_ns": cutoff}

        def ready():
            if latest is None or latest["stamp_ns"] <= cutoff or not condition(latest):
                return False
            match = next((row["header_stamp_ns"] for row in reversed(check.scans.values())
                          if cutoff <= row["header_stamp_ns"] <= latest["stamp_ns"]
                          and row["input_tf"] == "AVAILABLE"), None)
            if match is None:
                return False
            reviews[label].update(scan_time_tf_stamp_ns=match, costmap_stamp_ns=latest["stamp_ns"])
            return True

        try:
            pump(ready, SETTLE_TIMEOUT_S, f"LOCAL_COSTMAP_OBSERVATION_UNCONFIRMED:{label}")
        finally:
            if latest is not None and latest["stamp_ns"] > cutoff:
                stages[label] = latest
                nav2.json_file(check.evidence / f"{label}_local_costmap.json", latest)

    outcome = {}
    try:
        nav2.transition(check, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE, lifecycle, owner=OWNER)
        nav2.transition(check, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE, lifecycle, owner=OWNER)
        expected[TOPIC] = [OWNER]
        costmap_topics = (TOPIC, "/local_costmap/costmap", "/local_costmap/published_footprint")

        def ready():
            return (latest is not None and all(check.names(topic) == [OWNER] for topic in costmap_topics)
                    and any(slam.full_name(ep) == OWNER for ep in check.get_subscriptions_info_by_topic(slam.SCAN)))

        if not slam.spin(check, processes, 8, ready):
            nav2.json_file(check.evidence / "graph_costmap_startup_timeout.json", nav2.graph(check))
            raise RuntimeError("LOCAL_COSTMAP_STARTUP_TIMEOUT")
        snapshot, gid = check_local_graph(check, expected)
        nav2.json_file(check.evidence / "graph_active.json", snapshot)
        nav2.json_file(check.evidence / "local_costmap_parameter_readback.json", nav2.verify_node_parameters(check, OWNER, params))
        check.collect = True
        body = check.tf_buffer.lookup_transform("odom", "base_link", Time()).transform
        robot = (body.translation.x, body.translation.y,
                 planar_yaw([body.rotation.x, body.rotation.y, body.rotation.z, body.rotation.w]))
        observe("baseline", lambda row: FREE in row["data"])
        command("PLACED", "Place the obstacle in front of the stationary cart, step aside, and type PLACED.")
        observe("placed", lambda row: bool(changed_cells(stages["baseline"], row, FREE, LETHAL)))
        marked = changed_cells(stages["baseline"], stages["placed"], FREE, LETHAL)
        outcome["marked_cells"] = marked
        command("REMOVED", "Remove the obstacle, leave the background visible, step aside, and type REMOVED.")
        observe("removed", lambda row: bool(changed_cells(stages["placed"], row, LETHAL, FREE, candidates=marked)))
        cleared = changed_cells(stages["placed"], stages["removed"], LETHAL, FREE, candidates=marked)
        outcome.update(cleared_cells=cleared, still_lethal_cells=[i for i in marked if stages["removed"]["data"][i] == LETHAL])
        # Finish outstanding scan-time TF observations while the producers remain available.
        slam.spin(check, processes, timeout, tick=tick)
    finally:
        check.collect = False
        check.destroy_subscription(subscription)
        try:
            finalize_costmap(check, lifecycle)
        finally:
            if stages:
                render_costmap_stages(check.evidence / "local_costmap_obstacle.svg", stages, robot,
                                      outcome.get("marked_cells", []), outcome.get("cleared_cells", []))
            nav2.json_file(check.evidence / "local_costmap_experiment.json", {
                **outcome, "costmap_publisher_gid": gid, "observations": reviews, "lifecycle": lifecycle,
                "cells_by_phase": {label: dict(Counter(row["data"])) for label, row in stages.items()},
            })
