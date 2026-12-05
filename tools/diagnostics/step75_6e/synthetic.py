"""FollowPath with a synthetic differential-drive plant and private velocity recorder."""
import argparse
import json
import math
import os
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import FollowPath
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from ..step75_5a_slam import SCAN, Processes
from ..step75_5b_graph_probe import inspect_domain
from ..step75_6b import diagnostic as nav2
from ..step75_6d.shutdown_probe import PROFILE
from . import controller


def planar_rotation(rotation, yaw):
    rotation.z = math.sin(yaw / 2)
    rotation.w = math.cos(yaw / 2)


def motion(command):
    return abs(command["linear_x"]) > 1e-6 or abs(command["angular_z"]) > 1e-6


def stop_observed(rows):
    moving = [i for i, row in enumerate(rows) if motion(row)]
    return bool(moving and moving[-1] < len(rows) - 1)


class Plant:
    def __init__(self, node, recorder, mount):
        self.node = node
        self.recorder = recorder
        self.x, self.y, self.yaw = 0., -.12, 0.
        self.last = time.monotonic()
        self.drop = None
        self.samples = 0
        self.odom = node.create_publisher(Odometry, "/odom", 10)
        self.scan = node.create_publisher(LaserScan, SCAN, qos_profile_sensor_data)
        self.tf = TransformBroadcaster(node)
        self.static = StaticTransformBroadcaster(node)
        self.mount = mount["translation_xyz_m"]
        static = TransformStamped()
        static.header.stamp = node.get_clock().now().to_msg()
        static.header.frame_id, static.child_frame_id = "base_link", "ld19_sensor"
        static.transform.translation.x, static.transform.translation.y, static.transform.translation.z = self.mount
        planar_rotation(static.transform.rotation, mount["rpy_rad"][2])
        self.static.sendTransform(static)
        node.create_timer(.04, self.tick)

    def tick(self):
        now = time.monotonic()
        dt = min(now - self.last, .1)
        self.last = now
        v, w = 0., 0.
        if self.recorder.records:
            row = self.recorder.records[-1]
            if now - row["receipt_monotonic_ns"] / 1e9 < .25:
                v, w = row["linear_x"], row["angular_z"]
        self.x += v * dt * math.cos(self.yaw + w * dt / 2)
        self.y += v * dt * math.sin(self.yaw + w * dt / 2)
        self.yaw += w * dt
        stamp = self.node.get_clock().now()
        tf = TransformStamped()
        tf.header.stamp = stamp.to_msg()
        tf.header.frame_id, tf.child_frame_id = "odom", "base_link"
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        planar_rotation(tf.transform.rotation, self.yaw)
        self.tf.sendTransform(tf)
        if self.drop != "odom":
            odom = Odometry()
            odom.header = tf.header
            odom.child_frame_id = "base_link"
            odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
            odom.pose.pose.orientation = tf.transform.rotation
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
            self.odom.publish(odom)
            self.samples += 1
        self.recorder.write("synthetic_pose.jsonl", dict(stamp_ns=stamp.nanoseconds, x=self.x, y=self.y,
            yaw=self.yaw, fed_odom=self.drop != "odom", fed_scan=self.drop != "scan", linear_x=v, angular_z=w))
        if self.drop == "scan":
            return
        self.scan.publish(room_scan(stamp, (self.x, self.y, self.yaw), self.mount))


def room_scan(stamp, pose, mount):
    """Simulated returns in the open-room fixture."""
    x, y, yaw = pose
    scan = LaserScan()
    scan.header.stamp = stamp.to_msg()
    scan.header.frame_id = "ld19_sensor"
    scan.angle_min, scan.angle_max, scan.angle_increment = 0., math.tau, math.tau / 360
    scan.range_min, scan.range_max, scan.scan_time = .02, 12., .04
    ox = x + mount[0] * math.cos(yaw)
    oy = y + mount[0] * math.sin(yaw)
    for i in range(361):
        angle = i * math.tau / 360 + yaw
        dx, dy = math.cos(angle), math.sin(angle)
        rx = ((4. if dx > 0 else -1.5) - ox) / dx if abs(dx) > 1e-9 else math.inf
        ry = ((1.5 if dy > 0 else -1.5) - oy) / dy if abs(dy) > 1e-9 else math.inf
        scan.ranges.append(min(rx, ry))
    return scan


def goal_for(node, plant, case):
    goal = FollowPath.Goal()
    goal.controller_id = "FollowPath"
    goal.goal_checker_id = "goal_checker"
    if hasattr(goal, "progress_checker_id"):
        goal.progress_checker_id = "progress_checker"
    goal.path.header.frame_id = "odom"
    goal.path.header.stamp = node.get_clock().now().to_msg()
    y = 0. if case == "goal" else plant.y
    for i in range(21):
        point = PoseStamped()
        point.header = goal.path.header
        point.pose.position.x, point.pose.position.y = plant.x + i / 20, y
        planar_rotation(point.pose.orientation, 0.)
        goal.path.poses.append(point)
    return goal


def run_cases(node, recorder, plant, pump):
    client = ActionClient(node, FollowPath, controller.ACTION)
    outcomes = []
    try:
        pump(client.server_is_ready, 5, "FOLLOW_PATH_UNAVAILABLE")
        for case in ("goal", "cancel", "loss_odom", "loss_scan"):
            recorder.phase = case
            start = len(recorder.records)
            start_pose = [plant.x, plant.y, plant.yaw]
            odom_start = plant.samples
            pump(lambda: not recorder.stale(), 4, "CONTROLLER_INPUT_NOT_RECOVERED")
            goal = goal_for(node, plant, case)
            recorder.write("follow_path_goals.jsonl", dict(case=case, frame=goal.path.header.frame_id,
                stamp_ns=node.get_clock().now().nanoseconds,
                poses=[[point.pose.position.x, point.pose.position.y] for point in goal.path.poses]))
            request = client.send_goal_async(goal)
            pump(request.done, 4, "FOLLOW_PATH_NOT_ACCEPTED")
            handle = request.result()
            if not handle.accepted:
                raise RuntimeError(f"FOLLOW_PATH_REJECTED:{case}")
            result = handle.get_result_async()
            pump(lambda: any(r["linear_x"] > 0. for r in recorder.records[start:]), 4, f"NO_FORWARD_TWIST:{case}")
            expected = GoalStatus.STATUS_SUCCEEDED
            stale = []
            if case != "goal":
                expected = GoalStatus.STATUS_CANCELED
                if case.startswith("loss_"):
                    plant.drop = case.removeprefix("loss_")
                    pump(lambda: bool(recorder.stale()), 2, "INPUT_LOSS_NOT_DETECTED")
                    stale = recorder.stale()
                    if plant.drop not in stale:
                        raise RuntimeError(f"UNEXPECTED_INPUT_LOSS:{stale}")
                stop_request_ns = time.monotonic_ns()
                cancellation = handle.cancel_goal_async()
                pump(cancellation.done, 2, "FOLLOW_PATH_CANCEL_NO_RESPONSE")
                if not cancellation.result().goals_canceling:
                    raise RuntimeError("FOLLOW_PATH_CANCEL_REFUSED")
            else:
                stop_request_ns = None
            pump(result.done, 16, f"FOLLOW_PATH_RESULT_TIMEOUT:{case}")
            result_at = time.monotonic_ns()
            response = result.result()
            if response.status != expected or response.result.error_code != 0:
                raise RuntimeError(f"FOLLOW_PATH_RESULT:{case}:{response.status}:{response.result.error_code}")
            pump(lambda: time.monotonic_ns() - result_at > 300_000_000, 1, "TERMINAL_OBSERVATION_TIMEOUT")
            rows = recorder.records[start:]
            if not stop_observed(rows) or any(motion(row) for row in rows
                                                 if row["receipt_monotonic_ns"] > result_at + 100_000_000):
                raise RuntimeError(f"FOLLOW_PATH_TERMINAL_ZERO_UNVERIFIED:{case}")
            zero = rows[-1]["receipt_monotonic_ns"]
            if stop_request_ns is not None:
                after_cancel = [row for row in rows if row["receipt_monotonic_ns"] >= stop_request_ns]
                first_zero = next((i for i, row in enumerate(after_cancel) if not motion(row)), None)
                if first_zero is None or any(motion(row) for row in after_cancel[first_zero:]):
                    raise RuntimeError(f"FOLLOW_PATH_STOP_NOT_MAINTAINED:{case}")
                zero = after_cancel[first_zero]["receipt_monotonic_ns"]
                if zero - stop_request_ns > 1_000_000_000:
                    raise RuntimeError(f"FOLLOW_PATH_STOP_LATENCY:{case}")
            end_pose = [plant.x, plant.y, plant.yaw]
            error_m = math.hypot(plant.x - goal.path.poses[-1].pose.position.x,
                                 plant.y - goal.path.poses[-1].pose.position.y)
            if case == "goal" and (error_m > .08 or abs(plant.yaw) > .15 or plant.samples <= odom_start
                                   or max(abs(row["angular_z"]) for row in rows) <= .03):
                raise RuntimeError(f"CLOSED_LOOP_GOAL_UNVERIFIED:{end_pose}:{error_m}")
            outcomes.append(dict(case=case, status=response.status, error_code=response.result.error_code,
                start_pose=start_pose, end_pose=end_pose, goal_error_m=error_m, commands=len(rows),
                forward_commands=sum(row["linear_x"] > 0. for row in rows),
                steering_commands=sum(abs(row["angular_z"]) > .03 for row in rows), terminal_zero=True,
                stale_inputs=stale, cancel_monotonic_ns=stop_request_ns, terminal_zero_monotonic_ns=zero,
                result_monotonic_ns=result_at))
            nav2.json_file(recorder.evidence / "follow_path_cases.json", outcomes)
            plant.drop = None
    finally:
        client.destroy()
    return outcomes


def run(evidence, profile):
    result = dict(result="FAIL", input="SYNTHETIC", lifecycle=[], refusal_reasons=[],
                  navigation_admitted=False, powered_motion_authorized=False)
    processes = Processes(evidence)
    node = None
    rclpy.init(args=[])
    try:
        preflight = inspect_domain()
        nav2.json_file(evidence / "graph_preflight.json", preflight)
        if preflight["result"] != "EMPTY":
            raise RuntimeError("ROS_DOMAIN_NOT_EMPTY")
        node = rclpy.create_node("sie_controller_fixture")
        recorder = controller.Recorder(node, evidence)
        plant = Plant(node, recorder, profile["ld19_mount"]["candidate_static_tf"])

        def pump(condition, seconds, reason):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                processes.check()
                if recorder.error:
                    raise RuntimeError(recorder.error)
                if condition():
                    return
                rclpy.spin_once(node, timeout_sec=.03)
            raise RuntimeError(reason)

        fixture = node.get_fully_qualified_name()
        controller.start(node, processes, recorder, profile, result["lifecycle"], pump, fixture, fixture)
        result["cases"] = run_cases(node, recorder, plant, pump)
        controller.verify_velocity_graph(recorder)
    except (Exception, KeyboardInterrupt) as exc:
        result["refusal_reasons"].append(f"{type(exc).__name__}:{exc}")
    finally:
        if node is not None and processes.children:
            try:
                controller.finalize(node, result["lifecycle"])
            except (Exception, KeyboardInterrupt) as exc:
                result["refusal_reasons"].append(f"CONTROLLER_LIFECYCLE_SHUTDOWN:{exc}")
        result["shutdown"] = processes.stop()
        if result["shutdown"].get("controller") != {"signals": ["SIGINT"], "exit_code": 0}:
            result["refusal_reasons"].append("CONTROLLER_SHUTDOWN_NOT_CLEAN")
        if node is not None:
            node.destroy_node()
        final = inspect_domain()
        nav2.json_file(evidence / "graph_final.json", final)
        result["final_graph"] = final["result"]
        if final["result"] != "EMPTY":
            result["refusal_reasons"].append("ROS_GRAPH_NOT_EMPTY")
        rclpy.try_shutdown()
    if not result["refusal_reasons"]:
        result["result"] = "PASS"
    nav2.json_file(evidence / "controller_qualification.json", result)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    if os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or not os.environ.get("ROS_DOMAIN_ID"):
        parser.error("Use a dedicated localhost ROS domain")
    root = Path(__file__).resolve().parents[3]
    result = run(args.evidence, json.loads((root / PROFILE).read_text()))
    print(json.dumps(result, sort_keys=True))
    return int(result["result"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
