"""Isolated native Nav2 comparison. Uses simulated odometry and no device transport."""

import argparse
import json
import math
import os
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State, Transition
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

from .step75_5a_slam import Processes
from .step75_5b_graph_probe import inspect_domain
from .step75_6b import diagnostic
from .step75_6e import controller, synthetic
from .step76.fixture import geometry_from_checkout
from .step80_experience import pose_of
from .step80_lattice import configure


def start_server(node, processes, name, package, executable, params, evidence, transitions, remaps=()):
    path = evidence / f"{name}.yaml"
    path.write_text(yaml.safe_dump(params))
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    processes.start(name, [str(binary), "--ros-args", *remaps, "--params-file", str(path)])
    diagnostic.transition(node, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE,
                          transitions, owner=f"/{executable}")
    diagnostic.transition(node, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE,
                          transitions, owner=f"/{executable}")


def costs(processes):
    result = {}
    for name, process in processes.children:
        pid = process.pid
        status = Path(f"/proc/{pid}/status").read_text().splitlines()
        stat = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[-1].split()
        result[name] = dict(rss_kib=int(next(row.split()[1] for row in status if row.startswith("VmRSS:"))),
                            cpu_seconds=(int(stat[11]) + int(stat[12])) / os.sysconf("SC_CLK_TCK"))
    return result


def run(args):
    from .step75_6b.recorded_grid import Footprint, Grid
    from .step75_6d.shutdown_probe import PROFILE

    source = Path(__file__).resolve().parents[2]
    profile = json.loads((source / PROFILE).read_text())
    geometry = geometry_from_checkout(source)
    footprint = Footprint(profile["physical_footprint"]["vertices_xy_m"])
    # The closed-loop plant runs inside the synthetic LD19 room model.
    # A recorded occupancy grid can instead be evaluated planner-only.
    resolution = .05
    if args.recorded:
        grid = Grid(json.loads(args.recorded.read_text()))
    else:
        width, height = 120, 70
        grid = Grid(dict(frame="map", header_stamp_ns=1, resolution_m=resolution,
                         width=width, height=height,
                         origin={"position_m": [-1.75, -1.75, 0.], "orientation_xyzw": [0., 0., 0., 1.]},
                         data=[(-1 if x >= 115 else 100 if x < 5 or y < 5 or y >= 65 else 0)
                               for y in range(height) for x in range(width)]))
    pc, _ = diagnostic.effective_config(args.output, grid, footprint)
    cc, _ = controller.settings(args.output, profile, progress_angle_rad=.50)
    if args.primitives:
        pc, cc, primitive_info = configure(pc, cc, args.primitives, grid.resolution, geometry)
        diagnostic.json_file(args.output / "primitives.json", primitive_info)
    results = []
    transitions = {}
    processes = Processes(args.output)
    rclpy.init(args=[])
    node = None
    try:
        if inspect_domain()["result"] != "EMPTY":
            raise RuntimeError("PROBE_ROS_DOMAIN_NOT_EMPTY")
        node = rclpy.create_node("sie_step80_probe")
        recorder = controller.Recorder(node, args.output)
        plant = synthetic.Plant(node, recorder, profile["ld19_mount"]["candidate_static_tf"])
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "map", "odom"
        tf.header.stamp = node.get_clock().now().to_msg()
        tf.transform.rotation.w = 1.
        plant.static.sendTransform(tf)
        pub = node.create_publisher(OccupancyGrid, "/map", QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        message = diagnostic.occupancy_message(grid)
        message.info.resolution = grid.resolution
        message.header.stamp = node.get_clock().now().to_msg()
        pub.publish(message)

        def pump(seconds, ready):
            end = time.monotonic() + seconds
            while not ready() and time.monotonic() < end:
                processes.check()
                rclpy.spin_once(node, timeout_sec=.02)
            return ready()

        start_server(node, processes, "planner", "nav2_planner", "planner_server", pc, args.output,
                     transitions.setdefault("planner_server", []))
        plan = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
        if not pump(10, plan.server_is_ready):
            raise RuntimeError("PROBE_PLANNER_UNAVAILABLE")
        follow = None
        if not args.recorded:
            start_server(node, processes, "controller", "nav2_controller", "controller_server",
                         cc, args.output, transitions.setdefault("controller_server", []),
                         ("-r", f"cmd_vel:={controller.VELOCITY}"))
            follow = ActionClient(node, FollowPath, controller.ACTION)
            if not pump(10, lambda: follow.server_is_ready() and not recorder.stale()):
                raise RuntimeError("PROBE_CONTROLLER_INPUT_UNAVAILABLE")
        cases = (json.loads(args.cases.read_text()) if args.cases else [
            {"name": name, "start": [0., 0., 0.], "goal": goal}
            for name, goal in (("forward", [.75, 0., 0.]), ("arc", [.65, .35, math.pi / 4]),
                               ("reverse", [-.65, 0., 0.]), ("pivot", [0., 0., math.pi / 2]),
                               ("unknown", [4.1, 0., 0.]))])
        for case in cases:
            start, goal = case["start"], case["goal"]
            plant.x, plant.y, plant.yaw = start
            recorder.records.clear()
            pump(.3, lambda: False)
            paths = []
            begun = time.monotonic()
            row = diagnostic.submit(node, plan, start, goal, case["name"], pump=pump,
                                    on_path=paths.append, live=True)
            row["planner_wall_seconds"] = time.monotonic() - begun
            poses = [pose_of(p.pose) for p in paths[0].poses] if paths else []
            row["swept_collision"] = footprint.sweep(grid, [start, *poses]) if poses else None
            if (follow is not None and poses and row["swept_collision"] is None
                    and (row.get("status"), row.get("error_code")) == (GoalStatus.STATUS_SUCCEEDED, 0)):
                request = FollowPath.Goal()
                request.path = paths[0]
                request.controller_id = "FollowPath"
                request.goal_checker_id = "goal_checker"
                if hasattr(request, "progress_checker_id"):
                    request.progress_checker_id = "progress_checker"
                accepting = follow.send_goal_async(request)
                handle = pending = None
                try:
                    if not pump(5, accepting.done):
                        row["follow"] = "ACCEPT_TIMEOUT"
                    elif accepting.result().accepted:
                        handle = accepting.result()
                        pending = handle.get_result_async()
                        if pump(35, pending.done):  # Fixture wall-clock budget only.
                            response = pending.result()
                            row["follow"] = {"status": response.status, "error_code": response.result.error_code}
                        else:
                            row["follow"] = "FIXTURE_TIMEOUT"
                    else:
                        row["follow"] = "REJECTED"
                finally:
                    terminal, _ = diagnostic.finish_action(node, accepting, handle, pending)
                    if not terminal:
                        raise RuntimeError("PROBE_ACTION_TERMINATION_UNVERIFIED")
                row["simulated_end"] = [plant.x, plant.y, plant.yaw]
                row["simulated_displacement_m"] = math.dist(start[:2], (plant.x, plant.y))
                signs = [[], []]
                for command in recorder.records:
                    v, w = command["linear_x"], command["angular_z"]
                    for index, value in enumerate((v - geometry.track_width_m * w / 2,
                                                    v + geometry.track_width_m * w / 2)):
                        if value:
                            signs[index].append(math.copysign(1, value))
                row["commanded_wheel_reversals"] = [sum(a != b for a, b in zip(wheel, wheel[1:]))
                                                     for wheel in signs]
            row["resources"] = costs(processes)
            results.append(row)
            diagnostic.json_file(args.output / "comparison.json", results)
    finally:
        try:
            if node is not None:
                for name, history in reversed(list(transitions.items())):
                    if history and history[-1].get("state") == State.PRIMARY_STATE_ACTIVE:
                        controller.local_costmap.finalize_costmap(node, history, owner=f"/{name}")
        finally:
            shutdown = processes.stop()
            if node is not None:
                node.destroy_node()
            diagnostic.json_file(args.output / "shutdown.json",
                                 {"processes": shutdown, "graph": inspect_domain(), "lifecycle": transitions})
            rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--primitives", type=Path)
    parser.add_argument("--recorded", type=Path)
    parser.add_argument("--cases", type=Path, help="Common stamped-state XY/yaw start and goal pairs")
    args = parser.parse_args()
    if (os.environ.get("ROS_DISTRO") != "jazzy" or not os.environ.get("ROS_DOMAIN_ID")
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        parser.error("Use an isolated localhost Jazzy domain")
    if args.recorded and args.cases is None:
        parser.error("Provide recorded start and goal pairs with --cases")
    args.output.mkdir()
    run(args)


if __name__ == "__main__":
    main()
