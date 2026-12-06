"""Isolated native Nav2 comparison. Uses simulated odometry and no device transport."""

import argparse
from contextlib import ExitStack
import json
import math
import os
import statistics
import subprocess
import sys
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import State, Transition
from nav2_msgs.action import ComputePathToPose, FollowPath
from nav_msgs.msg import OccupancyGrid, Path as RosPath
import rclpy
from .step80_mock_navigation import InvalidFixture
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
import yaml

from .step75_5a_slam import Processes
from .step75_5b_graph_probe import inspect_domain
from .step75_6b import diagnostic
from .step75_6e import controller, synthetic
from .step76.fixture import geometry_from_checkout
from .step80_experience import cost_grid, encoder_pose_margin, pose_of, relative, spatial_departure, transform
from .step80_lattice import configure, controller_candidate
from .step80_maneuvers import explicit_maneuvers, path_intent, wheel_sign_changes


def start_server(node, processes, name, package, executable, params, evidence, transitions, remaps=(),
                 *, pump, before_activate=None):
    path = evidence / f"{name}.yaml"
    path.write_text(yaml.safe_dump(params))
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    processes.start(name, [str(binary), "--ros-args", *remaps, "--params-file", str(path)])
    diagnostic.transition(node, Transition.TRANSITION_CONFIGURE, State.PRIMARY_STATE_INACTIVE,
                          transitions, owner=f"/{executable}", pump=pump)
    if before_activate is not None:
        before_activate()
    diagnostic.transition(node, Transition.TRANSITION_ACTIVATE, State.PRIMARY_STATE_ACTIVE,
                          transitions, owner=f"/{executable}", pump=pump)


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
                         data=[(-1 if x >= (49 if args.step86 else 115) else 100 if x < 5 or y < 5 or y >= 65 else 0)
                               for y in range(height) for x in range(width)]))
    if args.step84_boundary:
        # Put a cell edge just inside the nominal synthetic footprint,
        # outside its encoder-resolution erosion.
        grid.origin = (-1.8125, *grid.origin[1:])
    if args.step82_departure:
        unknown = grid.index(footprint.xmin if args.step84_boundary else -.12, .02)
        grid.data[unknown[1] * grid.width + unknown[0]] = -1
    pc, _ = diagnostic.effective_config(args.output, grid, footprint)
    cc, _ = controller.settings(args.output, profile, progress_angle_rad=.50,
                                ld19_expected_update_s=(controller.INPUT_MAX_AGE_S
                                                        if args.step84_runtime or args.step86 else None))
    if args.primitives:
        pc, cc, primitive_info = configure(pc, cc, args.primitives, grid.resolution, geometry)
        diagnostic.json_file(args.output / "primitives.json", primitive_info)
    if args.mock_uart:
        cc = controller_candidate(cc, args.controller)
    (args.output / "effective_parameters.yaml").write_text(yaml.safe_dump(pc))
    (args.output / "effective_controller.yaml").write_text(yaml.safe_dump(cc))
    results = []
    stack = ExitStack()
    transitions = {}
    processes = Processes(args.output)
    rclpy.init(args=[])
    node = None
    try:
        if inspect_domain()["result"] != "EMPTY":
            raise RuntimeError("PROBE_ROS_DOMAIN_NOT_EMPTY")
        node = rclpy.create_node("sie_step80_probe")
        recorder = controller.Recorder(node, args.output)
        recorder.velocity_topic = controller.VELOCITY
        mount = profile["ld19_mount"]["candidate_static_tf"]
        strategy = None
        if args.step84_runtime or args.step86:
            from .step84_space import CoherentSpatialState
            from .step84_strategy import StrategyProcess, choose_frontier, compute_strategy

            strategy = StrategyProcess(choose_frontier if args.step86 else compute_strategy)
            stack.callback(strategy.close)
            node.coherent_spatial = CoherentSpatialState(round(controller.INPUT_MAX_AGE_S * 1e9))
            node.spatial_status_journal = lambda row: recorder.write("coherent_spatial.jsonl", row)
        if args.mock_uart:
            from .step80_mock_navigation import MockNavigation

            mock = MockNavigation(node, recorder, mount, geometry, stack)
            plant = None
        else:
            mock = None
            plant = synthetic.Plant(node, recorder, mount)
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
            while True:
                processes.check()
                if mock is not None:
                    mock.check()
                if ready():
                    return True
                remaining = end - time.monotonic()
                if remaining <= 0:
                    return False
                rclpy.spin_once(node, timeout_sec=min(.02, remaining))

        prepare_planner = None
        if mock is not None:
            timeout = pc["global_costmap"]["global_costmap"]["ros__parameters"]["initial_transform_timeout"]
            prepare_planner = lambda: mock.prepare_startup(pump, timeout)
        start_server(node, processes, "planner", "nav2_planner", "planner_server", pc, args.output,
                     transitions.setdefault("planner_server", []), pump=pump, before_activate=prepare_planner)
        plan = ActionClient(node, ComputePathToPose, "/compute_path_to_pose")
        if not pump(10, plan.server_is_ready):
            raise RuntimeError("PROBE_PLANNER_UNAVAILABLE")
        follow = None
        if not args.recorded:
            start_server(node, processes, "controller", "nav2_controller", "controller_server",
                         cc, args.output, transitions.setdefault("controller_server", []),
                         ("-r", f"cmd_vel:={controller.VELOCITY}"), pump=pump)
            follow = ActionClient(node, FollowPath, controller.ACTION)
            if not pump(10, lambda: follow.server_is_ready() and not recorder.stale()):
                raise RuntimeError("PROBE_CONTROLLER_INPUT_UNAVAILABLE")
        rotation = departure = None
        spin_params = {}
        if args.step81_spin:
            from geometry_msgs.msg import TwistStamped
            from . import step81_spin
            from .step80_mock_navigation import FixtureDeparture

            local_settings = cc[controller.local_costmap.OWNER]["ros__parameters"]
            spin_params = step81_spin.parameters(cc[controller.OWNER]["ros__parameters"], local_settings)
            start_server(node, processes, "rotation", "nav2_behaviors", "behavior_server",
                         spin_params, args.output, transitions.setdefault("behavior_server", []),
                         step81_spin.REMAPS, pump=pump)
            rotation = step81_spin.NativeRotation(node, mock.binding, geometry)

            def record_spin(message):
                recorder.write("spin_velocity.jsonl", dict(phase=recorder.phase, linear_x=message.twist.linear.x,
                               angular_z=message.twist.angular.z,
                               stamp_ns=Time.from_msg(message.header.stamp).nanoseconds))

            recorder.subscriptions.append(node.create_subscription(TwistStamped, step81_spin.TOPIC, record_spin, 30))

            departure = FixtureDeparture(mock, footprint, grid)

        cases = (json.loads(args.cases.read_text()) if args.cases else [
            {"name": name, "start": [0., 0., 0.], "goal": goal}
            for name, goal in (("forward", [.75, 0., 0.]), ("arc", [.65, .35, math.pi / 4]),
                               ("reverse", [-.65, 0., 0.]), ("pivot", [0., 0., math.pi / 2]),
                               ("unknown", [4.1, 0., 0.]))])
        if mock is not None and not args.cases and not args.step86:
            cases.extend({"name": name, "start": path[0], "goal": path[-1], "explicit_path": path}
                         for name, path in explicit_maneuvers(primitive_info["metadata"]["heading_angles"]).items())
        maneuver_config = None
        if args.step81_route:
            goal_check = cc[controller.OWNER]["ros__parameters"]["goal_checker"]
            maneuver_config = (goal_check["xy_goal_tolerance"], goal_check["yaw_goal_tolerance"])
            recorded = json.loads(args.step81_route.read_text())
            retained = {"cusp"} if args.step81_spin else {"forward", "reverse", "cusp"}
            cases = [case for case in cases if case["name"] in retained]
            cases.append(recorded)
            if args.step81_spin and any(recorded["recorded_sweep"].values()):
                raise RuntimeError("STATE303_RECORDED_SWEEP_BLOCKED")
            # Conditional component check at the *end* of the original
            # heading correction. The full route above retains that correction.
            if not args.step81_spin:
                cases.append({**recorded, "name": "state303_translation_after_heading",
                              "start": recorded["explicit_path"][0],
                              "assumption": "INITIAL_HEADING_ALREADY_ACHIEVED_IN_FIXTURE"})
        if args.step82_departure or args.step84_runtime or args.step86:
            from .exploration_mission import ExplorationMission, LOCAL_COSTMAP
            if args.step84_runtime or args.step86:
                cases = [dict(name="step86_frontier" if args.step86 else "step84_runtime",
                              start=(0., 0., 0.), goal=None)]
            else:
                cases = [dict(name="step82_departure", start=(0., 0., 0.), goal=(.4, 0., 0.),
                              explicit_path=((0., 0., 0.), (.2, 0., 0.), (.4, 0., 0.)))]
            goal_check = cc[controller.OWNER]["ros__parameters"]["goal_checker"]
            if not args.step86:
                maneuver_config = (goal_check["xy_goal_tolerance"], goal_check["yaw_goal_tolerance"])
            node.grids, node.grid_receipt_s, node.scans = {}, {}, {}
            node.uart_worker = mock.worker
            node.failure = None
            node.live_map = dict(frame="map", header_stamp_ns=1, width=grid.width, height=grid.height,
                                 resolution_m=grid.resolution, data=grid.data,
                                 origin=dict(position_m=grid.origin, orientation_xyzw=grid.orientation))
            departure_report = {"boot_session_id": mock.boot}
            mission = ExplorationMission(
                node, departure_report, footprint=footprint, capability="navfn" if args.step86 else "lattice",
                strategy_process=strategy, native_frontiers=args.step86,
                pose_margin=encoder_pose_margin(geometry, footprint),
                verified_strategies=frozenset({"FORWARD"}) if args.step84_runtime else None)

            def observe_costmap():
                as_scan = recorder.inputs.get("scan")
                as_grid = recorder.inputs.get("costmap")
                if as_scan is not None and as_grid is not None:
                    receipt, lidar_stamp = as_scan
                    current = node.get_clock().now().nanoseconds
                    node.scans = {key: value for key, value in node.scans.items()
                                  if 0 <= current - key <= controller.INPUT_MAX_AGE_S * 1e9}
                    node.scans[lidar_stamp] = dict(receipt_monotonic_ns=round(receipt * 1e9))
                    if not (args.step84_runtime or args.step86):
                        for key, sample in node.scans.items():
                            sample["input_tf"] = ("AVAILABLE" if node.tf_buffer.can_transform(
                                "odom", "ld19_sensor", Time(nanoseconds=key)) else None)
                    node.grids[LOCAL_COSTMAP] = recorder.grid
                    node.grid_receipt_s[LOCAL_COSTMAP] = as_grid[0]

            def departure(part, expected, stamp, tolerances):
                observe_costmap()
                return mission.maneuver_departure(part, expected, stamp, tolerances)

        readback = diagnostic.verify_parameters(node, pc)
        if follow is not None:
            readback.update({name: diagnostic.verify_node_parameters(
                node, name, dict(controller.flatten(entry["ros__parameters"])))
                for name, entry in (cc | spin_params).items()})
        diagnostic.json_file(args.output / "parameter_readback.json", readback)
        for case in cases:
            start, goal = case["start"], case["goal"]
            recorder.phase = case["name"]
            if mock is not None:
                if args.step84_runtime or args.step86:
                    node.coherent_spatial.invalidate()
                mock.place(start, pump)
            else:
                plant.x, plant.y, plant.yaw = start
            recorder.records.clear()
            pump(.3, lambda: False)
            paths = []
            begun = time.monotonic()
            if mock is not None:
                try:
                    start_proof = mock.spatial_proof(pump, start=start)
                except InvalidFixture as exc:
                    results.append(dict(kind=case["name"], outcome="INVALID_FIXTURE", error=str(exc)))
                    diagnostic.json_file(args.output / "comparison.json", results)
                    break
            else:
                start_proof = None
            strategy_selection = None
            if args.step86:
                # The native NavFn refusal is a synthetic counterpart to
                # the retained Mission 10 Lattice 206. Nothing is armed.
                refused_goal = (-1.6, 0., 0.)
                mission.next_goal()
                refused = diagnostic.submit(node, plan, start, refused_goal, "step86_occupied_goal",
                                            pump=pump,
                                            start_stamp=Time(nanoseconds=start_proof["stamp_ns"]).to_msg(),
                                            live=True)
                diagnostic.json_file(args.output / "initial_refusal.json", refused)
                if refused.get("error_code") != 206:
                    raise RuntimeError("NATIVE_206_NOT_REPRODUCED")
                mission.observe_outcome(dict(event="PLAN_RESULT", start_stamp_ns=start_proof["stamp_ns"], **refused))
            if args.step84_runtime or args.step86:
                selected_command = None
                search_started = time.monotonic_ns()

                def choose():
                    nonlocal selected_command
                    observe_costmap()
                    selected_command = mission.next_goal()
                    return selected_command is not None

                if not pump(30., choose):  # Fixture watchdog only.
                    results.append(dict(kind=case["name"], outcome="STRATEGY_DID_NOT_PRODUCE_DEPARTURE",
                                        strategy=departure_report))
                    diagnostic.json_file(args.output / "comparison.json", results)
                    break
                goal = tuple(map(float, selected_command.split()[1:]))
                strategy_selection = dict(
                    goal=goal, elapsed_ns=time.monotonic_ns() - search_started,
                    strategy=departure_report.get("strategy_evaluation"),
                    localization=node.coherent_spatial.last.evidence(),
                    local_costmap_stamp_ns=recorder.grid["stamp_ns"],
                    scan_stamp_ns=recorder.inputs["scan"][1])
            if "explicit_path" in case:
                path = RosPath()
                path.header.frame_id = "map"
                path.header.stamp = node.get_clock().now().to_msg()
                path.poses = [diagnostic.pose_message(path.header.stamp, item) for item in case["explicit_path"]]
                paths.append(path)
                row = dict(kind=case["name"], start=start, goal=goal, path_source="CONTROLLED_SE2_FIXTURE",
                           explicit_path=case["explicit_path"])
            else:
                stamp = Time(nanoseconds=start_proof["stamp_ns"]).to_msg() if start_proof else None
                row = diagnostic.submit(node, plan, start, goal, case["name"], pump=pump, start_stamp=stamp,
                                        on_path=paths.append, live=True)
                row["path_source"] = "NATIVE_COMPUTE_PATH"
                row["planner_wall_seconds"] = time.monotonic() - begun
            row["start_spatial_proof"] = start_proof
            if strategy_selection is not None:
                row["strategy_selection"] = strategy_selection
            if args.step81_spin and case is recorded:
                row["recorded_map_sweep"] = case["recorded_sweep"]
            if args.step86 and paths:
                mission.orient_path(paths[0])
            poses = [pose_of(p.pose) for p in paths[0].poses] if paths else []
            row["swept_collision"] = footprint.sweep(grid, [start, *poses]) if poses else None
            if args.step82_departure and row["swept_collision"] == {
                    "interval": 0, "cell": list(unknown), "occupancy": -1}:
                # The actual production evaluator below requires live simulated
                # LD19 support. The historical strict result remains recorded.
                row["strict_initial_footprint_hit"] = row["swept_collision"]
            row["path_intent"] = path_intent([start, *poses])
            executable = ("explicit_path" in case or
                          (row.get("status"), row.get("error_code")) == (GoalStatus.STATUS_SUCCEEDED, 0))
            before = costs(processes)
            if (mock is not None and follow is not None and poses and executable
                    and (row["swept_collision"] is None or row.get("strict_initial_footprint_hit"))):
                begun = time.monotonic()
                def check_native_departure():
                    observe_costmap()
                    return mission.native_departure(paths[0])

                try:
                    row["mock_execution"] = mock.follow(follow, paths[0], pump, start=start,
                                                        maneuver_config=maneuver_config,
                                                        rotation=rotation, departure=departure,
                                                        start_check=check_native_departure if args.step86 else None)
                except InvalidFixture as exc:
                    row.update(outcome="INVALID_FIXTURE", error=str(exc))
                    results.append(row)
                    diagnostic.json_file(args.output / "comparison.json", results)
                    break
                row["outcome"] = row["mock_execution"]["outcome"]
                row["execution_wall_seconds"] = time.monotonic() - begun
                result = row["mock_execution"]
                if result["settled_pose"] is not None:
                    pose, stamp = result["settled_pose"]
                    row.update(simulated_end=pose, settled_pose_stamp_ns=stamp,
                               simulated_displacement_m=math.dist(start[:2], pose[:2]),
                               xy_error_m=math.dist(goal[:2], pose[:2]),
                               yaw_error_rad=math.remainder(pose[2] - goal[2], math.tau))
                row["accepted_wheel_reversals"] = wheel_sign_changes(result["accepted_targets"])
                trajectory = [start, *result["observed_map_trajectory"]]
                row["executed_sweep_first_nonfree"] = footprint.sweep(grid, trajectory)
                row["simulated_heading_travel_rad"] = sum(
                    abs(math.remainder(b[2] - a[2], math.tau)) for a, b in zip(trajectory, trajectory[1:]))
                row["simulated_center_travel_m"] = sum(
                    math.dist(a[:2], b[:2]) for a, b in zip(trajectory, trajectory[1:]))
                row["follow"] = result.get("follow_path")
                if args.step82_departure:
                    row["departure_observation"] = departure_report.get("maneuver_departure")
                    actual_odom = [transform(start_proof["odom_pose"], relative(start, pose))
                                   for pose in trajectory]
                    actual = spatial_departure(
                        footprint, grid, cost_grid(recorder.grid), trajectory, actual_odom,
                        margin=mission.pose_margin, initial_unknown=True)
                    row["executed_departure_sweep"] = {key: actual[key] for key in ("global", "local")}
                    observation = row["departure_observation"] or {}
                    row["departure_accepted"] = bool(
                        (not args.step84_boundary or tuple(unknown) in observation.get("initial_boundary", ()))
                        and row.get("strict_initial_footprint_hit")
                        and tuple(unknown) in observation.get("initial_unknown", ())
                        and row["outcome"] == "FOLLOW_PATH_SUCCEEDED"
                        and result.get("follow_path_terminated") and result.get("priority_stop_verified")
                        and result.get("stop_spatial_proof") and result.get("accepted_targets")
                        and not any(row["executed_departure_sweep"].values()))
                if args.step86:
                    row["departure_observation"] = departure_report.get("maneuver_departure")
                if args.step84_runtime or args.step86:
                    row["runtime_accepted"] = bool(
                        row["outcome"] == "FOLLOW_PATH_SUCCEEDED" and result.get("follow_path_terminated")
                        and result.get("priority_stop_verified") and result.get("accepted_targets")
                        and result.get("stop_spatial_proof") and row["executed_sweep_first_nonfree"] is None)
                if args.step81_spin:
                    from .step81_spin import fixture_accepted
                    row["route_accepted"] = fixture_accepted(row, original=case is recorded)
            elif (mock is None and follow is not None and poses and executable
                  and row["swept_collision"] is None):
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
            commands = recorder.records
            intervals_ms = [(b["receipt_monotonic_ns"] - a["receipt_monotonic_ns"]) / 1e6
                            for a, b in zip(commands, commands[1:])]
            row["commands"] = len(commands)
            if intervals_ms:
                row["command_intervals_ms"] = {
                    "median": statistics.median(intervals_ms), "max": max(intervals_ms)}
            row["resources"] = costs(processes)
            row["post_plan_cpu_delta_seconds"] = {
                name: value["cpu_seconds"] - before[name]["cpu_seconds"]
                for name, value in row["resources"].items()
            }
            results.append(row)
            diagnostic.json_file(args.output / "comparison.json", results)
            if row.get("outcome") == "INVALID_FIXTURE":
                break
    except InvalidFixture as exc:
        results.append(dict(kind="fixture", outcome="INVALID_FIXTURE", error=str(exc)))
        diagnostic.json_file(args.output / "comparison.json", results)
    finally:
        try:
            stack.close()
        finally:
            finish(node, transitions, processes, args.output, observe_graph=not (args.step81_spin or args.step82_departure or args.step84_runtime or args.step86))
    if any(row.get("outcome") == "INVALID_FIXTURE" for row in results):
        return 2
    if args.step81_spin and (len(results) != 2 or not all(row.get("route_accepted") for row in results)):
        return 3
    if args.step82_departure and (len(results) != 1 or not results[0].get("departure_accepted")):
        return 3
    if (args.step84_runtime or args.step86) and (len(results) != 1 or not results[0].get("runtime_accepted")):
        return 3
    return 0


def finish(node, transitions, processes, output, *, observe_graph=True):
    lifecycle_error = None
    try:
        if node is not None:
            for name, history in reversed(list(transitions.items())):
                if history and history[-1].get("state") == State.PRIMARY_STATE_ACTIVE:
                    controller.local_costmap.finalize_costmap(node, history, owner=f"/{name}")
    except (ValueError, RuntimeError, OSError) as exc:
        if observe_graph:
            raise
        lifecycle_error = f"{type(exc).__name__}: {exc}"
    finally:
        shutdown = processes.stop()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        record = {"processes": shutdown, "lifecycle": transitions, "lifecycle_error": lifecycle_error,
                  "servers_exited_cleanly": bool(shutdown) and all(
                      value == {"signals": ["SIGINT"], "exit_code": 0} for value in shutdown.values())}
        if observe_graph:
            # Historical probes retain their existing context-shutdown snapshot.
            observed = subprocess.run(
                [sys.executable, "-m", "tools.diagnostics.step75_5b_graph_probe"],
                capture_output=True, text=True, timeout=15, check=False)
            try:
                record["graph_after_context_shutdown"] = json.loads(observed.stdout)
            except ValueError:
                record["graph_after_context_shutdown"] = {"result": "UNVERIFIED", "probe_stderr": observed.stderr}
        diagnostic.json_file(output / "shutdown.json", record)



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--primitives", type=Path)
    parser.add_argument("--recorded", type=Path)
    parser.add_argument("--mock-uart", action="store_true")
    parser.add_argument("--step81-route", type=Path)
    parser.add_argument("--step81-spin", action="store_true")
    parser.add_argument("--step82-departure", action="store_true")
    parser.add_argument("--step84-runtime", action="store_true")
    parser.add_argument("--step84-boundary", action="store_true")
    parser.add_argument("--step86", action="store_true")
    parser.add_argument("--controller", choices=("rpp", "shim", "mppi"), default="rpp")
    parser.add_argument("--cases", type=Path, help="Common stamped-state XY/yaw start and goal pairs")
    args = parser.parse_args()
    if (os.environ.get("ROS_DISTRO") != "jazzy" or not os.environ.get("ROS_DOMAIN_ID")
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        parser.error("Use an isolated localhost Jazzy domain")
    if args.recorded and args.cases is None:
        parser.error("Provide recorded start and goal pairs with --cases")
    if args.mock_uart and ((not args.primitives and not args.step86) or args.recorded):
        parser.error("Mock UART requires the lattice profile and the simulated room")
    if args.step81_route and (not args.mock_uart or args.controller != "rpp"):
        parser.error("Step 81 requires the isolated lattice RPP mock fixture")
    if args.step81_spin and not args.step81_route:
        parser.error("Step 81.1 requires the verified State 303 route")
    if args.step82_departure and (not args.mock_uart or args.controller != "rpp"
                                 or args.step81_route or args.cases):
        parser.error("Step 82 uses one departure in the isolated lattice RPP mock fixture")
    if args.step84_runtime and (not args.mock_uart or args.controller != "rpp"
                               or args.step81_route or args.cases or args.step82_departure):
        parser.error("Step 84 requires the isolated lattice RPP mock fixture")
    if args.step86 and (not args.mock_uart or args.controller != "rpp" or args.primitives or args.recorded
                       or args.step81_route or args.cases or args.step82_departure or args.step84_runtime):
        parser.error("Step 86 requires the isolated NavFn/RPP mock fixture")
    if args.step84_boundary and not args.step82_departure:
        parser.error("The Step 84 boundary scenario uses the Step 82 departure fixture")
    args.output.mkdir()
    raise SystemExit(run(args))


if __name__ == "__main__":
    main()
