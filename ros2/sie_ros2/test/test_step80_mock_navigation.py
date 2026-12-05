"""A native DDS action/velocity endpoint and the real supervisor on mock wire."""

from contextlib import ExitStack
import os
import time
from threading import Thread
from types import SimpleNamespace

import pytest

from tools.diagnostics.step80_maneuvers import explicit_maneuvers, path_intent


def test_controlled_paths_contain_real_cusp_and_rotation():
    paths = explicit_maneuvers((0., .45, .8, 1.1))
    assert path_intent(paths["cusp"]) == ["FORWARD", "REVERSE"]
    assert path_intent(paths["pure_rotation"]) == ["ROTATION"]
    assert path_intent(paths["embedded_rotation"]) == ["FORWARD", "ROTATION", "FORWARD"]


@pytest.mark.parametrize(("cusp", "segmented", "step82", "step84"), [
    (False, False, False, False), (True, False, False, False), (True, True, False, False),
    (False, True, True, False), (False, True, False, True),
])
@pytest.mark.skipif(not os.environ.get("SIE_STEP80_DDS"), reason="isolated DDS fixture opt-in")
def test_dds_reverse_through_supervisor_mock_wire_and_stopped_odometry(tmp_path, cusp, segmented, step82, step84):
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import Path
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.executors import MultiThreadedExecutor
    from sie_ros2.wheel_odometry import WheelGeometry

    from tools.diagnostics.step75_6b.diagnostic import pose_message
    from tools.diagnostics.step75_6e.controller import Recorder, VELOCITY
    from tools.diagnostics.step80_mock_navigation import MockNavigation

    rclpy.init()
    mock_node = rclpy.create_node("step80_wire_fixture")
    controller = rclpy.create_node("controller_server")
    executor = MultiThreadedExecutor()
    executor.add_node(controller)
    thread = Thread(target=executor.spin)
    pub = controller.create_publisher(TwistStamped, VELOCITY, 10)
    recorder = Recorder(mock_node, tmp_path)
    recorder.velocity_topic = VELOCITY
    mount = dict(translation_xyz_m=(-.225, 0., .43), rpy_rad=(0., 0., 0.))
    server = None

    def pump(seconds, ready):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if ready():
                return True
            rclpy.spin_once(mock_node, timeout_sec=.01)
        return ready()

    try:
        with ExitStack() as stack:
            strategy = None
            if step84:
                from tools.diagnostics.step84_space import CoherentSpatialState
                from tools.diagnostics.step84_strategy import StrategyProcess

                mock_node.coherent_spatial = CoherentSpatialState(350_000_000)
                strategy = StrategyProcess()
                stack.callback(strategy.close)
            binding = MockNavigation(mock_node, recorder, mount, WheelGeometry(), stack)

            def follow(handle):
                deadline = time.monotonic() + 6
                reverse = not cusp
                target = handle.request.path.poses[-1].pose.position.x
                while time.monotonic() < deadline:
                    if handle.is_cancel_requested:
                        handle.canceled()
                        return FollowPath.Result()
                    speed = .20
                    if binding.odom is not None:
                        x = binding.odom[0][0]
                        if not segmented and x > .03:
                            reverse = True
                        if segmented:
                            reverse = target < 0.
                        if step84:
                            speed = min(.12, abs(x-target) / .4)
                        if (segmented and abs(x-target) < (.008 if step84 else .012)
                                or not segmented and reverse and x < -.025):
                            handle.succeed()
                            return FollowPath.Result()
                    command = TwistStamped()
                    command.header.frame_id = "base_link"
                    command.header.stamp = controller.get_clock().now().to_msg()
                    command.twist.linear.x = -speed if reverse else speed
                    pub.publish(command)
                    time.sleep(.045)
                handle.abort()
                return FollowPath.Result()

            server = ActionServer(controller, FollowPath, "/follow_path", execute_callback=follow,
                                  cancel_callback=lambda _: CancelResponse.ACCEPT)
            thread.start()
            binding.place((0., 0., 0.), pump)
            client = ActionClient(mock_node, FollowPath, "/follow_path")
            path = Path()
            path.header.frame_id = "map"
            path.header.stamp = mock_node.get_clock().now().to_msg()
            poses = [(0., 0., 0.), (-.25, 0., 0.)]
            if cusp:
                poses.insert(1, (.20 if segmented else .03, 0., 0.))
            path.poses = [pose_message(path.header.stamp, p) for p in poses]
            departure = None
            if step82 or step84:
                from tools.diagnostics.exploration_mission import ExplorationMission, LOCAL_COSTMAP
                from tools.diagnostics.step75_6b.recorded_grid import Footprint

                origin = (-1., -1., 0.)
                layout = dict(width=40, height=40, resolution_m=.05)
                orientation = (0., 0., 0., 1.)
                global_data = [0] * 1600
                global_data[20 * 40 + 22 if step82 else 1599] = -1
                mock_node.live_map = dict(**layout, frame="map", header_stamp_ns=1,
                                          origin=dict(position_m=origin, orientation_xyzw=orientation),
                                          data=global_data)
                mock_node.uart_worker = binding.worker
                departure_report = {"boot_session_id": binding.boot}
                body = Footprint([(-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)])
                mission = ExplorationMission(mock_node, departure_report, footprint=body,
                                             capability="lattice", pose_margin=.003, strategy_process=strategy,
                                             verified_strategies=frozenset({"REVERSE"}) if step84 else None)

                def refresh_inputs():
                    now = mock_node.get_clock().now().nanoseconds
                    raw = dict(**layout, frame="odom", stamp_ns=now, origin_m=origin,
                               orientation_xyzw=orientation, data=[0] * 1600)
                    mock_node.grids = {LOCAL_COSTMAP: raw}
                    mock_node.scans = {binding.last_scan_stamp: {
                        "input_tf": "AVAILABLE", "receipt_monotonic_ns": time.monotonic_ns()}}
                    mock_node.grid_receipt_s = {LOCAL_COSTMAP: time.monotonic()}

                def departure(part, expected, stamp, tolerances):
                    refresh_inputs()
                    return mission.maneuver_departure(part, expected, stamp, tolerances)

                if step84:
                    command = None

                    def choose():
                        nonlocal command
                        if command is None:
                            refresh_inputs()
                            command = mission.next_goal()
                        return command is not None

                    began = time.monotonic_ns()
                    assert pump(10., choose)
                    took_ms = (time.monotonic_ns() - began) / 1e6
                    goal = tuple(map(float, command.split()[1:]))
                    assert goal[0] < 0 and departure_report["strategy_evaluation"]["generation"] > 0
                    path.poses = [pose_message(path.header.stamp, p) for p in (poses[0], goal)]

            case = binding.follow(client, path, pump, start=(0., 0., 0.) if segmented else None,
                                  maneuver_config=(.02, .15) if segmented else None, departure=departure)
            if step82:
                assert departure_report["maneuver_departure"]["initial_unknown"] == [(22, 20)]
                assert global_data[20 * 40 + 22] == -1
            assert case["outcome"] == "FOLLOW_PATH_SUCCEEDED", case
            assert case["follow_path_terminated"] is True
            assert any(r < 0 and l < 0 for r, l in case["accepted_targets"])
            assert any(r > 0 and l > 0 for r, l in case["accepted_targets"]) == cusp
            if cusp:
                assert len(case["target_epochs"]) == 2
                assert case["target_epochs"][1] > case["target_epochs"][0]
                assert case["reversal_rearms"] == (0 if segmented else 1)
                if segmented:
                    assert [row["direction"] for row in case["maneuvers"]] == ["FORWARD", "REVERSE"]
                    assert case["maneuvers"][0]["post_stop_controller"]["mode"] == "STOPPED"
                    assert case["maneuvers"][0]["stopped_pose"][0] > .18
            else:
                assert case["target_epochs"] == [case["armed_epoch"]]
                assert case["reversal_rearms"] == 0
            assert case["post_stop_controller"]["mode"] == "STOPPED"
            assert case["post_stop_controller"]["epoch"] > case["armed_epoch"]
            assert case["settled_pose"][0][0] < -.025
            if step84:
                import json
                selection = departure_report["strategy_evaluation"]
                authorization = selection["authorization_ros_ns"]
                print(json.dumps({"case": "async_strategy_to_dds_followpath", "selection_ms": took_ms,
                                  "authorized_snapshot_age_ms": (authorization-selection["authorized_pose_stamp_ns"])/1e6,
                                  "authorized_costmap_age_ms": (authorization-selection["authorized_costmap_stamp_ns"])/1e6,
                                  "goal": goal, "stopped_pose": case["settled_pose"][0],
                                  "targets": len(case["accepted_targets"]), "stop_epoch": case["post_stop_controller"]["epoch"]},
                                 sort_keys=True))
    finally:
        executor.shutdown()
        if thread.is_alive():
            thread.join()
        if server is not None:
            server.destroy()
        controller.destroy_node()
        mock_node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.skipif(not os.environ.get("SIE_STEP80_DDS"), reason="isolated DDS fixture opt-in")
def test_planner_activation_waits_for_mock_tf_and_pumps_feedback(tmp_path, monkeypatch):
    import rclpy
    from lifecycle_msgs.msg import State, Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.time import Time
    from sie_ros2.wheel_odometry import WheelGeometry
    from tf2_ros import Buffer, TransformListener

    from tools.diagnostics import step80_native_probe as probe
    from tools.diagnostics.step75_6e.controller import Recorder, VELOCITY
    from tools.diagnostics.step80_mock_navigation import MockNavigation

    rclpy.init()
    node = rclpy.create_node("step80_startup_fixture")
    planner = rclpy.create_node("planner_server")
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(planner)
    thread = Thread(target=executor.spin)
    recorder = Recorder(node, tmp_path)
    recorder.velocity_topic = VELOCITY
    tf = Buffer()
    listener = TransformListener(tf, planner)
    callbacks = ReentrantCallbackGroup()
    state = State.PRIMARY_STATE_UNCONFIGURED
    observations = []
    mount = dict(translation_xyz_m=(-.225, 0., .43), rpy_rad=(0., 0., 0.))

    def pump(seconds, ready):
        deadline = time.monotonic() + seconds
        while not ready():
            mock.check()
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            rclpy.spin_once(node, timeout_sec=min(.01, remaining))
        return True

    def change(request, response):
        nonlocal state
        transition = request.transition.id
        # The lifecycle RPC remains outstanding until a new scan has been
        # produced by the caller's ROS pump on the fixture process.
        previous = mock.last_scan_stamp or 0
        deadline = time.monotonic() + 2.
        while (mock.last_scan_stamp or 0) <= previous and time.monotonic() < deadline:
            time.sleep(.005)
        fresh_scan = (mock.last_scan_stamp or 0) > previous
        chain = transition == Transition.TRANSITION_ACTIVATE and tf.can_transform(
            "map", "ld19_sensor", Time(), timeout=Duration(seconds=1))
        observations.append((transition, fresh_scan, chain))
        response.success = bool(fresh_scan and (transition == Transition.TRANSITION_CONFIGURE or chain))
        if response.success:
            state = (State.PRIMARY_STATE_INACTIVE if transition == Transition.TRANSITION_CONFIGURE
                     else State.PRIMARY_STATE_ACTIVE)
        return response

    def get_state(_, response):
        response.current_state.id = state
        return response

    try:
        with ExitStack() as stack:
            mock = MockNavigation(node, recorder, mount, WheelGeometry(), stack)
            assert not node.tf_buffer.can_transform("map", "base_link", Time())
            planner.create_service(ChangeState, "/planner_server/change_state", change, callback_group=callbacks)
            planner.create_service(GetState, "/planner_server/get_state", get_state)
            thread.start()
            transitions = []
            monkeypatch.setattr(probe, "get_package_prefix", lambda _: str(tmp_path))
            processes = SimpleNamespace(start=lambda name, argv: None)
            probe.start_server(node, processes, "planner", "nav2_planner", "planner_server", {},
                               tmp_path, transitions, pump=pump,
                               before_activate=lambda: mock.prepare_startup(pump, 3.))
            assert observations == [(Transition.TRANSITION_CONFIGURE, True, False),
                                    (Transition.TRANSITION_ACTIVATE, True, True)]
            assert transitions[-1]["state"] == State.PRIMARY_STATE_ACTIVE
    finally:
        executor.shutdown()
        if thread.is_alive():
            thread.join()
        listener.unregister()
        planner.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.skipif(not os.environ.get("SIE_STEP80_DDS"), reason="isolated DDS fixture opt-in")
def test_distinct_placements_seen_by_independent_tf_consumer(tmp_path):
    import importlib.util
    import rclpy
    from rclpy.time import Time
    from sie_ros2.wheel_odometry import WheelGeometry
    from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
    from tools.diagnostics.step75_6e.controller import Recorder, VELOCITY
    from tools.diagnostics.step80_mock_navigation import MockNavigation, agrees

    rclpy.init()
    node = rclpy.create_node("step80_placements")
    consumer = rclpy.create_node("step80_independent_consumer")
    buffer = Buffer()
    listener = TransformListener(buffer, consumer)

    def pump(seconds, ready):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            mock.check()
            rclpy.spin_once(node, timeout_sec=.005)
            rclpy.spin_once(consumer, timeout_sec=.005)
            if ready():
                return True
        return False

    try:
        with ExitStack() as stack:
            recorder = Recorder(node, tmp_path)
            recorder.velocity_topic = VELOCITY
            mock = MockNavigation(node, recorder, dict(translation_xyz_m=(-.225, 0., .43),
                                                      rpy_rad=(0., 0., 0.)), WheelGeometry(), stack)
            upstream = os.environ.get("SIE_STEP80_JAZZY_STATIC_SOURCE")
            if upstream or os.environ.get("ROS_DISTRO") == "jazzy":
                legacy_type = StaticTransformBroadcaster
                if upstream:
                    spec = importlib.util.spec_from_file_location("jazzy_static", upstream)
                    module = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(module)
                    legacy_type = module.StaticTransformBroadcaster
                legacy = legacy_type(node)
                legacy.sendTransform(mock.static_transform("old_map", "old_odom", (0., 0., 0.)))
                assert pump(3, lambda: buffer.can_transform("old_map", "old_odom", Time()))
                from tf2_msgs.msg import TFMessage
                received = []
                consumer.create_subscription(TFMessage, "/tf_static", received.append, 10)
                assert pump(3, lambda: legacy.pub_tf.get_subscription_count() >= 4)
                legacy.sendTransform(mock.static_transform("old_map", "old_odom", (.65, -.4, .55)))
                assert pump(3, lambda: any(t.child_frame_id == "old_odom"
                                           for m in received for t in m.transforms))
                assert buffer.lookup_transform("old_map", "old_odom", Time()).transform.translation.x == 0.
            for requested in ((0., 0., 0.), (.65, -.4, .55)):
                mock.place(requested, pump)
                evidence = mock.spatial_proof(pump, start=requested)
                at = Time(nanoseconds=evidence["stamp_ns"])
                assert pump(3, lambda: buffer.can_transform("map", "base_link", at))
                from tools.diagnostics.step75_6b.recorded_grid import planar_yaw
                tf = buffer.lookup_transform("map", "base_link", at).transform
                q = tf.rotation
                assert agrees((tf.translation.x, tf.translation.y, planar_yaw((q.x, q.y, q.z, q.w))), requested)
    finally:
        listener.unregister()
        consumer.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
