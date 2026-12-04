"""Opt-in DDS verification. No hardware resources or motor command topics."""
import os
import time

import pytest

pytestmark = pytest.mark.skipif(not os.environ.get("SIE_TF_RECEIVER"), reason="opt-in DDS fixture")

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import ComputePathToPose, FollowPath
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from tf2_msgs.msg import TFMessage

from tools.diagnostics.step75_6b import diagnostic
from tools.diagnostics.step76.tf_authority import NativeTfStream, TfAuthority


@pytest.fixture
def graph():
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=3)
    nodes = []

    def node(name):
        instance = rclpy.create_node(name)
        nodes.append(instance)
        return instance

    def pump(seconds, ready):
        deadline = time.monotonic() + seconds
        while not ready() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
        return ready()

    try:
        yield node, executor, pump
    finally:
        executor.shutdown()
        for instance in reversed(nodes):
            instance.destroy_node()
        rclpy.shutdown()


def test_native_tf_one_shot_and_restart(graph):
    node, executor, pump = graph
    observer = node("fixture_observer")
    publisher_node = node("fixture_slam")
    executor.add_node(observer)
    executor.add_node(publisher_node)
    topic = "/tf"
    edge = ("map", "odom")
    authority = TfAuthority({topic: {edge: "/fixture_slam"}})
    native = NativeTfStream(os.environ["SIE_TF_RECEIVER"])

    def owners():
        return {bytes(info.endpoint_gid).hex(): "/" + info.node_name
                for info in observer.get_publishers_info_by_topic(topic)}

    def publish_once(publisher):
        assert pump(10, lambda: publisher.get_subscription_count() > 0)
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = edge
        transform.header.stamp = observer.get_clock().now().to_msg()
        transform.transform.rotation.w = 1.
        publisher.publish(TFMessage(transforms=[transform]))
        received = []
        assert pump(10, lambda: bool(received.extend(native.poll()) or received))
        assert len(received) == 1
        return received[0]

    try:
        pub = publisher_node.create_publisher(TFMessage, topic, 10)
        receipt = publish_once(pub)
        # Reproduce the discovery ordering deterministically with a real
        # received GID. Measure natural discovery separately in live evidence.
        assert authority.inspect(*receipt, {}) is None
        assert pump(10, lambda: receipt[2] in owners())
        assert authority.refresh(topic, owners()) is None
        assert authority.delayed_attributions == 1
        assert authority.inspect(*receipt, owners()) is None
        publisher_node.destroy_publisher(pub)
        assert pump(10, lambda: receipt[2] not in owners())
        replacement = publisher_node.create_publisher(TFMessage, topic, 10)
        second = publish_once(replacement)
        assert second[2] != receipt[2]
        assert pump(10, lambda: second[2] in owners())
        assert authority.inspect(*second, owners()) is None
    finally:
        native.child.terminate()
        native.child.wait(timeout=10)
        native.child.stdout.close()


def test_planning_and_follow_path_action_lifecycle(graph):
    node, executor, pump = graph
    server = node("fixture_action_server")
    client = node("fixture_action_client")
    executor.add_node(server)
    # The cleanup helper spins the client itself after an interrupted request.
    def drive(seconds, ready):
        def spin_client():
            rclpy.spin_once(client, timeout_sec=0)
            return ready()
        return pump(seconds, spin_client)

    def plan(handle):
        result = ComputePathToPose.Result()
        goal = handle.request.goal
        if goal.pose.position.x < 0:
            handle.abort()
            result.error_code = 208
        else:
            if goal.pose.position.x == 1:
                time.sleep(10.2)
            result.path.header = goal.header
            result.path.poses = [PoseStamped(header=goal.header, pose=goal.pose)]
            handle.succeed()
        return result

    def follow_decision(goal):
        x = goal.path.poses[-1].pose.position.x
        if x == 2:
            return GoalResponse.REJECT
        if x == 4:
            time.sleep(.25)
        return GoalResponse.ACCEPT

    def follow(handle):
        x = handle.request.path.poses[-1].pose.position.x
        if x == 3:
            handle.abort()
        elif x == 4:
            deadline = time.monotonic() + 5
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(.01)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()
        else:
            handle.succeed()
        return FollowPath.Result()

    planner = ActionServer(server, ComputePathToPose, "/fixture_plan", plan)
    controller = ActionServer(server, FollowPath, "/fixture_follow", follow,
                              goal_callback=follow_decision, cancel_callback=lambda _: CancelResponse.ACCEPT,
                              callback_group=rclpy.callback_groups.ReentrantCallbackGroup())
    plan_client = ActionClient(client, ComputePathToPose, "/fixture_plan")
    follow_client = ActionClient(client, FollowPath, "/fixture_follow")
    try:
        assert drive(10, lambda: plan_client.server_is_ready() and follow_client.server_is_ready())
        for x in (-1, 1, 2, 3, 4, 5, 6):
            paths = []
            row = diagnostic.submit(client, plan_client, (0., 0., 0.), (float(x), 0., 0.),
                                    "dds", pump=drive, live=True, on_path=paths.append)
            if x == -1:
                assert row["status"] == GoalStatus.STATUS_ABORTED
                continue
            assert row["status"] == GoalStatus.STATUS_SUCCEEDED
            request = follow_client.send_goal_async(FollowPath.Goal(path=paths[0]))
            if x == 4:
                assert not drive(.05, request.done)
            assert drive(5, request.done)
            handle = request.result()
            if x == 2:
                assert not handle.accepted
                assert diagnostic.finish_action(client, request) == (True, None)
                continue
            result = handle.get_result_async()
            if x == 4:
                cancel = handle.cancel_goal_async()
                assert drive(5, cancel.done)
            assert drive(5, result.done)
            assert result.result().status == {
                3: GoalStatus.STATUS_ABORTED, 4: GoalStatus.STATUS_CANCELED,
            }.get(x, GoalStatus.STATUS_SUCCEEDED)
            assert diagnostic.finish_action(client, request, handle, result) == (True, None)
    finally:
        controller.destroy()
        planner.destroy()


def test_motion_block_terminates_follow_path_before_rearm(graph, monkeypatch):
    from threading import Event, Thread

    from nav_msgs.msg import Path

    from test_step76_unified_uart import ManualRecoveryDevice
    from test_step77_2_nav2_unified import Fixture
    from test_step77_4_motion import motion_velocity
    from tools.diagnostics import step77_4_motion as motion

    node, executor, _ = graph
    server = node("fixture_recovery_server")
    client = node("fixture_recovery_client")
    executor.add_node(server)
    fx = Fixture(monkeypatch, device=ManualRecoveryDevice(), recovery=True)
    owner = fx.owner
    release_goal = Event()
    terminals = []
    calls = []

    def follow(handle):
        number = len(calls)
        calls.append(handle.request.path.poses[-1].pose.position.x)
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                terminals.append(GoalStatus.STATUS_CANCELED)
                break
            if number and release_goal.is_set():
                handle.succeed()
                terminals.append(GoalStatus.STATUS_SUCCEEDED)
                break
            time.sleep(.005)
        else:
            handle.abort()
            terminals.append(GoalStatus.STATUS_ABORTED)
        return FollowPath.Result()

    controller = ActionServer(server, FollowPath, "/fixture_motion_recovery", follow,
                              cancel_callback=lambda _: CancelResponse.ACCEPT,
                              callback_group=rclpy.callback_groups.ReentrantCallbackGroup())
    action = ActionClient(client, FollowPath, "/fixture_motion_recovery")
    runner = Thread(target=executor.spin)
    runner.start()
    client.last_disarmed_velocity = None
    monkeypatch.setattr(motion, "localization", lambda _: ((0., 0., 0.), fx.ros_ns()))
    index = 0
    arm_write_count = 0
    injected = False
    command_enabled = False

    def drive(seconds, ready):
        nonlocal injected
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if ready():
                return True
            rclpy.spin_once(client, timeout_sec=.005)
            if command_enabled:
                fx.command()
                if fx.events[-1]["event"] == "nav2_velocity_not_offered":
                    client.last_disarmed_velocity = motion_velocity(fx.events[-1]["source"])
                if fx.device.operations.count("CVEL_V1") > arm_write_count:
                    if index == 0 and not injected:
                        fx.device.block()
                        injected = True
                    elif index == 1:
                        release_goal.set()
            fx.step(.008)
        return ready()

    def path(x):
        pose = PoseStamped()
        pose.pose.position.x = x
        result = Path(poses=[pose])
        result.header.frame_id = "map"
        return result

    try:
        assert drive(5, action.server_is_ready)
        command_enabled = True
        first = {"submitted_goals": 0}
        assert motion.execute_follow_path(client, owner, drive, first, action, path(1.), lambda: None) == "MOTION_BLOCKED"
        assert first["follow_path_terminated"] is True
        assert terminals == [GoalStatus.STATUS_CANCELED]
        assert fx.device.operations.count("CARM_V1") == 1
        command_enabled = False
        assert motion.settle(owner, drive, recovery=True)["arm_ready"]
        index = 1
        command_enabled = True
        arm_write_count = fx.device.operations.count("CVEL_V1")
        second = {"submitted_goals": 0}
        assert motion.execute_follow_path(client, owner, drive, second, action, path(-1.), lambda: None,
                                          recovery_epoch=first["motion_block"]["blocked_epoch"]) == "FOLLOW_PATH_SUCCEEDED"
        assert terminals == [GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED]
        assert calls == [1., -1.]
        assert second["armed_epoch"] > first["motion_block"]["blocked_epoch"]
        assert fx.device.operations.count("CARM_V1") == 2
    finally:
        executor.shutdown()
        runner.join()
        action.destroy()
        controller.destroy()
