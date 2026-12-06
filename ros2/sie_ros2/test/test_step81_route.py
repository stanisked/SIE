"""Regressions for mandatory path transitions and their execution evidence."""

import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import pytest

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as RosPath
from tools.diagnostics.step75_6e.synthetic import planar_rotation
from tools.diagnostics.step81_route import UnsupportedRoute, run_segments, segments


def path(points):
    result = RosPath()
    result.header.frame_id = "map"
    for x, y, yaw in points:
        p = PoseStamped()
        p.header = result.header
        p.pose.position.x, p.pose.position.y = x, y
        planar_rotation(p.pose.orientation, yaw)
        result.poses.append(p)
    return result


@pytest.mark.parametrize("sign", (-1, 1))
def test_preserves_original_cusp_and_continuous_segments(sign):
    source = path([(0., 0., 0.), (sign * .19, 0., 0.), (sign * .45, 0., 0.), (-sign * .15, 0., 0.)])
    a, b = segments(source, (0., 0., 0.))
    assert a.path.poses == source.poses[:3]
    assert b.path.poses == source.poses[2:]
    assert (a.direction, b.direction) == (("FORWARD", "REVERSE") if sign == 1 else ("REVERSE", "FORWARD"))
    assert len(segments(a.path, (0., 0., 0.))) == 1


@pytest.mark.parametrize("rotation", [0, 1])
def test_preserves_initial_and_embedded_rotation_as_explicit_refusal(rotation):
    source = [(0., 0., 0.), (.4, 0., 0.)]
    x = source[rotation][0]
    source.insert(rotation+1, (x + 3e-8, 0., math.pi / 12))
    with pytest.raises(UnsupportedRoute, match="ROTATION_PRIMITIVE_UNSUPPORTED"):
        segments(path(source), (0., 0., 0.))


@pytest.mark.parametrize(("stop", "pose", "expected"), [
    (True, (.45, 0., 0.), "FOLLOW_PATH_SUCCEEDED"),
    (False, (.45, 0., 0.), "MANEUVER_STOP_OR_ACTION_UNVERIFIED"),
    (True, (0., 0., 0.), "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED"),
    (True, None, "MANEUVER_LOCALIZATION_UNAVAILABLE"),
])
def test_never_continues_on_action_success_alone(stop, pose, expected):
    calls = []
    parts = segments(path([(0., 0., 0.), (.45, 0., 0.), (-.15, 0., 0.)]), (0., 0., 0.))
    def move(part, _, start, continuation):
        calls.append(part.direction)
        return "FOLLOW_PATH_SUCCEEDED", dict(follow_path_terminated=True, priority_stop_verified=stop)
    def observe():
        return (pose if len(calls) == 1 else (-.15, 0., 0.), len(calls)) if pose else None
    outcome, proof = run_segments(parts, (0., 0., 0.), move, observe, xy_tolerance=.02, yaw_tolerance=.15)
    assert outcome == expected
    assert calls == (["FORWARD", "REVERSE"] if outcome == "FOLLOW_PATH_SUCCEEDED" else ["FORWARD"])
    assert len(proof) == len(calls)


def test_native_recorded_state303_route_preserves_unsupported_heading_correction():
    source = os.environ.get("SIE_STEP81_ROUTE")
    if source is None:
        pytest.skip("Set SIE_STEP81_ROUTE to the verified state 303 extract")
    row = json.loads(Path(source).read_text())
    assert row["recorded_sweep"] == {"global_hit": None, "local_hit": None}
    assert row["explicit_path"][0][2] > .1
    assert row["explicit_path"][1][0] < 0 < row["explicit_path"][-1][0]
    with pytest.raises(UnsupportedRoute, match="ROTATION_PRIMITIVE_UNSUPPORTED"):
        segments(path(row["explicit_path"]), tuple(row["start"]))
    after_heading = tuple(row["explicit_path"][0])
    reverse, forward = segments(path(row["explicit_path"]), after_heading)
    assert (reverse.direction, forward.direction) == ("REVERSE", "FORWARD")
    assert reverse.path.poses[-1] == forward.path.poses[0]


def test_mission_keeps_unsupported_goal_deferred_until_relevant_context_changes(monkeypatch):
    import time
    from dataclasses import replace
    from test_step80_experience import BODY
    from tools.diagnostics.exploration_mission import ExplorationMission, LOCAL_COSTMAP
    from sie.task_evaluator.evaluator import Viewpoint

    grid = dict(frame="map", header_stamp_ns=1, width=40, height=40, resolution_m=.05,
                origin=dict(position_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.)),
                data=[0] * 1600)
    cost = dict(frame="odom", stamp_ns=1, width=40, height=40, resolution_m=.05,
                origin_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.), data=[0] * 1600)
    grid["data"][19 * 40 + 18] = -1
    well_received = time.monotonic_ns() - 10_000_000
    check = SimpleNamespace(live_map=grid, grids={LOCAL_COSTMAP: cost},
                            uart_worker=SimpleNamespace(mode="STOPPED", armed=False, transition=False,
                                                        quiet_feedback=lambda: True),
                            grid_receipt_s={LOCAL_COSTMAP: time.monotonic()},
                            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2)),
                            scans={1: dict(input_tf="AVAILABLE", receipt_monotonic_ns=well_received)},
                            tf_buffer=SimpleNamespace(lookup_transform=lambda *args: SimpleNamespace(
                                transform=SimpleNamespace(translation=SimpleNamespace(x=0., y=0.),
                                                          rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))))
    from tools.diagnostics import exploration_mission
    evaluate = exploration_mission.evaluate_exploration
    monkeypatch.setattr(exploration_mission, "evaluate_exploration", lambda o: replace(
        evaluate(o), frontiers=((26, 20),), viewpoints=(Viewpoint((26, 20), (26, 20), 1, 0, 1),)))
    report = {"boot_session_id": "boot"}
    mission = ExplorationMission(check, report, footprint=BODY, capability="lattice", commands=object(),
                                 locate=lambda _: ((0., 0., 0.), 1), pose_margin=.003,
                                 verified_strategies={"FRONTIER_DEPARTURE"})
    first = mission.next_goal()
    assert first.startswith("GOAL")
    mission.observe_outcome(dict(event="FOLLOW_PATH_RESULT", outcome="MANEUVER_ROTATION_PRIMITIVE_UNSUPPORTED",
                                 goal=mission.selected.goal))
    assert mission.next_goal() is None
    changed = list(grid["data"])
    changed[-1] = 100
    check.live_map = {**grid, "data": changed, "header_stamp_ns": 2}
    assert mission.next_goal() is None
    assert report["exploration_status"] == "WAITING_FOR_RELEVANT_SPATIAL_EVIDENCE"
    changed[19 * 40 + 18] = 0  # Relevant under-body global observation now corroborates local support.
    check.live_map = {**grid, "data": changed, "header_stamp_ns": 3}
    assert mission.next_goal() == first


def test_explicit_rotation_preserves_order_and_original_segment_endpoints():
    source = path([(0., 0., .1), (-.072, -.007, .1), (.12, .012, .1),
                   (.12, .012, -.2), (.3, -.025, -.2)])
    parts = segments(source, (0., 0., 0.), allow_rotation=True)
    assert [part.direction for part in parts] == ["ROTATION", "REVERSE", "FORWARD", "ROTATION", "FORWARD"]
    assert [part.path.poses for part in parts] == [
        source.poses[:1], source.poses[:2], source.poses[1:3], source.poses[2:4], source.poses[3:]]


@pytest.mark.parametrize(("yaw", "ticks", "valid"), [
    (.1035, (15, -15), True),
    (-.1035, (-15, 15), False),
    (.1035, (0, 0), False),
    (.1035, (10, -10), False),
    (.14369171302478606, (21, -21), True),
])
def test_rotation_has_signed_encoder_and_pose_proof(yaw, ticks, valid):
    from sie_ros2.wheel_odometry import WheelGeometry
    from tools.diagnostics.step81_route import rotation_measurement

    ok, proof = rotation_measurement((0., 0., 0.), (0., 0., yaw), .1035, ticks, WheelGeometry())
    assert ok == valid
    assert proof["heading_error_rad"] == pytest.approx(yaw - .1035)


@pytest.mark.parametrize(("cell", "stopped_yaw", "expected"), [
    (0, .14369171302478606, "FOLLOW_PATH_SUCCEEDED"),
    (254, .14369171302478606, "MANEUVER_DEPARTURE_BLOCKED"),
    (255, .14369171302478606, "MANEUVER_DEPARTURE_BLOCKED"),
    (0, 2., "MANEUVER_CONTINUATION_WRONG_DIRECTION"),
])
def test_state303_overshoot_checks_actual_departure_before_submitting_next_action(cell, stopped_yaw, expected):
    from sie_ros2.wheel_odometry import WheelGeometry
    from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid
    from tools.diagnostics.step81_route import departure_hits, rotation_target
    from tools.diagnostics.step80_experience import cost_grid, pose_of

    start = (0., 0., 0.)
    stopped = (-.000045461, -.000003272, stopped_yaw)
    yaw = .10350640015445553
    # The original State 303 direction changes and settled yaw from 7u6g33.
    points = [(0., 0., yaw), (-.07222957, -.00457719, yaw),
              (-.05271243, -.00626159, -.21824424), (.01931738, -.01331352, -.21824424),
              (.06928644, -.02154925, -.21824424)]
    source = path(points)
    parts = segments(source, start, allow_rotation=True)
    geometry = WheelGeometry()
    ticks = (21, -21) if stopped_yaw < 1 else (292, -292)
    body = Footprint([(-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)])
    shape = dict(width=80, height=80, resolution_m=.025)
    origin = dict(position_m=(-1., -1., 0.), orientation_xyzw=(0., 0., 0., 1.))
    grid = Grid(dict(**shape, frame="map", header_stamp_ns=1, origin=origin, data=[0] * 6400))
    data = [0] * 6400
    data[40 * 80 + 29] = cell  # x=[-.275,-.25], reached on the rear departure only.
    local = cost_grid(dict(**shape, frame="odom", stamp_ns=1, origin_m=origin["position_m"],
                           orientation_xyzw=origin["orientation_xyzw"], data=data))
    states = iter(((stopped, 23), (points[1], 29), (points[-1], 36)))
    checks, moves = [], []

    def departure(part, pose, stamp):
        checks.append((part.direction, pose, stamp))
        waypoints = ([rotation_target(pose, part)] if part.direction == "ROTATION"
                     else [pose_of(p.pose) for p in part.path.poses])
        return ("MANEUVER_DEPARTURE_BLOCKED"
                if any(departure_hits(body, grid, local, pose, pose, waypoints).values()) else None)

    def move(part, index, current, continuation):
        moves.append(part.direction)
        proof = dict(follow_path_terminated=True, priority_stop_verified=True)
        if part.direction == "ROTATION":
            return "SPIN_SUCCEEDED", dict(proof, rotation_encoder=(current, ticks, yaw))
        if part.direction == "REVERSE":
            assert continuation["from_pose"] == stopped and continuation["departure_supported"]
            assert pose_of(part.path.poses[0].pose) == pytest.approx(stopped)
            assert part.path.poses[0].header.stamp.nanosec == 23
            assert part.path.poses[1:] == source.poses[1:2]
        return "FOLLOW_PATH_SUCCEEDED", proof

    outcome, proof = run_segments(parts, start, move, lambda: next(states), xy_tolerance=.02, yaw_tolerance=.15,
                                  geometry=geometry, observe_departure=departure)
    assert outcome == expected
    assert proof[0]["stopped_pose"] == stopped
    assert proof[0]["rotation_proof"]["heading_error_rad"] == pytest.approx(stopped_yaw - yaw)
    if expected == "FOLLOW_PATH_SUCCEEDED":
        assert moves == ["ROTATION", "REVERSE", "FORWARD"]
        assert checks[1] == ("REVERSE", stopped, 23)
        assert proof[-1]["stopped_pose"] == points[-1]
    else:
        assert moves == ["ROTATION"]
        assert proof[0]["continuation"]["refusal"] == expected


def test_terminal_rotation_checks_requested_task_orientation():
    from sie_ros2.wheel_odometry import WheelGeometry

    initial = (0., 0., 0.)
    stopped = (0., 0., .14369171302478606)
    parts = segments(path([(0., 0., .1035064)]), initial, allow_rotation=True)

    def move(part, index, current, continuation):
        return "SPIN_SUCCEEDED", dict(follow_path_terminated=True, priority_stop_verified=True,
                                      rotation_encoder=(current, (21, -21), .1035064))

    for target, expected in ((.1035064, "FOLLOW_PATH_SUCCEEDED"), (.31, "MANEUVER_SPATIAL_COMPLETION_UNVERIFIED")):
        outcome, proof = run_segments(parts, initial, move, lambda: (stopped, 23),
                                      geometry=WheelGeometry(), xy_tolerance=.02, yaw_tolerance=.15,
                                      terminal_goal=(0., 0., target))
        assert outcome == expected
        assert proof[0]["terminal_orientation_met"] == (outcome == "FOLLOW_PATH_SUCCEEDED")


@pytest.mark.parametrize(("blocked", "complete_route"), [(False, False), (True, False), (False, True)])
@pytest.mark.skipif(not os.environ.get("SIE_STEP80_DDS"), reason="isolated DDS fixture opt-in")
def test_spin_dds_shares_uart_and_checks_live_sweep(tmp_path, blocked, complete_route):
    from contextlib import ExitStack
    from threading import Thread
    import time

    import rclpy
    from geometry_msgs.msg import TwistStamped
    from nav2_msgs.action import FollowPath, Spin
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from sie_ros2.wheel_odometry import WheelGeometry
    from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid
    from tools.diagnostics.step75_6e.controller import Recorder, VELOCITY
    from tools.diagnostics.step80_mock_navigation import FixtureDeparture, MockNavigation
    from tools.diagnostics.step81_spin import ACTION, TOPIC, NativeRotation
    from tools.diagnostics.step80_experience import pose_of, relative

    route_source = os.environ.get("SIE_STEP81_ROUTE")
    if complete_route and route_source is None:
        pytest.skip("Set SIE_STEP81_ROUTE to the verified State 303 extract")
    route = (json.loads(Path(route_source).read_text())["explicit_path"] if complete_route
             else [(0., 0., .1035)])
    requested_yaw = route[0][2]
    scripted_yaw = .14369171302478606 if complete_route else requested_yaw

    rclpy.init()
    node = rclpy.create_node("spin_mock_fixture")
    behavior = rclpy.create_node("behavior_server")
    other = rclpy.create_node("controller_server")
    executor = MultiThreadedExecutor()
    executor.add_node(behavior)
    if complete_route:
        executor.add_node(other)
    pub = behavior.create_publisher(TwistStamped, TOPIC, 10)
    excluded = other.create_publisher(TwistStamped, VELOCITY, 10)
    recorder = Recorder(node, tmp_path)
    recorder.velocity_topic = VELOCITY
    geometry = WheelGeometry()
    mount = dict(translation_xyz_m=(-.225, 0., .43), rpy_rad=(0., 0., 0.))

    def pump(seconds, ready):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            mock.check()
            if ready():
                return True
            rclpy.spin_once(node, timeout_sec=.01)
        return ready()

    def spin(handle):
        end = time.monotonic() + 8.
        initial = mock.odom[0][2]
        assert handle.request.target_yaw == pytest.approx(requested_yaw)
        while time.monotonic() < end:
            if handle.is_cancel_requested:
                handle.canceled()
                return Spin.Result()
            yaw = mock.odom[0][2] - initial
            remaining = scripted_yaw - yaw
            if remaining <= .004:
                handle.succeed()
                return Spin.Result()
            command = TwistStamped()
            command.header.frame_id = "base_link"
            command.header.stamp = behavior.get_clock().now().to_msg()
            command.twist.angular.z = min(.05, remaining / .35)
            pub.publish(command)
            foreign = TwistStamped()
            foreign.header = command.header
            foreign.twist.linear.x = .25
            excluded.publish(foreign)
            time.sleep(.035)
        handle.abort()
        return Spin.Result()

    server = ActionServer(behavior, Spin, ACTION, execute_callback=spin,
                          cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
    follow_server = None
    if complete_route:
        def follow(handle):
            terminal = pose_of(handle.request.path.poses[-1].pose)
            direction = -1 if terminal[0] < 0 else 1
            end = time.monotonic() + 8.
            while time.monotonic() < end:
                if handle.is_cancel_requested:
                    handle.canceled()
                    return FollowPath.Result()
                x, y, _ = relative(mock.map_sample.mapped, terminal)
                distance = math.hypot(x, y)
                if distance < .008:
                    handle.succeed()
                    return FollowPath.Result()
                velocity = direction * min(.1, distance / .45)
                command = TwistStamped()
                command.header.frame_id = "base_link"
                command.header.stamp = other.get_clock().now().to_msg()
                command.twist.linear.x = velocity
                command.twist.angular.z = velocity * 2 * y / distance**2
                excluded.publish(command)
                time.sleep(.035)
            handle.abort()
            return FollowPath.Result()

        follow_server = ActionServer(other, FollowPath, "/follow_path", execute_callback=follow,
                                     cancel_callback=lambda _: CancelResponse.ACCEPT,
                                     callback_group=ReentrantCallbackGroup())
    thread = Thread(target=executor.spin)
    thread.start()
    try:
        with ExitStack() as stack:
            mock = MockNavigation(node, recorder, mount, geometry, stack)
            mock.place((0., 0., 0.), pump)
            rotation = NativeRotation(node, mock.binding, geometry)

            assert pump(2., mock.localization_authority)
            origin = dict(position_m=(-2., -2., 0.), orientation_xyzw=(0., 0., 0., 1.))
            room = dict(width=80, height=80, resolution_m=.05)
            grid = Grid(dict(**room, frame="map", header_stamp_ns=1, origin=origin, data=[0] * 6400))
            recorder.grid = dict(**room, frame="odom", origin_m=origin["position_m"],
                                 orientation_xyzw=origin["orientation_xyzw"], data=[0] * 6400)
            recorder.stale = lambda: []  # Synthetic costmap input for this DDS action test.
            monitor = FixtureDeparture(mock, Footprint([(-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)]), grid)
            injected = False

            def departure(part, expected, stamp, tolerances):
                nonlocal injected
                recorder.grid["stamp_ns"] = node.get_clock().now().nanoseconds
                if not injected and any(row["event"] == "target_delivered" for row in mock.events):
                    if blocked:
                        recorder.grid["data"][40 * 80 + 40] = 254
                    # Hold the newer map sample out of the callback for one
                    # check after a real accepted Spin CVEL.
                    pending, mock.map_sample = mock.map_sample, None
                    try:
                        result = monitor(part, expected, stamp, tolerances)
                        assert monitor.snapshot is not None
                        injected = True
                        return result
                    finally:
                        mock.map_sample = pending
                return monitor(part, expected, stamp, tolerances)

            client = ActionClient(node, FollowPath, "/follow_path") if complete_route else None
            result = mock.follow(client, path(route), pump, start=(0., 0., 0.),
                                 maneuver_config=(.02, .15), rotation=rotation, departure=departure)
            expected = "MANEUVER_DEPARTURE_BLOCKED" if blocked else "FOLLOW_PATH_SUCCEEDED"
            assert injected
            assert result["outcome"] == expected, result
            checked = [json.loads(line) for line in (tmp_path / "spatial_snapshot.jsonl").read_text().splitlines()]
            assert any(row.get("localization_state") == "SNAPSHOT_TIMESTAMP_MISMATCH"
                       and row["refusal"] == (expected if blocked else None) for row in checked)
            assert result["follow_path_terminated"]
            assert result["post_stop_controller"]["mode"] == "STOPPED"
            assert result["accepted_targets"]
            phases = result["maneuvers"]
            initial_epoch = phases[0]["armed_epoch"]
            assert all(right > 0 > left for epoch, (right, left) in
                       zip(result["accepted_target_epochs"], result["accepted_targets"]) if epoch == initial_epoch)
            if complete_route:
                assert [row["direction"] for row in phases] == ["ROTATION", "REVERSE", "FORWARD"]
                assert all(row["post_stop_controller"]["mode"] == "STOPPED" for row in phases)
                assert [row["armed_epoch"] for row in phases] == result["target_epochs"]
                assert phases[0]["rotation_proof"]["heading_error_rad"] > phases[0]["rotation_proof"]["encoder_yaw_quantum_rad"]
                assert phases[1]["continuation_first_command"]["linear_x"] < 0
                assert math.dist(result["settled_pose"][0][:2], route[-1][:2]) <= .02
                assert monitor.footprint.sweep(grid, [(0., 0., 0.), *result["observed_map_trajectory"]]) is None
            assert mock.binding.velocity_source[1] == "/controller_server"
            if not blocked:
                assert result["maneuvers"][0]["rotation_proof"]["signed_progress_rad"] > 0
    finally:
        executor.shutdown()
        thread.join()
        if follow_server is not None:
            follow_server.destroy()
        server.destroy()
        behavior.destroy_node()
        other.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.fixture
def temporal_departure(monkeypatch):
    from dataclasses import replace
    from sie_ros2.wheel_odometry import WheelGeometry
    from tf2_ros import TransformException
    from tools.diagnostics import step80_mock_navigation as fixture
    from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid
    from tools.diagnostics.step76.execution import MAX_AGE_NS

    now = SimpleNamespace(ros=1_000_000_000, mono=2_000_000_000)
    initial = fixture.EncoderPose((0., 0., 0.), now.ros - 20_000_000,
                                  now.mono - 50_000_000, now.mono - 20_000_000, 1)
    raw = dict(frame="odom", stamp_ns=now.ros, width=80, height=80, resolution_m=.05,
               origin_m=(-2., -2., 0.), orientation_xyzw=(0., 0., 0., 1.), data=[0] * 6400)
    grid = Grid(dict(frame="map", header_stamp_ns=1, width=80, height=80, resolution_m=.05,
                     origin=dict(position_m=(-2., -2., 0.), orientation_xyzw=(0., 0., 0., 1.)),
                     data=[0] * 6400))
    journal = []
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now.ros)),
                           tf_buffer=object())
    recorder = SimpleNamespace(phase="rotation", grid=raw, stale=lambda: [],
                               write=lambda name, row: journal.append((name, row)))
    mock = SimpleNamespace(node=node, worker=SimpleNamespace(now=lambda: now.mono, failure=None),
                           placement=1, encoder=initial, map_sample=fixture.SpatialSnapshot(initial, initial.odom, 1),
                           recorder=recorder, localization_authority=lambda: True, geometry=WheelGeometry())
    available = {initial.stamp: initial.odom}

    def tf_pose(_, frame, when):
        if when.nanoseconds not in available:
            raise TransformException("not received yet")
        return available[when.nanoseconds]

    monkeypatch.setattr(fixture, "tf_pose", tf_pose)
    monitor = fixture.FixtureDeparture(mock, Footprint([(-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)]), grid)
    part, = segments(path([(0., 0., .1035064)]), (0., 0., 0.), allow_rotation=True)

    def advance(ns=110_000_000, *, matching_map=False, tf=False, continuity=1):
        now.ros += ns
        now.mono += ns
        mock.encoder = replace(initial, odom=(0., 0., .02736985), stamp=now.ros - 1_000_000,
                               wire_start=now.mono - 36_000_000, receipt=now.mono - 1_000_000,
                               continuity=continuity)
        if matching_map:
            mock.map_sample = fixture.SpatialSnapshot(mock.encoder, mock.encoder.odom, mock.placement)
        if tf:
            available[mock.encoder.stamp] = mock.encoder.odom

    return SimpleNamespace(mock=mock, journal=journal, initial=initial, advance=advance,
                           monitor=monitor, check=lambda: monitor(part, None, None, (.02, .15)),
                           valid_age=MAX_AGE_NS)


def test_spin_uses_previous_coherent_stamp_until_new_tf_arrives(temporal_departure):
    f = temporal_departure
    assert f.check() is None
    f.advance()
    assert f.check() is None
    row = f.journal[-1][1]
    assert row["detail"] == "SNAPSHOT_TIMESTAMP_MISMATCH"
    assert row["snapshot_stamp_ns"] == f.initial.stamp
    assert row["motion_margin_m"] > f.journal[0][1]["motion_margin_m"]
    f.advance(0, matching_map=True)
    assert f.check() is None
    assert f.journal[-1][1]["detail"] == "TF_UNAVAILABLE"
    assert f.monitor.snapshot.encoder.stamp == f.initial.stamp
    f.advance(0, matching_map=True, tf=True)
    assert f.check() is None
    assert f.monitor.snapshot.encoder == f.mock.encoder
    assert f.journal[-1][1]["detail"] == "COHERENT"


def test_spin_refuses_expired_snapshot_even_with_fresh_encoders(temporal_departure):
    f = temporal_departure
    assert f.check() is None
    f.advance(f.valid_age)
    assert f.check() == "MANEUVER_LOCALIZATION_UNAVAILABLE"
    assert f.journal[-1][1]["detail"] == "SNAPSHOT_EXPIRED"
    assert f.monitor.snapshot is None


@pytest.mark.parametrize(("change", "detail"), [
    ("feedback", "ENCODER_FEEDBACK_INVALID"), ("worker", "ENCODER_FEEDBACK_INVALID"),
    ("authority", "LOCALIZATION_AUTHORITY_LOST"), ("placement", "SNAPSHOT_TIMESTAMP_MISMATCH"),
    ("continuity", "SNAPSHOT_TIMESTAMP_MISMATCH"),
])
def test_spin_invalidates_previous_snapshot(temporal_departure, change, detail):
    f = temporal_departure
    assert f.check() is None
    if change == "feedback":
        f.mock.encoder = None
    elif change == "worker":
        f.mock.worker.failure = OSError("feedback lost")
    elif change == "authority":
        f.mock.localization_authority = lambda: False
    elif change == "placement":
        f.mock.placement += 1
    else:
        f.advance(continuity=2)
    assert f.check() == "MANEUVER_LOCALIZATION_UNAVAILABLE"
    assert f.monitor.snapshot is None
    assert f.journal[-1][1]["detail"] == detail


def test_spin_stops_for_new_obstacle_inside_motion_bound(temporal_departure):
    f = temporal_departure
    assert f.check() is None
    f.advance()
    assert f.check() is None
    grid = f.mock.recorder.grid
    # The cell at x=[.30,.35] is outside the uninflated rotation, but
    # inside the envelope while the newer encoder pose is incomplete.
    grid["data"][40 * grid["width"] + 46] = 254
    assert f.check() == "MANEUVER_DEPARTURE_BLOCKED"
    row = f.journal[-1][1]
    assert row["detail"] == "SPATIAL_DEPARTURE_BLOCKED"
    assert row["hits"]["local"]["occupancy"] == 254


def test_reacquired_authority_requires_a_new_coherent_snapshot(temporal_departure):
    f = temporal_departure
    assert f.check() is None
    f.mock.localization_authority = lambda: False
    assert f.check() == "MANEUVER_LOCALIZATION_UNAVAILABLE"
    f.mock.localization_authority = lambda: True
    assert f.check() == "MANEUVER_LOCALIZATION_UNAVAILABLE"
    f.advance(matching_map=True, tf=True)
    assert f.check() is None


def test_previous_complete_pair_can_be_certified_after_the_next_encoder_receipt(temporal_departure):
    f = temporal_departure
    f.advance()
    assert f.monitor.snapshot is None
    assert f.check() is None
    assert f.monitor.snapshot.encoder == f.initial
    assert f.journal[-1][1]["detail"] == "SNAPSHOT_TIMESTAMP_MISMATCH"


@pytest.mark.parametrize(("v", "w"), [(+.2, 0.), (0., .2)])
def test_wrong_continuation_does_not_reach_mock_uart(monkeypatch, v, w):
    from test_step76_unified_uart import Fixture

    fx = Fixture(monkeypatch, supervised=True)
    fx.warm()
    assert fx.owner.rearm()
    assert not fx.owner.offer(fx.velocity(v, w), continuation_sign=-1)
    fx.owner.step()
    assert fx.owner.stop_reason == "MANEUVER_CONTINUATION_WRONG_DIRECTION"
    assert "STOP" in fx.device.operations and "CVEL_V1" not in fx.device.operations
