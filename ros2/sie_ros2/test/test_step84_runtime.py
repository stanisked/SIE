"""Coherent TF joins and a recorded-strategy reproduction on isolated DDS."""

from contextlib import ExitStack
from dataclasses import replace
import hashlib
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

import pytest

from sie.contracts.maneuver import StampedPose
from tools.diagnostics.exploration_mission import ExplorationMission
from tools.diagnostics.step75_6b.recorded_grid import Footprint, Grid
from tools.diagnostics.step80_experience import cost_grid
from tools.diagnostics.step84_space import CoherentSpatialState
from tools.diagnostics.step84_strategy import FrozenGrid, StrategyInput, StrategyProcess, compute_strategy


def feedback(state, stamp, pose=(0., 0., 0.), distance=0., heading=0., reason="VALID"):
    attempt = SimpleNamespace(ros_receipt_ns=stamp, received_ns=stamp, started_ns=stamp-10)
    estimate = SimpleNamespace(pose=SimpleNamespace(x=pose[0], y=pose[1], yaw=pose[2]),
                               distance_travelled=distance, heading_travelled=heading)
    state.feedback(attempt, SimpleNamespace(reason=reason, estimate=estimate))


def test_coherent_pose_prefers_complete_pair_without_refreshing_it():
    state = CoherentSpatialState(350)
    feedback(state, 100)
    feedback(state, 200, (.04, 0., .1), .04, .1)
    available = {100: ((1., 0., 0.), (0., 0., 0.))}

    def lookup(stamp):
        return (*available[stamp], None) if stamp in available else (None, None, "MAP_TF_UNAVAILABLE")

    selected = state.select(250, 250, lookup, authority_valid=True)
    assert selected.pair.encoder.stamp_ns == selected.pair.encoder.receipt_ns == 100
    assert (selected.distance_m, selected.heading_rad) == (.04, .1)
    assert selected.predicate == "MAP_TF_UNAVAILABLE"
    assert state.select(455, 455, lookup, authority_valid=True).predicate == "SNAPSHOT_EXPIRED"
    available[200] = (1.04, 0., .1), (.04, 0., .1)
    latest = state.select(470, 470, lookup, authority_valid=True)
    assert latest.pair.encoder.stamp_ns == 200 and latest.predicate is None


@pytest.mark.parametrize("event", ("DISCONTINUITY", "WRITER_CHANGED", "AUTHORITY_LOST", "INVALID_FEEDBACK"))
def test_a_previous_pose_cannot_survive_invalidated_feedback_or_authority(event):
    state = CoherentSpatialState(350)
    edge = ("map", "odom")
    state.observe_writer(edge, "first")
    feedback(state, 100)
    lookup = lambda _: ((1., 0., 0.), (0., 0., 0.), None)
    assert state.select(101, 101, lookup, authority_valid=True).pair
    if event == "DISCONTINUITY":
        feedback(state, 200, reason="SAMPLE_GAP")
    elif event == "WRITER_CHANGED":
        state.observe_writer(edge, "replacement")
    elif event == "INVALID_FEEDBACK":
        feedback(state, 200, reason="CONTROLLER_FAULT")
    result = state.select(210, 210, lookup, authority_valid=event != "AUTHORITY_LOST")
    assert result.pair is None
    assert state.select(211, 211, lookup, authority_valid=True).pair is None


def test_reconciliation_checks_current_geometry_and_owner_without_map_timestamp_gate():
    origin = (-1., -1., 0.)
    grid = FrozenGrid(40, 40, .05, origin, (0., 0., 0., 1.), (0,) * 1599 + (-1,), 1)
    local = replace(grid, data=(0,) * 1600)
    polygon = ((-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15))
    obs = StampedPose("map", 1, (0., 0., 0.))
    old = StrategyInput(3, b"revision", grid, local, obs, replace(obs, frame="odom"), "boot:0",
                        ("boot", 3, 0), (), frozenset(), frozenset(), frozenset(), frozenset(),
                        False, 1, True, polygon, "lattice", frozenset({"FORWARD"}), .003, .3, .5)
    result = compute_strategy(old)
    assert result.selected is not None
    mission = ExplorationMission(SimpleNamespace(), {}, commands=object(),
                                 footprint=Footprint(polygon))
    unrelated = replace(grid, stamp=10, data=grid.data[:-1] + (100,))
    current = replace(old, grid=unrelated, revision=b"updated", scan_stamp=9,
                      local=replace(local, stamp=9), start=replace(obs, stamp_ns=9))
    assert mission.reconcile_strategy(old, current, result).selected.goal == result.selected.goal
    blocked = list(local.data)
    cell = local.index(.25, 0.)
    blocked[cell[1] * local.width + cell[0]] = 254
    assert mission.reconcile_strategy(old, replace(current, local=replace(local, data=tuple(blocked))), result) is None
    assert mission.reconcile_strategy(old, replace(current, authority=("boot", 4, 1)), result) is None
    assert mission.reconcile_strategy(old, replace(current, continuity="boot:1"), result) is None


def test_incomplete_pose_checks_current_obstacles_with_a_motion_envelope():
    from sie_ros2.wheel_odometry import WheelGeometry
    from tools.diagnostics.step80_experience import spatial_departure
    from tools.diagnostics.step84_space import motion_envelope

    origin = (-1., -1., 0.)
    grid = FrozenGrid(40, 40, .05, origin, (0., 0., 0., 1.), (0,) * 1600, 1)
    data = list(grid.data)
    cell = grid.index(.26, .0)
    data[cell[1] * grid.width + cell[0]] = 254
    local = replace(grid, data=tuple(data))
    pose = 0., 0., 0.
    body = Footprint(((-.2, -.15), (.2, -.15), (.2, .15), (-.2, .15)))
    state = CoherentSpatialState(350_000_000)
    feedback(state, 1_000_000_000)
    feedback(state, 1_100_000_000, (0., 0., .2), distance=.03, heading=.2)
    selected = state.select(
        1_100_000_100, 1_100_000_100,
        lambda stamp: (pose, pose, None) if stamp == 1_000_000_000 else (None, None, "MAP_TF_UNAVAILABLE"),
        authority_valid=True)
    margin = motion_envelope(selected, body, WheelGeometry(), 1_100_000_100)
    assert margin > .07
    assert spatial_departure(body, grid, local, (pose,), (pose,), margin=.003)["local"] is None
    blocked = spatial_departure(body, grid, local, (pose,), (pose,), margin=.003, carried_motion=margin)
    assert blocked["local"]["occupancy"] == 254


def test_live_scan_tf_can_finish_after_the_observer_timeout():
    from tools.diagnostics.exploration_mission import LOCAL_COSTMAP

    now = time.time_ns()
    stamp = now - 60_000_000
    check = SimpleNamespace(
        coherent_spatial=object(), get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now)),
        grid_receipt_s={LOCAL_COSTMAP: time.monotonic()},
        scans={stamp: {"input_tf": "MISSING_WITHIN_TIMEOUT", "receipt_monotonic_ns": time.monotonic_ns()}},
        tf_buffer=SimpleNamespace(can_transform=lambda *args: args[-1].nanoseconds == stamp))
    mission = ExplorationMission(check, {}, commands=object())
    assert mission.current_obstacle_stamp(SimpleNamespace(stamp=now)) == stamp
    check.scans[stamp]["receipt_monotonic_ns"] -= 500_000_000
    assert mission.current_obstacle_stamp(SimpleNamespace(stamp=now)) is None
    assert mission.obstacle_predicate == "SCAN_EXPIRED"


def test_cancel_is_processed_while_strategy_result_is_pending():
    from tools.diagnostics.step77_4_motion import OperatorCancel

    def cancel():
        raise OperatorCancel("OPERATOR_CANCELLED")

    mission = ExplorationMission(SimpleNamespace(), {}, commands=SimpleNamespace(poll=cancel))
    mission.authorized = True
    mission.strategy_inflight = object()

    def must_not_evaluate():
        pytest.fail("A pending decision was evaluated after cancellation")

    mission.next_goal = must_not_evaluate
    with pytest.raises(OperatorCancel):
        mission.read(lambda _, check: check(), "")


def recorded_input():
    path = Path(os.environ["SIE_STEP84_EVIDENCE"])
    manifest = (path / "SHA256SUMS.txt").read_bytes()
    assert hashlib.sha256(manifest).hexdigest() == "174161bf4561ac96097ed4f07767d8e425478e13d62cd158c59ceacd2d2c2548"
    for line in manifest.decode().splitlines():
        digest, filename = line.split("  ", 1)
        assert hashlib.sha256((path / filename).read_bytes()).hexdigest() == digest
    read = lambda name: json.loads((path / name).read_text())
    grid = FrozenGrid.from_grid(Grid(read("unified_occupancy_grid.json")))
    local = FrozenGrid.from_grid(cost_grid(read("local_costmap.json")))
    # Start of mission 9. Use the retained startup local grid in the same
    # location. Receipt intervals below are synthetic measurements.
    pose = StampedPose("map", grid.stamp, (0., 0., 0.))
    polygon = read("robot_geometry_footprint_v2.json")["physical_footprint"]["vertices_xy_m"]
    return StrategyInput(
        1, hashlib.sha256(repr(grid.data).encode()).digest(), grid, local, pose, replace(pose, frame="odom"),
        "recorded:0", ("recorded", 0, 0), (), frozenset(), frozenset(), frozenset(), frozenset(),
        False, local.stamp, True, tuple(map(tuple, polygon)), "lattice",
        frozenset({"FORWARD", "REVERSE", "ARC_LEFT", "FRONTIER_DEPARTURE", "RETURN"}), .0031073553, .3, .5)


def slow_strategy(snapshot):
    began = time.monotonic_ns()
    while time.monotonic_ns() - began < 650_000_000:
        pass
    return replace(compute_strategy(snapshot), duration_ns=time.monotonic_ns() - began)


@pytest.mark.skipif(not os.environ.get("SIE_STEP84_EVIDENCE"), reason="requires original ninth mission evidence")
def test_recorded_strategy_handoff_preserves_selection():
    snapshot = recorded_input()
    expected = compute_strategy(snapshot)
    assert expected.selected is not None
    with ExitStack() as stack:
        worker = StrategyProcess()
        stack.callback(worker.close)
        worker.submit(snapshot)
        deadline = time.monotonic() + 25  # Test failure budget only.
        result = None
        while result is None and time.monotonic() < deadline:
            time.sleep(.005)
            result = worker.poll()
        assert result is not None
        assert (result.selected, result.proxy) == (expected.selected, expected.proxy)


@pytest.mark.skipif(not (os.environ.get("SIE_STEP80_DDS") and os.environ.get("SIE_STEP84_EVIDENCE")),
                    reason="isolated DDS with recorded mission geometry")
def test_slow_strategy_keeps_dds_odom_scan_feedback_and_stop_responsive(tmp_path):
    from threading import Timer

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from sie_ros2.wheel_odometry import WheelGeometry
    from tools.diagnostics.step75_6e.controller import Recorder, VELOCITY
    from tools.diagnostics.step80_mock_navigation import MockNavigation
    from tools.diagnostics.step77_4_motion import LineCommands, OperatorCancel

    snapshot = recorded_input()
    rclpy.init()
    node = rclpy.create_node("step84_timing_probe")
    recorder = Recorder(node, tmp_path)
    recorder.velocity_topic = VELOCITY
    arrivals = {"odom": [], "scan": [], "map_pair": [], "scan_tf": []}
    first = {}
    geometry = WheelGeometry()

    def odom(message):
        arrivals["odom"].append(time.monotonic_ns())
        first["odom_stamp"] = Time.from_msg(message.header.stamp)

    def scan(message):
        arrivals["scan"].append(time.monotonic_ns())
        first["scan_stamp"] = Time.from_msg(message.header.stamp)

    node.create_subscription(Odometry, "/odom", odom, 10)
    node.create_subscription(LaserScan, "/sie/lidar/scan_raw", scan, qos_profile_sensor_data)

    def pump(seconds, ready):
        deadline = time.monotonic() + seconds
        while not ready() and time.monotonic() < deadline:
            mock.check()
            rclpy.spin_once(node, timeout_sec=.005)
            for subject, frame, target in (("odom_stamp", "map", "base_link"),
                                           ("scan_stamp", "odom", "ld19_sensor")):
                stamp = first.get(subject)
                if stamp and node.tf_buffer.can_transform(frame, target, stamp):
                    arrivals["map_pair" if subject == "odom_stamp" else "scan_tf"].append(time.monotonic_ns())
                    first.pop(subject, None)
        return ready()

    def issue_stop(write_end, requests):
        requests.append(time.monotonic_ns())
        os.write(write_end, b"STOP\n")

    def commanded_stop():
        if len(verified_stops) == len(requests) == expected_stops:
            return True
        try:
            commands.poll()
        except OperatorCancel:
            mock.worker.request_stop("OPERATOR_STOP")
            mock.worker.step()
            if mock.worker.drive_state() == ("STOPPED", "OPERATOR_STOP"):
                verified_stops.append(time.monotonic_ns())
                return True
        return False

    def stats(markers):
        intervals = [(b-a)/1e6 for a, b in zip(markers, markers[1:])]
        return dict(count=len(markers), max_gap_ms=max(intervals, default=None))

    try:
        with ExitStack() as stack:
            worker = StrategyProcess(slow_strategy)
            stack.callback(worker.close)
            mount = dict(translation_xyz_m=(-.225, 0., .43), rpy_rad=(0., 0., 0.))
            mock = MockNavigation(node, recorder, mount, geometry, stack)
            mock.prepare_startup(pump, 3.)
            assert pump(3., lambda: all(len(v) >= 3 for v in arrivals.values()))
            assert mock.worker.claim() is not False
            read_end, write_end = os.pipe()
            stack.callback(os.close, read_end)
            stack.callback(os.close, write_end)
            commands = LineCommands(read_end)
            requests, verified_stops = [], []
            expected_stops = 1
            baseline_prev = {name: values[-1] for name, values in arrivals.items()}
            begin_base = time.monotonic_ns()
            baseline_stop = Timer(.25, issue_stop, args=(write_end, requests))
            baseline_stop.start()
            baseline = slow_strategy(snapshot)
            end_base = time.monotonic_ns()
            baseline_stop.join()
            assert commanded_stop()
            baseline_stop_ack_ms = (time.monotonic_ns() - requests[-1]) / 1e6
            assert not any(begin_base < t < end_base for t in arrivals["odom"])
            assert pump(3., lambda: all(values[-1] > end_base for values in arrivals.values()))
            baseline_gaps = {key: (next(t for t in values if t > end_base) - baseline_prev[key]) / 1e6
                             for key, values in arrivals.items()}
            begin = time.monotonic_ns()
            worker.submit(snapshot)
            expected_stops = 2
            candidate_stop = Timer(.25, issue_stop, args=(write_end, requests))
            candidate_stop.start()
            assert pump(5., commanded_stop)
            stopped = time.monotonic_ns()
            candidate_stop.join()
            stop_requested = requests[-1]
            assert mock.worker.drive_state() == ("STOPPED", "OPERATOR_STOP")
            result = None

            def done():
                nonlocal result
                if result is None:
                    result = worker.poll()
                return result is not None

            assert pump(25., done)
            end = time.monotonic_ns()
            assert result.selected == baseline.selected
            sample = {key: stats([t for t in values if begin < t < end]) for key, values in arrivals.items()}
            assert stopped < end
            assert all(sample[key]["count"] >= 3 for key in sample)
            encoder_receipts = [r["attempt"]["received_ns"] for r in mock.events if r["event"] == "sample"]
            measurements = dict(
                case="recorded_ninth_start_with_650ms_cpu_stress", baseline_compute_ms=baseline.duration_ns/1e6,
                baseline_no_callback_ms=(end_base-begin_base)/1e6, baseline_callback_gap_ms=baseline_gaps,
                candidate_compute_ms=result.duration_ns/1e6, baseline_stop_ack_ms=baseline_stop_ack_ms,
                baseline_encoder=stats([t for t in encoder_receipts if begin_base < t < end_base]),
                candidate_encoder=stats([t for t in encoder_receipts if begin < t < end]),
                candidate_callback_stats=sample, candidate_selected_ms=(end-begin)/1e6,
                candidate_stop_ack_ms=(stopped-stop_requested)/1e6)
            print(json.dumps(measurements, sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
