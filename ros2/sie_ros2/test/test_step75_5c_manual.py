"""Manual diagnostic evidence and operator transitions without hardware."""
import json
import math
from types import SimpleNamespace as Obj

import pytest

from tools.diagnostics import step75_5c_manual as manual


def vec(x=0.0, y=0.0, z=0.0):
    return Obj(x=x, y=y, z=z)


def pose(x=0.0, yaw=0.0):
    return Obj(position=vec(x), orientation=Obj(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))


def header(stamp, frame):
    return Obj(stamp=Obj(sec=0, nanosec=stamp), frame_id=frame)


def odom(stamp, x=0.0, yaw=0.0, speed=0.0, turn=0.0):
    return Obj(header=header(stamp, "odom"), child_frame_id="base_link", pose=Obj(pose=pose(x, yaw)),
               twist=Obj(twist=Obj(linear=vec(speed), angular=vec(z=turn))))


def grid(evidence, stamp, data):
    metadata = {
        "header_stamp_ns": stamp, "frame": "map", "resolution_m": 0.05, "width": 3, "height": 1,
        "cells_by_occupancy": {value: data.count(value) for value in set(data)},
    }
    assert evidence.occupancy_grid(Obj(info=Obj(origin=pose()), data=data), metadata) is None


def test_manual_odom_requires_finite_increasing_samples_and_stationary_endpoints(tmp_path):
    evidence = manual.ManualEvidence(tmp_path)
    assert evidence.odometry(odom(1, speed=1), 1) == "MANUAL_STATIONARY_PHASE_MOVEMENT"
    evidence.enter(manual.INITIAL, "start")
    assert evidence.odometry(odom(1), 1) is None
    assert evidence.odometry(odom(2), 2_000_000_001) is None
    assert evidence.stationary_ready(2_010_000_001)
    assert not evidence.stationary_ready(2_500_000_001)
    evidence.enter(manual.FORWARD, "GO")
    assert evidence.odometry(odom(3, x=0.5, speed=0.1), 2_020_000_001) is None
    assert evidence.odometry(odom(3, speed=0.2), 2_030_000_001) == "MANUAL_ODOMETRY_NOT_INCREASING"
    assert evidence.odometry(odom(4, speed=math.nan), 2_030_000_001) == "MANUAL_ODOMETRY_NONFINITE_OR_INVALID"
    evidence.enter(manual.TURNS, "TURN")
    assert evidence.odometry(odom(5, x=0.5, yaw=0.5, turn=0.2), 2_040_000_001) is None
    evidence.enter(manual.FINAL, "DONE")
    assert evidence.odometry(odom(6, turn=0.2), 2_050_000_001) == "MANUAL_STATIONARY_PHASE_MOVEMENT"


@pytest.mark.parametrize(("map_values", "pose_stamp", "refusal"), [
    ([0, 0, 100], 20, None),
    ([0, -1, -1], 20, "MANUAL_KNOWN_MAP_COVERAGE_INCREASE_NOT_OBSERVED"),
    ([0, 0, 100], 10, "MANUAL_SCAN_STAMPED_LOCALIZATION_MISSING"),
])
def test_evaluation_preserves_trajectories_and_both_maps(tmp_path, map_values, pose_stamp, refusal):
    evidence = manual.ManualEvidence(tmp_path)
    evidence.enter(manual.INITIAL, "start")
    grid(evidence, 10, [0, -1, -1])
    evidence.initial_grid = evidence.latest_grid
    evidence.enter(manual.FORWARD, "GO")
    assert evidence.odometry(odom(20, x=1, speed=0.1), 1) is None
    move = Obj(translation=vec(1), rotation=pose().orientation)
    assert evidence.scanned_map_pose(20, manual.FORWARD, move) is None
    assert evidence.mapper_pose(Obj(header=header(pose_stamp, "map"),
                                    pose=Obj(pose=pose(1), covariance=[0.0] * 36))) is None
    evidence.enter(manual.TURNS, "TURN")
    assert evidence.odometry(odom(30, x=1, yaw=0.5, turn=0.2), 2) is None
    assert evidence.scanned_map_pose(30, manual.TURNS, move) is None
    evidence.enter(manual.FINAL, "DONE")
    evidence.finish_cutoff_ns = 30
    grid(evidence, 30, [0, 0, 0])
    assert evidence.final_grid is None
    grid(evidence, 40, map_values)
    evidence.complete = True
    scans = {stamp: {"phase": phase, "input_tf": "AVAILABLE", "map_tf": True}
             for stamp, phase in [(20, manual.FORWARD), (30, manual.TURNS)]}
    reasons = []
    summary = evidence.write(scans, reasons)
    assert reasons == ([refusal] if refusal else [])
    assert summary["manual_scan_tf_by_phase"][manual.TURNS]["scan_time_full_chain"] == 1
    assert json.loads((tmp_path / "initial_occupancy_grid.json").read_text())["data"] == [0, -1, -1]
    assert json.loads((tmp_path / "final_occupancy_grid.json").read_text())["data"] == map_values
    assert len((tmp_path / "manual_map_trajectory.jsonl").read_text().splitlines()) == 2


def test_operator_protocol_uses_fresh_stationary_endpoints_and_records_phases(tmp_path, monkeypatch):
    evidence = manual.ManualEvidence(tmp_path)
    check = Obj(manual=evidence, pose_stamps={10})
    commands = iter(("GO\n", "TURN\n", "DONE\n"))
    monkeypatch.setattr(manual.select, "select", lambda *_: ([manual.sys.stdin], [], []))
    monkeypatch.setattr(manual.sys, "stdin", Obj(readline=lambda: next(commands)))
    monkeypatch.setattr(manual.time, "monotonic_ns", lambda: 5_000_000_000)

    def pump(_, condition, reason):
        if reason == "MANUAL_STATIONARY_BASELINE_TIMEOUT":
            grid(evidence, 10, [0, -1, -1])
            evidence.scanned_map_pose(11, manual.INITIAL, Obj(translation=vec(), rotation=pose().orientation))
            assert evidence.odometry(odom(12), 1_000_000_000) is None
            assert evidence.odometry(odom(13), 5_000_000_000) is None
        elif reason == "MANUAL_STATIONARY_FINISH_TIMEOUT":
            assert evidence.odometry(odom(30), 1_000_000_000) is None
            assert evidence.odometry(odom(31), 5_000_000_000) is None
            grid(evidence, 32, [0, 0, 100])
        assert condition()

    manual.run_operator_phases(check, pump)
    assert [event["phase"] for event in evidence.events] == [
        manual.INITIAL, manual.FORWARD, manual.TURNS, manual.FINAL,
    ]
    assert evidence.complete


def test_v2_operator_records_single_route_without_a_map_growth_requirement(tmp_path, monkeypatch):
    evidence = manual.ManualEvidence(tmp_path, free_route=True)
    check = Obj(manual=evidence, pose_stamps={10})
    commands = iter(("DONE\n",))
    monkeypatch.setattr(manual.select, "select", lambda *_: ([manual.sys.stdin], [], []))
    monkeypatch.setattr(manual.sys, "stdin", Obj(readline=lambda: next(commands)))
    monkeypatch.setattr(manual.time, "monotonic_ns", lambda: 5_000_000_000)
    move = Obj(translation=vec(), rotation=pose().orientation)

    def pump(seconds, condition, reason):
        if reason == "MANUAL_STATIONARY_BASELINE_TIMEOUT":
            grid(evidence, 10, [0, -1, -1])
            evidence.scanned_map_pose(11, manual.INITIAL, move)
            assert evidence.odometry(odom(11, yaw=.2, turn=.2), 500_000_000) is None
            assert evidence.odometry(odom(12), 1_000_000_000) is None
            assert evidence.odometry(odom(13), 5_000_000_000) is None
        elif reason == "MANUAL_STATIONARY_FINISH_TIMEOUT":
            grid(evidence, 21, [0, 0, 0])
            assert evidence.odometry(odom(28, yaw=.4, turn=.1), 500_000_000) is None
            assert evidence.final_grid is None and evidence.finish_cutoff_ns == 28
            assert evidence.odometry(odom(30, yaw=.5), 1_000_000_000) is None
            assert evidence.odometry(odom(31, yaw=.5), 5_000_000_000) is None
            grid(evidence, 32, [0, -1, -1])
        else:
            assert seconds is None
            if evidence.phase == manual.FREE_ROUTE:
                assert evidence.odometry(odom(20, yaw=.5, turn=.2), 5_000_000_000) is None
                assert evidence.scanned_map_pose(20, manual.FREE_ROUTE, move) is None
                assert evidence.mapper_pose(Obj(header=header(20, "map"),
                                                pose=Obj(pose=pose(yaw=.5), covariance=[0.] * 36))) is None
        assert condition()

    manual.run_operator_phases(check, pump)
    assert [event["phase"] for event in evidence.events] == [manual.INITIAL, manual.FREE_ROUTE, manual.FINAL]
    assert evidence.events[1]["operator_action"] == "initial_map_ready"
    reasons = []
    report = evidence.write({20: {"phase": manual.FREE_ROUTE, "input_tf": "AVAILABLE", "map_tf": True}}, reasons)
    assert reasons == []
    assert report["manual_route_motion_samples"] == report["manual_verified_motion_slam_poses"] == 1
    assert report["manual_known_cells_delta"] == 0
    assert json.loads((tmp_path / "final_occupancy_grid.json").read_text())["data"] == [0, -1, -1]
