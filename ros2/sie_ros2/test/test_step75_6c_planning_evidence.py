"""Regression tests for fresh native TF support and stationary goal candidates."""
import math
from pathlib import Path
import sys

import pytest

DIAGNOSTICS = Path(__file__).resolve().parents[3] / "tools" / "diagnostics"
sys.path.insert(0, str(DIAGNOSTICS))
from step75_6b.recorded_grid import Footprint, Grid
from step75_6c.planning_evidence import NS, fresh, localization_support, pose_change, stationary_goals


def grid(room):
    width = 60
    return Grid({
        "width": width, "height": width, "resolution_m": 0.05, "frame": "map", "header_stamp_ns": 1,
        "origin": {"position_m": [0, 0, 0], "orientation_xyzw": [0, 0, 0, 1]},
        "data": [0 if room(x, y) else -1 for y in range(width) for x in range(width)],
    })


@pytest.fixture
def footprint():
    return Footprint([[0.034, 0.160], [-0.2645, 0.160], [-0.2645, -0.160], [0.034, -0.160]])


@pytest.mark.parametrize("stamp", [0, NS - 1, 2 * NS + 1])
def test_missing_stale_or_future_pose_refused(stamp):
    assert not fresh(2 * NS, stamp, NS)


def test_usable_stamp_includes_exact_maximum_age():
    assert fresh(2 * NS, NS, NS)


def test_localization_requires_exact_native_wheel_receipt_and_bracketing_map_tf():
    t = 10 * NS
    assert localization_support(t, {t - 1}, {t - 1, t + 1}) is None
    assert localization_support(t, {t}, {t - 1}) is None
    assert localization_support(t, {t}, {t + 1}) is None
    assert localization_support(t, {t}, {t - NS - 1, t + 1}) is None
    assert localization_support(t, {t}, {t - 20, t + 10}) == [t - 20, t + 10]
    assert localization_support(t, {t}, {t}) == [t, t]


def test_stationary_candidates_keep_start_yaw_and_clear_entire_sweep(footprint):
    source = grid(lambda x, y: 11 <= x < 50 and 10 <= y < 49)
    start = (1.5, 1.5, math.pi / 4)
    goals = stationary_goals(source, footprint, start)
    assert len(goals) == 6
    for goal in goals:
        assert goal[2] == start[2]
        assert math.dist(goal[:2], start[:2]) >= 0.25
        assert footprint.sweep(source, [start, goal]) is None


def test_stationary_unknown_or_insufficient_coverage_refuses(footprint):
    start = (1.5, 1.5, 0)
    assert stationary_goals(grid(lambda x, y: False), footprint, start) == []
    small = grid(lambda x, y: 24 <= x <= 32 and 26 <= y <= 33)
    assert footprint.blocked(small, start) is None
    assert stationary_goals(small, footprint, start) == []


def test_pose_change_uses_wrapped_yaw_and_cell_scale():
    start = (0, 0, math.radians(179.5))
    assert not pose_change(start, (0, 0, math.radians(-179.5)), 0.05)
    assert pose_change(start, (0, 0, math.radians(-177)), 0.05)
    assert pose_change(start, (0.026, 0, start[2]), 0.05)


def test_live_tf_checkpoint_defers_partial_and_unresolved_receipts(tmp_path):
    from collections import defaultdict
    from types import SimpleNamespace

    pytest.importorskip("rclpy")
    from step75_5a_slam import Check, MAP_EDGE, MAPPER, ODOM_EDGE

    endpoint = "ab" * 16
    journal = tmp_path / "tf_receipts.txt"
    journal.write_text(f'TF_RECEIPT /tf {endpoint} 123 "map" "odom"\nTF_RECEIPT /tf')
    refusals = []
    observer = SimpleNamespace(
        evidence=tmp_path, tf_endpoints=defaultdict(dict), edge_gids=defaultdict(set),
        tf_conflicted_endpoints=set(), tf_pending_receipts=defaultdict(set), tf_observed_stamps={ODOM_EDGE: {124}},
        edge_owners=defaultdict(set), tf_attributed_stamps=defaultdict(set), refuse=refusals.append,
    )
    observer.attribute_tf = Check.attribute_tf.__get__(observer)
    observer.finish_tf_attribution = Check.finish_tf_attribution.__get__(observer)
    Check.reconcile_native_tf(observer, final=False)
    assert not refusals
    assert not observer.tf_attributed_stamps[MAP_EDGE]
    assert observer.tf_pending_receipts["/tf", MAP_EDGE, endpoint] == {123}

    observer.tf_endpoints["/tf"][endpoint] = MAPPER
    Check.reconcile_native_tf(observer, final=False)
    assert observer.tf_attributed_stamps[MAP_EDGE] == {123}
    assert not refusals

    with pytest.raises(ValueError):
        Check.reconcile_native_tf(observer)
    journal.write_text(f'TF_RECEIPT /tf {endpoint} 123 "map" "odom"\n')
    Check.reconcile_native_tf(observer)
    assert refusals == [f"TF_RECEIPT_COVERAGE_INCOMPLETE:{ODOM_EDGE}"]
