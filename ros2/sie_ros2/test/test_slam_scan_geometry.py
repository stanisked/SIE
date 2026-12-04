import math
from types import SimpleNamespace

import pytest

from tools.diagnostics.slam_scan_geometry import BEAM_COUNT, TF_QUEUE_SIZE, slam_scan


def source(count):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="ld19_sensor", stamp=123),
        angle_min=0.0, angle_max=math.tau, angle_increment=math.tau / (count - 1),
        range_min=0.02, range_max=12.0, scan_time=0.1, time_increment=0.1 / (count - 1),
        ranges=[math.nan] * count, intensities=[math.nan] * count,
    )


@pytest.mark.parametrize("count", (500, 501, 502, 503, 504, 507))
def test_recorded_geometry_shapes_with_synthetic_returns(count):
    scan = source(count)
    scan.ranges[0], scan.ranges[-1] = 0.6, 2.0
    scan.ranges[173], scan.intensities[173] = 1.0, 248.0
    adjusted = slam_scan(scan)
    assert adjusted.header is scan.header
    assert adjusted.scan_time == scan.scan_time
    assert adjusted.time_increment == 0
    assert len(adjusted.ranges) == BEAM_COUNT
    assert adjusted.ranges[0] == 0.6 and adjusted.ranges[-1] == 2.0
    slot = adjusted.ranges.index(1.0)
    assert abs(slot * adjusted.angle_increment - 173 * scan.angle_increment) <= adjusted.angle_increment / 2
    assert adjusted.intensities[slot] == 248.0
    assert sum(math.isfinite(value) for value in adjusted.ranges) == 3
    assert len(scan.ranges) == count


def test_collision_retains_nearer_range_and_its_intensity():
    scan = source(507)
    scan.ranges[42:44] = [2.0, 0.5]
    scan.intensities[42:44] = [120.0, 240.0]
    adjusted = slam_scan(scan)
    assert adjusted.ranges[42] == 0.5
    assert adjusted.intensities[42] == 240.0
    assert 2.0 not in adjusted.ranges


def test_unknown_does_not_make_synthetic_free_space():
    scan = source(501)
    scan.ranges[:7] = [math.nan, math.inf, -math.inf, 0.0, 0.02, 12.0, 20.0]
    assert all(math.isnan(value) for value in slam_scan(scan).ranges)
    scan.angle_increment *= 2
    with pytest.raises(ValueError, match="UNSUPPORTED_LD19_SCAN_GEOMETRY"):
        slam_scan(scan)


def test_measured_tf_wait_and_missing_tf_model():
    # A queue entry lives until matching TF, native timeout or displacement.
    def replay(depth, delay):
        pending, accepted = [], []
        events = [(0.0, "scan", 0), (0.097, "scan", 1), (0.194, "scan", 2)]
        if delay is not None:
            events.append((delay, "tf", 0))
        for _, event, stamp in sorted(events + [(0.2, "timeout", 0)]):
            if event == "scan":
                pending.append(stamp)
                pending = pending[-depth:]
            elif stamp in pending:
                pending.remove(stamp)
                if event == "tf":
                    accepted.append(stamp)
        return accepted

    assert replay(1, 0.152) == []
    assert replay(TF_QUEUE_SIZE, 0.152) == [0]
    assert replay(TF_QUEUE_SIZE, 0.199) == [0]
    assert replay(TF_QUEUE_SIZE, None) == []
    assert replay(TF_QUEUE_SIZE, 0.201) == []


def test_pi_4jvqp6_recorded_header_geometry():
    # The first scan in scan_timing.jsonl, with synthetic obstacle ranges.
    scan = source(502)
    scan.angle_max = 6.2831854820251465
    scan.angle_increment = 0.012541288509964943
    scan.range_min = 0.019999999552965164
    scan.range_max = 25.0
    scan.ranges[30:34] = [1.0, 13.0, 25.0, math.inf]
    adjusted = slam_scan(scan)
    assert adjusted.header is scan.header
    assert (adjusted.range_min, adjusted.range_max) == (scan.range_min, 25.0)
    assert [value for value in adjusted.ranges if math.isfinite(value)] == [1.0, 13.0]


@pytest.mark.parametrize("limits", ((-0.02, 25.0), (0.02, math.inf), (math.nan, 25.0), (25.0, 25.0)))
def test_invalid_range_limits(limits):
    scan = source(502)
    scan.range_min, scan.range_max = limits
    with pytest.raises(ValueError, match="INVALID_LD19_RANGE_LIMITS"):
        slam_scan(scan)
