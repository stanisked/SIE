"""Mock command execution, with no ROS or serial requirements."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from tools.diagnostics.step76 import execution, fixture

ROOT = Path(__file__).resolve().parents[3]
T0 = 5_000_000_000


@pytest.fixture
def geo():
    return fixture.geometry_from_checkout(ROOT)


def sample(v=0., w=0., *, offset=0, source_skew=0):
    t = T0 + offset
    return execution.Velocity(v, w, t + source_skew, t, t)


def exercise(geometry, v=.2, w=.4):
    drive = execution.Recorder(geometry)
    assert drive.observe_encoder_odometry(sample())
    assert drive.offer(sample(v, w))
    return drive


@pytest.mark.parametrize(("v", "w", "right", "left"), [
    (.2, 0., .2, .2), (.2, .4, .258, .142), (.2, -.4, .142, .258),
    (0., .4, .058, -.058), (-.2, 0., -.2, -.2), (0., 0., 0., 0.),
])
def test_velocity_conversion_and_signs(geo, v, w, right, left):
    targets = execution.wheel_targets(geo, v, w)
    assert (targets.right_m_s, targets.left_m_s) == pytest.approx((right, left))
    r, l = geo.wheel_displacements(targets.right_ticks_s, targets.left_ticks_s)
    assert (r, l) == pytest.approx((right, left))
    assert targets.right_rad_s * geo.effective_right_wheel_diameter_m / 2 == pytest.approx(right)
    assert targets.left_rad_s * geo.effective_left_wheel_diameter_m / 2 == pytest.approx(left)


@pytest.mark.parametrize(("command", "reason"), [
    (sample(.1, offset=1, source_skew=1), "SOURCE_VELOCITY_STALE_OR_FUTURE"),
    (sample(.1, offset=1, source_skew=-execution.MAX_AGE_NS), "SOURCE_VELOCITY_STALE_OR_FUTURE"),
    (sample(float("nan"), offset=1), "INVALID_VELOCITY_OR_CLOCK"),
    (sample(.1), "COMMAND_OUT_OF_ORDER"),
])
def test_rejected_command_clears_previous_target(geo, command, reason):
    drive = exercise(geo)
    assert drive.tick(T0).intent == "WHEEL_TARGET"
    assert not drive.offer(command)
    stopped = drive.tick(T0 + 1)
    assert (stopped.intent, stopped.reason) == ("STOP", reason)
    assert stopped.wheel_targets.right_m_s == stopped.wheel_targets.left_m_s == 0


def test_transport_recovery_cannot_replay_target(geo):
    drive = exercise(geo)
    assert drive.tick(T0).mock_delivered
    drive.link_up = False
    refused = drive.tick(T0 + 1)
    assert (refused.intent, refused.reason, refused.mock_delivered) == ("STOP", "MOCK_LINK_LOST", False)
    drive.link_up = True
    assert not drive.offer(sample(.3, offset=2))
    stop = drive.tick(T0 + 2)
    assert stop.intent == "STOP" and stop.mock_delivered and not stop.physical_stop_verified


def test_stop_overrides_queued_motion_and_link_loss(geo):
    drive = exercise(geo)
    drive.link_up = False
    drive.tick(T0)
    drive.stop()
    assert not drive.offer(sample(.1, offset=1))
    assert drive.tick(T0 + 1).reason == "STOP_REQUESTED"


def test_elapsed_source_age_consumes_monotonic_lease(geo):
    drive = execution.Recorder(geo)
    assert drive.observe_encoder_odometry(sample())
    assert drive.offer(sample(.2, source_skew=-execution.MAX_AGE_NS+2))
    assert drive.tick(T0+1).intent == "WHEEL_TARGET"
    assert drive.tick(T0+2).reason == "COMMAND_EXPIRED"


def test_sample_from_future_monotonic_receipt_cannot_drive(geo):
    drive = execution.Recorder(geo)
    assert drive.observe_encoder_odometry(sample())
    assert drive.offer(sample(.2, offset=100))
    assert drive.tick(T0).reason == "COMMAND_RECEIPT_IN_FUTURE"


def test_missing_feedback_and_feedback_age(geo):
    drive = execution.Recorder(geo)
    assert drive.offer(sample(.2))
    assert drive.tick(T0).reason == "ENCODER_ODOMETRY_EXPIRED_OR_MISSING"
    drive = exercise(geo)
    assert drive.offer(sample(.2, offset=1))
    assert drive.tick(T0 + execution.MAX_AGE_NS).reason == "ENCODER_ODOMETRY_EXPIRED_OR_MISSING"


def test_fixture_uses_live_odometry_only_as_read_only_input(tmp_path, monkeypatch):
    stamp = T0 - 20_000_000
    monkeypatch.setattr(fixture.time, "monotonic_ns", lambda: T0)
    recorder = SimpleNamespace(
        latest_odometry=(0., 0., stamp, T0, T0),
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=T0))),
        records=[dict(linear_x=0., angular_z=0., header_stamp_ns=stamp, header_frame_id="base_link",
                      receipt_ros_ns=T0, receipt_monotonic_ns=T0)],
    )
    fixture.record_live(tmp_path, ROOT, recorder)
    report = json.loads((tmp_path / "step76_mock_execution.json").read_text())
    assert report["result"] == "PASS"
    assert report["transport"] == "IN_MEMORY_ONLY"
    assert report["odometry_input"] == "LIVE_ENCODER_DERIVED_ODOM"
    assert report["request_input"] == "SYNTHETIC_OFF_ROS"
    assert not report["navigation_admitted"] and not report["powered_motion_authorized"]
    target, stop = report["motor_off_trace"]
    assert target["encoder_derived_wheel_rates"]["right_ticks_s"] == 0.
    assert target["wheel_targets"]["right_m_s"] > target["wheel_targets"]["left_m_s"] > 0.
    assert stop["intent"] == "STOP"
    assert report["controller_zero_replay"]["receipt_time_model"]["intent"] == "ZERO"


def test_fixture_refuses_moving_feedback(tmp_path):
    with pytest.raises(RuntimeError, match="ODOMETRY_NOT_STATIONARY"):
        fixture.record_live(tmp_path, ROOT, SimpleNamespace(latest_odometry=(.01, 0., T0, T0, T0)))
    assert not list(tmp_path.iterdir())
