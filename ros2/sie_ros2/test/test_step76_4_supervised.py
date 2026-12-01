"""Firmware and host transition evidence with an offline moving encoder stub."""
from types import SimpleNamespace

import pytest

from test_step76_motor_off_v16 import Device
from test_step76_unified_uart import Fixture
from tools.diagnostics.step76 import qualify_unified as live
from tools.diagnostics.step76.motor_off_v16 import validate_v16_state
from tools.diagnostics.step76.execution import Velocity, wheel_targets
from tools.diagnostics.step76.unified_uart import REVERSAL_REASON, firmware_targets
from sie_ros2.wheel_odometry import WheelGeometry


class MovingDevice(Device):
    def __init__(self):
        super().__init__()
        self.positions = list(self.totals)

    def advance(self, seconds):
        if self.mode == "ARMED":
            active_s = min(seconds, max(0, self.deadline - self.now) / 1000)
            for index in range(2):
                self.positions[index] += active_s * self.targets[index]
            self.totals = tuple(round(position) for position in self.positions)
        super().advance(seconds)


def test_archived_nav2_overlimit_target_scaled_by_common_ratio():
    geom = WheelGeometry()
    raw = wheel_targets(geom, .25, .6666666666666664)
    rounded, scale = firmware_targets(raw, scale_to_limit=True)
    assert rounded[0] == 300
    assert scale == pytest.approx(300 / 350.17372412)
    assert rounded[1] == round(raw.left_ticks_s * scale)
    assert firmware_targets(wheel_targets(geom, 0, -.4), scale_to_limit=True)[0] == (-59, 58)


def test_archived_nav2_overlimit_command_reaches_v16_2_within_envelope(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    fx.warm()
    assert fx.owner.rearm()
    assert fx.owner.offer(fx.velocity(.25, .6666666666666664))
    fx.send()
    row = next(event for event in fx.events if event["event"] == "target_delivered")
    assert row["targets"] == fx.device.targets == (300, 132)
    assert row["rate_scale"] == pytest.approx(300 / 350.17372412)


def test_loaded_start_refusal_records_firmware_fault_and_brake_without_clearing_it(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity(.08, 0))
    replies = fx.device.replies

    def reject_target(operation, args):
        if operation != "CVEL_V1":
            return replies(operation, args)
        fx.device.brake("BREAKAWAY_NOT_FOUND")
        fx.device.mode = "FAULT"
        return 409, {"accepted": False, "reason": "CONTINUOUS_NOT_ARMED",
                     "controller_reason": "BREAKAWAY_NOT_FOUND"}

    fx.device.replies = reject_target
    with pytest.raises(ValueError, match="CVEL_V1_REFUSED:CONTINUOUS_NOT_ARMED:BREAKAWAY_NOT_FOUND"):
        fx.send()
    assert fx.owner.fatal
    assert fx.owner.cleanup()
    assert fx.device.operations.count("STOP") == 1
    assert fx.device.mode == "FAULT" and not fx.owner.offer(fx.velocity(.08, 0))
    assert any(e["event"] == "command_refused" and e["reply"]["controller_reason"] == "BREAKAWAY_NOT_FOUND"
               for e in fx.events)


def test_loaded_start_status_accepts_measured_pwm_and_rejects_outside_hardware_envelope(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    fx.warm()
    fx.owner.rearm()
    fx.device.targets = (81, 80)
    code, state = fx.device.replies("CSTATUS_V1", [])
    for side in ("right", "left"):
        state[f"{side}_requested_pwm"] = state[f"{side}_applied_pwm"] = 225
    assert validate_v16_state(code, state, fx.device.BOOT, None, drive_enabled=True) == state
    state["right_requested_pwm"] = state["right_applied_pwm"] = 236
    with pytest.raises(ValueError, match="REQUESTED_PWM"):
        validate_v16_state(code, state, fx.device.BOOT, None, drive_enabled=True)


def test_complete_supervised_exercise_simulated_without_power(monkeypatch):
    fx = Fixture(monkeypatch, device=MovingDevice(), supervised=True)
    monkeypatch.setattr(live, "time", SimpleNamespace(monotonic=lambda: fx.device.now / 1000,
                                                     sleep=fx.device.advance, monotonic_ns=fx.now))
    monkeypatch.setattr(live, "run_concurrent", fx.fit())
    confirmed = []
    monkeypatch.setattr(live, "operator_prepare", lambda _, __, case: confirmed.append(case))
    assert live.exercise_supervised(fx.owner, lambda: None, fx.ros) == fx.device.BOOT
    summary = live.summarize_supervised(fx.events)
    assert len(confirmed) == 2 and len(summary) == 4
    assert any(msg["event"] == "watchdog_brake_observed" for msg in fx.events)
    assert any(msg["event"] == "stop_observed" and msg["reason"] == "OPERATOR_STOP" for msg in fx.events)
    assert fx.device.mode == "STOPPED" and fx.owner.mode == "STOPPED"
    assert fx.device.operations.count("STOP") == 2  # reversal and explicit stop only
    assert sum(estimate.linear_x > 0 for estimate, _ in fx.published) > 0


def start_reversal(fx):
    fx.warm()
    assert fx.owner.rearm()
    assert fx.owner.offer(fx.velocity(.08, 0))
    fx.send()
    fx.device.advance(.003)
    assert fx.owner.offer(fx.velocity(0, .35))
    fx.owner.step()
    assert fx.owner.transition and fx.owner.stop_reason == REVERSAL_REASON


def test_reversal_requires_command_issued_after_settling(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    start_reversal(fx)
    for _ in range(25):
        fx.device.advance(.02)
        assert fx.owner.offer(fx.velocity(0, .35))
        fx.owner.step()
        if fx.owner.transition_ready_ns is not None:
            break
    settled = fx.owner.transition_ready_ns
    assert settled is not None
    fx.device.advance(.02)
    now = fx.now()
    # Arrived after readiness but the source stamp predates it.
    assert fx.owner.offer(Velocity(0, .35, fx.ros() - (now - settled + 1), fx.ros(), now))
    assert fx.owner.pending is None
    assert fx.device.operations.count("CARM_V1") == 1
    fx.device.advance(.02)
    assert fx.owner.offer(fx.velocity(0, .35))
    for _ in range(25):
        fx.owner.step()
        fx.device.advance(.02)
        if fx.owner.armed and fx.owner.sequence:
            break
    assert fx.owner.armed and fx.owner.last_targets[0] > 0 > fx.owner.last_targets[1]


@pytest.mark.parametrize("reason", ["source_silence", "explicit_stop", "transport_loss"])
def test_reversal_never_resumes_after_interruption(reason, monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    start_reversal(fx)
    if reason == "source_silence":
        for _ in range(25):
            fx.device.advance(.02)
            fx.owner.step()
    elif reason == "explicit_stop":
        fx.owner.request_stop()
        fx.owner.step()
    else:
        def fail(_):
            raise TimeoutError("UART_REPLY_TIMEOUT")
        fx.device.after = fail
        fx.device.advance(.02)
        with pytest.raises(TimeoutError):
            fx.owner.step()
    assert not fx.owner.offer(fx.velocity(0, .35))
    assert not fx.owner.transition and not fx.owner.armed
    assert fx.device.operations.count("CARM_V1") == 1


def test_fresh_neutral_is_not_operator_stop(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    fx.warm()
    assert fx.owner.rearm()
    epoch = fx.owner.epoch
    assert fx.owner.offer(fx.velocity(.08, 0))
    fx.send()
    fx.device.advance(.003)
    assert fx.owner.offer(fx.velocity(0, 0))
    fx.send()
    assert fx.owner.armed and fx.owner.epoch == epoch
    assert fx.device.targets == (0, 0)
    assert fx.device.operations.count("STOP") == 0
    fx.device.advance(.003)
    assert fx.owner.offer(fx.velocity(.08, 0))
    fx.send()
    assert fx.device.targets[0] > 0 and fx.device.targets[1] > 0
    assert fx.device.operations.count("CARM_V1") == 1
    fx.owner.request_stop()
    fx.owner.step()
    assert not fx.owner.offer(fx.velocity(.08, 0))
    assert fx.device.operations.count("STOP") == 1


def test_neutral_during_reversal_never_arms_for_zero(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    start_reversal(fx)
    for _ in range(45):
        fx.device.advance(.02)
        assert fx.owner.offer(fx.velocity(0, 0))
        fx.owner.step()
        assert not fx.owner.armed and fx.owner.pending is None
    assert fx.owner.transition_ready_ns is not None
    assert fx.device.operations.count("CARM_V1") == 1
    fx.device.advance(.02)
    assert fx.owner.offer(fx.velocity(0, .35))
    for _ in range(25):
        fx.owner.step()
        fx.device.advance(.02)
        if fx.owner.armed and fx.owner.sequence:
            break
    assert fx.owner.armed and fx.owner.last_targets[0] > 0 > fx.owner.last_targets[1]


def test_fault_tail_is_read_only_without_odometry(monkeypatch):
    fx = Fixture(monkeypatch, supervised=True)
    fx.warm()
    fx.owner.rearm()
    fx.device.brake("WHEEL_PROGRESS_MISSING")
    fx.device.mode = "FAULT"
    fx.owner.mark_fatal()
    monkeypatch.setattr(live, "time", SimpleNamespace(monotonic=lambda: fx.device.now / 1000,
                                                     sleep=fx.device.advance, monotonic_ns=fx.now))
    before = len(fx.published)
    operations = len(fx.device.operations)
    assert live.capture_fault_tail(fx.owner) > 0
    assert len(fx.published) == before
    assert set(fx.device.operations[operations:]) == {"WHEEL_ENCODERS_V1"}
    assert fx.device.mode == "FAULT" and fx.owner.fatal
