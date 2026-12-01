"""Simulate the complete shared UART schedule, including serial airtime."""
from contextlib import contextmanager
from dataclasses import asdict, is_dataclass
from io import StringIO
import json
from pathlib import Path
from threading import Thread
from types import SimpleNamespace

import pytest

from sie_ros2.wheel_odometry import WheelGeometry
from tools.diagnostics.step76 import motor_off_v16 as wire, qualify_unified as live
from tools.diagnostics.step76.execution import Velocity, wheel_targets
from tools.diagnostics.step76.unified_uart import ClockBracket, MS, UnifiedUart

from test_step76_motor_off_v16 import Device


class Fixture:
    def __init__(self, monkeypatch):
        self.device = Device()
        self.device.mode = "STOPPED"
        self.device.reason = "STOP_REQUESTED"
        self.device.epoch = 8
        self.journal = StringIO()
        self.events = []
        self.published = []
        monkeypatch.setattr(wire.uart, "exchange_frame", self.device.exchange)
        self.owner = UnifiedUart(wire.Session(100, self.journal, ros_now_ns=self.ros), WheelGeometry(),
                                 acquisition_hz=10, max_interval_us=350000,
                                 timing_check=lambda *_: None, now=self.now,
                                 emit=self.emit, publish=lambda estimate, stamp: self.published.append((estimate, stamp)))

    def emit(self, event, **items):
        self.events.append(dict(event=event, phase=self.owner.phase,
                                **{k: asdict(v) if is_dataclass(v) else v for k, v in items.items()}))

    def now(self):
        return int(self.device.now * MS)

    def ros(self):
        return 2_000_000_000 + self.now()

    def velocity(self, v=0.0045, w=0.009):
        return Velocity(v, w, self.ros(), self.ros(), self.now())

    def warm(self):
        self.owner.initialize()
        self.owner.step()
        self.device.advance(0.10)
        self.owner.step()
        assert self.published

    def send(self):
        for _ in range(35):
            self.owner.step()
            self.device.advance(0.002)
            if self.device.operations[-1] == "CVEL_V1":
                return
        pytest.fail("No wire target was delivered")

    def fit(self):
        """Deterministic producer schedule while transfers advance the shared clock."""
        def source(owner, spin, ros_now, duration, scenario):
            finish = self.device.now + duration * 1000
            next_offer = self.device.now
            i = 0
            while self.device.now < finish:
                if self.device.now >= next_offer:
                    v, w = scenario(i)
                    assert owner.offer(self.velocity(v, w))
                    i += 1
                    next_offer += 1000 / 15
                owner.step()
                assert owner.armed
                self.device.advance(.002)

        return source


def test_full_shared_wire_and_stationary_odometry(monkeypatch):
    fx = Fixture(monkeypatch)
    monkeypatch.setattr(live, "time", SimpleNamespace(monotonic=lambda: fx.device.now / 1000,
                                                     sleep=fx.device.advance, monotonic_ns=fx.now))
    monkeypatch.setattr(live, "run_concurrent", fx.fit())
    assert live.exercise(fx.owner, lambda: None, fx.ros) == fx.device.BOOT
    phases = live.summarize(fx.events)
    assert phases[live.FORWARD_PHASE]["commands"] >= 20
    assert phases[live.FORWARD_PHASE]["encoder_samples"] >= 20
    assert phases[live.ROTATE_PHASE]["commands"] >= 10
    assert phases[live.ROTATE_PHASE]["encoder_samples"] >= 10
    assert all(estimate.linear_x == estimate.angular_z == 0 for estimate, _ in fx.published)
    rows = [json.loads(row) for row in fx.journal.getvalue().splitlines()]
    assert len({row["request_id"] for row in rows}) == len(rows)
    assert fx.device.mode == "STOPPED" and fx.owner.mode == "STOPPED"


def test_latest_pending_and_preempting_stop(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity(.01, 0.0))
    fx.device.advance(.003)
    assert fx.owner.offer(fx.velocity(.012, 0.0))
    fx.send()
    target = next(e for e in fx.events if e["event"] == "target_delivered")["targets"]
    assert target == (12, 12) and fx.owner.superseded == 1
    fx.device.advance(.002)
    assert fx.owner.offer(fx.velocity())
    n = len(fx.device.operations)
    fx.owner.request_stop()
    fx.owner.step()
    assert fx.device.operations[n:] == ["STOP", "CSTATUS_V1"]
    assert not fx.owner.offer(fx.velocity())


@pytest.mark.parametrize("interrupt", ["timeout", "new_boot", "old_epoch", "continuity", "wrong_thread"])
def test_failed_transport_never_reissues_target(monkeypatch, interrupt):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity())
    fx.send()
    if interrupt == "wrong_thread":
        failures = []

        def non_owner():
            try:
                fx.owner.request("CSTATUS_V1")
            except ValueError as exc:
                failures.append(str(exc))

        thread = Thread(target=non_owner)
        thread.start()
        thread.join()
        assert failures == ["UART_OWNER_THREAD_REQUIRED"]
        return
    if interrupt == "timeout":
        def inject(op):
            if op == "WHEEL_ENCODERS_V1":
                raise TimeoutError("UART_REPLY_TIMEOUT")
        fx.device.after = inject
    elif interrupt == "new_boot":
        fx.device.BOOT = "B" * 16
    elif interrupt == "old_epoch":
        fx.device.epoch += 1
        fx.device.advance(.003)
        assert fx.owner.offer(fx.velocity())
    else:
        fx.device.samples += 1
    fx.device.advance(.09)
    with pytest.raises((ValueError, TimeoutError)):
        for _ in range(4):
            fx.owner.step()
            fx.device.advance(.032)
    assert fx.owner.fatal
    assert not fx.owner.offer(fx.velocity())
    with pytest.raises(ValueError, match="REARM_REFUSED_LOCALLY"):
        fx.owner.rearm()
    n = len(fx.device.operations)
    with pytest.raises(ValueError, match="RESUME_AFTER_LINK"):
        fx.owner.step()
    assert len(fx.device.operations) == n


def test_reverse_and_real_overlimit_commands_are_refused(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity())
    fx.send()
    fx.device.advance(.003)
    assert fx.owner.offer(fx.velocity(0, .4))
    fx.owner.step()
    assert fx.owner.stop_reason == "WHEEL_REVERSAL_REQUIRES_STOP_AND_REARM"
    assert fx.device.operations.count("CVEL_V1") == 1
    for _ in range(6):
        fx.device.advance(.09)
        fx.owner.step()
    fx.owner.rearm()
    first_recorded = fx.velocity(.25, .6666666666666664)
    wheels = wheel_targets(WheelGeometry(), first_recorded.linear_x, first_recorded.angular_z)
    assert wheels.right_ticks_s == pytest.approx(350.17372412)
    assert not fx.owner.offer(first_recorded)
    fx.owner.step()
    assert fx.owner.stop_reason == "WHEEL_TARGET_LIMIT"
    assert fx.device.operations.count("CVEL_V1") == 1


def test_device_clock_bracket_deadline_cap_and_age():
    anchor = ClockBracket(950 * MS, 1000 * MS, 1040 * MS)
    deadline, low, high = anchor.deadline(1050 * MS, 1180 * MS)
    assert (deadline, low, high) == (1088, 958, 1002)
    assert anchor.deadline(1050 * MS, 1450 * MS)[0] == low + 250
    with pytest.raises(ValueError, match="NO_CAUSAL_DEVICE_DEADLINE"):
        anchor.deadline(1050 * MS, 1060 * MS)
    with pytest.raises(ValueError, match="CLOCK_ANCHOR_STALE"):
        anchor.deadline(1410 * MS, 2000 * MS)


def test_stop_arriving_during_encoder_transaction_wins_next_slot(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity())
    fx.send()
    fx.device.advance(.085)
    assert fx.owner.offer(fx.velocity(.008, 0))
    n = len(fx.device.operations)

    def request_stop_during_poll(op):
        if op == "WHEEL_ENCODERS_V1":
            fx.owner.request_stop()

    fx.device.after = request_stop_during_poll
    fx.owner.step()
    fx.owner.step()
    assert fx.device.operations[n:] == ["WHEEL_ENCODERS_V1", "STOP", "CSTATUS_V1"]
    assert not fx.owner.armed and fx.owner.stop_reason == "OPERATOR_STOP"


def test_command_silence_stops_even_with_fresh_encoder_telemetry(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity())
    fx.send()
    before_pause = len(fx.published)
    for _ in range(125):
        fx.device.advance(.002)
        fx.owner.step()
        if not fx.owner.armed:
            break
    assert fx.owner.stop_reason == "COMMAND_LEASE_STALE"
    assert len(fx.published) > before_pause and fx.device.operations.count("CVEL_V1") == 1
    assert not fx.owner.offer(fx.velocity())


def test_disjoint_device_clock_terminal(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.device.advance(.10)
    fx.owner.last_device_ms = int(fx.device.now)
    with pytest.raises(ValueError, match="DEVICE_CLOCK_BRACKETS_DISJOINT"):
        fx.owner.anchor((fx.device.now + 1000) * MS)


def test_motor_off_attestation_blocks_before_ros_or_uart(tmp_path, monkeypatch):
    @contextmanager
    def forbidden(*args):
        pytest.fail("UART was reached without operator attestation")
        yield

    monkeypatch.setattr(wire.uart, "open_uart", forbidden)
    result = live.qualify(tmp_path, False)
    assert result["result"] == "BLOCKED"
    root = Path(result["evidence"])
    assert wire.sha256(root / "SHA256SUMS.txt") == result["manifest_sha256"]
