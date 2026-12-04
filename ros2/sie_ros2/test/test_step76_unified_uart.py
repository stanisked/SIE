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
    def __init__(self, monkeypatch, *, device=None, supervised=False):
        self.device = device if device is not None else Device()
        self.device.build = (wire.uart.V16_SUPERVISED_BUILD if supervised else wire.uart.V16_RELOCATION_BUILD)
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
                                 emit=self.emit, publish=lambda estimate, stamp: self.published.append((estimate, stamp)),
                                 supervised_drive=supervised)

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
        def source(owner, spin, ros_now, duration, scenario, *, reversing=False):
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
                assert owner.armed or reversing and owner.transition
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


def test_disarmed_relocation_publishes_pose_and_allows_explicit_rearm(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    epoch = fx.owner.epoch
    before = len(fx.published)
    fx.device.totals = (24, 28)
    fx.device.measured = (45.0, 45.0)
    fx.device.arm_ready = False
    fx.device.advance(.10)
    fx.owner.step()
    assert len(fx.published) == before + 1
    assert fx.published[-1][0].pose.x > 0
    assert fx.published[-1][0].linear_x > 0
    assert fx.owner.epoch == epoch and not fx.owner.fatal
    assert fx.owner.rearm() is False
    assert "CARM_V1" not in fx.device.operations
    fx.device.measured = (0.0, 0.0)
    fx.device.arm_ready = True
    fx.device.advance(.10)
    fx.owner.step()
    assert fx.published[-1][0].pose.x > 0 and fx.published[-1][0].linear_x == 0
    assert fx.owner.rearm() is True
    assert fx.owner.epoch == epoch + 1


def test_fresh_boot_initialization_reads_moving_cart_before_claim(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.device.mode = "LEGACY"
    fx.device.epoch = 1
    fx.owner.initialize()
    fx.owner.step()
    fx.device.totals = (23, 28)
    fx.device.advance(.10)
    fx.owner.step()
    assert fx.published[-1][0].linear_x > 0
    with pytest.raises(ValueError, match="CLAIM_REQUIRES_FRESH_QUIET_FEEDBACK"):
        fx.owner.claim()
    assert "CENTRY_V1" not in fx.device.operations
    fx.device.advance(.10)
    fx.owner.step()
    fx.owner.claim()
    assert fx.device.mode == "BRAKING"


def test_relocation_between_readiness_and_arm_returns_to_wait(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    old_reply = fx.device.replies

    def movement_during_arm(op, args):
        if op == "CARM_V1":
            fx.device.arm_ready = False
        return old_reply(op, args)

    fx.device.replies = movement_during_arm
    assert fx.owner.rearm() is False
    assert not fx.owner.armed and not fx.owner.fatal
    assert fx.owner.epoch == 8
    assert fx.device.operations[-2:] == ["CARM_V1", "CSTATUS_V1"]


def test_original_v16_cannot_enter_revised_qualification(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.device.build = wire.BUILD
    with pytest.raises(ValueError, match="FIRMWARE_BUILD_MISMATCH"):
        fx.owner.initialize()
    assert fx.device.operations == ["STATUS"]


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


@pytest.mark.parametrize("interrupt", ["timeout", "new_boot", "old_epoch", "wrong_thread"])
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


def test_single_encoder_gap_stops_and_recovers_without_reissuing_target(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity())
    fx.send()
    fx.device.samples += 1
    fx.device.advance(.09)
    fx.owner.step()
    assert fx.owner.stop_pending == "ENCODER_ODOMETRY_STALE"
    fx.owner.step()
    assert fx.device.operations[-2:] == ["STOP", "CSTATUS_V1"]
    assert not fx.owner.fatal and not fx.owner.armed and fx.owner.pending is None
    fx.device.advance(.1)
    fx.owner.step()
    assert fx.owner.feedback_ns is not None
    assert fx.device.operations.count("CVEL_V1") == 1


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


@pytest.mark.parametrize("reason", ["DEVICE_SAMPLE_INTERVAL_EXCEEDED", "HOST_TELEMETRY_STALE"])
def test_idle_temporal_discontinuity_discards_interval_and_recovers(monkeypatch, reason):
    fx = Fixture(monkeypatch)
    fx.warm()
    previous = fx.published[-1]
    if reason == "HOST_TELEMETRY_STALE":
        fx.owner.timing_check = lambda *_: reason
    fx.device.advance(.37)
    fx.owner.step()
    assert fx.events[-1]["update"]["reason"] == reason
    assert fx.owner.feedback_ns is None and not fx.owner.quiet_feedback()
    assert not fx.owner.fatal and fx.owner.stop_pending is None
    assert fx.published[-1] == previous
    fx.owner.timing_check = lambda *_: None
    for _ in range(3):
        fx.device.advance(.1)
        fx.owner.step()
    assert fx.owner.quiet_feedback()
    assert fx.published[-1][0].pose == previous[0].pose
    assert fx.device.operations.count("CVEL_V1") == 0


def test_active_interval_refusal_stops_before_new_command(monkeypatch):
    fx = Fixture(monkeypatch)
    fx.warm()
    fx.owner.rearm()
    assert fx.owner.offer(fx.velocity())
    fx.send()
    # Make the device interval large in a valid framed reply while keeping
    # UART scheduling and host freshness clocks inside their active bounds.
    fx.owner.engine.max_interval_us = 90_000
    fx.device.advance(.1)
    fx.owner.step()
    assert fx.events[-1]["update"]["reason"] == "DEVICE_SAMPLE_INTERVAL_EXCEEDED"
    assert fx.owner.feedback_ns is None
    assert fx.owner.stop_pending == "ENCODER_ODOMETRY_STALE"
    fx.owner.step()
    assert fx.device.operations[-2:] == ["STOP", "CSTATUS_V1"]
    fx.owner.engine.max_interval_us = 350_000
    for _ in range(3):
        fx.device.advance(.10)
        fx.owner.step()
    assert fx.owner.quiet_feedback()
    assert not fx.owner.armed and not fx.owner.fatal and fx.owner.pending is None
    assert fx.device.operations.count("CVEL_V1") == 1


def test_nswwdh_recorded_idle_interval_replay(monkeypatch):
    import os
    from sie_ros2.wheel_odometry_node import ReceiptClock

    evidence = os.environ.get("SIE_ODOM_REPLAY_EVIDENCE")
    if evidence is None:
        pytest.skip("set SIE_ODOM_REPLAY_EVIDENCE to the verified NswWDh evidence")
    journal = Path(evidence) / "uart_attempts.jsonl"
    rows = [json.loads(line) for line in journal.read_text().splitlines()]
    samples = [row for row in rows if row["operation"] == "WHEEL_ENCODERS_V1"]
    assert len(samples) == 148
    fx = Fixture(monkeypatch)
    fx.owner.boot = samples[0]["reply"]["boot_session_id"]
    fx.owner.timing_check = ReceiptClock(.35, .05).check
    for row in samples:
        def reply(operation):
            assert operation == "WHEEL_ENCODERS_V1"
            fx.owner.session.last_attempt = SimpleNamespace(
                started_ns=row["started_ns"], received_ns=row["received_ns"],
                ros_receipt_ns=row["ros_receipt_ns"])
            return 200, wire.encoder.decode_reply(bytes.fromhex(row["response_hex"]), row["request_id"])

        fx.owner.now = lambda: row["received_ns"]
        fx.owner.request = reply
        fx.owner.update_odom()
    last = fx.events[-1]
    assert last["sample"]["sample_sequence"] == 148
    assert last["sample_interval_us"] == 368_996
    assert last["uart_elapsed_ns"] == 38_974_788
    assert last["poll_lateness_ns"] == 267_387_300
    assert last["update"]["reason"] == "DEVICE_SAMPLE_INTERVAL_EXCEEDED"
    assert len(fx.published) == 146
    assert fx.owner.engine.anchor.sample_sequence == 148
    assert fx.owner.feedback_ns is None and fx.owner.stop_pending is None and not fx.owner.fatal


class ManualRecoveryDevice(Device):
    blocked = None

    def block(self):
        self.brake("BREAKAWAY_NOT_FOUND")
        self.blocked = dict(blocked_reason=self.reason, blocked_epoch=self.epoch,
                            fault_device_ms=str(int(self.now)), fault_wheel="LEFT",
                            fault_left={"last_drive_pwm": 235}, fault_right={"last_drive_pwm": 215})

    def replies(self, op, args):
        code, reply = super().replies(op, args)
        if op == "CSTATUS_V1":
            reply.update(manual_recovery_v1=True, **(self.blocked or {}))
        elif op == "CARM_V1" and code == 202:
            assert args[-1] == "MANUAL_RECOVERY"
            self.blocked = None
        elif op == "CVEL_V1" and code == 409 and self.blocked:
            reply.update(reason="CONTINUOUS_NOT_ARMED", controller_reason=self.blocked["blocked_reason"])
        return code, reply


@pytest.mark.parametrize("detected_by", ["encoder", "target", "status", "stop"])
def test_manual_blocked_motion_reconciles_epoch_and_requires_new_maneuver(monkeypatch, detected_by):
    fx = Fixture(monkeypatch, device=ManualRecoveryDevice(), supervised=True)
    fx.owner.manual_recovery = True
    fx.warm()
    assert fx.owner.rearm()
    old = fx.velocity(v=0.1, w=0)
    assert fx.owner.offer(old)
    fx.device.block()
    if detected_by == "encoder":
        fx.owner.update_odom()
    elif detected_by == "target":
        fx.owner.next_sample_ns = fx.now() + 100 * MS
        fx.owner.step()
    elif detected_by == "stop":
        fx.owner.request_stop()
        fx.owner.step()
    else:
        fx.owner.status()
    assert not fx.owner.armed and not fx.owner.fatal
    assert fx.owner.pending is None and fx.owner.feedback_ns is None
    assert fx.owner.epoch == fx.device.epoch
    assert fx.owner.motion_blocked["fault_left"]["last_drive_pwm"] == 235
    assert not fx.owner.rearm(recover_blocked=True)
    while fx.device.mode != "STOPPED" or not fx.owner.quiet_feedback():
        fx.device.advance(.10)
        fx.owner.step()
    assert not fx.owner.rearm()
    assert fx.owner.rearm(recover_blocked=True)
    assert not fx.owner.offer(old)
    fx.owner.step()
    for _ in range(10):
        fx.device.advance(.10)
        fx.owner.step()
    assert fx.owner.quiet_feedback()
    assert fx.owner.rearm()
    assert fx.owner.offer(fx.velocity(v=-0.1, w=0))
    fx.send()
    assert all(value < 0 for value in fx.device.targets)
    assert sum(row["event"] == "motion_blocked" for row in fx.events) == 1
    assert sum(row["event"] == "motion_blocked_settled" for row in fx.events) == 1


@pytest.mark.parametrize("failure", ["invalid_epoch", "latched", "link_loss"])
def test_manual_recovery_does_not_accept_critical_failure(monkeypatch, failure):
    fx = Fixture(monkeypatch, device=ManualRecoveryDevice(), supervised=True)
    fx.owner.manual_recovery = True
    fx.warm()
    assert fx.owner.rearm()
    fx.device.block()
    if failure == "invalid_epoch":
        fx.device.epoch += 2
    elif failure == "latched":
        fx.device.mode = "FAULT"
    else:
        def drop(*args, **kwargs):
            raise OSError("test UART disconnect")
        monkeypatch.setattr(wire.uart, "exchange_frame", drop)
    fx.owner.next_sample_ns = fx.now()
    with pytest.raises((ValueError, OSError)):
        fx.owner.step()
    assert fx.owner.fatal and fx.owner.motion_blocked is None
    assert not fx.owner.offer(fx.velocity())


def test_keyboard_discards_repeats_until_explicit_recovery(monkeypatch):
    from tools.diagnostics.step76 import keyboard_drive

    fx = Fixture(monkeypatch, device=ManualRecoveryDevice(), supervised=True)
    fx.owner.manual_recovery = True
    fx.warm()
    clock = SimpleNamespace(monotonic=lambda: fx.device.now / 1000, sleep=fx.device.advance)
    monkeypatch.setattr(keyboard_drive, "time", clock)
    monkeypatch.setattr(keyboard_drive, "q", SimpleNamespace(
        require=wire.require, wait_for_quiet=lambda *_: None, settled=lambda *_: None,
        velocity=lambda _, v, w: fx.velocity(v=v, w=w)))
    for function in ("noecho", "set_escdelay", "flushinp"):
        monkeypatch.setattr(keyboard_drive.curses, function, lambda *_: None)
    request = fx.owner.request

    def request_with_profile(operation, *args):
        if operation == "CPWM_GET_V1":
            return 200, dict(accepted=True, start_pwm=210, turn_start_pwm=205, maximum_pwm=235)
        return request(operation, *args)

    monkeypatch.setattr(fx.owner, "request", request_with_profile)
    up, down = keyboard_drive.curses.KEY_UP, keyboard_drive.curses.KEY_DOWN
    keys = iter([up, up, up, ord(" "), -1, -1, -1, -1, -1, down, down, ord("q")])

    class Screen:
        def getch(self):
            return next(keys)

        def getmaxyx(self):
            return 35, 100

        def __getattr__(self, _):
            return lambda *_: None

    injected = False

    def spin():
        nonlocal injected
        if fx.owner.armed and not injected:
            injected = True
            fx.device.block()
        fx.device.advance(.10)

    keyboard_drive.keyboard(Screen(), fx.owner, spin, fx.ros)
    maneuvers = [row["direction"] for row in fx.events if row["event"] == "keyboard_motion_requested"]
    assert maneuvers == ["FORWARD", "BACKWARD"]
    assert sum(row["event"] == "motion_blocked" for row in fx.events) == 1
    assert not fx.owner.fatal
