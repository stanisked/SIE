"""Simulate v16 replies, serial airtime, faults and evidence finalization."""
from contextlib import contextmanager
import json
from pathlib import Path

import pytest

from tools.diagnostics.step76 import motor_off_v16 as rig


class Device:
    BOOT = "0123456789ABCDEF"

    def __init__(self, defect=None):
        self.now = 10
        self.mode = "LEGACY"
        self.reason = "UNCLAIMED"
        self.epoch = 1
        self.sequence = self.deadline = 0
        self.stop_at = 0
        self.targets = (0, 0)
        self.samples = 30
        self.totals = (15, 19)
        self.measured = (0.0, 0.0)
        self.arm_ready = True
        self.build = rig.BUILD
        self.defect = defect
        self.operations = []
        self.after = None

    def advance(self, seconds):
        self.now += seconds * 1000
        if self.mode == "ARMED" and self.now >= self.deadline and self.defect != "no_watchdog":
            self.brake("COMMAND_WATCHDOG", self.deadline)
        if self.mode == "BRAKING" and self.now >= self.stop_at + 400:
            self.mode = "COAST_SETTLING"
        if self.mode == "COAST_SETTLING" and self.now >= self.stop_at + 460:
            self.mode = "STOPPED"

    def brake(self, reason, now=None):
        self.mode = "BRAKING"
        self.reason = reason
        self.stop_at = self.now if now is None else now
        self.epoch += 1
        self.sequence = self.deadline = 0
        self.targets = (0, 0)

    def replies(self, op, args):
        refused = 409, {"accepted": False, "reason": "CONTINUOUS_GUARD_REFUSED"}
        accepted = 202, {"accepted": True}
        if op == "STATUS":
            return 200, dict(firmware_build_id="v15" if self.defect == "wrong_build" else self.build,
                             boot_session_id=self.BOOT, state="READY", fault=None, active_command_id=None,
                             right_pwm=0, left_pwm=0, bounded_fault_latched=False,
                             steered_safety_latched=False, remote_stop_pending=False)
        if op == "WHEEL_ENCODERS_V1":
            self.samples += 1
            return 200, dict(version=1,
                             boot_session_id=("F" * 16 if self.defect == "reboot" and self.samples > 40
                                              else self.BOOT),
                             sample_sequence=str(self.samples), sample_monotonic_us=str(int(self.now * 1000)),
                             right_total_signed_ticks=str(self.totals[0]), left_total_signed_ticks=str(self.totals[1]),
                             controller_state={"ARMED": "DRIVING", "BRAKING": "BRAKING",
                                               "COAST_SETTLING": "COASTING"}.get(self.mode, "READY"),
                             fault_latched=False, steered_safety_latched=False,
                             right_counter_overflow=False, left_counter_overflow=False, sequence_exhausted=False)
        if op == "CSTATUS_V1":
            brake = self.mode in {"BRAKING", "FAULT"}
            drive = self.defect == "applied_drive" and any(self.targets)
            right, left = self.targets
            powered = self.build == rig.uart.V16_SUPERVISED_BUILD
            output_right = right // 2 if powered else 4 if drive else 0
            output_left = left // 2 if powered else 0
            return 200, dict(version=1, boot_session_id=self.BOOT, legacy_state="READY", mode=self.mode,
                             reason=self.reason, epoch=self.epoch, last_sequence=self.sequence,
                             arm_ready=self.mode == "STOPPED" and self.arm_ready,
                             device_ms=str(int(self.now)), deadline_ms=str(self.deadline),
                             encoder_sample_valid=self.mode != "LEGACY", encoder_sample_us=str(int(self.now * 1000)),
                             continuous_drive_output_enabled=powered or self.defect == "gate_enabled",
                             physical_stop_verified=False, bounded_fault_latched=False, steered_safety_latched=False,
                             right_target_ticks_s=right, left_target_ticks_s=left, right_requested_pwm=right // 2,
                             left_requested_pwm=left // 2, right_applied_pwm=output_right, left_applied_pwm=output_left,
                             right_applied_mode="DRIVE" if output_right else "BRAKE" if brake else "COAST",
                             left_applied_mode="DRIVE" if output_left else "BRAKE" if brake else "COAST",
                             right_measured_ticks_s=self.measured[0], left_measured_ticks_s=self.measured[1],
                             **({"direct_pwm_mode": False,
                                 "right_direct_pwm": 0,
                                 "left_direct_pwm": 0} if powered else {}))
        if op == "STOP":
            if self.mode == "FAULT":
                return 202, {"accepted": True, "stopped": False, "basis": "CONTINUOUS_STOP_REQUEST"}
            if self.defect == "ignored_stop" and self.mode == "ARMED":
                return 202, {"accepted": True, "stopped": False, "basis": "CONTINUOUS_STOP_REQUEST"}
            if self.defect == "late_stop" and self.mode == "ARMED":
                self.advance((self.deadline - self.now + 1) / 1000)
            self.brake("STOP_REQUESTED")
            return 202, {"accepted": True, "stopped": False, "basis": "CONTINUOUS_STOP_REQUEST"}
        if op in ("MOVE", "STEER"):
            assert args[-1] == "invalid"
            reason = "CONTINUOUS_OWNS_MOTORS" if self.defect != "legacy_bypass" else "OTHER"
            return 409, {"accepted": False, "reason": reason}
        boot, epoch, deadline, *target = args
        if boot != self.BOOT:
            return 409, {"accepted": False, "reason": "BOOT_SESSION_MISMATCH"}
        if int(epoch) != self.epoch or not 0 < int(deadline) - int(self.now) <= 250:
            return refused
        if op == "CENTRY_V1" and self.mode == "LEGACY":
            self.brake("ENTERED_CONTINUOUS_MODE")
            return accepted
        if op == "CARM_V1" and self.mode == "STOPPED" and self.arm_ready:
            self.mode = "ARMED"
            self.reason = "ARMED"
            self.epoch += 1
            self.deadline = int(deadline)
            return accepted
        if op == "CVEL_V1" and self.mode == "ARMED":
            seq, right, left = map(int, target)
            if seq > self.sequence or self.defect == "stale_accepted":
                self.targets = (right, left)
                self.sequence = seq
                self.deadline = int(deadline)
                return accepted
        return refused

    def exchange(self, fd, timeout, request, attempt, receipt_clock=None):
        assert timeout == 0.25
        core, crc = request.removesuffix(b"\n").rsplit(b"|", 1)
        assert rig.uart.frame_crc(core) == crc
        start, request_id, op, *args = core.decode().split("|")
        assert (start, request_id) == ("@1", f"{len(self.operations) + 1:08X}")
        self.operations.append(op)
        attempt.started_ns = int(self.now * 1_000_000)
        attempt.written_hex = request.hex()
        self.advance(10 * len(request) / 115200)
        code, reply = self.replies(op, args)
        core = f"@1|{request_id}|{code}|".encode() + json.dumps(reply, separators=(",", ":")).encode()
        response = core + b"|" + rig.uart.frame_crc(core) + b"\n"
        self.advance(10 * len(response) / 115200)
        attempt.received_ns = int(self.now * 1_000_000)
        if receipt_clock is not None:
            attempt.ros_receipt_ns = receipt_clock()
        attempt.response_hex = response.hex()
        if self.after is not None:
            self.after(op)
        return response


def simulated_qualification(monkeypatch, tmp_path, device, disconnected=True):
    port = tmp_path / "fake-device"
    port.touch()

    @contextmanager
    def open_uart(path, state_dir):
        assert path == port
        assert state_dir == tmp_path
        yield 100

    monkeypatch.setattr(rig, "PORT", port)
    monkeypatch.setattr(rig.uart, "open_uart", open_uart)
    monkeypatch.setattr(rig.uart, "owners", lambda _: set())
    monkeypatch.setattr(rig.uart, "exchange_frame", device.exchange)
    trial_type = rig.Qualification
    monkeypatch.setattr(rig, "Qualification", lambda *args: trial_type(
        *args, sleep=device.advance, clock=lambda: device.now / 1000))
    result = rig.qualify(tmp_path, disconnected)
    evidence = Path(result["evidence"])
    for row in (evidence / "SHA256SUMS.txt").read_text().splitlines():
        digest, name = row.split("  ", 1)
        assert rig.sha256(evidence / name) == digest
    assert rig.sha256(evidence / "SHA256SUMS.txt") == result["manifest_sha256"]
    return result, evidence


def test_complete_motor_off_run(monkeypatch, tmp_path):
    result, evidence = simulated_qualification(monkeypatch, tmp_path, Device())
    assert result["result"] == "PASS", result
    assert result["valid_encoder_samples"] == 24
    assert result["final_sequence"] - result["initial_sequence"] == 23
    assert result["stationary_totals"] == (15, 19)
    assert result["uart_owners_after_close"] == []
    assert result["navigation_admitted"] is result["powered_motion_authorized"] is False
    assert result["watchdog"]["first_brake_observed_device_ms"] >= result["watchdog"]["deadline_device_ms"]
    rows = [json.loads(line) for line in (evidence / "uart_attempts.jsonl").read_text().splitlines()]
    assert len({r["request_id"] for r in rows}) == len(rows)
    assert all(r["request_hex"] == r["written_hex"] and r["response_hex"] for r in rows)
    stale = [r for r in rows if r["phase"] == "stale_requests" and r["reply_code"] == 409]
    assert len(stale) == 5
    watchdog = [r for r in rows if r["phase"] == "watchdog"]
    assert watchdog and all(r["operation"] in {"CSTATUS_V1", "WHEEL_ENCODERS_V1"} for r in watchdog)
    assert not result["refusal_reasons"]


@pytest.mark.parametrize(("fault", "reason"), [
    ("wrong_build", "FIRMWARE_BUILD_MISMATCH"), ("gate_enabled", "DRIVE_OUTPUT_GATE_NOT_INHIBITED"),
    ("legacy_bypass", "MOVE_EXPECTED_REFUSAL_MISSING"), ("applied_drive", "APPLIED_DRIVE_OUTPUT"),
    ("stale_accepted", "CVEL_V1_EXPECTED_REFUSAL_MISSING"), ("no_watchdog", "WATCHDOG_STOP_NOT_VERIFIED"),
    ("ignored_stop", "CONTINUOUS_OUTPUT_NOT_CLEARED"), ("reboot", "BOOT_CHANGED"),
    ("late_stop", "PRIORITY_STOP_NOT_VERIFIED"),
])
def test_refusals(monkeypatch, tmp_path, fault, reason):
    device = Device(fault)
    result, _ = simulated_qualification(monkeypatch, tmp_path, device)
    blocked = fault in {"wrong_build", "gate_enabled"}
    assert result["result"] == ("BLOCKED" if blocked else "FAIL"), result
    assert reason in result["refusal_reasons"][0]
    if blocked:
        assert not set(device.operations) & {"CENTRY_V1", "CARM_V1", "CVEL_V1", "STOP"}
    else:
        assert "STOP" in device.operations


def test_disconnection_attestation_required(monkeypatch, tmp_path):
    device = Device()
    result, _ = simulated_qualification(monkeypatch, tmp_path, device, disconnected=False)
    assert result["result"] == "BLOCKED"
    assert device.operations == []


def test_missing_encoder_sequence_refuses_before_entry(monkeypatch, tmp_path):
    device = Device()

    def skip_sample(op):
        if op == "WHEEL_ENCODERS_V1":
            device.samples += 1

    device.after = skip_sample
    result, _ = simulated_qualification(monkeypatch, tmp_path, device)
    assert result["result"] == "BLOCKED"
    assert result["refusal_reasons"] == ["ValueError:SAMPLE_GAP"]
    assert "CENTRY_V1" not in device.operations


@pytest.mark.parametrize("event", [KeyboardInterrupt, TimeoutError])
def test_ambiguous_entry_performs_stop_and_preserves_partial_attempt(monkeypatch, tmp_path, event):
    device = Device()

    def interrupt(op):
        if op == "CENTRY_V1":
            raise event("simulated interruption")

    device.after = interrupt
    result, evidence = simulated_qualification(monkeypatch, tmp_path, device)
    assert result["result"] == "FAIL" and result["cleanup_stop_verified"] is True
    assert result["uart_owners_after_close"] == []
    assert any("simulated interruption" in row for row in
               (evidence / "uart_attempts.jsonl").read_text().splitlines())
    assert device.mode == "STOPPED"


def test_link_loss_preserves_unverified_cleanup_and_uart_release(monkeypatch, tmp_path):
    device = Device()

    def lose_link(op):
        if op in {"CENTRY_V1", "STOP"}:
            raise TimeoutError("UART_REPLY_TIMEOUT")

    device.after = lose_link
    result, _ = simulated_qualification(monkeypatch, tmp_path, device)
    assert result["result"] == "FAIL" and result["cleanup_stop_verified"] is False
    assert result["uart_owners_after_close"] == []
    assert result["refusal_reasons"][-1] == "CLEANUP_STOP_UNVERIFIED"
    assert device.operations.count("STOP") == 2


@pytest.mark.parametrize(("corruption", "reason"), [
    ("missing_newline", "INVALID_FRAMING"), ("crc", "CRC_MISMATCH"),
    ("wrong_id", "REQUEST_ID_MISMATCH"), ("nonfinite", "NONFINITE_REPLY_NUMBER"),
])
def test_diagnostic_reply_validation(corruption, reason):
    request_id = "00000002" if corruption == "wrong_id" else "00000001"
    body = b'{"value":NaN}' if corruption == "nonfinite" else b'{}'
    core = b"@1|" + request_id.encode() + b"|200|" + body
    frame = core + b"|" + (b"BAD!" if corruption == "crc" else rig.uart.frame_crc(core)) + b"\n"
    if corruption == "missing_newline":
        frame = frame[:-1]
    with pytest.raises(ValueError, match=reason):
        rig.decode_reply(frame, "00000001")
