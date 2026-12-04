"""Step 76.2: stationary, motor-off qualification of the reviewed v16 image."""
import argparse
from dataclasses import asdict
import hashlib
import json
import math
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from firmware.esp32.tools import wheel_encoder_telemetry_v1 as encoder
from sie_ros2 import wheel_odometry_uart as uart
from vision_core.tools import uart_http_transport

BUILD = uart.V16_BUILD
APPLICATION_SHA256 = "96442275632077d9e8271d87e8769372979bb2c8fb8cec77c7c0fcc76a6c9498"
PORT = Path("/dev/ttyAMA0")
STATE_DIR = Path.home() / ".local/state/sie"
TIMEOUT_S = 0.25
LEASE_MS = 250
POLL_PERIOD_S = 0.10
ARG_COUNTS = {"CTRACE_V1": 1, "CPWM_DRIVE_V1": 6, "CPWM_GET_V1": 0, "CPWM_SET_V1": 5, "STATUS": 0, "CSTATUS_V1": 0, "WHEEL_ENCODERS_V1": 0, "STOP": 0,
              "CENTRY_V1": 3, "CARM_V1": 3, "CVEL_V1": 6, "MOVE": 3, "STEER": 4}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def record(handle, row):
    handle.write(json.dumps(row, allow_nan=False, sort_keys=True) + "\n")
    handle.flush()


def decode_reply(frame, request_id):
    require(frame.endswith(b"\n"), "INVALID_FRAMING")
    line = frame[:-1].removesuffix(b"\r")
    require(len(line) <= encoder.MAX_FRAME_BYTES and b"\r" not in line and b"\n" not in line,
            "INVALID_FRAMING")
    core, sep, crc = line.rpartition(b"|")
    require(sep and uart.frame_crc(core) == crc, "CRC_MISMATCH")
    fields = core.split(b"|", 3)
    require(len(fields) == 4 and fields[0] == b"@1", "INVALID_FRAMING")
    require(fields[1] == request_id.encode("ascii"), "REQUEST_ID_MISMATCH")
    require(fields[2] in {b"200", b"202", b"400", b"409", b"503"}, "UNEXPECTED_REPLY_CODE")
    def finite_number(token):
        value = float(token)
        require(math.isfinite(value), "NONFINITE_REPLY_NUMBER")
        return value

    body = json.loads(fields[3].decode("ascii"), object_pairs_hook=uart.unique_object,
                      parse_float=finite_number, parse_constant=finite_number)
    require(isinstance(body, dict), "INVALID_REPLY_JSON")
    return int(fields[2]), body


class Session:
    def __init__(self, fd, journal, *, ros_now_ns=None, record_attempt=None):
        self.fd = fd
        self.journal = journal
        self.record_attempt = record_attempt if record_attempt is not None else lambda row: record(journal, row)
        self.ros_now_ns = ros_now_ns
        self.index = 0
        self.last_attempt = None

    def request(self, phase, operation, *args):
        manual_arm = operation == "CARM_V1" and len(args) == 4 and args[-1] == "MANUAL_RECOVERY"
        require(manual_arm or operation in ARG_COUNTS and len(args) == ARG_COUNTS[operation],
                "INVALID_OPERATION")
        # These deliberately malformed bounded requests can only test dispatch refusal.
        require(operation not in {"MOVE", "STEER"} or args[-1] == "invalid", "LEGACY_PROBE_NOT_SAFE")
        self.index += 1
        request_id = f"{self.index:08X}"
        core = "|".join(("@1", request_id, operation, *map(str, args))).encode("ascii")
        wire = (encoder.encode_request(request_id) if operation == "WHEEL_ENCODERS_V1"
                else core + b"|" + uart.frame_crc(core) + b"\n")
        attempt = uart.Attempt(operation, request_id, wire.hex())
        self.last_attempt = attempt
        result = None
        error = None
        try:
            if self.ros_now_ns is None:
                frame = uart.exchange_frame(self.fd, TIMEOUT_S, wire, attempt)
            else:
                frame = uart.exchange_frame(self.fd, TIMEOUT_S, wire, attempt, self.ros_now_ns)
            result = ((200, encoder.decode_reply(frame, request_id))
                      if operation == "WHEEL_ENCODERS_V1" else decode_reply(frame, request_id))
            return result
        except (ValueError, OSError, RuntimeError, KeyboardInterrupt) as exc:
            error = f"{type(exc).__name__}:{exc}"
            raise
        finally:
            code, body = result or (None, None)
            self.record_attempt({**asdict(attempt), "phase": phase, "reply_code": code,
                                  "error": error, "arguments": args,
                                  "reply": asdict(body) if isinstance(body, encoder.EncoderSample) else body})


def integer(body, name, maximum=(1 << 32) - 1):
    value = body.get(name)
    require(type(value) is int and 0 <= value <= maximum, f"INVALID_{name.upper()}")
    return value


def decimal(body, name, maximum=encoder.U64_MAX):
    value = body.get(name)
    require(isinstance(value, str) and encoder.DECIMAL.fullmatch(value) and 0 <= int(value) <= maximum,
            f"INVALID_{name.upper()}")
    return int(value)


def validate_v16_status(code, body, expected_boot=None, *, build=BUILD):
    require(code == 200 and body.get("firmware_build_id") == build, "FIRMWARE_BUILD_MISMATCH")
    boot = body.get("boot_session_id")
    require(isinstance(boot, str) and encoder.BOOT_ID.fullmatch(boot), "INVALID_BOOT_ID")
    require(expected_boot is None or boot == expected_boot, "BOOT_CHANGED")
    require(body.get("state") == "READY", "LEGACY_NOT_READY")
    require(all(key in body and body[key] is None for key in ("fault", "active_command_id")),
            "ACTIVE_LEGACY_COMMAND_OR_FAULT")
    require(all(body.get(key) is False for key in ("bounded_fault_latched", "steered_safety_latched",
                                                   "remote_stop_pending")), "LEGACY_SAFETY_LATCH")
    require(integer(body, "right_pwm") == integer(body, "left_pwm") == 0, "LEGACY_PWM_NONZERO")
    return boot


def validate_v16_state(code, body, boot, previous_ms, *, stationary=False, drive_enabled=False, allow_fault=False):
    require(code == 200 and integer(body, "version") == 1, "INVALID_CONTINUOUS_STATUS")
    require(body.get("boot_session_id") == boot, "BOOT_CHANGED")
    require(body.get("continuous_drive_output_enabled") is drive_enabled,
            "SUPERVISED_DRIVE_GATE_MISMATCH" if drive_enabled else "DRIVE_OUTPUT_GATE_NOT_INHIBITED")
    if not drive_enabled:
        require(body.get("physical_stop_verified") is False, "UNEXPECTED_PHYSICAL_STOP_CLAIM")
    require(body.get("legacy_state") == "READY" and body.get("bounded_fault_latched") is False
            and body.get("steered_safety_latched") is False, "LEGACY_STATE_OR_LATCH_CHANGED")
    mode = body.get("mode")
    require(mode in ("LEGACY", "BRAKING", "COAST_SETTLING", "STOPPED", "ARMED") or allow_fault and mode == "FAULT",
            "CONTINUOUS_FAULT_OR_INVALID_MODE")
    require(type(body.get("encoder_sample_valid")) is bool and isinstance(body.get("reason"), str),
            "INVALID_CONTINUOUS_STATUS")
    for field in ("epoch", "last_sequence"):
        integer(body, field, (1 << 32) - 2)
    device_ms = decimal(body, "device_ms")
    require(previous_ms is None or device_ms >= previous_ms, "DEVICE_CLOCK_REVERSED")
    decimal(body, "deadline_ms")
    decimal(body, "encoder_sample_us", encoder.I64_MAX)
    maximum_pwm = 235 if drive_enabled else 160  # Loaded envelope versus the archived motor-off model.
    for side in ("right", "left"):
        for key, limit in ((f"{side}_target_ticks_s", 300), (f"{side}_requested_pwm", maximum_pwm)):
            require(type(body.get(key)) is int and abs(body[key]) <= limit, f"INVALID_{key.upper()}")
        pin_mode = body.get(f"{side}_applied_mode")
        pwm = body.get(f"{side}_applied_pwm")
        require(type(pwm) is int and ((pin_mode in ("BRAKE", "COAST") and pwm == 0) or
                (drive_enabled and mode == "ARMED" and pin_mode == "DRIVE"
                 and pwm != 0 and pwm == body[f"{side}_requested_pwm"])), "APPLIED_DRIVE_OUTPUT")
        rate = body.get(f"{side}_measured_ticks_s")
        require(type(rate) in (float, int) and math.isfinite(rate), "INVALID_MEASURED_RATE")
        if stationary and body["encoder_sample_valid"]:
            require(rate == 0, "WHEEL_MOVED")
    return body


class Qualification:
    def __init__(self, session, samples, report, *, sleep=time.sleep, clock=time.monotonic):
        self.session = session
        self.samples = samples
        self.report = report
        self.sleep = sleep
        self.clock = clock
        self.phase = "preflight"
        self.last_device_ms = None
        self.boot = None
        self.counts = None
        self.continuity = encoder.EncoderSampleContinuity()
        self.entry_attempted = False
        self.finished = False

    def request(self, operation, *args):
        return self.session.request(self.phase, operation, *args)

    def verify_legacy_status(self):
        code, body = self.request("STATUS")
        self.boot = self.report["boot_session_id"] = validate_v16_status(code, body, self.boot)

    def state(self):
        code, body = self.request("CSTATUS_V1")
        status = validate_v16_state(code, body, self.boot, self.last_device_ms, stationary=True)
        self.last_device_ms = decimal(status, "device_ms")
        return status

    def sample(self, expected_state=None):
        _, sample = self.request("WHEEL_ENCODERS_V1")
        disposition = self.continuity.observe(sample)
        record(self.samples, {**asdict(sample), "phase": self.phase, **asdict(disposition),
                              "host_monotonic_ns": time.monotonic_ns()})
        require(sample.boot_session_id == self.boot, "BOOT_CHANGED")
        require(disposition.status in {"BASELINE", "CONSECUTIVE"}, disposition.status)
        require(not sample.fault_latched and not sample.steered_safety_latched
                and sample.controller_state != "FAULT", "ENCODER_CONTROLLER_FAULT")
        require(expected_state is None or sample.controller_state == expected_state,
                "ENCODER_CONTROLLER_STATE_MISMATCH")
        counts = (sample.right_total_signed_ticks, sample.left_total_signed_ticks)
        if self.counts is None:
            self.counts = counts
            self.report["initial_sequence"] = sample.sample_sequence
        require(counts == self.counts, "WHEEL_TOTALS_CHANGED")
        self.report.update(final_sequence=sample.sample_sequence, stationary_totals=counts,
                           valid_encoder_samples=self.report.get("valid_encoder_samples", 0) + 1)

    def require_zero(self, body):
        require(body["right_target_ticks_s"] == body["left_target_ticks_s"] == 0
                and body["right_requested_pwm"] == body["left_requested_pwm"] == 0
                and decimal(body, "deadline_ms") == 0 and body["last_sequence"] == 0,
                "CONTINUOUS_OUTPUT_NOT_CLEARED")

    def settled(self, reason):
        limit = self.clock() + 1.6
        while self.clock() < limit:
            status = self.state()
            require(status["reason"] == reason, "UNEXPECTED_STOP_REASON")
            self.require_zero(status)
            if status["mode"] == "STOPPED":
                require(status["encoder_sample_valid"]
                        and status["right_applied_mode"] == status["left_applied_mode"] == "COAST",
                        "STOP_SETTLE_INVALID")
                return status
            require(status["mode"] in {"BRAKING", "COAST_SETTLING"}, "CONTINUOUS_NOT_DISARMED")
            self.sleep(0.02)
        raise TimeoutError("CONTINUOUS_SETTLE_TIMEOUT")

    def accepted(self, operation, *args):
        code, body = self.request(operation, *args)
        require(code == 202 and body.get("accepted") is True, f"{operation}_REFUSED")
        return body

    def rejected(self, operation, *args, reason="CONTINUOUS_GUARD_REFUSED"):
        code, body = self.request(operation, *args)
        require(code == 409 and body.get("accepted") is False and body.get("reason") == reason,
                f"{operation}_EXPECTED_REFUSAL_MISSING")

    @staticmethod
    def deadline(status):
        # The sampled ESP32 clock is a conservative lower bound at receipt.
        return decimal(status, "device_ms") + LEASE_MS

    def arm_and_target(self, stopped, targets):
        deadline = self.deadline(stopped)
        self.accepted("CARM_V1", self.boot, stopped["epoch"], deadline)
        epoch = stopped["epoch"] + 1
        self.accepted("CVEL_V1", self.boot, epoch, deadline, 2, *targets)
        return epoch, deadline

    def verify_target(self, epoch, deadline, targets, *, pwm=False):
        status = self.state()
        require(status["mode"] == "ARMED" and status["epoch"] == epoch
                and status["last_sequence"] == 2 and decimal(status, "deadline_ms") == deadline
                and decimal(status, "device_ms") < deadline and status["encoder_sample_valid"]
                and (status["right_target_ticks_s"], status["left_target_ticks_s"]) == targets,
                "ARMED_TARGET_NOT_VERIFIED")
        if pwm:
            require(status["right_requested_pwm"] * targets[0] > 0
                    and status["left_requested_pwm"] * targets[1] > 0, "WRONG_REQUESTED_PWM_SIGNS")
        return status

    def stop(self):
        reply = self.accepted("STOP")
        require(reply.get("basis") == "CONTINUOUS_STOP_REQUEST" and reply.get("stopped") is False,
                "CONTINUOUS_STOP_ACK_INVALID")

    def stop_active(self, epoch, deadline):
        self.stop()
        status = self.state()
        self.require_zero(status)
        require(status["epoch"] == epoch + 1 and status["mode"] == "BRAKING"
                and status["reason"] == "STOP_REQUESTED"
                and decimal(status, "device_ms") < deadline
                and status["right_applied_mode"] == status["left_applied_mode"] == "BRAKE",
                "PRIORITY_STOP_NOT_VERIFIED")
        self.settled("STOP_REQUESTED")

    def stationary_series(self):
        for index in range(10):
            if index:
                self.sleep(POLL_PERIOD_S)
            self.sample("READY")

    def run(self):
        self.verify_legacy_status()
        initial = self.state()
        require(initial["mode"] == "LEGACY", "FRESH_LEGACY_BOOT_REQUIRED")
        self.require_zero(initial)
        self.stationary_series()

        self.phase = "exclusive_continuous_entry"
        initial = self.state()
        self.entry_attempted = True
        self.accepted("CENTRY_V1", self.boot, initial["epoch"], self.deadline(initial))
        settled = self.settled("ENTERED_CONTINUOUS_MODE")
        require(settled["epoch"] == initial["epoch"] + 1, "ENTRY_EPOCH_NOT_ADVANCED")
        self.rejected("MOVE", self.boot, "step76_2", "invalid", reason="CONTINUOUS_OWNS_MOTORS")
        self.rejected("STEER", self.boot, "step76_2", 1, "invalid", reason="CONTINUOUS_OWNS_MOTORS")
        self.sample("READY")

        self.phase = "signed_targets_and_priority_stop"
        epoch, deadline = self.arm_and_target(self.state(), (60, -40))
        self.sample("DRIVING")
        self.verify_target(epoch, deadline, (60, -40), pwm=True)
        self.stop_active(epoch, deadline)
        self.sample("READY")

        self.phase = "stale_requests"
        stopped = self.state()
        current_epoch, deadline = self.arm_and_target(stopped, (-45, 70))
        other_boot = "0000000000000000" if self.boot != "0000000000000000" else "0000000000000001"
        self.rejected("CVEL_V1", other_boot, current_epoch, deadline, 3, -45, 70,
                      reason="BOOT_SESSION_MISMATCH")
        self.rejected("CVEL_V1", self.boot, epoch, deadline, 3, -45, 70)
        self.rejected("CVEL_V1", self.boot, current_epoch, deadline, 2, -45, 70)
        self.rejected("CVEL_V1", self.boot, current_epoch, deadline, 1, -45, 70)
        self.rejected("CVEL_V1", self.boot, current_epoch, decimal(stopped, "device_ms"), 3, -45, 70)
        armed = self.verify_target(current_epoch, deadline, (-45, 70), pwm=True)

        self.phase = "watchdog"
        # Deliberately leave UART idle across expiry, including no status polling.
        self.sleep(0.26)
        stopped = self.state()
        require(stopped["mode"] == "BRAKING" and stopped["reason"] == "COMMAND_WATCHDOG"
                and stopped["epoch"] == current_epoch + 1 and decimal(stopped, "device_ms") >= deadline
                and stopped["right_applied_mode"] == stopped["left_applied_mode"] == "BRAKE",
                "WATCHDOG_STOP_NOT_VERIFIED")
        self.require_zero(stopped)
        self.report["watchdog"] = {"last_armed_device_ms": decimal(armed, "device_ms"),
                                   "deadline_device_ms": deadline,
                                   "first_brake_observed_device_ms": decimal(stopped, "device_ms")}
        self.settled("COMMAND_WATCHDOG")
        self.sample("READY")

        self.phase = "rearm_and_final_stationary"
        stopped = self.state()
        self.rejected("CVEL_V1", self.boot, stopped["epoch"], self.deadline(stopped), 1, 60, -40)
        epoch, deadline = self.arm_and_target(self.state(), (60, -40))
        self.sleep(0.025)
        self.verify_target(epoch, deadline, (60, -40), pwm=True)
        self.stop_active(epoch, deadline)
        self.stationary_series()
        self.verify_legacy_status()
        final = self.state()
        self.require_zero(final)
        require(final["mode"] == "STOPPED", "FINAL_MODE_NOT_STOPPED")
        self.report["final_continuous_state"] = final
        self.finished = True

    def cleanup(self):
        if self.finished or not self.entry_attempted:
            return
        self.phase = "cleanup_priority_stop"
        for _ in range(2):
            try:
                self.stop()
                self.settled("STOP_REQUESTED")
                self.report["cleanup_stop_verified"] = True
                return
            except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as exc:
                self.report.setdefault("cleanup_errors", []).append(f"{type(exc).__name__}:{exc}")
        self.report["cleanup_stop_verified"] = False
        self.report["refusal_reasons"].append("CLEANUP_STOP_UNVERIFIED")


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def qualify(state_dir, disconnected):
    root = Path(tempfile.mkdtemp(prefix="step76_2_v16_motor_off.", dir=state_dir))
    report = {"result": "BLOCKED", "evidence": str(root), "refusal_reasons": [],
              "firmware_build_expected": BUILD, "expected_application_sha256": APPLICATION_SHA256,
              "traction_power_disconnected": disconnected, "traction_power_provenance": "OPERATOR_ATTESTATION",
              "navigation_admitted": False, "powered_motion_authorized": False,
              "uart_port": str(PORT), "uart_timeout_s": TIMEOUT_S,
              "source_sha256": {Path(path).name: sha256(Path(path)) for path in
                                (__file__, uart.__file__, encoder.__file__, uart_http_transport.__file__)}}
    session_started = False
    try:
        require(disconnected, "TRACTION_POWER_DISCONNECT_NOT_CONFIRMED")
        with ((root / "uart_attempts.jsonl").open("x") as journal,
              (root / "encoder_samples.jsonl").open("x") as samples,
              uart.open_uart(PORT, state_dir) as fd):
            session_started = True
            trial = Qualification(Session(fd, journal), samples, report)
            try:
                trial.run()
                report["result"] = "PASS"
            except (OSError, ValueError, RuntimeError, KeyboardInterrupt) as exc:
                report.update(result="FAIL" if trial.entry_attempted else "BLOCKED", failed_phase=trial.phase)
                report["refusal_reasons"].append(f"{type(exc).__name__}:{exc}")
            finally:
                trial.cleanup()
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as exc:
        report["result"] = "FAIL" if session_started else "BLOCKED"
        report["refusal_reasons"].append(f"{type(exc).__name__}:{exc}")
    finally:
        if session_started:
            try:
                report["uart_owners_after_close"] = sorted(uart.owners(PORT.resolve(strict=True)))
                require(not report["uart_owners_after_close"], "UART_RELEASE_UNVERIFIED")
            except (OSError, ValueError, RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as exc:
                report["result"] = "FAIL"
                report["refusal_reasons"].append(f"{type(exc).__name__}:{exc}")
        (root / "qualification.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
        manifest = root / "SHA256SUMS.txt"
        manifest.write_text("".join(f"{sha256(path)}  {path.name}\n" for path in sorted(root.iterdir())))
    return {**report, "manifest_sha256": sha256(manifest)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--traction-power-disconnected", action="store_true",
                        help="attest that you physically disconnected traction power and wheels are stationary")
    args = parser.parse_args()
    STATE_DIR.mkdir(mode=0o700, parents=True, exist_ok=True)

    def terminate(_signal, _frame):
        raise KeyboardInterrupt("SIGTERM")

    signal.signal(signal.SIGTERM, terminate)
    report = qualify(STATE_DIR, args.traction_power_disconnected)
    print(json.dumps(report, indent=2))
    return {"PASS": 0, "FAIL": 1, "BLOCKED": 2}[report["result"]]


if __name__ == "__main__":
    raise SystemExit(main())
