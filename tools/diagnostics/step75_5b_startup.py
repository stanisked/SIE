"""Read-only Step 75.5b STATUS preflight, before the wheel adapter starts."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import secrets
import subprocess
import time

import yaml

UART = "/dev/ttyAMA0"
MAX_ATTEMPTS = 3
RETRY_DELAY_S = 0.1
SAFE_STATUS = {
    "state": "READY", "right_pwm": 0, "left_pwm": 0, "active_command_id": None,
    "fault": None, "bounded_fault_reason": None, "steered_safety_latched": False,
    "bounded_fault_latched": False, "remote_stop_pending": False,
}


def startup_status(serial, expected_boot, attempts, *, delay=time.sleep):
    expected = dict(SAFE_STATUS)
    if expected_boot is not None:
        expected["boot_session_id"] = expected_boot
    for index in range(MAX_ATTEMPTS):
        attempt = serial.make_attempt(status=True)
        record = {"attempt": None, "status": None, "refusal": None, "will_retry": False}
        attempts.append(record)
        try:
            status = serial.exchange(attempt)
            record["status"] = status
            mismatches = [key for key, value in expected.items()
                          if key not in status or type(status[key]) is not type(value) or status[key] != value]
            if mismatches:
                raise RuntimeError(f"STATUS_MISMATCH:{','.join(mismatches)}")
            return status
        except (OSError, ValueError, RuntimeError) as exc:
            record["refusal"] = str(exc)
            record["will_retry"] = (
                isinstance(exc, TimeoutError) and str(exc) == "UART_REPLY_TIMEOUT"
                and attempt.written_hex == attempt.request_hex and not attempt.response_hex
                and attempt.received_ns is None and index + 1 < MAX_ATTEMPTS
            )
            if not record["will_retry"]:
                raise
        finally:
            record["attempt"] = asdict(attempt)
        delay(RETRY_DELAY_S)
    raise AssertionError("STATUS startup retry limit exceeded")


def verify_startup(source, evidence_path, expected_boot=None):
    from sie_ros2.wheel_odometry_uart import ReadOnlyUart, open_uart

    for name in ("run_shadow_uart", "supervised_bounded_executor", "live_steered_forward",
                 "shadow_supervisor", "shadow_edge_turn"):
        result = subprocess.run(["pgrep", "-f", name], capture_output=True, timeout=2)
        if result.returncode != 1:
            raise RuntimeError(f"MOTION_RUNNER_CHECK_REFUSED:{name}")

    path = source / "ros2/sie_ros2/config/wheel_odometry_v1.yaml"
    timeout = yaml.safe_load(path.read_text())["sie_wheel_odometry"]["ros__parameters"]["uart_timeout_s"]
    attempts = []
    status = None
    try:
        with open_uart(UART, Path.home() / ".local/state/sie") as fd:
            serial = ReadOnlyUart(fd, timeout, time.time_ns)
            # The diagnostic uses a separate request ID range from the
            # production wheel adapter, and never reuses an ID on a retry.
            serial.index = (1 << 30) | secrets.randbits(30)
            status = startup_status(serial, expected_boot, attempts)
    finally:
        evidence_path.write_text(json.dumps({
            "attempt": attempts[-1]["attempt"] if attempts else None,
            "status": attempts[-1]["status"] if attempts else None,
            "expected_boot": expected_boot,
            "uart_timeout_s": timeout,
            "attempts": attempts,
        }, indent=2) + "\n")
        print("Read-only STATUS evidence:", evidence_path, flush=True)
    return path, status


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    _, status = verify_startup(args.source, args.evidence)
    print("Verified current ESP32 boot ID:", status["boot_session_id"])
    print("Live diagnostics obtain and verify their own boot baseline through read-only STATUS.")


if __name__ == "__main__":
    main()
