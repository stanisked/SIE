"""Read the Step 77.6 ESP32 journal after the motion owner has exited."""

import argparse
import hashlib
from pathlib import Path
import tempfile

from .motor_off_v16 import PORT, STATE_DIR, Session, record, require, uart


def read_trace(session, journal, *, expected_boot=None):
    cursor = 0
    bounds = None
    boot = None
    while True:
        status, row = session.request("post_stop_traction_trace", "CTRACE_V1", cursor)
        require(status == 200 and row.get("version") == 1, f"TRACTION_TRACE_REFUSED:{status}:{row}")
        oldest, end = int(row["oldest"]), int(row["next"])
        current = int(row["cursor"])
        require(1 <= oldest <= end and end - oldest <= 384, "INVALID_TRACTION_TRACE_RANGE")
        require(current == (cursor or oldest), "TRACTION_TRACE_CURSOR_GAP")
        if bounds is None:
            bounds = oldest, end
            boot = row["boot_session_id"]
            require(expected_boot is None or boot == expected_boot, "TRACTION_TRACE_BOOT_MISMATCH")
        require((oldest, end) == bounds and row["boot_session_id"] == boot, "TRACTION_TRACE_CHANGED")
        if current == end:
            require(row["record"] is None, "TRACTION_TRACE_TRAILING_RECORD")
            return {"boot_session_id": boot, "records": end - oldest, "overwritten": oldest - 1,
                    "oldest": oldest, "next": end}
        require(current < end and isinstance(row["record"], dict), "TRACTION_TRACE_RECORD_MISSING")
        record(journal, {"cursor": current, "boot_session_id": boot, **row["record"]})
        cursor = current + 1


def extract_trace(evidence, port, *, expected_boot=None):
    with (evidence / "traction_trace_uart_attempts.jsonl").open("x") as attempts, \
         (evidence / "traction_trace.jsonl").open("x") as journal:
        with uart.open_uart(port, STATE_DIR) as fd:
            return read_trace(Session(fd, attempts), journal, expected_boot=expected_boot)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=Path, default=PORT)
    args = parser.parse_args()
    state = STATE_DIR / "evidence"
    state.mkdir(parents=True, exist_ok=True)
    evidence = Path(tempfile.mkdtemp(prefix="step77_6_traction.", dir=state))
    print(evidence, flush=True)
    summary = extract_trace(evidence, args.port)
    with (evidence / "qualification.json").open("x") as output:
        record(output, summary)
    with (evidence / "SHA256SUMS.txt").open("x") as manifest:
        for name in ("qualification.json", "traction_trace.jsonl", "traction_trace_uart_attempts.jsonl"):
            digest = hashlib.sha256((evidence / name).read_bytes()).hexdigest()
            manifest.write(f"{digest}  {name}\n")


if __name__ == "__main__":
    main()
