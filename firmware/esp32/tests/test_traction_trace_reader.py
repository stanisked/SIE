from io import StringIO
from types import SimpleNamespace
import json

import pytest

from tools.diagnostics.step76.read_traction_trace import read_trace


def test_trace_reader_preserves_overwrite_count_and_order():
    replies = iter([(200, {"version": 1, "boot_session_id": "boot", "oldest": "9", "next": "11",
                           "cursor": str(cursor), "record": {"epoch": 3} if cursor < 11 else None})
                    for cursor in (9, 10, 11)])
    requested = []

    def request(phase, operation, cursor):
        assert operation == "CTRACE_V1"
        requested.append(cursor)
        return next(replies)

    journal = StringIO()
    result = read_trace(SimpleNamespace(request=request), journal)
    assert requested == [0, 10, 11]
    assert result["overwritten"] == 8 and result["records"] == 2
    assert [json.loads(row)["cursor"] for row in journal.getvalue().splitlines()] == [9, 10]


def test_trace_reader_preserves_disarmed_requirement_refusal():
    session = SimpleNamespace(request=lambda *args: (409, {"reason": "TRACTION_TRACE_READ_REQUIRES_DISARMED_STABLE_STATE"}))
    with pytest.raises(ValueError, match="TRACTION_TRACE_REFUSED:409"):
        read_trace(session, StringIO())


def test_trace_reader_rejects_a_different_boot_before_recording():
    reply = {"version": 1, "boot_session_id": "unexpected", "oldest": "1",
             "next": "2", "cursor": "1", "record": {"epoch": 3}}
    session = SimpleNamespace(request=lambda *args: (200, reply))
    journal = StringIO()
    with pytest.raises(ValueError, match="TRACTION_TRACE_BOOT_MISMATCH"):
        read_trace(session, journal, expected_boot="expected")
    assert not journal.getvalue()
