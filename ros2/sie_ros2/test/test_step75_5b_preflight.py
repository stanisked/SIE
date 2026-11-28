"""Local graph and simulated UART regressions for the live diagnostic preflight."""
import json
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.context import Context
from std_msgs.msg import String

from sie_ros2.wheel_odometry_uart import FIRMWARE_BUILD, ReadOnlyUart, decode_status, frame_crc
from tools.diagnostics import step75_5b_graph_probe as graph_probe
from tools.diagnostics import step75_5b_startup as startup

BOOT = "23456789ABCDEF12"


@pytest.fixture
def context():
    ctx = Context()
    rclpy.init(args=[], context=ctx)
    yield ctx
    ctx.try_shutdown()


def test_empty_graph_excludes_its_observer(context):
    result = graph_probe.inspect_domain(context=context, settle_s=0.4)
    assert result["result"] == "EMPTY"
    assert result["observer_identity_seen"]
    assert result["foreign_nodes"] == []
    assert result["publishers"] == []


def test_occupied_graph_keeps_hidden_cli_node_and_publishers(context):
    node = rclpy.create_node("_ros2cli_2085", namespace="/peer", context=context)
    try:
        node.create_publisher(String, "/_foreign_topic", 10)
        result = graph_probe.inspect_domain(context=context, settle_s=0.4)
        assert result["result"] == "OCCUPIED"
        assert {"namespace": "/peer", "name": "_ros2cli_2085", "count": 1} in result["foreign_nodes"]
        assert any(
            pub["name"] == "_ros2cli_2085" and pub["namespace"] == "/peer"
            and pub["topic"] == "/_foreign_topic" and pub["gid"]
            for pub in result["publishers"]
        )
    finally:
        node.destroy_node()


def test_foreign_node_matching_observer_identity_is_retained(context, monkeypatch):
    monkeypatch.setattr(graph_probe, "uuid4", lambda: SimpleNamespace(hex="collision"))
    node = rclpy.create_node("_sie_step755_graph_collision", context=context)
    try:
        node.create_publisher(String, "/duplicate_identity_topic", 10)
        result = graph_probe.inspect_domain(context=context, settle_s=0.4)
        assert result["result"] == "OCCUPIED"
        assert {"namespace": "/", "name": "_sie_step755_graph_collision", "count": 1} in result["foreign_nodes"]
        assert any(pub["topic"] == "/duplicate_identity_topic" for pub in result["publishers"])
    finally:
        node.destroy_node()


class FakeSerial(ReadOnlyUart):
    def __init__(self, outcomes):
        super().__init__(-1, 0.25, lambda: 1)
        self.outcomes = iter(outcomes)
        self.stale_id = None

    def exchange(self, attempt):
        assert attempt.operation == "STATUS"
        attempt.written_hex = attempt.request_hex
        outcome = next(self.outcomes)
        if outcome == "timeout":
            self.stale_id = attempt.request_id
            raise TimeoutError("UART_REPLY_TIMEOUT")
        if outcome == "partial timeout":
            attempt.response_hex = b"@1|".hex()
            raise TimeoutError("UART_REPLY_TIMEOUT")
        if outcome == "send timeout":
            attempt.written_hex = attempt.request_hex[:4]
            raise TimeoutError("UART_SEND_TIMEOUT")
        body = {**startup.SAFE_STATUS, "firmware_build_id": FIRMWARE_BUILD, "boot_session_id": BOOT}
        if isinstance(outcome, dict):
            body.update(outcome)
        response_id = self.stale_id if outcome == "late reply" else attempt.request_id
        core = b"@1|" + response_id.encode() + b"|200|" + json.dumps(body).encode()
        crc = b"0000" if outcome == "crc error" else frame_crc(core)
        response = core + b"|" + crc + b"\n"
        attempt.response_hex = response.hex()
        attempt.received_ns = 17
        return decode_status(response, attempt.request_id)


def test_startup_status_recovers_with_a_fresh_request_id():
    serial = FakeSerial(["timeout", "ok"])
    attempts, delays = [], []
    assert startup.startup_status(serial, BOOT, attempts, delay=delays.append)["boot_session_id"] == BOOT
    assert [row["attempt"]["request_id"] for row in attempts] == ["00000001", "00000002"]
    assert [row["will_retry"] for row in attempts] == [True, False]
    assert delays == [0.1]
    assert serial.timeout_s == 0.25


@pytest.mark.parametrize(("outcomes", "error", "match", "count"), [
    (["timeout"] * 3, TimeoutError, "^UART_REPLY_TIMEOUT$", 3),
    (["partial timeout"], TimeoutError, "^UART_REPLY_TIMEOUT$", 1),
    (["send timeout"], TimeoutError, "^UART_SEND_TIMEOUT$", 1),
    (["timeout", "late reply"], ValueError, "^STATUS_INVALID_RESPONSE$", 2),
    (["crc error"], ValueError, "^STATUS_CRC_MISMATCH$", 1),
    ([{"boot_session_id": "FFFFFFFFFFFFFFFF"}], RuntimeError, "^STATUS_MISMATCH:boot_session_id$", 1),
    ([{"right_pwm": 1}], RuntimeError, "^STATUS_MISMATCH:right_pwm$", 1),
    ([{"steered_safety_latched": True}], ValueError, "^CONTROLLER_STATUS_FAULT_OR_PENDING$", 1),
    ([{"firmware_build_id": "other"}], ValueError, "^FIRMWARE_BUILD_MISMATCH$", 1),
])
def test_startup_retry_remains_bounded_and_strict(outcomes, error, match, count):
    attempts = []
    with pytest.raises(error, match=match):
        startup.startup_status(FakeSerial(outcomes), BOOT, attempts, delay=lambda _: None)
    assert len(attempts) == count
    assert len({row["attempt"]["request_id"] for row in attempts}) == count
    assert not attempts[-1]["will_retry"]
