"""Native execution of the motor-off v16 controller and legacy invariants."""
from pathlib import Path
import re
import subprocess

import pytest

from firmware.esp32.tests.test_wheel_encoder_telemetry_v1 import V15, sketch
from firmware.esp32.tools.wheel_encoder_telemetry_v1 import decode_reply

ROOT = Path(__file__).resolve().parents[1]
V16 = ROOT / "traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity"


def function(source, name):
    match = re.search(rf"^\w[^\n]*?\b{name}\([^;{{}}]*?\)\s*\n\{{\n.*?^\}}\n",
                      source, re.M | re.S)
    assert match is not None, name
    return match[0]


@pytest.fixture(scope="module")
def core(tmp_path_factory):
    executable = tmp_path_factory.mktemp("v16") / "wheel_control"
    subprocess.run(
        ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O2",
         "-fsanitize=undefined", "-fno-sanitize-recover=all",
         "-I", str(V16), "-o", str(executable), str(Path(__file__).with_suffix(".cpp"))],
        check=True,
    )
    return executable


@pytest.mark.parametrize("case", ["signs", "stop", "watchdog", "faults", "relocation", "telemetry",
                                  "loaded", "loaded_protection", "rate_guard", "stop_settle_retry",
                                  "adaptive_velocity", "smooth_velocity", "low_speed_approach", "low_speed_stall", "traction_trace"])
def test_wheel_core(core, case):
    subprocess.run([core, case], check=True, timeout=5)


def test_speed_hysteresis_recorded_replay(core):
    fixture = Path(__file__).with_name("step77_6_sBSzs1_traction_replay.txt")
    with fixture.open("rb") as inputs:
        subprocess.run([core, "speed_hysteresis_replay"], stdin=inputs, check=True, timeout=5)


def test_legacy_motion_and_guard_implementations_retained():
    old, new = sketch(V15), sketch(V16)
    for name in ("setDrivePwm", "stopMotors", "brakeMotorsWithTrace",
                 "beginBoundedBraking", "updateBoundedBraking", "handleAckFault",
                 "readMotionCounts", "updateMotion", "queueBoundedMotionRequest", "handleShadowTurn",
                 "onRightEncoderA", "onLeftEncoderA"):
        assert function(old, name) == function(new, name)
    for file in ("brake_timing.h", "command_replay_guard.h", "fault_snapshot.h", "remote_stop_observer.h"):
        assert (V15 / file).read_bytes() == (V16 / file).read_bytes()
    guard = function(new, "steeredSafetyTask")
    assert guard.replace("    if (continuousOwnsMotors.load()) {\n      vTaskDelay(1);\n      continue;\n    }\n", "") == (
        function(old, "steeredSafetyTask")
    )


def test_protocol_dispatch_exclusive_and_gpio_drive_veto():
    source = sketch(V16)
    dispatcher = function(source, "handleUartFrame")
    assert dispatcher.index("uartCrc16(core)") < dispatcher.index('fields[2] == "STOP"')
    assert dispatcher.index('fields[2] == "STOP"') < dispatcher.index("CONTINUOUS_OWNS_MOTORS")
    assert dispatcher.index("CONTINUOUS_OWNS_MOTORS") < dispatcher.index('fields[2] == "MOVE"')
    handler = function(source, "handleContinuousRequest")
    assert handler.index("BOOT_SESSION_MISMATCH") < handler.index("continuous.enter(")
    assert handler.index("!motionOrSquareIsBusy()") < handler.index("continuousOwnsMotors.store(true)")
    loop = function(source, "loop")
    assert loop.index("if (continuousOwnsMotors.load())") < loop.index("updateMotion();")
    assert "constexpr bool CONTINUOUS_DRIVE_OUTPUT_ENABLED = false;" in source
    outputs = function(source, "writeContinuousWheel")
    assert outputs.index("!CONTINUOUS_DRIVE_OUTPUT_ENABLED") < outputs.index("analogWrite(")


@pytest.mark.parametrize("powered", [False, True])
def test_actual_v16_framed_uart_dispatch(tmp_path, powered):
    source = sketch(V16)
    functions = (
        "onRightEncoderA", "onLeftEncoderA", "resetEncoderCounts", "uartCrc16",
        "uartHex16", "uartHexIdValid", "sendUartReply", "sampleWheelEncoderTelemetry",
        "continuousPinModeName", "continuousEncoderState", "sendContinuousStatus",
        "parseUint32Strict", "parseContinuousTarget", "parseContinuousDeadline", "handleContinuousRequest",
        "sendWheelEncoderTelemetry", "handleUartFrame",
    )
    (tmp_path / "wheel_encoder_sketch.inc").write_text(
        "\n".join(function(source, name) for name in functions)
    )
    executable = tmp_path / "uart"
    power_build = ["-DSIE_TEST_V16_POWERED"] if powered else []
    subprocess.run(
        ["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread", "-DSIE_TEST_V16",
         "-fsanitize=undefined", "-fno-sanitize-recover=all", *power_build,
         "-I", str(tmp_path), "-I", str(V16), "-o", str(executable),
         str(Path(__file__).with_name("wheel_encoder_telemetry_sketch_harness.cpp"))],
        check=True,
    )
    frame = subprocess.check_output([executable, "v16-dispatch"], timeout=5)
    sample = decode_reply(frame, "00000020")
    assert sample.sample_sequence == 1
    assert sample.controller_state == "BRAKING"
    assert sample.right_total_signed_ticks == sample.left_total_signed_ticks == 0
