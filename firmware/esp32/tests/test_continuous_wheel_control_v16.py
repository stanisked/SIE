"""Native execution of the motor-off v16 controller and legacy invariants."""
from bisect import bisect_right
import hashlib
import json
import math
import os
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
                                  "loaded", "loaded_protection", "rate_guard", "recorded_opposite_direction", "stop_settle_retry",
                                  "adaptive_velocity", "smooth_velocity", "low_speed_approach", "low_speed_stall", "traction_trace", "load_recovery", "manual_motion_blocked"])
def test_wheel_core(core, case):
    subprocess.run([core, case], check=True, timeout=5)


def test_speed_hysteresis_recorded_replay(core):
    fixture = Path(__file__).with_name("step77_6_sBSzs1_traction_replay.txt")
    with fixture.open("rb") as inputs:
        subprocess.run([core, "speed_hysteresis_replay"], stdin=inputs, check=True, timeout=5)



def test_bpuxdn_recorded_recovery_effort(core):
    root = os.environ.get("SIE_BPUXDN_EVIDENCE_ROOT")
    if root is None:
        pytest.skip("set SIE_BPUXDN_EVIDENCE_ROOT to the original mission and CTRACE evidence")

    def verified(dirname, digest, member):
        directory = Path(root) / dirname
        manifest = (directory / "SHA256SUMS.txt").read_bytes()
        assert hashlib.sha256(manifest).hexdigest() == digest
        for line in manifest.decode().splitlines():
            expected, path = line.split(maxsplit=1)
            assert hashlib.sha256((directory / path).read_bytes()).hexdigest() == expected
        with (directory / member).open() as stream:
            return [json.loads(line) for line in stream]

    captured = verified("BPuxDN_traction_trace.AucIqF",
                        "664819c4bf9b00ede37d1eed163ced464171f7a74b391003dae9864ce8809ed5",
                        "traction_trace.jsonl")
    uart = verified("sie_exploration.BPuxDN",
                    "01cc266be43c3121b1937c5c446bf858df37538f77650a202d79738503e6d61b",
                    "unified_uart.jsonl")
    rows = [row for row in captured if 800 <= row["cursor"] <= 822]
    assert [row["cursor"] for row in rows] == list(range(800, 823))
    assert {row["boot_session_id"] for row in rows} == {"79210B7CE19C5675"}
    assert all(row["epoch"] == 49 and row["left"][1] and row["left"][6] == 2 for row in rows)
    fault = next(row for row in captured if row["cursor"] == 823)
    assert fault["mode"] == 5 and int(fault["applied_us"]) // 1000 == 137229

    targets = {row["sequence"]: row["targets"] for row in uart
               if row["event"] == "target_delivered" and row["epoch"] == 49}
    totals = [(row["sample"]["sample_monotonic_us"], row["sample"]["left_total_signed_ticks"])
              for row in uart if row["event"] == "sample"]
    stamps = [stamp for stamp, _ in totals]
    start = int(rows[0]["encoder_us"])
    index = bisect_right(stamps, start)
    assert totals[index - 1][1] == totals[index][1] == 3232
    assert totals[-1][1] == 3237
    metres_per_tick = math.pi * .0652 / 206
    previous_rate = None
    window_start = int(next(row for row in captured if row["cursor"] == 799)["encoder_us"])
    inputs = []
    for row in rows:
        at = int(row["encoder_us"])
        right, left = row["right"], row["left"]
        assert [right[5], left[5]] == targets[row["sequence"]]
        index = bisect_right(stamps, at)
        lower = totals[index - 1][1] - 3232
        upper = totals[min(index, len(totals) - 1)][1] - 3232
        rate = left[4]
        if rate != previous_rate:
            # The captured estimator changes identify the window
            # boundaries in this interval. Use UART totals as bounds,
            # since it does not expose all within-window tick times.
            quantum = metres_per_tick / ((at - window_start) * 1e-6)
            window_start = at
            previous_rate = rate
        desired = left[5] * metres_per_tick
        correction = min(.025, max(-.025, -1.5 * row["path_error_m"]))
        target = min(desired + .025, max(0., desired + correction))
        inputs.append(f"{(int(row['applied_us']) - int(rows[0]['applied_us']) + 500) // 1000} "
                      f"{target} {rate} {quantum} {lower} {upper} {left[7]}")
    output = subprocess.check_output(
        [core, "recorded_recovery_effort"], input="\n".join(inputs), text=True, timeout=5)
    results = [tuple(map(int, line.split())) for line in output.splitlines()]
    assert next(t for t, old, _, _ in results if old == 235) == 440
    assert next(t for t, _, early, late in results if early == late == 235) == 120
    assert all(170 <= pwm <= 235 for _, *pwms in results for pwm in pwms)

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
        "sendWheelEncoderTelemetry", "handleContinuousPwm", "handleUartFrame",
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

def test_dthepf_coast_recovery_replay(core):
    root = os.environ.get("SIE_BPUXDN_EVIDENCE_ROOT")
    if root is None:
        pytest.skip("set SIE_BPUXDN_EVIDENCE_ROOT to verified physical evidence")
    directory = Path(root) / "dTHePf_traction_trace.ak9G4j"
    manifest = (directory / "SHA256SUMS.txt").read_bytes()
    assert hashlib.sha256(manifest).hexdigest() == "04df208d71e028d9035a93fecec73edad9afb5cae229370883b7aeef7886b14a"
    for line in manifest.decode().splitlines():
        expected, path = line.split(maxsplit=1)
        assert hashlib.sha256((directory / path).read_bytes()).hexdigest() == expected
    rows = {r["cursor"]: r for line in (directory / "traction_trace.jsonl").read_text().splitlines()
            if (r := json.loads(line))["epoch"] in (37, 38)}
    before, coast, resume, deficit, last = (rows[n] for n in (466, 467, 471, 476, 478))
    assert [r["right"][7] for r in (before, coast, resume, deficit, last)] == [-225, 0, -170, -175, -185]
    metres_per_tick = math.pi * .0646 / 205
    target = abs(deficit["right"][5]) * metres_per_tick + 1.5 * deficit["path_error_m"]
    quantum = metres_per_tick / .1
    answer = subprocess.check_output(
        [core, "coast_recovery_replay"],
        input=f"{target} {deficit['right'][4]} {quantum} {metres_per_tick} 225 50",
        text=True, timeout=5)
    assert int(answer) == 214
