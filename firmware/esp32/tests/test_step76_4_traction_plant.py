"""Output-dependent illustrative plant. No physical acceptance claims."""
from pathlib import Path
import subprocess
import json
import pytest

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "traction_control_v4_2_uart_shadow_v16_continuous_wheel_velocity"

@pytest.fixture(scope="module")
def model(tmp_path_factory):
    executable = tmp_path_factory.mktemp("traction_plant") / "plant"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-O2",
                    "-fsanitize=undefined", "-fno-sanitize-recover=all", "-I", str(SOURCE),
                    str(Path(__file__).with_suffix(".cpp")), "-o", str(executable)], check=True)
    return executable

@pytest.mark.parametrize("case", ["no_start", "loaded_start", "pivot_left", "pivot_right",
                                  "jam_left", "jam_right", "stop", "watchdog", "neutral"])
def test_traction_plant(model, case):
    subprocess.run([model, case], check=True, timeout=5)


@pytest.mark.parametrize("trace_key,case", [("v16_2", "trace_old_start"),
                                            ("v16_2", "trace_loaded_start"),
                                            ("v16_3", "trace_pivot"),
                                            ("v16_3_pivot", "trace_pivot")])
def test_accepted_command_trace(model, trace_key, case):
    traces = json.loads(Path(__file__).with_name("step76_4_accepted_commands.json").read_text())
    trace = traces[trace_key]
    ops = {"CARM_V1": 1, "CVEL_V1": 2, "STOP": 3}
    data = f"{trace['end_us']} {len(trace['events'])}\n"
    data += "".join(f"{e['us']} {ops[e['op']]} {e['targets'][0]} {e['targets'][1]}\n" for e in trace["events"])
    subprocess.run([model, case], input=data, text=True, check=True, timeout=5)
