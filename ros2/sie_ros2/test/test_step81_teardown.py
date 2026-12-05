"""Verify the Jazzy graph observer from a process separate from the probe."""

import json
import os

import pytest


@pytest.mark.skipif(not os.environ.get("SIE_STEP80_DDS"), reason="isolated DDS fixture opt-in")
def test_independent_inventory_after_probe_exit_still_detects_a_live_foreign_node():
    import subprocess
    import sys

    child = ("import sys, rclpy; rclpy.init(); node = rclpy.create_node('sie_step80_probe'); "
             "print('READY', flush=True); sys.stdin.readline(); node.destroy_node(); rclpy.try_shutdown()")
    command = [sys.executable, "-m", "tools.diagnostics.step75_5b_graph_probe"]
    probe = subprocess.Popen([sys.executable, "-c", child], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             text=True)
    try:
        assert probe.stdout.readline().strip() == "READY"
        occupied = subprocess.run(command, capture_output=True, text=True, timeout=15, check=False)
        graph = json.loads(occupied.stdout)
        assert occupied.returncode == 1 and graph["result"] == "OCCUPIED"
        assert any(node["name"] == "sie_step80_probe" for node in graph["foreign_nodes"])
        probe.communicate("\n", timeout=10)
        assert probe.returncode == 0
        empty = subprocess.run(command, capture_output=True, text=True, timeout=15, check=False)
        assert empty.returncode == 0 and json.loads(empty.stdout)["result"] == "EMPTY"
    finally:
        if probe.poll() is None:
            probe.kill()
            probe.communicate()


def test_probe_records_lifecycle_failure_separately_and_still_stops_servers(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from lifecycle_msgs.msg import State
    from tools.diagnostics import step80_native_probe as probe

    events = []

    def fail(*args, **kwargs):
        raise RuntimeError("lifecycle refusal")

    monkeypatch.setattr(probe.controller.local_costmap, "finalize_costmap", fail)
    monkeypatch.setattr(probe.rclpy, "try_shutdown", lambda: events.append("context"))
    monkeypatch.setattr(probe.subprocess, "run", lambda *a, **k: pytest.fail("observer started before exit"))

    def stop():
        events.append("servers")
        return {"rotation": {"exit_code": 0, "signals": ["SIGINT"]}}

    probe.finish(SimpleNamespace(destroy_node=lambda: events.append("node")),
                 {"behavior_server": [{"state": State.PRIMARY_STATE_ACTIVE}]},
                 SimpleNamespace(stop=stop), tmp_path, observe_graph=False)
    assert events == ["servers", "node", "context"]
    report = json.loads((tmp_path / "shutdown.json").read_text())
    assert report["lifecycle_error"] == "RuntimeError: lifecycle refusal"
    assert report["servers_exited_cleanly"]
    assert "graph_after_context_shutdown" not in report
