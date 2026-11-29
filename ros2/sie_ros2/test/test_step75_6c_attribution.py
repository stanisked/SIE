"""Attribution geometry, phase challenge, and real archive/ray reconciliation."""
import math
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
from step75_6c.self_body_attribution import (
    PHASES, attribution_result, check_raster, phase_result, reconcile, require_setup, survey_scan,
)
from step75_6c.attribution_session import AttributionSession

SETUP = {
    "target_x_m": -.221, "target_y_m": [.0107, .017], "target_z_floor_m": [.211, .233],
    "column_xy_m": [-.220, 0], "column_radius_m": .0095,
    "survey_uncertainty_m": .00025, "registration_uncertainty_m": .003,
    "sightline_range_m": .55, "sightline_uncertainty_m": .008,
    "sightline_verified": True, "target_clearance_verified": True, "baseline_target_removed": True,
    "survey_method": "fixture caliper and witness marks", "target_surface": "matte card",
}


def test_outboard_face_is_clear_and_straddling_bin_separate():
    setup = require_setup(SETUP, ROOT)
    assert setup["target_ray_clearance_lower_bound_m"] > 0
    # The guaranteed target sector intersects the first ray centerline,
    # and overlaps a different beam bin spanning the physical tangent.
    scan = {"angle_min": math.radians(176.766), "angle_increment": math.radians(.719),
            "ranges": [.221, .220], "intensities": [142.0, 81.0], "range_min": .02, "range_max": 10}
    direct, edge = survey_scan(scan, setup)
    assert direct["target_compatible"] and direct["intensity"] == 142.0
    assert edge["sampling_bin_straddles_nominal_edge"] and not edge["guaranteed_target_centerline"]
    assert not edge["target_compatible"]


@pytest.mark.parametrize("override", [
    {"target_y_m": [.008, .014]}, {"survey_uncertainty_m": .001}, {"sightline_verified": False},
    {"target_clearance_verified": False}, {"target_x_m": -.217}, {"target_z_floor_m": [.225, .245]},
    {"baseline_target_removed": False},
])
def test_unreviewed_target_or_sightline_is_blocked(override):
    with pytest.raises(ValueError, match="^BLOCKED_"):
        require_setup({**SETUP, **override}, ROOT)


def controls(target_hits):
    template = {"guaranteed_target_centerline": True, "nominal_signature": True,
                "sampling_bin_straddles_nominal_edge": True, "sightline_matches_surveyed_background": True}
    return phase_result([[{**template, "target_compatible": i < target_hits}] for i in range(20)])


def test_preregistered_phase_challenge_requires_reversal_and_sightline():
    phases = dict(zip(PHASES, map(controls, (0, 16, 2)), strict=True))
    assert attribution_result(phases) == "EXTERNAL_TARGET_DISCRIMINATED_AT_CLEAR_CENTERLINES"
    assert attribution_result({**phases, "A2": controls(16)}).startswith("INCONCLUSIVE")
    assert attribution_result({**phases, "B": {**phases["B"], "edge_overlap": 9}}).startswith("BLOCKED")
    assert attribution_result({**phases, "A": {**phases["A"], "sightline_matches": 0}}).endswith("SIGHTLINE_UNCONFIRMED_IN_SCANS")


def test_raw_recorder_labels_original_source_time_and_preserves_indexing(tmp_path):
    clock = SimpleNamespace(nanoseconds=100)
    node = SimpleNamespace(evidence=tmp_path, ld19_startup_gid=b"source",
                           get_clock=lambda: SimpleNamespace(now=lambda: clock))
    survey = tmp_path / "setup.json"
    survey.write_text(json.dumps(SETUP))
    session = AttributionSession(node, ROOT, survey, None)
    clock.nanoseconds = 200
    session.mark("TRANSITION")
    clock.nanoseconds = 300
    session.mark("B")

    stamp = SimpleNamespace(sec=0, nanosec=295)
    message = SimpleNamespace(
        header=SimpleNamespace(frame_id="ld19_sensor", stamp=stamp),
        ranges=[.221, math.inf], intensities=[120., 72.], angle_min=math.radians(176.766),
        angle_max=math.radians(177.485), angle_increment=math.radians(.719), time_increment=0.,
        scan_time=.1, range_min=.02, range_max=10.,
    )
    session.scan(message, 301, b"source")
    stamp.nanosec = 305
    session.scan(message, 310, b"source")
    rows = [json.loads(line) for line in (tmp_path / "attribution_raw.jsonl").read_text().splitlines()]
    assert [row["phase"] for row in rows] == ["TRANSITION", "B"]
    assert rows[0]["candidate_beams"] == [] and rows[0]["receipt_ros_ns"] == 301
    assert rows[1]["ranges"] == [.221, "+Inf"]
    assert [beam["beam_index"] for beam in rows[1]["candidate_beams"]] == [0, 1]
    assert rows[1]["candidate_beams"][1]["intensity"] == 72.
    with pytest.raises(ValueError, match="SOURCE_ORDER"):
        session.scan(message, 320, b"source")
    with pytest.raises(ValueError, match="AUTHORITY"):
        session.scan(message, 321, b"another-source")


def observed(ns, phase="A", beams=101):
    s, n = divmod(ns, 10**9)
    return {"phase": phase, "raw": {"header": {"frame_id": "ld19_sensor", "stamp": {"sec": s, "nanosec": n}},
                                     "ranges": [1.2] * beams}}


def native_row(ns, identity=0):
    return f"SCAN {identity} {float(ns) / 1e9:.17g} 0 0 0 0 0 0 -0.025 0 0 101 -0.5 0.01 0.02 2 1.8"


@pytest.mark.parametrize("case", ["unseen", "double_collision", "duplicate_id", "duplicate_stamp", "beam_count"])
def test_accepted_id_never_inferred_from_nearest_receipt(case):
    start = 1795900545000000000
    rows = {start: observed(start)}
    output = native_row(start)
    if case == "unseen":
        output = native_row(start + 200_000)
    elif case == "double_collision":
        rows[start + 1] = observed(start + 1)
    elif case == "duplicate_id":
        rows[start + 200_000] = observed(start + 200_000)
        output += "\n" + native_row(start + 200_000)
    elif case == "duplicate_stamp":
        output += "\n" + native_row(start, 1)
    else:
        rows[start] = observed(start, beams=102)
    with pytest.raises(ValueError, match="ACCEPTED_SCAN_"):
        reconcile(output, rows)


def test_native_rays_account_for_endpoint_pass_increment_and_missing_rows():
    one = [{"karto_scan_id": 3}]
    assert check_raster("RAY 3 7 8 4 1\nCELL 7 8 5 1 100", one, [(7, 8)])[1] == {(7, 8): (5, 1, 100)}
    with pytest.raises(ValueError, match="INCOMPLETE_ACCEPTED_RAY_JOURNAL"):
        check_raster("CELL 7 8 5 1 100", one, [(7, 8)])
    with pytest.raises(ValueError, match="ACCEPTED_RAY_COUNTER_MISMATCH"):
        check_raster("RAY 3 7 8 4 1\nCELL 7 8 4 1 100", one, [(7, 8)])


@pytest.mark.skipif(not all(os.getenv(v) for v in ("SIE_ATTRIBUTION_READER", "SIE_ATTRIBUTION_FIXTURE")),
                    reason="local Karto 2.8.5 native reader and fixture binaries required")
def test_real_mapper_snapshot_integration(tmp_path):
    snapshot = str(tmp_path / "accepted")
    subprocess.run([os.environ["SIE_ATTRIBUTION_FIXTURE"], snapshot], check=True, timeout=10)
    binary = os.environ["SIE_ATTRIBUTION_READER"]
    start = 1795900545000000000
    stamps = [start + delta for delta in (0, 100_000_000, 200_000_000)]
    raw = dict(zip(stamps, (observed(ns, phase) for ns, phase in zip(stamps, PHASES)), strict=True))
    accepted = reconcile(subprocess.check_output([binary, snapshot], text=True, timeout=10), raw)
    assert [row["source_stamp_ns"] for row in accepted] == [stamps[0], stamps[2]]
    assert [row["phase"] for row in accepted] == ["A", "A2"]
    assert [row["corrected_body_pose_map"][0] for row in accepted] == [0, .6]
    assert all(row["corrected_sensor_pose_map"][0] == pytest.approx(row["corrected_body_pose_map"][0] - .025)
               for row in accepted)
    args = [binary, snapshot, "100", "100", "-2", "-2", ".05", "2"]
    cells = [(42, 40), (55, 40)]
    counts = subprocess.check_output(args, input="42 40\n55 40\n", text=True, timeout=10)
    rays, totals = check_raster(counts, accepted, cells)
    assert rays[(0, 42, 40)][0] > 0 and rays[(1, 42, 40)] == (0, 0)
    assert rays[(1, 55, 40)][0] > 0 and totals[(55, 40)][0] > rays[(1, 55, 40)][0]
    Path(snapshot + ".data").write_bytes(b"truncated")
    bad = subprocess.run([binary, snapshot], capture_output=True, text=True, timeout=5)
    assert bad.returncode == 1 and "MAPPER_ATTRIBUTION_REFUSED" in bad.stderr
