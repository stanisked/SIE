"""Independent overlap challenges and evidence integrity for offline v2."""
import hashlib
import json
import math
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools/diagnostics"))
from step75_6c.self_body_filter_v2 import POLICY_V2, load_filter_v2
from step75_6c.self_body_replay_v2 import read_manifest


@pytest.fixture
def classifier():
    return load_filter_v2(ROOT)


def scan(angle, value, *, resolution=0.72):
    return {
        "header": {"frame_id": "ld19_sensor", "stamp": {"sec": 15, "nanosec": 723}},
        "angle_min": math.radians(angle), "angle_increment": math.radians(resolution),
        "range_min": 0.02, "range_max": 12.0, "ranges": [value], "intensities": [250.0],
    }


@pytest.mark.parametrize(("angle", "value", "reason"), [
    (180.0, 0.12, "RETAIN_NEARER_OBSTACLE"),
    (180.0, 0.221, "RETAIN_AMBIGUOUS_NOMINAL_AND_EMPIRICAL"),
    (177.4, 0.221, "RETAIN_AMBIGUOUS_SAMPLING_EDGE"),
    (176.6, 0.221, "RETAIN_AMBIGUOUS_EMPIRICAL_ONLY"),
    (180.0, 0.228, "RETAIN_UNCERTAIN_OUTSIDE_EMPIRICAL_SUPPORT"),
    (181.0, 0.243, "RETAIN_OUTSIDE_FOOTPRINT"),
    (181.0, 1.80, "RETAIN_DISTANT_RETURN"),
    (20.0, 0.221, "RETAIN_OUTSIDE_CANDIDATE_DIRECTION"),
    (180.0, "NaN", "RETAIN_NONFINITE"),
    (180.0, "+Inf", "RETAIN_NONFINITE"),
    (180.0, 15.0, "RETAIN_INVALID_RANGE"),
])
def test_independent_synthetic_obstacles_never_create_free_space(classifier, angle, value, reason):
    evidence = scan(angle, value)
    before = json.dumps(evidence)
    ranges, audit = classifier.evaluate(evidence)
    assert ranges == [value]
    assert json.dumps(evidence) == before
    assert audit["source_header"] == evidence["header"]
    assert audit["geometry_sha256"] == classifier.baseline.column.sha256
    assert audit["policy_sha256"] == classifier.digest
    assert audit["counts"] == {reason: 1}
    assert audit["suppression_enabled"] is False


def test_identical_signature_is_not_independent_attribution(classifier):
    # Two separate scene hypotheses with the same one-echo payload.
    body_hypothesis = scan(178.5, 0.221)
    external_target_hypothesis = scan(178.5, 0.221)
    prior, _ = classifier.baseline.evaluate(body_hypothesis)
    assert prior == ["NaN"]
    observed_body, body_audit = classifier.evaluate(body_hypothesis)
    observed_external, external_audit = classifier.evaluate(external_target_hypothesis)
    assert observed_body == observed_external == [0.221]
    assert body_audit == external_audit
    beam = external_audit["sector_beams"][0]
    assert beam["nominal_geometry_intersection"] and beam["empirical_range_support"]
    assert beam["independent_body_attribution"] is False
    assert beam["beam_index"] == 0


def test_geometry_and_runtime_gates(classifier):
    wrong = scan(180, 0.221)
    wrong["header"]["frame_id"] = "base_link"
    with pytest.raises(ValueError, match="SELF_BODY_SCAN_FRAME_MISMATCH"):
        classifier.evaluate(wrong)
    policy = json.loads(POLICY_V2.read_text())
    policy["suppression_enabled"] = True
    with pytest.raises(ValueError, match="SELF_BODY_V2_POLICY_MISMATCH"):
        load_filter_v2(ROOT, policy_bytes=json.dumps(policy).encode())


def test_nested_manifest_checks_actual_bytes(tmp_path):
    directory = tmp_path / "capture"
    (directory / "ros_log").mkdir(parents=True)
    file = directory / "ros_log/topic.log"
    file.write_bytes(b"recorded message")
    digest = hashlib.sha256(file.read_bytes()).hexdigest()
    manifest = f"{digest}  ros_log/topic.log\n".encode()
    (directory / "SHA256SUMS.txt").write_bytes(manifest)
    expected = hashlib.sha256(manifest).hexdigest()
    assert read_manifest(directory, expected) == {"ros_log/topic.log": b"recorded message"}
    file.write_bytes(b"changed")
    with pytest.raises(ValueError, match="CAPTURE_CHECKSUM_MISMATCH"):
        read_manifest(directory, expected)


def test_manifest_refuses_path_traversal_even_with_pinned_sha(tmp_path):
    manifest = f"{'0' * 64}  ros_log/../../outside\n".encode()
    (tmp_path / "SHA256SUMS.txt").write_bytes(manifest)
    with pytest.raises(ValueError, match="UNSAFE_OR_DUPLICATE_CAPTURE_MEMBER"):
        read_manifest(tmp_path, hashlib.sha256(manifest).hexdigest())
