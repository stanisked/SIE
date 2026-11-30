"""Exercise attribution using real DDS metadata, including the Jazzy fallback."""
from collections import defaultdict
import json
import os
from pathlib import Path
from types import MethodType, SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.node import Node
from rclpy.time import Time

from tools.diagnostics import step75_5a_slam as slam


@pytest.mark.parametrize("duplicate", [False, True])
def test_native_attribution_with_two_endpoints_on_mapper_node(tmp_path, duplicate):
    executable = os.environ.get("SIE_TF_AUDIT_EXECUTABLE")
    if not executable:
        pytest.skip("Set SIE_TF_AUDIT_EXECUTABLE to the built diagnostic subscriber")

    rclpy.init(args=[])
    check = slam.Check("synthetic", {}, tmp_path, None, native_tf_audit=True)
    mapper = Node(slam.MAPPER.lstrip("/"))
    processes = slam.Processes(tmp_path)
    journal = tmp_path / "tf_receipts.txt"
    try:
        odom = check.create_publisher(slam.TFMessage, "/tf", 30)
        map_primary = mapper.create_publisher(slam.TFMessage, "/tf", 30)
        map_secondary = mapper.create_publisher(slam.TFMessage, "/tf", 30)
        processes.start("tf_audit", [str(Path(executable).resolve(strict=True)), str(journal)])
        assert slam.spin(check, processes, 5, lambda: all(
            publisher.get_subscription_count() >= 3 for publisher in (odom, map_primary, map_secondary)
        ))
        stamp = check.get_clock().now().nanoseconds
        odom.publish(slam.fixture_tf(Time(nanoseconds=stamp), 0.0))
        message = slam.fixture_tf(Time(nanoseconds=stamp + 1), 0.0)
        message.transforms[0].header.frame_id, message.transforms[0].child_frame_id = slam.MAP_EDGE
        map_primary.publish(message)
        if duplicate:
            # Same node name and identical frame/stamp/value, different DDS writer.
            map_secondary.publish(message)
        assert slam.spin(check, processes, 5, lambda: journal.is_file() and
                         journal.read_text().count("TF_RECEIPT ") == (3 if duplicate else 2))
        assert slam.spin(check, processes, 3, lambda: stamp + 1 in check.tf_observed_stamps[slam.MAP_EDGE])
        check.remember_tf_endpoints("/tf")
        check.destroy_publisher(odom)
        mapper.destroy_publisher(map_primary)
        mapper.destroy_publisher(map_secondary)
        assert slam.drain_tf_observer(check)
        shutdown, complete = processes.finish_native_audit(journal.with_suffix(".txt.drain"))
        assert complete and shutdown["tf_audit"]["exit_code"] == 0
        check.reconcile_native_tf(require_drain=True)
        assert check.edge_owners[slam.ODOM_EDGE] == {slam.CHECK}
        assert check.edge_owners[slam.MAP_EDGE] == {slam.MAPPER}
        assert len(check.edge_gids[slam.MAP_EDGE]) == (2 if duplicate else 1)
        assert check.failure == (f"MULTIPLE_TF_AUTHORITIES:{slam.MAP_EDGE}" if duplicate else None)
    finally:
        processes.stop()
        mapper.destroy_node()
        check.destroy_node()
        rclpy.try_shutdown()


def test_missing_native_receipt_refuses_endpoint_only_attribution(tmp_path):
    rclpy.init(args=[])
    check = slam.Check("synthetic", {}, tmp_path, None, native_tf_audit=True)
    try:
        (tmp_path / "tf_receipts.txt").touch()
        check.tf_observed_stamps[slam.MAP_EDGE].add(42)
        check.tf_endpoints["/tf"]["a1"] = slam.MAPPER
        check.reconcile_native_tf()
        assert check.failure == f"TF_RECEIPT_COVERAGE_INCOMPLETE:{slam.MAP_EDGE}"
        assert not check.edge_owners
    finally:
        check.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize(("receipt_case", "refusal"), [
    ("legitimate", None),
    ("same_node_duplicate", f"MULTIPLE_TF_AUTHORITIES:{slam.MAP_EDGE}"),
    ("unknown_gid", "TF_PUBLISHER_IDENTITY_UNRESOLVED:"),
    ("wrong_owner", "UNEXPECTED_TF_AUTHORITY:"),
    ("wrong_edge", "UNEXPECTED_TF_EDGE:"),
    ("zero_gid", "TF_PUBLISHER_GID_UNAVAILABLE:"),
    ("incomplete_record", "TF_JOURNAL_PARTIAL_LINE:2"),
    ("missing_stamp", "TF_RECEIPT_COVERAGE_INCOMPLETE:"),
])
def test_receipt_validation_offline(tmp_path, receipt_case, refusal):
    wheel_gid, mapper_gid, extra_mapper_gid = (part * 16 for part in ("ab", "cd", "ef"))
    check = SimpleNamespace(
        evidence=tmp_path, failure=None, edge_owners=defaultdict(set), edge_gids=defaultdict(set),
        tf_endpoints={"/tf": {wheel_gid: slam.CHECK, mapper_gid: slam.MAPPER, extra_mapper_gid: slam.MAPPER}},
        tf_observed_stamps={slam.ODOM_EDGE: {100}, slam.MAP_EDGE: {101}},
        tf_attributed_stamps=defaultdict(set), tf_pending_receipts=defaultdict(set), tf_conflicted_endpoints=set(),
    )
    for method in (slam.Check.refuse, slam.Check.attribute_tf, slam.Check.reconcile_native_tf,
                   slam.Check.finish_tf_attribution):
        setattr(check, method.__name__, MethodType(method, check))
    rows = [f'TF_RECEIPT /tf {wheel_gid} 100 "odom" "base_link"\n',
            f'TF_RECEIPT /tf {mapper_gid} 101 "map" "odom"\n']
    if receipt_case == "same_node_duplicate":
        rows.append(f'TF_RECEIPT /tf {extra_mapper_gid} 101 "map" "odom"\n')
    elif receipt_case == "unknown_gid":
        rows[1] = rows[1].replace(mapper_gid, "12" * 16)
    elif receipt_case == "wrong_owner":
        check.tf_endpoints["/tf"][mapper_gid] = "/foreign_mapper"
    elif receipt_case == "wrong_edge":
        rows[1] = rows[1].replace('"map" "odom"', '"map" "ld19_sensor"')
    elif receipt_case == "zero_gid":
        rows[1] = rows[1].replace(mapper_gid, "00" * 16)
    elif receipt_case == "incomplete_record":
        rows[1] = rows[1].rstrip("\n")
    elif receipt_case == "missing_stamp":
        rows.pop()
    (tmp_path / "tf_receipts.txt").write_text("".join(rows))
    if receipt_case == "incomplete_record":
        with pytest.raises(ValueError, match=refusal):
            check.reconcile_native_tf()
        return
    check.reconcile_native_tf()
    assert check.edge_owners[slam.ODOM_EDGE] == {slam.CHECK}
    if refusal is None:
        assert check.failure is None
        assert check.edge_owners[slam.MAP_EDGE] == {slam.MAPPER}
        assert check.edge_gids[slam.MAP_EDGE] == {mapper_gid}
    else:
        assert check.failure.startswith(refusal)


@pytest.fixture
def discovery_check(tmp_path):
    check = SimpleNamespace(
        evidence=tmp_path, failure=None, edge_owners=defaultdict(set), edge_gids=defaultdict(set),
        tf_endpoints=defaultdict(dict), tf_discovery_owners={}, tf_conflicted_endpoints=set(),
        tf_observed_stamps=defaultdict(set), tf_attributed_stamps=defaultdict(set),
        tf_pending_receipts=defaultdict(set), endpoints=[],
    )
    check.get_publishers_info_by_topic = lambda _: check.endpoints
    for method in (slam.Check.refuse, slam.Check.remember_tf_endpoints, slam.Check.attribute_tf,
                   slam.Check.reconcile_native_tf, slam.Check.finish_tf_attribution):
        setattr(check, method.__name__, MethodType(method, check))
    return check


def endpoint(gid, node_name, namespace="/"):
    return SimpleNamespace(endpoint_gid=bytes.fromhex(gid), node_name=node_name, node_namespace=namespace)


@pytest.mark.parametrize(("name", "namespace"), [
    ("_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_"),
    ("_CREATED_BY_BARE_DDS_APP_", "_CREATED_BY_BARE_DDS_APP_"),
    ("slam_toolbox", ""),
])
def test_incomplete_discovery_resolves_before_receipt_attribution(discovery_check, name, namespace):
    check = discovery_check
    gid = "12" * 16
    unknown = endpoint(gid, name, namespace)
    known = endpoint(gid, "slam_toolbox")
    check.endpoints = [unknown]
    assert check.remember_tf_endpoints("/tf") == {gid: None}
    check.attribute_tf("/tf", slam.MAP_EDGE, 100, gid)
    assert not check.edge_owners
    assert check.failure is None

    check.endpoints = [known]
    assert check.remember_tf_endpoints("/tf") == {gid: slam.MAPPER}
    check.endpoints = [unknown]
    assert check.remember_tf_endpoints("/tf") == {gid: slam.MAPPER}
    check.finish_tf_attribution()
    assert check.edge_owners[slam.MAP_EDGE] == {slam.MAPPER}
    assert check.tf_attributed_stamps[slam.MAP_EDGE] == {100}
    assert check.failure is None

    journal = check.evidence / "tf_endpoint_transitions.jsonl"
    events = [json.loads(line) for line in journal.read_text().splitlines()]
    assert [(row["previous_owner"], row["current_owner"]) for row in events] == [
        (None, slam.full_name(unknown)),
        (slam.full_name(unknown), slam.MAPPER),
        (slam.MAPPER, slam.full_name(unknown)),
    ]
    assert [row["current_resolved"] for row in events] == [False, True, False]
    assert events[2]["previous_resolved_owner"] == slam.MAPPER
    assert all(a["host_monotonic_ns"] <= b["host_monotonic_ns"] for a, b in zip(events, events[1:]))


def test_resolved_identity_conflict_is_refused_even_through_incomplete_state(discovery_check):
    check = discovery_check
    gid = "12" * 16
    for observed in (
        endpoint(gid, "slam_toolbox"),
        endpoint(gid, "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_"),
        endpoint(gid, "foreign_mapper"),
    ):
        check.endpoints = [observed]
        check.remember_tf_endpoints("/tf")
    (check.evidence / "tf_receipts.txt").write_text(f'TF_RECEIPT /tf {gid} 100 "map" "odom"\n')
    check.reconcile_native_tf()
    assert check.failure == f"TF_ENDPOINT_IDENTITY_CONFLICT:/tf:{gid}:/slam_toolbox:/foreign_mapper"
    assert not check.edge_owners
    assert not check.tf_attributed_stamps
    record = json.loads((check.evidence / "tf_endpoint_transitions.jsonl").read_text().splitlines()[-1])
    assert record["previous_resolved_owner"] == slam.MAPPER
    assert record["current_owner"] == "/foreign_mapper"
    assert record["current_resolved"] is True


def test_unused_mapper_endpoint_does_not_gain_authority(discovery_check):
    check = discovery_check
    writer, unused = "34" * 16, "56" * 16
    check.endpoints = [
        endpoint(writer, "slam_toolbox"),
        endpoint(unused, "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_"),
    ]
    check.remember_tf_endpoints("/tf")
    (check.evidence / "tf_receipts.txt").write_text(f'TF_RECEIPT /tf {writer} 100 "map" "odom"\n')
    check.reconcile_native_tf()
    assert check.failure is None
    assert check.edge_gids[slam.MAP_EDGE] == {writer}


def test_graph_waits_for_spare_endpoint_metadata_without_adding_authority(discovery_check, monkeypatch):
    check = discovery_check
    relay_gid, mapper_gid, unused_gid = (part * 16 for part in ("aa", "bb", "cc"))
    known = [endpoint(relay_gid, slam.CHECK.strip("/")), endpoint(mapper_gid, "slam_toolbox")]
    placeholder = endpoint(unused_gid, "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_")
    snapshot = [*known, placeholder]
    check.live = False
    check.scan_topic = slam.SCAN
    check.self_body = None
    check.endpoints = lambda _: []
    check.get_publishers_info_by_topic = lambda topic: snapshot if topic == "/tf" else []
    check.get_subscriptions_info_by_topic = lambda _: []
    def discover_owner(*_args, **_kwargs):
        snapshot[2] = endpoint(unused_gid, "slam_toolbox")

    monkeypatch.setattr(slam.rclpy, "spin_once", discover_owner)
    slam.Check.check_graph(check, {"/tf": [slam.CHECK, slam.MAPPER]})
    assert check.tf_endpoints["/tf"][unused_gid] == slam.MAPPER
    assert not check.edge_gids


def test_receipt_with_unresolved_placeholder_is_refused(discovery_check):
    check = discovery_check
    gid = "12" * 16
    check.endpoints = [endpoint(gid, "_NODE_NAME_UNKNOWN_", "_NODE_NAMESPACE_UNKNOWN_")]
    check.remember_tf_endpoints("/tf")
    (check.evidence / "tf_receipts.txt").write_text(f'TF_RECEIPT /tf {gid} 100 "map" "odom"\n')
    check.reconcile_native_tf()
    assert check.failure == f"TF_PUBLISHER_IDENTITY_UNRESOLVED:/tf:{slam.MAP_EDGE}:{gid}"
    assert not check.edge_owners


def test_local_costmap_refuses_map_edge_even_from_mapper_authority():
    check = SimpleNamespace(mode=slam.LOCAL_COSTMAP, failure=None, mount={})
    check.refuse = MethodType(slam.Check.refuse, check)
    slam.Check.attribute_tf(check, "/tf", slam.MAP_EDGE, 1, "ab" * 16)
    assert check.failure == f"UNEXPECTED_TF_EDGE:/tf:{slam.MAP_EDGE}"
