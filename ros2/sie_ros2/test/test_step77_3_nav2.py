"""Motor-off wiring tests with no ROS processes, physical devices or live goals."""
from collections import defaultdict
from io import StringIO
import json
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs.msg")
from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer

from test_step76_motor_off_v16 import Device
from tools.diagnostics import step77_3_nav2 as live
from tools.diagnostics.step76 import motor_off_v16 as wire


def test_missing_physical_confirmation_refuses_before_launch(monkeypatch, tmp_path):
    monkeypatch.setattr(live.slam, "Processes", lambda *_: pytest.fail("Lifecycle launch reached"))
    with pytest.raises(ValueError, match="TRACTION_POWER_DISCONNECT_NOT_CONFIRMED"):
        live.run(tmp_path, tmp_path / "native", traction_power_disconnected=False)


@pytest.mark.parametrize("operation", ["CENTRY_V1", "CARM_V1", "CVEL_V1", "CPWM_DRIVE_V1", "MOVE"])
def test_motor_off_session_cannot_put_mutating_targets_on_wire(monkeypatch, operation):
    monkeypatch.setattr(wire.uart, "exchange_frame", lambda *_: pytest.fail("UART reached"))
    session = live.MotorOffSession(100, StringIO())
    with pytest.raises(ValueError, match=f"MOTOR_OFF_UART_OPERATION_REFUSED:{operation}"):
        session.request("test", operation)
    assert not session.operations and not session.journal.getvalue()


def test_encoder_read_and_priority_stop_reuse_the_framed_session(monkeypatch):
    device = Device()
    device.build = wire.uart.V16_SUPERVISED_BUILD
    device.mode = "STOPPED"
    monkeypatch.setattr(wire.uart, "exchange_frame", device.exchange)
    session = live.MotorOffSession(100, StringIO())
    assert session.request("preflight", "STATUS")[1]["boot_session_id"] == device.BOOT
    assert session.request("capture", "WHEEL_ENCODERS_V1")[1].controller_state == "READY"
    assert session.request("cleanup", "STOP")[1]["basis"] == "CONTINUOUS_STOP_REQUEST"
    records = [json.loads(line) for line in session.journal.getvalue().splitlines()]
    assert device.operations == [row["operation"] for row in records] == list(session.operations)
    assert all(row["written_hex"] == row["request_hex"] and row["response_hex"] for row in records)


def endpoint(name, gid, *, kind=live.TWIST_STAMPED, reliability=ReliabilityPolicy.RELIABLE):
    namespace, node = name.rsplit("/", 1)
    qos = QoSProfile(depth=10, reliability=reliability, durability=DurabilityPolicy.VOLATILE,
                     liveliness=LivelinessPolicy.AUTOMATIC)
    return SimpleNamespace(node_name=node, node_namespace=namespace or "/", topic_type=kind,
                           endpoint_gid=gid, qos_profile=qos)


def test_only_bound_topic_authority_and_compatible_qos_are_required():
    pub = endpoint(live.controller.OWNER, b"controller")
    sub = endpoint(live.NODE, b"unified")
    other = endpoint("/observer", b"observer")
    pubs, subs = [pub], [sub, other]
    node = SimpleNamespace(get_publishers_info_by_topic=lambda _: pubs,
                           get_subscriptions_info_by_topic=lambda _: subs)
    check = lambda: live.verify_route(node, live.CMD, live.controller.OWNER, live.TWIST_STAMPED, live.NODE)
    info = check()
    assert info["publisher"]["node"] == live.controller.OWNER
    assert info["subscriber"]["node"] == live.NODE
    pubs.append(other)
    with pytest.raises(ValueError, match="ROUTE_PUBLISHER_CONFLICT"):
        check()
    pubs[:] = [endpoint(live.controller.OWNER, b"controller", reliability=ReliabilityPolicy.BEST_EFFORT)]
    with pytest.raises(ValueError, match="ROUTE_QOS_INCOMPATIBLE"):
        check()


def transform(parent, child, time_s):
    result = TransformStamped()
    result.header.frame_id, result.child_frame_id = parent, child
    result.header.stamp.sec = time_s
    result.transform.rotation.w = 1.
    return result


def test_scan_lookups_use_original_stamp_and_report_real_misses(monkeypatch):
    slam = live.slam
    buffer = Buffer()
    buffer.set_transform_static(transform("base_link", "ld19_sensor", 1), "mount")
    for time_s in (2, 4):
        buffer.set_transform(transform("odom", "base_link", time_s), "unified")
        buffer.set_transform(transform("map", "odom", time_s), "slam")
    rows = {sec * slam.NS: dict(receipt_monotonic_ns=i, input_tf=None, map_tf=False)
            for sec, i in ((1, 0), (3, 10 * slam.NS))}
    check = SimpleNamespace(scans=rows, tf_buffer=buffer)
    monkeypatch.setattr(live.time, "monotonic_ns", lambda: int(10.2 * slam.NS))
    live.Observer.update_scan_tf(check, .3)
    good, missing = rows[3 * slam.NS], rows[slam.NS]
    assert good["input_tf"] == "AVAILABLE" and good["map_tf"] is True
    assert missing["input_tf"] == "MISSING_WITHIN_TIMEOUT" and missing["map_tf_expired"]
    assert missing["input_tf_last_error"].startswith("ExtrapolationException")


@pytest.mark.parametrize("competing", [None, "duplicate", "wrong_parent"])
def test_native_audit_attributes_real_edges_in_shared_graph(tmp_path, competing):
    slam = live.slam
    tf = {"/tf": {slam.ODOM_EDGE: live.NODE, slam.MAP_EDGE: slam.MAPPER},
          "/tf_static": {slam.MOUNT_EDGE: slam.STATIC}}
    node = SimpleNamespace(evidence=tmp_path, mount=None, mode="step77_3", tf_authorities=tf, failure=None,
                           tf_endpoints={"/tf": {"ab": live.NODE, "ac": slam.MAPPER, "fe": "/foreign"},
                                         "/tf_static": {"ad": slam.STATIC}},
                           edge_gids=defaultdict(set), edge_owners=defaultdict(set),
                           tf_attributed_stamps=defaultdict(set), tf_observed_stamps=defaultdict(set),
                           tf_observer_receipts=defaultdict(dict), tf_pending_receipts=defaultdict(set),
                           tf_conflicted_endpoints=set())
    for method in (slam.Check.attribute_tf, slam.Check.finish_tf_attribution, slam.Check.refuse):
        setattr(node, method.__name__, method.__get__(node))
    lines = ["TF_RECEIPT /tf ab 1 odom base_link", "TF_RECEIPT /tf ac 1 map odom",
             "TF_RECEIPT /tf_static ad 0 base_link ld19_sensor", "TF_RECEIPT /tf ff 1 map camera"]
    if competing == "duplicate":
        lines.append("TF_RECEIPT /tf fe 2 odom base_link")
    if competing == "wrong_parent":
        lines.append("TF_RECEIPT /tf fe 2 map base_link")
    (tmp_path / "tf_receipts.txt").write_text("\n".join([*lines, f"TF_DRAIN_COMPLETE {len(lines)} 0", ""]))
    slam.Check.reconcile_native_tf(node, require_drain=True)
    assert dict(node.edge_owners) == {pair: {owner} for edges in tf.values() for pair, owner in edges.items()}
    if competing is None:
        assert node.failure is None
    else:
        assert node.failure.startswith("MULTIPLE_TF_AUTHORITIES" if competing == "duplicate" else "UNEXPECTED_TF_EDGE")


def test_shutdown_accepts_unrelated_nodes_but_detects_retained_owners():
    check = SimpleNamespace(mount=None)
    snapshot = {"nodes": [live.NODE, "/observer"], "publishers": {"/observer_data": ["observer"]}}
    assert live.graph_released(check, snapshot)
    snapshot["publishers"]["/map"] = [live.slam.MAPPER]
    assert not live.graph_released(check, snapshot)


def test_lifecycle_wait_pumps_until_service_reply_and_releases_client():
    future = SimpleNamespace(done=lambda: True, result=lambda: "reply")
    client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda req: future)
    released, intervals = [], []
    node = SimpleNamespace(create_client=lambda *_: client, destroy_client=released.append)

    def pump(seconds, predicate):
        intervals.append(seconds)
        return predicate()

    assert live.planner.service(node, object, "/test", object(), pump=pump) == "reply"
    assert released == [client] and intervals == [5, 5]


def test_ld19_native_freshness_configuration_and_initial_observation(tmp_path):
    import yaml
    from tools.diagnostics import step77_3_nav2 as live

    assert not live.first_ld19_costmap_observation(None)
    assert not live.first_ld19_costmap_observation({"data": [255, 255]})
    assert live.first_ld19_costmap_observation({"data": [255, 0]})
    profile = {"physical_footprint": {"vertices_xy_m": [[.034, .16], [-.2645, .16],
                                                        [-.2645, -.16], [.034, -.16]]}}
    key = "obstacle_layer.ld19.expected_update_rate"
    previous, _ = live.controller.settings(tmp_path, profile)
    assert key not in previous[live.costmap.OWNER]["ros__parameters"]
    effective, controller_file = live.controller.settings(
        tmp_path, profile, ld19_expected_update_s=live.LD19_EXPECTED_UPDATE_S)
    assert effective[live.costmap.OWNER]["ros__parameters"][key] == .35
    for path in (controller_file, tmp_path / "effective_local_costmap.yaml"):
        assert yaml.safe_load(path.read_text())[live.costmap.OWNER]["ros__parameters"][key] == .35


def test_supervised_navigation_counts_native_angular_progress(tmp_path):
    import yaml
    from tools.diagnostics import step77_3_nav2 as live

    profile = {"physical_footprint": {"vertices_xy_m": [[.034, .16], [-.2645, .16],
                                                        [-.2645, -.16], [.034, -.16]]}}
    historical, _ = live.controller.settings(tmp_path, profile)
    current, path = live.controller.settings(
        tmp_path, profile, progress_angle_rad=live.NAVIGATION_PROGRESS_ANGLE_RAD)
    old = historical[live.controller.OWNER]["ros__parameters"]
    new = yaml.safe_load(path.read_text())[live.controller.OWNER]["ros__parameters"]
    assert current[live.controller.OWNER]["ros__parameters"] == new
    assert old["progress_checker"]["plugin"] == "nav2_controller::SimpleProgressChecker"
    assert new["progress_checker"] == {
        "plugin": "nav2_controller::PoseProgressChecker",
        "required_movement_radius": .05,
        "required_movement_angle": .5,
        "movement_time_allowance": 4.,
    }
    assert {k: v for k, v in old.items() if k != "progress_checker"} == {
        k: v for k, v in new.items() if k != "progress_checker"}


def test_spatial_trace_preserves_tf_header_and_numeric_values():
    from geometry_msgs.msg import TransformStamped
    from types import SimpleNamespace
    from tools.diagnostics import step77_3_nav2 as live

    row = TransformStamped()
    row.header.stamp.sec, row.header.stamp.nanosec = 15, 123
    row.transform.translation.x = -.3
    row.transform.rotation.z, row.transform.rotation.w = .6, .8
    events = []
    trace = SimpleNamespace(emit=lambda event, **fields: events.append((event, fields)))
    live.motion_transform(trace, row, ("map", "odom"), 42)
    event, fields = events[0]
    assert event == "spatial_tf" and (fields["parent"], fields["child"]) == ("map", "odom")
    assert fields["stamp_ns"] == 15_000_000_123 and fields["receipt_monotonic_ns"] == 42
    assert tuple(fields["translation_m"]) == (-.3, 0., 0.)
    assert tuple(fields["rotation_xyzw"]) == (0., 0., .6, .8)


@pytest.mark.parametrize(("stop", "devices", "reason"), [
    (False, {str(live.PORT): []}, "STOP_UNVERIFIED"),
    (True, {}, "UART_RELEASE_UNVERIFIED"),
    (True, {str(live.PORT): [123]}, "UART_RELEASE_UNVERIFIED"),
])
def test_traction_trace_waits_for_stop_and_release(monkeypatch, tmp_path, stop, devices, reason):
    from tools.diagnostics.step76 import read_traction_trace

    monkeypatch.setattr(read_traction_trace, "extract_trace", lambda *_: pytest.fail("UART read reached"))
    report = {"cleanup_stop_observed": stop, "device_owners_after_shutdown": devices, "boot_session_id": "boot"}
    assert live.extract_after_stop(tmp_path, report) == {"result": "SKIPPED", "reason": reason}


def test_traction_trace_reads_under_the_session_boot_after_uart_release(monkeypatch, tmp_path):
    from tools.diagnostics.step76 import read_traction_trace

    port = tmp_path / "uart"
    port.touch()
    monkeypatch.setattr(live, "PORT", port)

    def extract(evidence, device, *, expected_boot):
        assert (evidence, device, expected_boot) == (tmp_path, port, "boot")
        return {"records": 384, "overwritten": 4}

    monkeypatch.setattr(read_traction_trace, "extract_trace", extract)
    monkeypatch.setattr(live.uart, "owners", lambda _: [])
    report = {"cleanup_stop_observed": True, "device_owners_after_shutdown": {str(port): []},
              "boot_session_id": "boot"}
    assert live.extract_after_stop(tmp_path, report) == {
        "result": "INCOMPLETE", "records": 384, "overwritten": 4, "uart_owners_after_read": []}


def test_failed_journal_does_not_interrupt_stop(monkeypatch, tmp_path):
    device = Device()
    device.build = wire.uart.V16_SUPERVISED_BUILD
    device.mode = "STOPPED"
    monkeypatch.setattr(wire.uart, "exchange_frame", device.exchange)
    failed = live.EvidenceJournal(tmp_path / "missing" / "uart.jsonl")
    failed.writer.join(timeout=1)
    session = wire.Session(100, None, record_attempt=failed.offer)
    assert session.request("cleanup", "STOP")[1]["basis"] == "CONTINUOUS_STOP_REQUEST"
    assert device.operations == ["STOP"]
    outcome = failed.finish()
    assert "FileNotFoundError" in outcome["error"] and outcome["dropped"] == 1


def test_optional_native_observer_exit_is_not_a_control_failure(tmp_path):
    processes = live.slam.Processes(tmp_path)
    processes.children = [("tf_audit", SimpleNamespace(poll=lambda: 1))]
    processes.optional.add("tf_audit")
    processes.check()
    processes.children.append(("controller", SimpleNamespace(poll=lambda: 1, returncode=1)))
    with pytest.raises(RuntimeError, match="CONTROLLER_EXITED"):
        processes.check()


def test_extra_static_transform_is_not_a_mount_mismatch():
    def transform(parent, child):
        value = TransformStamped()
        value.header.frame_id = parent
        value.child_frame_id = child
        value.transform.rotation.w = 1.
        return value

    mount = transform("base_link", "ld19_sensor")
    mount.transform.translation.x = -.225
    mount.transform.translation.z = .430
    owner = SimpleNamespace(observe_tf=lambda *args: None,
                            mount={"translation_xyz_m": [-.225, 0., .430]},
                            refuse=lambda reason: pytest.fail(reason))
    live.slam.Check.on_static(owner, SimpleNamespace(
        transforms=[mount, transform("base_link", "camera")]), {})


def test_native_dynamic_conflict_requests_priority_stop_without_evidence(tmp_path):
    from tools.diagnostics.step76.tf_authority import TfAuthority

    pair = ("map", "odom")
    stopped = []
    failures = []
    check = SimpleNamespace(
        tf_authorities={"/tf": {pair: "/slam_toolbox"}},
        operational_tf=TfAuthority({"/tf": {pair: "/slam_toolbox"}}),
        current_tf_owners=lambda _: {"01": "/slam_toolbox", "02": "/slam_toolbox"},
        uart_worker=SimpleNamespace(armed=True, transition=False, request_stop=stopped.append),
        refuse=failures.append,
    )
    for method in ("inspect_tf_receipt", "refresh_tf_authority", "refuse_tf_conflict"):
        setattr(check, method, getattr(live.Observer, method).__get__(check))
    stream = SimpleNamespace(
        poll=lambda: iter([("/tf", pair, "01"), ("/tf", pair, "02")]),
        received=2, invalid=0, ended=False,
    )
    status = {}
    live.poll_operational_tf(check, stream, status)
    assert stopped == failures == [f"MULTIPLE_TF_AUTHORITIES:{pair}"]
    assert status["native_received"] == 2
    assert not list(tmp_path.iterdir())


def test_operational_attribution_rechecks_discovery_without_another_receipt():
    from tools.diagnostics.step76.tf_authority import TfAuthority

    pair = ("map", "odom")
    owners = {}
    stopped = []
    check = SimpleNamespace(
        tf_authorities={"/tf": {pair: "/slam_toolbox"}},
        operational_tf=TfAuthority({"/tf": {pair: "/slam_toolbox"}}),
        current_tf_owners=lambda _: owners,
        uart_worker=SimpleNamespace(armed=True, transition=False, request_stop=stopped.append),
        refuse=lambda _: None,
    )
    for method in ("inspect_tf_receipt", "refresh_tf_authority", "refuse_tf_conflict"):
        setattr(check, method, getattr(live.Observer, method).__get__(check))
    check.inspect_tf_receipt("/tf", pair, "01", owners)
    live.poll_operational_tf(check, None, {})
    assert not stopped
    owners["01"] = "/foreign"
    status = {}
    live.poll_operational_tf(check, None, status)
    assert stopped == [f"UNEXPECTED_TF_AUTHORITY:{pair}:/foreign"]
    assert status["delayed_attributions"] == 1


def test_collision_context_preserves_stamps_unknown_and_raw_ranges():
    from nav_msgs.msg import Path
    from sensor_msgs.msg import LaserScan

    scan = LaserScan()
    scan.header.frame_id = "ld19_sensor"
    scan.header.stamp.sec = 1
    scan.ranges = [1., float("inf"), float("nan")]
    arc = Path()
    arc.header.frame_id = "odom"
    arc.header.stamp.sec = 2
    received = []
    check = SimpleNamespace(
        collision_journal=received.append, latest_scan=(scan, 10**9),
        latest_collision_arc=(arc, 7), scans={10**9: {"receipt_ros_ns": 10**9 + 1,
                                                      "receipt_monotonic_ns": 5}},
        grids={live.costmap.TOPIC: {"data": [255, 254, 0], "stamp_ns": 10**9 + 2}},
        grid_receipt_s={live.costmap.TOPIC: 6.})
    path = Path()
    path.header.stamp.sec = 3
    live.Observer.record_collision_context(check, path, 106)
    row, = received
    assert row["path_stamp_ns"] == 3 * 10**9 and row["published_arc"]["receipt_monotonic_ns"] == 7
    assert row["scan"]["ranges"] == [1., "+Inf", "NaN"]
    assert row["local_costmap"]["data"] == [255, 254, 0]
    assert row["provenance"] == "LATEST_OBSERVER_SAMPLES_NOT_INTERNAL_DECISION_SNAPSHOT"
    check.collision_journal = None
    live.Observer.record_collision_context(check, path, 106)
    assert len(received) == 1
