"""LD19 startup readiness regressions using localhost ROS publishers."""
from copy import copy
import json

import pytest

rclpy = pytest.importorskip("rclpy")
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from tools.diagnostics import step75_5a_slam as slam


@pytest.fixture
def observer(tmp_path):
    rclpy.init(args=[])
    check = slam.Check("global-plan", {}, tmp_path, "7A7CCC47B809524B")
    try:
        yield check
    finally:
        check.destroy_node()
        rclpy.try_shutdown()


def evidence(observer):
    return json.loads((observer.evidence / "ld19_readiness.json").read_text())


def test_delayed_discovery_spins_until_expected_publisher_and_header(observer):
    driver = rclpy.create_node("siee_ld19")
    publisher = None

    def publish_scan():
        nonlocal publisher
        if publisher is None:
            publisher = driver.create_publisher(LaserScan, slam.SCAN, qos_profile_sensor_data)
        message = LaserScan()
        message.header.frame_id = "ld19_sensor"
        message.header.stamp = driver.get_clock().now().to_msg()
        publisher.publish(message)

    observer.create_timer(0.12, publish_scan)
    try:
        slam.wait_for_ld19(observer, slam.Processes(observer.evidence), seconds=2)
        report = evidence(observer)
        assert report["result"] == "READY"
        assert [entry["state"] for entry in report["transitions"]][0] == "WAIT_PUBLISHER"
        assert [entry["state"] for entry in report["transitions"]][-2:] == ["WAIT_SCAN_HEADER", "READY"]
        assert 0.12 <= report["elapsed_s"] < 2
        assert report["first_header"]["frame_id"] == "ld19_sensor"
        assert len(report["graph_inventory"]["topics"][slam.SCAN]["publishers"]) == 1
        assert report["publisher_gid"] == observer.ld19_startup_gid.hex()
        assert not observer.scans
    finally:
        driver.destroy_node()


def test_missing_publisher_refuses_with_full_graph(observer):
    other = rclpy.create_node("unrelated")
    other.create_publisher(String, "/unrelated", 10)
    try:
        with pytest.raises(RuntimeError, match=r"^LD19_READINESS_TIMEOUT:WAIT_PUBLISHER$"):
            slam.wait_for_ld19(observer, slam.Processes(observer.evidence), seconds=0.25)
        report = evidence(observer)
        assert report["result"] == "REFUSED"
        assert report["elapsed_s"] >= 0.25
        assert report["refusal"] == "LD19_READINESS_TIMEOUT:WAIT_PUBLISHER"
        graph = report["graph_inventory"]
        assert graph["topics"][slam.SCAN]["publishers"] == []
        assert graph["topics"][slam.SCAN]["subscriptions"][0]["node"] == slam.CHECK
        assert graph["topics"]["/unrelated"]["publishers"][0]["node"] == "/unrelated"
        assert ["unrelated", "/"] in graph["nodes"]
    finally:
        other.destroy_node()


@pytest.mark.parametrize(("name", "copies", "reason"), [
    ("foreign", 1, "LD19_UNEXPECTED_PUBLISHER"),
    ("siee_ld19", 2, "LD19_DUPLICATE_PUBLISHERS"),
])
def test_bad_endpoint_refuses_immediately(observer, name, copies, reason):
    driver = rclpy.create_node(name)
    try:
        for _ in range(copies):
            driver.create_publisher(LaserScan, slam.SCAN, qos_profile_sensor_data)
        with pytest.raises(RuntimeError, match=f"^{reason}$"):
            slam.wait_for_ld19(observer, slam.Processes(observer.evidence), seconds=2)
        report = evidence(observer)
        assert report["result"] == "REFUSED"
        assert report["transitions"][-1]["state"] == reason
        assert report["elapsed_s"] < 2
    finally:
        driver.destroy_node()


def test_discovered_publisher_without_header_times_out(observer):
    driver = rclpy.create_node("siee_ld19")
    try:
        driver.create_publisher(LaserScan, slam.SCAN, qos_profile_sensor_data)
        with pytest.raises(RuntimeError, match=r"^LD19_READINESS_TIMEOUT:WAIT_SCAN_HEADER$"):
            slam.wait_for_ld19(observer, slam.Processes(observer.evidence), seconds=0.25)
        assert evidence(observer)["transitions"][-1]["state"] == "WAIT_SCAN_HEADER"
    finally:
        driver.destroy_node()



def test_unexpected_type_refuses(observer, monkeypatch):
    driver = rclpy.create_node("siee_ld19")
    driver.create_publisher(LaserScan, slam.SCAN, qos_profile_sensor_data)
    query = observer.get_publishers_info_by_topic

    def wrong_type(topic):
        endpoints = query(topic)
        if topic == slam.SCAN:
            endpoints = [copy(endpoint) for endpoint in endpoints]
            for endpoint in endpoints:
                endpoint.topic_type = "std_msgs/msg/String"
        return endpoints

    monkeypatch.setattr(observer, "get_publishers_info_by_topic", wrong_type)
    try:
        with pytest.raises(RuntimeError, match=r"^LD19_UNEXPECTED_MESSAGE_TYPE$"):
            slam.wait_for_ld19(observer, slam.Processes(observer.evidence), seconds=2)
        assert evidence(observer)["transitions"][-1]["endpoints"][0]["type"] == "std_msgs/msg/String"
    finally:
        driver.destroy_node()


def test_incompatible_qos_refuses(observer, monkeypatch):
    driver = rclpy.create_node("siee_ld19")
    driver.create_publisher(LaserScan, slam.SCAN, qos_profile_sensor_data)
    monkeypatch.setattr(slam, "qos_check_compatible",
                        lambda pub, sub: (slam.QoSCompatibility.ERROR, "fixture incompatibility"))
    try:
        with pytest.raises(RuntimeError, match=r"^LD19_INCOMPATIBLE_QOS$"):
            slam.wait_for_ld19(observer, slam.Processes(observer.evidence), seconds=2)
        assert evidence(observer)["transitions"][-1]["qos_reason"] == "fixture incompatibility"
    finally:
        driver.destroy_node()
