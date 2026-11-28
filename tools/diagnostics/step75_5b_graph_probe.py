"""Inventory foreign ROS nodes and publishers without using the ROS CLI daemon."""
import argparse
from collections import Counter
import json
import os
import time
from uuid import uuid4

import rclpy
from rclpy.utilities import get_rmw_implementation_identifier


def inspect_domain(*, context=None, settle_s=2.0):
    name = f"_sie_step755_graph_{uuid4().hex}"
    observer = rclpy.create_node(
        name, namespace="/", context=context, use_global_arguments=False,
        enable_rosout=False, start_parameter_services=False,
    )
    try:
        identity = observer.get_name(), observer.get_namespace()
        if identity != (name, "/"):
            raise RuntimeError("GRAPH_PROBE_IDENTITY_MISMATCH")
        # Jazzy creates a parameter-event publisher on every rclpy Node.
        # Remove our own publishers via their handles before taking inventory.
        for publisher in list(observer.publishers):
            if not observer.destroy_publisher(publisher):
                raise RuntimeError("GRAPH_PROBE_PUBLISHER_CLEANUP_FAILED")

        own_seen = False
        deadline = time.monotonic() + settle_s
        nodes = Counter()
        publishers = set()
        while True:
            snapshot = Counter(observer.get_node_names_and_namespaces())
            if snapshot[identity]:
                own_seen = True
                snapshot[identity] -= 1
            nodes |= snapshot
            for topic, _ in observer.get_topic_names_and_types():
                for endpoint in observer.get_publishers_info_by_topic(topic):
                    publishers.add((topic, endpoint.node_namespace, endpoint.node_name,
                                    endpoint.topic_type, bytes(endpoint.endpoint_gid).hex()))
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            time.sleep(min(0.1, remaining))
        return {
            "result": "UNVERIFIED" if not own_seen else "OCCUPIED" if nodes or publishers else "EMPTY",
            "observer_node": observer.get_fully_qualified_name(),
            "observer_identity_seen": own_seen,
            "foreign_nodes": [
                {"namespace": ns, "name": node, "count": count}
                for (node, ns), count in sorted(nodes.items())
            ],
            "publishers": [
                {"topic": topic, "namespace": ns, "name": node, "type": kind, "gid": gid}
                for topic, ns, node, kind, gid in sorted(publishers)
            ],
        }
    finally:
        observer.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    rclpy.init(args=[])
    try:
        result = inspect_domain()
        result.update(ros_domain_id=os.environ.get("ROS_DOMAIN_ID"),
                      effective_ros_domain_id=rclpy.get_default_context().get_domain_id(),
                      rmw_implementation=get_rmw_implementation_identifier())
    finally:
        rclpy.try_shutdown()
    print(json.dumps(result, indent=2))
    return 0 if result["result"] == "EMPTY" else 1


if __name__ == "__main__":
    raise SystemExit(main())
