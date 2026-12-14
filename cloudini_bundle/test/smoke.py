"""Run after sourcing the workspace, on an isolated ROS domain."""
import subprocess
import time
from contextlib import ExitStack

import rclpy
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import PointCloud2, PointField
from cloudini_bundle.msg import Bundle, Entry


def wait_for(node, condition):
    deadline = time.monotonic() + 10
    while not condition():
        if time.monotonic() > deadline:
            raise TimeoutError("ROS discovery or delivery failed")
        rclpy.spin_once(node, timeout_sec=0.05)


def stop(process):
    process.terminate()
    process.wait(timeout=5)


def run(stack):
    rclpy.init()
    stack.callback(rclpy.shutdown)
    node = rclpy.create_node("bundle_test")
    stack.callback(node.destroy_node)
    topics = ["/base", "/filtered", "/labels"]
    binary = get_package_prefix("cloudini_bundle") + "/lib/cloudini_bundle/bundle_node"
    for mode in ["encode", "decode"]:
        process = subprocess.Popen([
            binary, "--ros-args", "-r", "__node:=test_" + mode,
            "-p", "mode:=" + mode, "-p", "topics:=" + str(topics),
            "-p", "timeout_ms:=300",
        ])
        stack.callback(stop, process)
    pubs = [node.create_publisher(PointCloud2, t, 5) for t in topics]
    received = [[] for _ in topics]
    bundles = []
    node.create_subscription(Bundle, "/cloudini/bundle", bundles.append, 5)
    for t, dest in zip(topics, received):
        node.create_subscription(PointCloud2, "/restored" + t, dest.append, 5)
    wait_for(node, lambda: all(p.get_subscription_count() for p in pubs)
             and node.count_subscribers("/cloudini/bundle") >= 2
             and all(node.count_publishers("/restored" + t) for t in topics))
    fields = [PointField(name=name, offset=i*4, datatype=7, count=1)
              for i, name in enumerate(["x", "y", "z", "intensity"])]
    import random
    scan = PointCloud2(width=4096, height=1, point_step=16, row_step=65536,
                       fields=fields, data=random.Random(10).randbytes(65536))
    scan.header.stamp.sec = 1
    for i in [2, 0, 1]:
        pubs[i].publish(scan)
    wait_for(node, lambda: bundles and all(received))
    assert all(dest == [scan] for dest in received)
    assert [e.mode for e in bundles[0].entries] == [Entry.CLOUDINI, Entry.DELTA, Entry.DELTA]
    scan.header.stamp.sec = 2
    pubs[1].publish(scan)
    wait_for(node, lambda: len(bundles) == 2 and len(received[1]) == 2)
    assert len(bundles[1].entries) == 1 and received[1][-1] == scan
    print("Three-topic sharing and missing-base timeout passed")


if __name__ == "__main__":
    with ExitStack() as stack:
        run(stack)
