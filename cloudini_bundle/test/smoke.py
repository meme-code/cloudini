"""Run after sourcing the workspace, on an isolated ROS domain."""
import subprocess
import sys
import struct
import random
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
    lossy = "--lossy" in sys.argv
    rclpy.init(args=[])
    stack.callback(rclpy.shutdown)
    node = rclpy.create_node("bundle_test")
    stack.callback(node.destroy_node)
    topics = ["/base", "/filtered", "/labels", "/body", "/ground", "/optional"]
    binary = get_package_prefix("cloudini_bundle") + "/lib/cloudini_bundle/bundle_node"
    for mode in ["encode", "decode"]:
        process = subprocess.Popen([
            binary, "--ros-args", "-r", "__node:=test_" + mode,
            "-p", "mode:=" + mode, "-p", "topics:=" + str(topics),
            "-p", "timeout_ms:=1500",
            "-p", "resolution:=" + ("0.01" if lossy else "0.0"),
            "-p", "base_topics:=[/body]", "-p", "optional_topics:=[/optional]",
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
    scan = PointCloud2(width=4096, height=1, point_step=16, row_step=65536,
                       fields=fields, data=random.Random(10).randbytes(65536))
    expected = PointCloud2(width=scan.width, height=1, point_step=16, row_step=65536,
                           fields=fields, data=scan.data)
    if lossy:
        rng = random.Random(10)
        points = [(rng.randrange(-5000, 5000), rng.randrange(-5000, 5000),
                   rng.randrange(-5000, 5000)) for _ in range(4096)]
        def records(extra):
            return b"".join(struct.pack("<4f", *(v / 100 + extra for v in xyz), 1.23)
                            for xyz in points)
        scan.data = records(0.003)
        expected.data = records(0.0)
    scan.header.stamp.sec = expected.header.stamp.sec = 1
    # Allow endpoint discovery in both directions before the one-shot publish.
    time.sleep(0.5)
    start = time.monotonic()
    for i in [4, 2, 0, 3, 1]:
        pubs[i].publish(scan)
    wait_for(node, lambda: bundles and all(received[:-1]))
    assert time.monotonic() - start < 1.4
    assert all(dest == [expected] for dest in received[:-1])
    assert [e.mode for e in bundles[0].entries] == [Entry.CLOUDINI, Entry.DELTA, Entry.DELTA, Entry.CLOUDINI, Entry.DELTA]
    assert bundles[0].entries[4].payload[0] == 3
    assert bundles[0].version == (3 if lossy else 2)
    scan.header.stamp.sec = expected.header.stamp.sec = 2
    pubs[1].publish(scan)
    wait_for(node, lambda: len(bundles) == 2 and len(received[1]) == 2)
    assert len(bundles[1].entries) == 1 and received[1][-1] == expected
    print("Two bases, absent optional topic and missing-base timeout passed")


if __name__ == "__main__":
    with ExitStack() as stack:
        run(stack)
