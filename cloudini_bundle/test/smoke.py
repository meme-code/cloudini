"""Run after sourcing the workspace, on an isolated ROS domain."""
import os
import signal
import subprocess
import tempfile
import sys
import struct
import random
import time
from contextlib import ExitStack

import rclpy
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import PointCloud2, PointField
from cloudini_bundle.msg import Bundle, Entry, FixedCloud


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
    fixed = next((m for m in ("fixed32", "packed24") if "--"+m in sys.argv), None)
    storage = next((a.split("=")[1] for a in sys.argv if a.startswith("--storage=")), "auto")
    codec = next((a.split("=")[1] for a in sys.argv if a.startswith("--codec=")), "default")
    selected = "--selected" in sys.argv
    wanted = [1, 4] if selected else list(range(5))
    lossy = storage in ("fixed32", "packed24", "predictive") or fixed or "--lossy" in sys.argv
    rclpy.init(args=[])
    stack.callback(rclpy.shutdown)
    node = rclpy.create_node("bundle_test")
    stack.callback(node.destroy_node)
    topics = ["/base", "/filtered", "/labels", "/body", "/ground", "/optional"]
    binary = get_package_prefix("cloudini_bundle") + "/lib/cloudini_bundle/bundle_node"
    composed = "--composed" in sys.argv
    if composed:
        log = stack.enter_context(tempfile.TemporaryFile())
        manager = get_package_prefix("rclcpp_components") + "/lib/rclcpp_components/component_container_mt"
        container = subprocess.Popen([manager,
                                      "--ros-args", "-r", "__node:=test_container"], start_new_session=True,
                                     stdout=log, stderr=log)
        stack.callback(container.wait, timeout=5)
        stack.callback(os.killpg, container.pid, signal.SIGINT)
        wait_for(node, lambda: any(name == "/test_container/_container/load_node"
                                   for name, _ in node.get_service_names_and_types()))
    for mode in ["encode", "decode"]:
        extra = []
        if fixed:
            extra = (["-p", "origin:=[1.0, -2.0, 3.0]", "-p", "residual_mode:=signed"]
                     if mode == "encode" else ["-p", "output_mode:=" + fixed])
        if mode == "encode":
            if codec == "default":
                extra += ["-p", "storage_mode:=" + storage]
            else:
                extra += ["-p", "coordinate_format:=" + storage, "-p", "geometry_codec:=" + codec]
        if selected and mode == "decode":
            extra += ["-p", "output_topics:=[/filtered,/ground]"]
        parameters = [
            "-p", "mode:=" + mode, "-p", "topics:=" + str(topics),
            "-p", "timeout_ms:=1500",
            "-p", "resolution:=" + ("0.01" if lossy else "0.0"),
            "-p", "base_topics:=[/body]", "-p", "optional_topics:=[/optional]",
        ] + extra
        if composed:
            subprocess.run(["ros2", "component", "load", "/test_container", "cloudini_bundle",
                            "cloudini_bundle::BundleNode", "--node-name", "test_" + mode,
                            "-e", "use_intra_process_comms:=true"] + parameters, check=True, timeout=15)
        else:
            process = subprocess.Popen([binary, "--ros-args", "-r", "__node:=test_" + mode] + parameters)
            stack.callback(stop, process)
    pubs = [node.create_publisher(PointCloud2, t, 5) for t in topics]
    received = [[] for _ in topics]
    bundles = []
    node.create_subscription(Bundle, "/cloudini/bundle", bundles.append, 5)
    for t, dest in zip(topics, received):
        node.create_subscription(FixedCloud if fixed else PointCloud2, "/restored" + t, dest.append, 5)
    wait_for(node, lambda: all(p.get_subscription_count() for p in pubs)
             and node.count_subscribers("/cloudini/bundle") >= 2
             and all(node.count_publishers("/restored" + topics[i]) for i in wanted))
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
    wait_for(node, lambda: bundles and all(received[i] for i in wanted))
    assert time.monotonic() - start < 1.4
    def verify(message):
        if not fixed:
            assert message == expected
            return
        width = 3 if fixed == "packed24" else 4
        assert message.format == (2 if width == 3 else 1)
        assert message.resolution == 0.01 and list(message.origin) == [1., -2., 3.]
        c = message.cloud
        assert c.header == expected.header and c.point_step == width * 3 + 4
        raw = bytes(c.data)
        for i, xyz in enumerate(points):
            start = i * c.point_step
            for j, offset in enumerate((100, -200, 300)):
                pos = start + j * width
                assert int.from_bytes(raw[pos:pos+width], "little", signed=True) == xyz[j]-offset
            assert raw[start+3*width:start+c.point_step] == struct.pack("<f", 1.23)
    for i in wanted:
        verify(received[i][0])
    if selected:
        assert all(not node.count_publishers("/restored" + t) for i, t in enumerate(topics) if i not in wanted)
    independent = Entry.ZSTD if storage in ("fixed32", "packed24") else Entry.CLOUDINI
    if codec == "predictive":
        independent = Entry.CLOUDINI
    elif codec == "raw":
        independent = Entry.ZSTD
    elif codec == "adaptive":
        independent = bundles[0].entries[0].mode
        assert independent in (Entry.CLOUDINI, Entry.ZSTD)
    assert [e.mode for e in bundles[0].entries] == [independent, Entry.DELTA, Entry.DELTA, independent, Entry.DELTA]
    assert bundles[0].entries[4].payload[0] == 3
    assert bundles[0].version == {"fixed32": 5, "packed24": 6, "predictive": 4}.get(storage, 4 if fixed else 3 if lossy else 2)
    scan.header.stamp.sec = expected.header.stamp.sec = 2
    pubs[1].publish(scan)
    wait_for(node, lambda: len(bundles) == 2 and len(received[1]) == 2)
    assert len(bundles[1].entries) == 1
    verify(received[1][-1])
    if composed:
        log.seek(0)
        assert b"Received intra-process Cloudini bundle" in log.read()
        print("Intra-process delivery confirmed")
    print("Two bases, absent optional topic and missing-base timeout passed")


if __name__ == "__main__":
    with ExitStack() as stack:
        run(stack)
