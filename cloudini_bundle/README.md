# Shared LiDAR scans for ROS 2

Use one recording or transport topic for several PointCloud2 views of the same
scan. Choose the raw scan or largest common parent first. The existing
single-topic Cloudini plugin is unchanged. Both ends need this package to
understand the new `cloudini_bundle/msg/Bundle` type.

## Run

From a ROS 2 workspace with the fork under src and dependencies installed
(tested on Humble with system Zstd and LZ4 development packages):

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-up-to cloudini_bundle --cmake-args -DCMAKE_BUILD_TYPE=Release -DCLOUDINI_BUILD_TOOLS=OFF -DCLOUDINI_WITH_PCL=OFF
source install/setup.bash
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_encoder \
  -p topics:="[/lidar/points, /lidar/ground, /lidar/obstacles]" \
  -p timeout_ms:=100 -p bundle_topic:=/cloudini/bundle
```

Record with `ros2 bag record /cloudini/bundle`. To restore live or during
playback, source the workspace in a separate terminal and run:

```bash
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_decoder \
  -p mode:=decode -p topics:="[/lidar/points, /lidar/ground, /lidar/obstacles]" \
  -p bundle_topic:=/cloudini/bundle -p prefix:=/restored
```

This publishes e.g. `/restored/lidar/points`. Use the same absolute topic list
on both sides. Keep restored names separate from the encoder inputs.

## Behavior and limits

* Inputs use sensor-data QoS. Bundle and restored publishers are reliable,
  depth 5. The encoder groups exact header stamps and sends complete groups
  immediately. After 100 ms of wall time, on repeated input for a stamp, or
  when the queue fills (default `max_pending=16` scans), available entries
  are sent as a partial bundle. Without a base they are encoded independently.
  Late arrivals may form another bundle. Groups can finish out of order.
  Allow time for the last partial group to flush before stopping.
* Each entry retains its topic and PointCloud2 metadata. The base uses
  headerless Cloudini v6 LOSSLESS with Zstd for contiguous little-endian
  scalar fields up to 256 bytes per point. Other layouts use bytewise Zstd
  to preserve padding and arrays. Maximum input data size is 128 MiB per cloud.
* Delta candidates require packed rows, equal frame IDs and byte order,
  and exactly matching FLOAT32 XYZ bits. The encoder builds one XYZ index
  per base. References are one-based, zero for unmatched points. It stores
  successive unsigned 32-bit differences in four byte planes, low byte first,
  then the original records XORed with the overlapping prefix of the referenced
  records. Unmatched bytes remain literal. Zstd compresses this block.
  Point order, duplicates, changed attributes and new points are reversible.
* Each derived view uses the smaller of its independent and delta payloads.
  Trying both costs CPU. Transforms, deskew, voxel centroids or different
  stamps may eliminate savings. No cross-scan state, TF lookup, approximate
  matching, vendor packet parsing or Livox CustomMsg conversion is performed.

## Verification

```bash
colcon test --packages-select cloudini_bundle
colcon test-result --verbose
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119 python3 src/cloudini/cloudini_bundle/test/smoke.py
build/cloudini_bundle/roundtrip src/cloudini/cloudini_lib/samples/dds_message.bin
```

The smoke test starts local nodes and exercises three inputs and a missing
base. The sample command constructs a modified half-scan. To benchmark
recorded data, pass alternating base and derived ROS 2 serialized PointCloud2
CDR files to `build/cloudini_bundle/roundtrip`. It checks exact message equality
and compares serialized bundle sizes with sharing disabled and enabled,
using the same metadata and independent lossless codecs. This measures
message bytes before bag compression and transport overhead.
