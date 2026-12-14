# Shared LiDAR scans for ROS 2

Use one recording or transport topic for several PointCloud2 views of the same
scan. Choose the raw scan or largest common parent first. The existing
single-topic Cloudini plugin is unchanged. Both ends need this package to
understand the new `cloudini_bundle/msg/Bundle` type.

## Run

From a ROS 2 workspace with the fork under src and dependencies installed
(tested on Humble with Eigen3, Zstd and LZ4 development packages):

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

## Optional lossy XYZ compression

Set the encoder's `resolution` to the grid spacing in metres. The default
`0.0` preserves the original bytes. A positive value applies to all eligible
clouds in a scan. For a 1 mm grid use the following command.

```bash
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_encoder \
  -p topics:="[/livox/lidar, /lidar/points_cropped, /lidar/points_filtered]" \
  -p resolution:=0.001
```

Use `0.01` for a 1 cm grid. The maximum rounding error per axis is half
the grid spacing plus FLOAT32 reconstruction rounding. Points retain their
order, including points that land in the same cell. Timestamps, intensity,
labels, other fields and padding retain their original bytes. The decoder
reads the spacing from the bundle. Upgrade the decoder before enabling lossy
encoding. Older decoders reject version 3.

The encoder requires packed little-endian rows with scalar FLOAT32 x, y, z
as the first three fields at offsets 0, 4 and 8. It falls back to lossless
for an entire entry if this layout is unavailable, any XYZ is nonfinite,
a grid index exceeds ±8,388,607, or reconstruction would overflow FLOAT32.
A fallback entry and a quantized entry do not share point references.

Version 3 appends an eight-byte little-endian binary64 spacing to each
payload (zero for lossless fallback). Coordinates are rounded to integer
cell indices before sharing, with ties away from zero. Native Cloudini v6
encodes those indices with unit resolution for supported layouts, including
up to 16 trailing padding bytes. Other quantized layouts use Zstd. Affine
predictions are rounded in grid units. The decoder restores metres once,
after resolving all references, so dependent views accumulate no extra
quantization error.

## Two coordinate frames on one output

List each base followed by its views. The first topic always starts a group.
Each additional name in `base_topics` starts a new group at its position in
`topics`. The decoder only needs the topic list. Entry indices refer to
the actual entries present in this bundle, even if a topic is missing.

```bash
topics="[/livox/lidar, /lidar/points_cropped, /lidar/points_filtered, /ground_segmentation/raw_points, /lidar/points_ground, /lidar/points_obstacle]"
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_encoder \
  -p topics:="$topics" -p base_topics:="[/ground_segmentation/raw_points]"
```

For deskewed labels with preserved firing times, use the sensor scan alone
as base. Here the unknown class can be absent without delaying publication.

```bash
topics="[/livox/lidar, /lidar/points_ground, /lidar/points_obstacle, /lidar/points_unknown]"
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_encoder \
  -p topics:="$topics" -p optional_topics:="[/lidar/points_unknown]"
```

Optional entries join if received before the last required input. Late
entries start another group and may be encoded independently. Leave a topic
required if its publisher normally sends it last and you want it to share.
Configure only the topics you want to record. Adding an extra base can
increase the total size.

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
* Sharing requires packed rows, matching byte order, FLOAT32 x/y/z and at
  most 256 bytes per point. Within one frame, XYZ bit patterns match first.
  Across frames or on an XYZ miss, the encoder can match a FLOAT64
  `timestamp` with UINT8 `line` and `tag` when present on both layouts.
  Forward order and FLOAT32 intensity help resolve duplicate firing keys.
  A reference predicts bytes only. An ambiguous match still reconstructs
  the original record via XOR.
* Version 2 delta payloads begin with a little-endian uint32 base entry
  index and a flags byte. Bit 0 selects an ordered membership bitmap
  (least significant bit first). Otherwise one-based references, zero
  for literals, use successive uint32 differences in four byte planes.
  Bit 1 appends XOR residuals in byte planes, omitting them entirely for
  identical records. Zstd compresses references and residuals together.
* Bit 2 adds a row-major 3x4 affine predictor before the compressed block.
  The encoder fits it to matched points and compares sizes with ordinary
  XOR and independent compression. The decoder uses the stored coefficients
  and explicit fused multiply-adds. This mode requires little-endian
  IEEE-754 floats and doubles with default round-to-nearest. No TF or IMU
  is needed for decoding. The fit has no calibration meaning.
* The ROS fields are unchanged. The decoder reads versions 1, 2 and 3.
  Upgrade readers before deploying v2 writers. Each message is self-contained.
  Exact scan stamps remain required. Livox CustomMsg is unsupported.

## Verification

```bash
colcon test --packages-select cloudini_bundle
colcon test-result --verbose
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119 python3 src/cloudini/cloudini_bundle/test/smoke.py
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119 python3 src/cloudini/cloudini_bundle/test/smoke.py --lossy
build/cloudini_bundle/roundtrip src/cloudini/cloudini_lib/samples/dds_message.bin
```

The smoke test starts local nodes and exercises two bases, an absent optional
topic and a missing base. The sample command constructs a modified half-scan. To benchmark
recorded data, pass alternating base and derived ROS 2 serialized PointCloud2
CDR files to `build/cloudini_bundle/roundtrip`. It checks exact message equality
and compares serialized bundle sizes with sharing disabled and enabled,
using the same metadata and independent lossless codecs. This measures
message bytes before bag compression and transport overhead.

For a synchronized six-topic MCAP matching the example, install the Python
`mcap` package and use a fresh output directory. The extractor keeps complete
groups only. These numbers cannot measure message loss or transport latency.

```bash
python3 src/cloudini/cloudini_bundle/test/extract.py scan.mcap /tmp/six
build/cloudini_bundle/roundtrip --six /tmp/six/*.cdr
python3 src/cloudini/cloudini_bundle/test/extract.py --obb labels.mcap /tmp/labels
build/cloudini_bundle/roundtrip --obb /tmp/labels/*.cdr
```

Repeat the comparison with a positive resolution to check the maximum
per-axis error, byte equality outside XYZ, and identical results with
sharing enabled and disabled.

```bash
build/cloudini_bundle/roundtrip --resolution 0.001 --six /tmp/six/*.cdr
build/cloudini_bundle/roundtrip --resolution 0.01 --obb /tmp/labels/*.cdr
```
