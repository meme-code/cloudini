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

To publish just the obstacles, add `-p output_topics:="[/lidar/obstacles]"`
to the decoder. Keep the full `topics` list. An empty selection publishes
all topics. The node inflates only selected entries and their required bases.
This works across bundle versions. Versions 5 and 6 use shared views internally.
In C++, `decodeSelected(bundle, names, options)` returns the matching entries
in wire order, skipping absent optional topics.

## Encoder storage on /cloudini/bundle

Keep one `cloudini_bundle/msg/Bundle` topic and choose its representation
on the **encoder** with `coordinate_format` and `geometry_codec`. Record only the bundle for these clouds.
The decoder detects the version per message. Its independent `output_mode`
still defaults to metric PointCloud2.

```bash
ros2 run cloudini_bundle bundle_node --ros-args \
  -p topics:="[/livox/lidar, /lidar/points_ground, /lidar/points_obstacle]" \
  -p coordinate_format:=packed24 -p geometry_codec:=predictive -p resolution:=0.001
```

| coordinate_format | Bundle | raw | predictive |
| --- | --- | --- | --- |
| float | v2 | Zstd over original records | Lossless Cloudini float XOR prediction |
| fixed32 | v5 | Four byte planes per axis | Integer prediction and variable-length residuals |
| packed24 | v6 | Three byte planes per axis | Integer prediction and variable-length residuals |

`geometry_codec:=adaptive` tries both independent encodings, keeps the smaller
payload per entry (raw wins ties), then compares with cross-topic delta coding.
The direct bitmap shortcut applies first. Every codec keeps cross-topic
sharing enabled. Empty entries and layouts outside the Cloudini field
profile use raw compression. Float requires zero resolution and origin.
Fixed formats share the same signed 24-bit grid. Predictive base payloads
are identical for both widths. Raw entries and cross-topic residuals retain
the selected width.

For ordered fixed-point scans, set `geometry_codec:=fast_raw` to trade larger
bundles for lower encoder CPU. It uses Zstd level -512 with standard v5/v6
raw planes. Same-frame subsets must match whole records in order. For other
frames it matches all bytes after XYZ in order, samples the affine fit, and
stores exact grid corrections. Small children (under 32 points) and failed
matches use independent compression, so reordered clouds can cost much more
bandwidth. The resolution, origin and decoder settings are unchanged.
ARM64 builds additionally accelerate the zero-origin 1 mm grid and byte
planes with NEON. Other resolutions and origins use the general quantizer.

**Upgrade ROS readers and Foxglove (1.8.0+) before using predictive or
adaptive v5/v6.** Older readers reject CLOUDINI entries inside v5/v6.
For existing v4 readers, use `storage_mode:=predictive` instead.
No new ROS message definitions are required.

For C++, use the last two arguments of `pack`, for example
`pack(names, clouds, bases, 0.001, {}, true, Storage::Packed24, GeometryCodec::Predictive)`.
The launch file accepts the same ROS parameters. Leave `storage_mode` at
`auto` when specifying `coordinate_format`. The legacy format names
`float`, `fixed32`, and `packed24` in `storage_mode` also accept an explicit
geometry codec. When `geometry_codec` is omitted or `default`, these
presets retain the original behavior.

| storage_mode | Version | Coordinate representation before compression |
| --- | --- | --- |
| auto (default) | 2, 3 or 4 | Existing lossless, XOR grid or predictive signed grid behavior |
| float | 2 | Original FLOAT32 coordinates, zero resolution and origin |
| predictive | 4 | Native INT32 columns with adaptive geometry prediction and variable-length residuals |
| fixed32 | 5 | Signed 24-bit cells in four bytes per axis |
| packed24 | 6 | Same cells in three bytes per axis |

```bash
ros2 run cloudini_bundle bundle_node --ros-args \
  -p topics:="[/livox/lidar, /lidar/points_ground, /lidar/points_obstacle]" \
  -p storage_mode:=predictive -p resolution:=0.001 -p origin:="[0.0, 0.0, 0.0]"
ros2 bag record /cloudini/bundle
```

Run the recorder in a second terminal. For the launch file, pass
`storage_mode:=predictive resolution:=0.001`. In C++ pass
`Storage::Predictive`, `Storage::Fixed32` or `Storage::Packed24` as the final argument to `pack`.


Predictive, fixed32 and packed24 require a positive metric resolution. The encoder computes
`round((x-origin)/resolution)` once per axis directly into three INT32
columns. At 1 mm spacing the grid rounding error is at most 0.5 mm per
axis before float reconstruction. Nonfinite or out-of-range XYZ, unsupported
layouts or conflicting residual settings reject the group. Use little-endian
packed rows with leading scalar FLOAT32 XYZ at offsets 0, 4, 8 and at
most 256 bytes per point. Original attributes stay in the source records.

In predictive mode the encoder feeds the integer columns directly into
Cloudini's V6 geometry predictor inside a **v4 bundle**. It retains lag
detection, zero masking, per-chunk predictor selection and attribute coding.
Layouts outside the V6 field profile use the v4 interleaved INT32 Zstd
fallback. Derived entries use v4 references and signed corrections. Existing
v4 readers work unchanged. To compare against the original v4 encoder, use
`storage_mode:=auto residual_mode:=signed` with the same positive resolution.

In fixed32 and packed24 modes raw independent entries use Zstd over byte planes. XYZ planes come first, axis
by axis, least significant byte first, followed by one plane per original
attribute or padding byte. The layout describes the original PointCloud2.
Delta entries use the v4 reference format, signed ZigZag XYZ corrections and
XOR attribute corrections. V6 wraps differences and reconstruction modulo
2^24 to handle both signed endpoints. Both versions retain the v4 origin
and resolution trailer. The version here refers to the bundle envelope,
separate from the single-cloud Cloudini codec version.

For an ordered exact subset the encoder can emit a bitmap directly if
its compressed size including the delta header is at most one byte per
selected point. Otherwise it compares independent and delta payload sizes.
Packed24 saves three bytes per independent point before Zstd. Predictive
v4 or fixed32 can produce smaller final messages. Compare serialized bytes
and median thread CPU time per group with the recording fixtures using
`build/cloudini_bundle/storage_benchmark --six /tmp/six/*.cdr` or
`--obb /tmp/labels/*.cdr`. This measures encoding only, excluding ROS
serialization, disk I/O and bag container overhead. The benchmark compares
all three decoder outputs with original v4, checks the compressed base
entries and reports how many complete bundles match. It rotates eleven
modes over eleven timed passes after one warmup at 1 mm and zero origin.

## ROS 2 composition

Launch both modes of `cloudini_bundle::BundleNode` in a single multithreaded
container with intra-process communication enabled.

```bash
ros2 launch cloudini_bundle shared.launch.py \
  topics:="[/livox/lidar, /lidar/points_ground, /lidar/points_obstacle]" \
  resolution:=0.001
```

The launch defaults to lossless. With default storage, positive resolution enables signed v4.
Override `bundle_topic` and `prefix` to change the transport and output
names. For custom compositions use one plugin instance per mode, distinct
node names, the standalone parameters and
`extra_arguments=[{"use_intra_process_comms": True}]` on each component.
The decoder logs the first confirmed intra-process delivery. The publishers
transfer message ownership. Encoding and reconstruction still allocate buffers.
External subscribers such as rosbag and Foxglove still use serialized transport.
Keep the restored topic names distinct from the inputs to prevent feedback.

The [Foxglove extension](../cloudini_foxglove/README.md) can visualize the
bundle directly without running a ROS decoder. To verify actual intra-process
delivery after building, source the workspace and run
`python3 cloudini_bundle/test/smoke.py --composed --fixed32 --selected`
on an isolated ROS domain.

## Lazy shared views

Enable `-p resolution:=0.001 -p residual_mode:=signed` on the encoder for
the following 1 mm example. Link the installed C++20 target
`cloudini_bundle::bundle_codec` after `find_package(cloudini_bundle REQUIRED)`.

```cpp
#include <cloudini_bundle/codec.hpp>

auto filter(cloudini_bundle::msg::Bundle::ConstSharedPtr message) {
  auto frame = cloudini_bundle::decodeShared(message);
  auto points = frame.view("/lidar/obstacles");
  auto roi = points.cropBox({{-5000, -5000, -2000}, {10000, 5000, 2000}});
  auto selected = points.select(roi & points.range(10000));
  auto bins = selected.voxels(50);  // 5 cm cells at 1 mm resolution
  return frame.materialize("/lidar/obstacles", selected);
}
```

The adapter retains the immutable message. The first `view` call decodes
the topic and its base if needed. Further calls reuse the cached result.
Exact subsets and permutations with compatible layouts share XYZ and attribute
columns. Corrections and affine predictions produce separate columns. V6
decodes directly into columns. Opaque Zstd layouts use temporary record
storage and expose each byte after XYZ as a column. Materialization restores
the original schema, stamp, attribute bytes and selected point order.
It defaults to PointCloud2 and also accepts fixed32 and packed24 options.

The ROS-independent API lives in [shared.hpp](../cloudini_lib/include/cloudini_lib/shared.hpp).
Build a `Cloudini::Shared::Frame` from entries in wire order, with an owner
for each compressed byte span. Views retain their columns after the frame
is released. Native views require little-endian signed v4–v6 grid entries,
leading XYZ and a stride of 12 to 256 bytes. Use `decodeSelected` for legacy
bundles, schema-free clouds and nonempty entries that fell back to lossless.

- XYZ uses int32 arrays with signed 24-bit values. Metres equal
  `origin[axis] + resolution * cell`. Filters take cells relative to that
  origin. Boxes and heights exclude the upper bound. Range includes the
  boundary and uses 64-bit squared distances. `bounds()` requires a point.
- Use `view.each` to visit column indices in topic order. Masks address
  backing columns. Combine masks from the same storage with `&`, `|` or
  `-`. Repeated indices count once in a mask and retain their multiplicity
  in `view.select(mask).size()`. Use `compact()` to copy selected columns.
- Voxel indices round toward negative infinity. Compare full keys to
  resolve hash collisions. `occupancy(x0, y0, width, cols, rows)` returns a
  row-major XY bitmap and ignores points outside the requested rectangle.
- Automatic dispatch uses AArch64 NEON or x86-64 AVX2 where supported for
  crop, height, range and dense voxel widths of 50 or powers of two.
  Other widths and sparse or reordered voxel loops use portable C++.
  Pass `Cloudini::Shared::Backend::Portable` for a reference run.

With testing enabled, run `build/cloudini_bundle/views_benchmark --six scan_dir/*`
or use `--obb` with four-topic groups. Supply serialized PointCloud2 files
in the same order as the roundtrip fixtures. The benchmark checks all three
outputs against eager decoding, then reports median thread CPU time per group.
`storageBytes()` counts retained column, mask and index bytes, excluding
compressed input, temporary buffers, allocator overhead and metadata.

## Native fixed-point outputs

Build both packages from this checkout. Set `output_mode` on the decoder.
Use a distinct output prefix for each message type.

| Mode | ROS message | XYZ representation | XYZ bytes |
| --- | --- | --- | ---: |
| `pointcloud2` (default) | sensor_msgs/msg/PointCloud2 | Original metric layout | 12 for FLOAT32 |
| `fixed32` | cloudini_bundle/msg/FixedCloud | Three sign-extended INT32 cells | 12 |
| `packed24` | cloudini_bundle/msg/FixedCloud | Three UINT8[3] fields in little-endian two's complement | 9 |

```bash
# Terminal A. Use a 1 mm grid and a local origin in each cloud's own frame.
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_encoder \
  -p topics:="[/livox/lidar, /lidar/points_filtered]" \
  -p resolution:=0.001 -p origin:="[0.0, 0.0, 0.0]" -p residual_mode:=signed

# Terminal B. Inherit the grid in the recording.
ros2 run cloudini_bundle bundle_node --ros-args -r __node:=scan_decoder \
  -p topics:="[/livox/lidar, /lidar/points_filtered]" \
  -p mode:=decode -p output_mode:=fixed32 -p prefix:=/cells
```

For the other fixed format, change the last two settings to
`-p output_mode:=packed24 -p prefix:=/packed`. Consumers read
`FixedCloud.cloud.header`, `.fields`, `.point_step`, `.row_step` and `.data`.
All attributes after XYZ retain their bytes, including per-point time and
padding. Packed records move every subsequent field three bytes earlier.
Keep the original byte order and use unaligned loads or memcpy. The metadata
describes cells, so a generic metric point viewer should use the default output.

For axis a, recover metres as `origin[a] + resolution * cell[a]`.
The signed range is −8,388,608 through 8,388,607. For packed bytes:

```cpp
int32_t cell = int32_t(p[0]) | (int32_t(p[1]) << 8) | (int32_t(p[2]) << 16);
if (cell >= 0x800000) cell -= 0x1000000;
```

By default fixed output inherits the encoded spacing and origin. With
lossless input it uses the first available spacing in the bundle, otherwise
0.001 m, and the recorded origin or zero. Decoder parameters `resolution`
(positive metres) and `origin` (three doubles) override these for fixed output.
A changed grid requantizes once and may introduce further rounding. An origin
is a numeric offset in the original frame, never a TF transformation.
Fixed output requires little-endian leading scalar FLOAT32 XYZ (offsets
0, 4, 8). Nonfinite coordinates, out-of-range cells and incompatible layouts
reject the bundle before publication. Use metric output to retain nonfinite
points exactly. A schema-free empty cloud remains empty.

### Choosing the residual codec with automatic storage

* `residual_mode:=xor` keeps the existing zero-origin v3 grid format. Lossless
  encoding still uses v2. The decoder accepts v1 through v6.
* With positive resolution, `residual_mode:=signed` or a nonzero encoder
  origin enables v4. Upgrade all readers first. V4 appends three little-endian
  binary64 origin values before the v3 spacing trailer. A zero spacing marks
  a lossless fallback. Native V6 streams decode straight to INT32 cells.
  For opaque Zstd grid entries these slots contain little-endian INT32 cells.
  Derived XYZ use zigzag-coded signed differences from the referenced cells
  or rounded affine predictions. Other bytes keep XOR coding. Unmatched
  points predict zero. Each entry can still choose independent compression.
* The native path resolves all references in cell units. Fixed32 reuses
  that storage. Packed24 compacts in place after the last reference, reducing
  transmitted record size while retaining the original allocation capacity.
  Affine prediction still evaluates double coefficients. V3 XOR depends on
  the float bit patterns of grid cells and converts them at final output.
  Lossless floating-point inputs require initial quantization for fixed output.

## Optional lossy XYZ compression with automatic storage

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
a grid index is outside the signed range (v3 also excludes −8,388,608), or reconstruction would overflow FLOAT32.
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
* The ROS fields are unchanged. The decoder reads versions 1 through 6.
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

To compare CPU time and serialized size on a six-topic Livox recording
with one base, extract complete header stamps in the order raw, cropped,
filtered, ground, obstacle and unknown. The benchmark checks decoded clouds
for each output format before timing `pack()` with the thread CPU clock.

```bash
python3 src/cloudini/cloudini_bundle/test/extract.py --livox-six --limit 1000 scan.mcap /tmp/livox-six
build/cloudini_bundle/storage_benchmark --livox-six /tmp/livox-six/*.cdr
```

### Offline MCAP compression

For lower recording CPU, record the bundle without MCAP chunk compression
and run `mcap compress input.mcap -o compressed.mcap` after recording.
This preserves the live bundle bytes. Budget space for the larger source file.

On 79 complete six-topic Livox scans (1 mm, zero origin), a local ARM64
Linux VM on a Mac measured the following mean file sizes in decimal KB per
scan. Each MCAP contained only `/cloudini/bundle`. The default CLI used
1 MiB chunks. The last column used Python MCAP with Zstd level 19.

| Encoder | Uncompressed chunks | Default CLI | Zstd 19, 16 MiB chunks |
| --- | ---: | ---: | ---: |
| fixed32/raw | 107.1 | 106.6 | 103.5 |
| fixed32/fast_raw | 241.0 | 102.1 | 87.3 |

Median encoder thread CPU per scan fell from 3.34 ms with `fixed32/raw`
at `cc7ce29` to 0.38 ms with `fixed32/fast_raw` on that Mac. These timings
exclude ROS delivery, serialization and file writing. Jetson performance
has yet to be measured with this mode.

### Smoke and roundtrip tests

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

### Benchmark all output and residual modes

Run with BUILD_TESTING enabled. Use complete synchronized groups extracted
above. Each command tests both encoders and all three decoder outputs.

```bash
for step in 0.001 0.01; do
  build/cloudini_bundle/grid_benchmark --six "$step" /tmp/six/*.cdr
  build/cloudini_bundle/grid_benchmark --obb "$step" /tmp/labels/*.cdr
done
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119 python3 src/cloudini/cloudini_bundle/test/smoke.py --fixed32
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=119 python3 src/cloudini/cloudini_bundle/test/smoke.py --packed24
```

One warm-up and five timed passes use preloaded messages. CPU times are
thread milliseconds per group, excluding CDR I/O, ROS transport and verification.
The ratio divides summed input CDR bytes by serialized bundle bytes. The
benchmark checks every coordinate, header, field, record order and attribute
against the input. Error metrics are per axis in millimetres. GBps divides
decoded record bytes by decode wall time. copy_GBps measures a separate
streaming memcpy of those records, counting one read and one write, median
of nine runs. Neither number measures physical DRAM traffic.
