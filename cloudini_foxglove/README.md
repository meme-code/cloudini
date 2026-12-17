# Cloudini Shared LiDAR for Foxglove

Install the fork's `.foxe` by dragging it into Foxglove's Extensions manager.
This build also includes the original Ascento single-cloud converter. Disable
the upstream converter if both extensions register the same schema.

Open a ROS 2 recording or live ROS connection that includes the Bundle and
Entry schema definitions. In the 3D panel enable the bundle topic to see its
first present entry. This works on any input name and can show a different
cloud if a base is missing. Use the named outputs below for stable selection.

## Named outputs

For input `/cloudini/bundle`, enable one or more virtual PointCloud2 topics
in the 3D panel. Each output matches an exact entry name and skips scans
where that name is absent. Set the fixed frame or provide TF as for the
original ROS topics. Headers, field metadata, point order and attributes
come from each original cloud. Grid XYZ is reconstructed in metres.

| Virtual topic | Default bundle entry | Foxglove string variable |
| --- | --- | --- |
| /cloudini/views/raw | /livox/lidar | cloudini_raw |
| /cloudini/views/cropped | /lidar/points_cropped | cloudini_cropped |
| /cloudini/views/filtered | /lidar/points_filtered | cloudini_filtered |
| /cloudini/views/body | /ground_segmentation/raw_points | cloudini_body |
| /cloudini/views/ground | /lidar/points_ground | cloudini_ground |
| /cloudini/views/obstacle | /lidar/points_obstacle | cloudini_obstacle |
| /cloudini/views/unknown | /lidar/points_unknown | cloudini_unknown |

For example, set the global variable `cloudini_obstacle` to the string
`/lidar/obstacles` to remap that view, then advance playback. Foxglove
registers topic names at activation. To change the named views' input,
change `inputTopics` in `src/BundleConverter.ts` and rebuild.

The extension uses the fork's C++ decoder in WebAssembly for bundle
versions 1–6 (including fixed32 and packed24 storage with raw, predictive or adaptive geometry). It caches one decoded bundle by message identity. The first
matching request decodes all present entries. Each bundle is limited to
256 entries and 128 MiB of combined payload and decoded record data.
Only the extension consumes these virtual topics. Use the ROS component
to republish reconstructed messages to other processes.

## Build and test

Use Node 24, CMake, Eigen headers and an activated Emscripten SDK
(tested with 4.0.23). From this directory run the commands below. Set
`EIGEN_INCLUDE_DIR` to the directory containing `Eigen/Cholesky`.
The standalone library's WASM build omits the bundle adapter.

```bash
emcmake cmake -S wasm -B build -DCMAKE_BUILD_TYPE=Release \
  -DEIGEN_INCLUDE_DIR=/usr/include/eigen3
cmake --build build --target cloudini_wasm_single --parallel
cp build/cloudini/cloudini_wasm_single.js src/
npm ci
npm run package
node test/converters.cjs
```

Find the installable file in `release/`. The test invokes the built
extension in a simulated web context with synthetic v1–v6 bundles.
It optionally accepts a folder of native reference cases. Each case
directory holds `bundle.json` with empty payload arrays, binary payloads
`p0`, `p1`, etc. and native decoded PointCloud2 data files `0`, `1`, etc.
