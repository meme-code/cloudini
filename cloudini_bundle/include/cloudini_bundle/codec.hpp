#pragma once
#include <array>
#ifdef CLOUDINI_FOXGLOVE
#include "bundle_types.hpp"
#else
#include <cloudini_bundle/msg/bundle.hpp>
#include <cloudini_bundle/msg/fixed_cloud.hpp>
#endif
#include <cloudini_lib/shared.hpp>
#include <optional>
namespace cloudini_bundle {
using Cloud = sensor_msgs::msg::PointCloud2;
using Clouds = std::vector<Cloud::ConstSharedPtr>;
using Origin = std::array<double, 3>;
struct Grid {
  double resolution = 0;
  Origin origin{};
};
// Encoder storage on the wire, independent of the decoder output format.
enum class Storage { Auto, Float, Fixed32, Packed24, Predictive };
enum class GeometryCodec { Default, Raw, Predictive, Adaptive, FastRaw };
enum class Output { PointCloud2, Fixed32, Packed24 };
struct Options {
  Output mode = Output::PointCloud2;
  double resolution = 0;
  std::optional<Origin> origin;
};
struct Decoded {
  std::vector<Cloud> clouds;
  std::vector<Grid> grids;
};
msg::Bundle pack(
    const std::vector<std::string>& topics, const Clouds& clouds, const std::vector<size_t>& bases = {0},
    double resolution = 0.0, Origin origin = {}, bool arithmetic = false, Storage storage = Storage::Auto);
// Select the independent geometry codec separately for Float, Fixed32 or Packed24.
msg::Bundle pack(
    const std::vector<std::string>& topics, const Clouds& clouds, const std::vector<size_t>& bases, double resolution,
    Origin origin, bool arithmetic, Storage storage, GeometryCodec geometry);
Decoded decode(const msg::Bundle& bundle, const Options& options = {});
std::vector<Cloud> unpack(const msg::Bundle& bundle);
// Only listed topics and their bases are decoded. Output follows bundle order.
Decoded decodeSelected(const msg::Bundle& bundle, const std::vector<std::string>& topics, const Options& options = {});

// Adapts a signed v4-v6 ROS message without copying its compressed payload.
class SharedBundle {
 public:
  explicit SharedBundle(msg::Bundle::ConstSharedPtr message);
  Cloudini::Shared::View view(std::string_view topic) const;
  Cloud materialize(
      std::string_view topic, const Cloudini::Shared::View& selection, const Options& options = {},
      Grid* output_grid = nullptr) const;
  size_t decodedCount() const {
    return frame_.decodedCount();
  }
  size_t storageBytes() const {
    return frame_.storageBytes();
  }

 private:
  msg::Bundle::ConstSharedPtr message_;
  Cloudini::Shared::Frame frame_;
};
inline SharedBundle decodeShared(msg::Bundle::ConstSharedPtr message) {
  return SharedBundle(std::move(message));
}
void formatOutput(Cloud& c, Grid& grid, bool native, const Options& options);
}  // namespace cloudini_bundle
