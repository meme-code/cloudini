#pragma once
#include <array>
#include <cloudini_bundle/msg/bundle.hpp>
#include <cloudini_bundle/msg/fixed_cloud.hpp>
#include <optional>
namespace cloudini_bundle {
using Cloud = sensor_msgs::msg::PointCloud2;
using Clouds = std::vector<Cloud::ConstSharedPtr>;
using Origin = std::array<double, 3>;
struct Grid {
  double resolution = 0;
  Origin origin{};
};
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
    double resolution = 0.0, Origin origin = {}, bool arithmetic = false);
Decoded decode(const msg::Bundle& bundle, const Options& options = {});
std::vector<Cloud> unpack(const msg::Bundle& bundle);
void formatOutput(Cloud& c, Grid& grid, bool native, const Options& options);
}  // namespace cloudini_bundle
