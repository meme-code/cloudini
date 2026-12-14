#pragma once
#include <cloudini_bundle/msg/bundle.hpp>
namespace cloudini_bundle {
using Cloud = sensor_msgs::msg::PointCloud2;
using Clouds = std::vector<Cloud::ConstSharedPtr>;
msg::Bundle pack(
    const std::vector<std::string>& topics, const Clouds& clouds, const std::vector<size_t>& bases = {0},
    double resolution = 0.0);
std::vector<Cloud> unpack(const msg::Bundle& bundle);
}  // namespace cloudini_bundle
