#pragma once
// Only the fields read by the native decoder. Foxglove supplies the ROS
// objects after deserialization and retains the original message metadata.
#include <cstdint>
#include <memory>
#include <string>
#include <vector>
namespace sensor_msgs::msg {
struct PointField {
  enum { UINT8 = 2, INT32 = 5 };
  std::string name;
  uint32_t offset, datatype, count;
};
struct PointCloud2 {
  using ConstSharedPtr = std::shared_ptr<const PointCloud2>;
  struct {
    struct Stamp {
      int32_t sec;
      uint32_t nanosec;
      bool operator==(const Stamp&) const = default;
    } stamp;
    std::string frame_id;
  } header;
  uint32_t width, height, point_step, row_step;
  bool is_bigendian, is_dense;
  std::vector<PointField> fields;
  std::vector<uint8_t> data;
};
}  // namespace sensor_msgs::msg
namespace cloudini_bundle::msg {
struct Entry {
  enum { CLOUDINI = 0, ZSTD = 1, DELTA = 2 };
  std::string topic;
  sensor_msgs::msg::PointCloud2 layout;
  uint32_t mode;
  std::vector<uint8_t> payload;
};
struct Bundle {
  using ConstSharedPtr = std::shared_ptr<const Bundle>;
  uint32_t version;
  std::vector<Entry> entries;
};
}  // namespace cloudini_bundle::msg
