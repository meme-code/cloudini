#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

#include "codec.hpp"

namespace cloudini_bundle {
namespace {
template <class T>
T load(const uint8_t* p) {
  T x;
  std::memcpy(&x, p, sizeof(x));
  return x;
}
int32_t checked(double q) {
  if (!std::isfinite(q) || q < -8388608 || q > 8388607 || std::trunc(q) != q) {
    throw std::runtime_error("Coordinate outside signed 24-bit grid. Check origin and resolution.");
  }
  return static_cast<int32_t>(q);
}
}  // namespace

// Compact in place after the last dependent cloud has used the 32-bit base.
void formatOutput(Cloud& c, Grid& grid, bool native, const Options& options) {
  const bool metric = options.mode == Output::PointCloud2;
  if (metric && (!grid.resolution || c.data.empty())) {
    return;
  }
  if (c.data.empty() && !c.point_step && c.fields.empty() && !metric) {
    // A schema-free empty cloud carries no coordinates.
    grid = {options.resolution ? options.resolution : 0.001, options.origin.value_or(grid.origin)};
    return;
  }
  if (c.is_bigendian || std::endian::native != std::endian::little || c.point_step < 12 || c.fields.size() < 3) {
    throw std::runtime_error("Fixed output expects little-endian leading FLOAT32 XYZ");
  }
  for (size_t i = 0; i < c.fields.size(); ++i) {
    const auto& f = c.fields[i];
    if (i < 3 ? (f.name.size() != 1 || f.name[0] != "xyz"[i] || f.datatype != 7 || f.count != 1 || f.offset != 4 * i)
              : f.offset < 12) {
      throw std::runtime_error("Unsupported XYZ layout");
    }
  }
  Grid target{
      options.resolution ? options.resolution : (grid.resolution ? grid.resolution : 0.001),
      options.origin.value_or(grid.origin)};
  const bool direct = grid.resolution && grid.resolution == target.resolution && grid.origin == target.origin;
  const bool packed = options.mode == Output::Packed24;
  const size_t stride = c.point_step, dest = stride - (packed ? 3 : 0);
  const size_t padding = c.row_step - size_t(c.width) * stride;
  size_t write = 0;
  // Native cells are range-checked while decoding. fixed32 needs metadata only.
  const bool ready = native && direct && !metric && !packed;
  for (size_t row = 0; !ready && !c.data.empty() && row < c.height; ++row) {
    const auto* src = c.data.data() + row * c.row_step;
    for (size_t i = 0; i < c.width; ++i, src += stride, write += dest) {
      auto* out = c.data.data() + write;
      for (size_t a = 0; a < 3; ++a) {
        auto* p = src + 4 * a;
        int32_t cell = 0;
        if (native) {
          cell = load<int32_t>(p);

        } else if (grid.resolution) {
          cell = checked(load<float>(p));
        }
        if (metric || !direct) {
          double metres = grid.resolution ? std::fma(double(cell), grid.resolution, grid.origin[a]) : load<float>(p);
          if (metric) {
            if (!std::isfinite(metres) || std::abs(metres) > std::numeric_limits<float>::max()) {
              throw std::runtime_error("Invalid metric coordinate");
            }
            float x = static_cast<float>(metres);
            std::memcpy(out + 4 * a, &x, 4);
            continue;
          }
          cell = checked(std::round((metres - target.origin[a]) / target.resolution));
        }
        if (packed) {
          std::memcpy(out + 3 * a, &cell, 3);
        } else if (!direct || !native) {
          std::memcpy(out + 4 * a, &cell, 4);
        }
      }
      if (packed) {
        std::memmove(out + 9, src + 12, stride - 12);
      }
    }
    if (packed && padding) {
      std::memmove(c.data.data() + write, src, padding);
    }
    write += padding;
  }
  if (metric) {
    return;
  }
  grid = target;
  for (size_t i = 0; i < c.fields.size(); ++i) {
    auto& f = c.fields[i];
    if (i < 3) {
      f.datatype = packed ? sensor_msgs::msg::PointField::UINT8 : sensor_msgs::msg::PointField::INT32;
      f.count = packed ? 3 : 1;
      f.offset = i * (packed ? 3 : 4);
    } else if (packed) {
      f.offset -= 3;
    }
  }
  if (packed) {
    c.point_step = dest;
    c.row_step = dest * c.width + padding;
    c.data.resize(write);
  }
}
}  // namespace cloudini_bundle
