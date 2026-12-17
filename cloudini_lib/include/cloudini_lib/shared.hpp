#pragma once
#include <array>
#include <bit>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "cloudini_lib/cloudini.hpp"

namespace Cloudini::Shared {
constexpr int32_t signed24(uint32_t value) {
  return int32_t((value & 0xffffffu) ^ 0x800000u) - 0x800000;
}
using Cell = std::array<int32_t, 3>;
using Bytes = std::vector<uint8_t>;
enum class Backend { Auto, Portable, Neon, Avx2 };
Backend availableBackend();
bool supported(Backend backend);
struct Grid {
  double resolution = 0;
  std::array<double, 3> origin{};
  bool operator==(const Grid&) const = default;
};
struct Box {
  Cell min, max;
};  // Lower inclusive, upper exclusive, in grid cells.
struct Attribute {
  PointField field;
  Bytes bytes;  // Contiguous values in storage order.
};
struct Columns {
  std::array<std::vector<int32_t>, 3> xyz;
  std::vector<Attribute> attributes;
  uint32_t stride = 12;
  size_t size() const {
    return xyz[0].size();
  }
  size_t bytes() const;
};

// Masks are indexed by the backing columns, including for reordered views.
class Mask {
 public:
  explicit Mask(size_t n = 0, bool full = false);
  size_t size() const {
    return n_;
  }
  size_t count() const;
  bool test(size_t i) const;
  void set(size_t i);
  Mask operator&(const Mask& b) const;
  Mask operator|(const Mask& b) const;
  Mask operator-(const Mask& b) const;
  std::span<const uint64_t> words() const {
    return bits_;
  }
  template <class F>
  void each(F&& f) const {
    size_t start = 0;
    for (uint64_t bits : bits_) {
      while (bits) {
        f(start + std::countr_zero(bits));
        bits &= bits - 1;
      }
      start += 64;
    }
  }

 private:
  size_t n_;
  std::vector<uint64_t> bits_;
  void check(const Mask&) const;
  friend class View;
};
struct VoxelHash {
  size_t operator()(const Cell& cell) const noexcept;
};

class View {
 public:
  explicit View(std::shared_ptr<const Columns> columns, Grid grid);
  const Columns& columns() const {
    return *columns_;
  }
  const Grid& grid() const {
    return grid_;
  }
  const Mask& mask() const {
    return *mask_;
  }
  size_t size() const {
    return count_;
  }
  size_t selectionBytes() const;
  template <class F>
  void each(F&& f) const {
    if (order_) {
      for (auto i : *order_) {
        f(i);
      }
    } else if (count_ == columns_->size()) {
      for (size_t i = 0; i < count_; ++i) {
        f(i);
      }
    } else {
      mask_->each(f);
    }
  }
  View select(const Mask& m) const;
  View gather(std::vector<uint32_t> indices) const;
  View compact() const;
  Mask cropBox(Box bounds, Backend backend = Backend::Auto) const;
  Mask height(int32_t min, int32_t max, Backend backend = Backend::Auto) const;
  Mask range(int32_t radius, Backend backend = Backend::Auto) const;
  Box bounds() const;
  std::vector<Cell> voxels(int32_t width, Backend backend = Backend::Auto) const;
  std::vector<size_t> voxelHashes(int32_t width, Backend backend = Backend::Auto) const;
  Mask occupancy(int32_t x0, int32_t y0, int32_t width, size_t cols, size_t rows) const;
  Bytes records() const;  // Interleaved INT32 XYZ and original attribute bytes.
 private:
  Mask filter(int, Box, int64_t, Backend) const;
  std::shared_ptr<const Columns> columns_;
  std::shared_ptr<const Mask> mask_;
  std::shared_ptr<const std::vector<uint32_t>> order_;
  Grid grid_;
  size_t count_;
};

// ROS-independent descriptor. payload includes the grid trailer. owner must
// keep the immutable bytes alive, for example a shared pointer to the bundle.
enum class Codec : uint8_t { Cloudini = 0, Zstd = 1, Delta = 2 };
struct Entry {
  std::string topic;
  int64_t stamp = 0;
  EncodingInfo info;
  Codec codec = Codec::Cloudini;
  std::span<const uint8_t> payload;
  std::shared_ptr<const void> owner;
  uint8_t plane_bytes = 0;  // v4 legacy, v5 four bytes, v6 three bytes per axis.
};
class Frame {
 public:
  explicit Frame(std::vector<Entry> entries);
  View view(std::string_view topic) const;
  size_t decodedCount() const;
  size_t storageBytes() const;

 private:
  struct State;
  std::shared_ptr<State> state_;
};
}  // namespace Cloudini::Shared
