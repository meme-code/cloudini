#include "cloudini_lib/shared.hpp"

#include <zstd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <mutex>
#include <set>
#include <stdexcept>

#include "cloudini_lib/encoding_utils.hpp"
#include "codec_common.hpp"
#include "v6_codec.hpp"

namespace Cloudini::Shared {
namespace {
using Span = std::span<const uint8_t>;
void valid(bool ok) {
  if (!ok) {
    throw std::runtime_error("Malformed or unsupported signed grid entry");
  }
}
template <class T>
T take(Span& s) {
  valid(s.size() >= sizeof(T));
  T v;
  std::memcpy(&v, s.data(), sizeof(T));
  s = s.subspan(sizeof(T));
  return v;
}
Bytes inflate(Span s, size_t n) {
  Bytes out(n);
  valid(ZSTD_decompress(out.data(), n, s.data(), s.size()) == n);
  return out;
}
size_t validate(const EncodingInfo& info) {
  valid(
      info.point_step >= 12 && info.point_step <= 256 && info.fields.size() >= 3 && info.fields.size() <= 256 &&
      detail::UsesV6Codec(info) && info.compression_opt == CompressionOption::ZSTD);
  size_t offset = 0;
  for (size_t i = 0; i < info.fields.size(); ++i) {
    auto& f = info.fields[i];
    valid(f.offset == offset && (i < 3 ? f.resolution == 1.f : !f.resolution));
    valid(f.type >= FieldType::INT8 && f.type <= FieldType::FLOAT64);
    offset += SizeOf(f.type);
  }
  uint64_t n = uint64_t(info.width) * info.height;
  valid(offset == info.point_step && n <= 128 * 1024 * 1024 / info.point_step);
  return size_t(n);
}
std::shared_ptr<Columns> allocate(const EncodingInfo& info, size_t n) {
  auto c = std::make_shared<Columns>();
  c->stride = info.point_step;
  for (auto& axis : c->xyz) {
    axis.resize(n);
  }
  for (size_t i = 3; i < info.fields.size(); ++i) {
    auto& f = info.fields[i];
    c->attributes.push_back({f, Bytes(n * SizeOf(f.type))});
  }
  return c;
}
void readBase(const Entry& e, Span payload, Columns& c) {
  if (e.plane_bytes) {
    valid(e.codec == Codec::Zstd);
    const size_t w = e.plane_bytes, n = c.size();
    auto data = inflate(payload, n * (c.stride - 12 + 3 * w));
    for (size_t a = 0; a < 3; ++a) {
      for (size_t i = 0; i < n; ++i) {
        uint32_t u = 0;
        for (size_t b = 0; b < w; ++b) {
          u |= uint32_t(data[(a * w + b) * n + i]) << (8 * b);
        }
        c.xyz[a][i] = w == 3 ? signed24(u) : std::bit_cast<int32_t>(u);
      }
    }
    for (auto& col : c.attributes) {
      size_t width = SizeOf(col.field.type);
      for (size_t b = 0; b < width; ++b) {
        size_t offset = (col.field.offset - 12 + 3 * w + b) * n;
        for (size_t i = 0; i < n; ++i) {
          col.bytes[i * width + b] = data[offset + i];
        }
      }
    }
    return;
  }
  if (e.codec == Codec::Zstd) {
    auto raw = inflate(payload, c.size() * c.stride);
    for (size_t i = 0; i < c.size(); ++i) {
      auto* p = raw.data() + i * c.stride;
      for (size_t a = 0; a < 3; ++a) {
        std::memcpy(&c.xyz[a][i], p + 4 * a, 4);
      }
      for (auto& col : c.attributes) {
        auto w = SizeOf(col.field.type);
        std::memcpy(col.bytes.data() + w * i, p + col.field.offset, w);
      }
    }
    return;
  }
  valid(e.codec == Codec::Cloudini);
  ConstBufferView data(payload.data(), payload.size());
  Bytes scratch;
  std::vector<uint8_t*> attributes(c.attributes.size());
  for (size_t first = 0; first < c.size(); first += detail::kPointsPerChunk) {
    auto n = std::min(c.size() - first, detail::kPointsPerChunk);
    valid(data.size() >= 4);
    uint32_t bytes;
    Cloudini::decode(data, bytes);
    valid(bytes <= data.size());
    auto stream = detail::DecompressChunk(
        e.info.compression_opt, {data.data(), bytes}, scratch, detail::V6StageBufferSize(e.info, n));
    int32_t* axes[3];
    for (int a = 0; a < 3; ++a) {
      axes[a] = c.xyz[a].data() + first;
    }
    for (size_t a = 0; a < attributes.size(); ++a) {
      auto& col = c.attributes[a];
      attributes[a] = col.bytes.data() + first * SizeOf(col.field.type);
    }
    detail::DecodeGridColumns(e.info, stream, axes, attributes, n);
    data.trim_front(bytes);
  }
  valid(data.empty());
}

View derive(const Entry& e, Span payload, const View& parent, size_t count) {
  auto& base = parent.columns();
  auto flags = take<uint8_t>(payload);
  valid(flags <= 7);
  bool mask = flags & 1, residual = flags & 2, affine = flags & 4;
  std::array<double, 12> m{};
  if (affine) {
    m = take<decltype(m)>(payload);
  }
  size_t prefix = mask ? (base.size() + 7) / 8 : 4 * count;
  const size_t axisBytes = e.plane_bytes == 3 ? 3 : 4;
  const size_t omitted = 3 * (4 - axisBytes);
  auto data = inflate(payload, prefix + (residual ? count * (e.info.point_step - omitted) : 0));
  bool exact =
      !affine && !residual && base.stride == e.info.point_step && e.info.fields.size() == 3 + base.attributes.size();
  for (size_t a = 0; exact && a < base.attributes.size(); ++a) {
    exact = e.info.fields[3 + a] == base.attributes[a].field;
  }
  std::vector<uint32_t> ids;
  constexpr uint32_t literal = UINT32_MAX;
  if (mask) {
    Mask selected(base.size());
    for (size_t b = 0; b < prefix; ++b) {
      unsigned bits = data[b];
      while (bits) {
        size_t id = 8 * b + std::countr_zero(bits);
        valid(id < base.size());
        selected.set(id);
        bits &= bits - 1;
      }
    }
    valid(selected.count() == count);
    if (exact) {
      return parent.select(selected);
    }
    ids.reserve(count);
    selected.each([&](size_t id) { ids.push_back(id); });
  } else {
    ids.resize(count);
    uint32_t ref = 0;
    for (size_t i = 0; i < count; ++i) {
      for (size_t b = 0; b < 4; ++b) {
        ref += uint32_t(data[b * count + i]) << (8 * b);
      }
      valid(ref <= base.size());
      ids[i] = ref ? ref - 1 : literal;
      if (!ref) {
        exact = false;
      }
    }
    if (exact) {
      return parent.gather(std::move(ids));
    }
  }

  // Corrections are byte planes. Scatter directly into the requested columns.
  auto dst = allocate(e.info, count);
  auto byte = [&](size_t pos, size_t i) -> uint8_t { return residual ? data[prefix + pos * count + i] : 0; };
  for (size_t i = 0; i < count; ++i) {
    size_t id = ids[i];
    for (int a = 0; a < 3; ++a) {
      int32_t pred = id == literal ? 0 : base.xyz[a][id];
      if (affine && id != literal) {
        double v = m[4 * a + 3];
        for (int j = 0; j < 3; ++j) {
          v = std::fma(double(base.xyz[j][id]), m[4 * a + j], v);
        }
        if (std::isfinite(v)) {
          pred = int32_t(std::round(std::clamp(v, -8388608., 8388607.)));
        }
      }
      uint32_t u = 0;
      for (size_t b = 0; b < axisBytes; ++b) {
        u |= uint32_t(byte(axisBytes * a + b, i)) << (8 * b);
      }
      int64_t x = pred + ((u & 1) ? -int64_t(u >> 1) - 1 : int64_t(u >> 1));
      if (axisBytes == 3) {
        x = signed24(uint32_t(x));
      }
      valid(x >= -8388608 && x <= 8388607);
      dst->xyz[a][i] = int32_t(x);
    }
  }
  std::array<const uint8_t*, 256> source{};
  std::array<size_t, 256> pitch{};
  for (auto& col : base.attributes) {
    size_t width = SizeOf(col.field.type);
    for (size_t j = 0; j < width; ++j) {
      source[col.field.offset + j] = col.bytes.data() + j;
      pitch[col.field.offset + j] = width;
    }
  }
  for (auto& col : dst->attributes) {
    size_t width = SizeOf(col.field.type);
    for (size_t b = 0; b < width; ++b) {
      auto pos = col.field.offset + b;
      for (size_t i = 0; i < count; ++i) {
        auto original = ids[i] != literal && source[pos] ? source[pos][pitch[pos] * ids[i]] : 0;
        col.bytes[width * i + b] = original ^ byte(pos - omitted, i);
      }
    }
  }
  return View(dst, parent.grid());
}
}  // namespace
struct Frame::State {
  std::vector<Entry> entries;
  std::vector<std::optional<View>> cache;
  std::mutex mutex;
  View get(size_t i) {
    if (cache[i]) {
      return *cache[i];
    }
    auto& e = entries[i];
    auto n = validate(e.info);
    valid(e.payload.size() >= 32);
    Span payload = e.payload.first(e.payload.size() - 32), tail = e.payload.last(32);
    Grid grid;
    for (double& v : grid.origin) {
      v = take<double>(tail);
    }
    grid.resolution = take<double>(tail);
    if (!e.plane_bytes && !n && !grid.resolution) {
      // Empty entries use the lossless fallback. Inherit the scan spacing.
      grid.resolution = .001;
      for (auto& other : entries) {
        if (other.payload.size() >= 32) {
          auto end = other.payload.last(8);
          double step = take<double>(end);
          if (step > 0 && std::isfinite(step)) {
            grid.resolution = step;
            break;
          }
        }
      }
    }
    valid(grid.resolution > 0 && std::isfinite(grid.resolution));
    if (e.codec == Codec::Delta) {
      auto b = take<uint32_t>(payload);
      valid(
          b < i && e.plane_bytes == entries[b].plane_bytes && entries[b].codec != Codec::Delta &&
          e.stamp == entries[b].stamp);
      auto parent = get(b);
      valid(grid == parent.grid());
      cache[i] = derive(e, payload, parent, n);
    } else {
      auto c = allocate(e.info, n);
      readBase(e, payload, *c);
      cache[i].emplace(c, grid);
    }
    return *cache[i];
  }
};
Frame::Frame(std::vector<Entry> entries) : state_(std::make_shared<State>()) {
  valid(std::endian::native == std::endian::little && !entries.empty());
  std::set<std::string> names;
  for (auto& e : entries) {
    valid(!e.plane_bytes || e.plane_bytes == 3 || e.plane_bytes == 4);
    valid(e.owner && !e.topic.empty() && names.insert(e.topic).second);
  }
  state_->entries = std::move(entries);
  state_->cache.resize(state_->entries.size());
}
View Frame::view(std::string_view topic) const {
  std::lock_guard lock(state_->mutex);
  for (size_t i = 0; i < state_->entries.size(); ++i) {
    if (state_->entries[i].topic == topic) {
      return state_->get(i);
    }
  }
  throw std::out_of_range("Missing cloud topic");
}
size_t Frame::decodedCount() const {
  std::lock_guard lock(state_->mutex);
  return std::count_if(state_->cache.begin(), state_->cache.end(), [](auto& v) { return bool(v); });
}
size_t Frame::storageBytes() const {
  std::lock_guard lock(state_->mutex);
  std::set<const Columns*> seen;
  size_t n = 0;
  for (auto& v : state_->cache) {
    if (v) {
      if (seen.insert(&v->columns()).second) {
        n += v->columns().bytes();
      }
      n += v->selectionBytes();
    }
  }
  return n;
}
}  // namespace Cloudini::Shared
