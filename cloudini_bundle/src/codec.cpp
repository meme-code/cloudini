#include "codec.hpp"

#include <zstd.h>

#include <algorithm>
#include <array>
#include <cloudini_lib/cloudini.hpp>
#include <cstring>
#include <optional>
#include <unordered_map>

namespace cloudini_bundle {
namespace {
using Bytes = std::vector<uint8_t>;
using msg::Entry;
constexpr size_t limit = 128 * 1024 * 1024;

size_t sizeOf(const Cloud& c) {
  uint64_t size = uint64_t(c.row_step) * c.height;
  if (size > limit || uint64_t(c.width) * c.point_step > c.row_step || (c.width && c.height && !c.point_step)) {
    throw std::runtime_error("Invalid or oversized PointCloud2");
  }
  return size;
}

Bytes compress(const Bytes& src) {
  Bytes dst(ZSTD_compressBound(src.size()));
  auto n = ZSTD_compress(dst.data(), dst.size(), src.data(), src.size(), 1);
  if (ZSTD_isError(n)) {
    throw std::runtime_error(ZSTD_getErrorName(n));
  }
  dst.resize(n);
  return dst;
}
Bytes expand(const Bytes& src, size_t size) {
  Bytes dst(size);
  if (ZSTD_decompress(dst.data(), size, src.data(), src.size()) != size) {
    throw std::runtime_error("Bad Zstd payload");
  }
  return dst;
}

// Derive the same header on both ends. Use opaque Zstd for row padding,
// arrays, overlapping fields and other layouts outside this profile.
std::optional<Cloudini::EncodingInfo> profile(const Cloud& c) {
  if (!sizeOf(c) || c.is_bigendian || c.point_step > 256 || c.row_step != c.width * c.point_step) {
    return {};
  }
  Cloudini::EncodingInfo info;
  info.version = 6;
  info.encoding_opt = Cloudini::EncodingOptions::LOSSLESS;
  info.use_threads = false;
  info.width = c.width;
  info.height = c.height;
  info.point_step = c.point_step;
  uint32_t offset = 0;
  for (auto& f : c.fields) {
    if (f.count != 1 || f.offset != offset || f.datatype < 1 || f.datatype > 8) {
      return {};
    }
    auto type = static_cast<Cloudini::FieldType>(f.datatype);
    info.fields.push_back({f.name, offset, type, {}});
    offset += Cloudini::SizeOf(type);
  }
  if (offset != c.point_step) {
    return {};
  }
  return info;
}

Entry independent(const std::string& topic, const Cloud& c) {
  if (c.data.size() != sizeOf(c)) {
    throw std::runtime_error("Invalid data length");
  }
  Entry e;
  e.topic = topic;
  e.layout = c;
  Bytes{}.swap(e.layout.data);
  if (auto info = profile(c)) {
    e.mode = Entry::CLOUDINI;
    Cloudini::PointcloudEncoder encoder(*info);
    e.payload.resize(Cloudini::MaxCompressedSize(*info, sizeOf(c) / c.point_step, false));
    Cloudini::BufferView out(e.payload.data(), e.payload.size());
    e.payload.resize(encoder.encode({c.data.data(), c.data.size()}, out, false));
  } else {
    e.mode = Entry::ZSTD;
    e.payload = compress(c.data);
  }
  return e;
}

// Match by the bit patterns of XYZ. Duplicate keys are safe because the
// entire predicted record is corrected by XOR, including extra fields.
using Key = std::string;
struct Geometry {
  std::array<uint32_t, 3> offsets{};
  bool valid = false;
  explicit Geometry(const Cloud& c) {
    if (!sizeOf(c) || c.row_step != c.width * c.point_step) {
      return;
    }
    for (size_t i = 0; i < 3; ++i) {
      auto it = std::find_if(c.fields.begin(), c.fields.end(), [i](auto& f) {
        return f.name.size() == 1 && f.name[0] == "xyz"[i] && f.datatype == 7 && f.count == 1;
      });
      if (it == c.fields.end() || uint64_t(it->offset) + 4 > c.point_step) {
        return;
      }
      offsets[i] = it->offset;
    }
    valid = true;
  }
  Key key(const uint8_t* point) const {
    Key result(12, 0);
    for (size_t i = 0; i < 3; ++i) {
      std::memcpy(result.data() + 4 * i, point + offsets[i], 4);
    }
    return result;
  }
};

void predict(uint8_t* record, size_t step, const Cloud& base, uint32_t ref) {
  if (!ref) {
    return;
  }
  size_t start = size_t(ref - 1) * base.point_step;
  if (start >= base.data.size()) {
    throw std::runtime_error("Invalid point reference");
  }
  for (size_t i = 0; i < std::min<size_t>(step, base.point_step); ++i) {
    record[i] ^= base.data[start + i];
  }
}

struct Index {
  const Cloud& base;
  Geometry geometry;
  std::unordered_map<Key, uint32_t> refs;
  explicit Index(const Cloud& c) : base(c), geometry(c) {}
  void tryDelta(Entry& entry, const Cloud& c) {
    Geometry g(c);
    if (!geometry.valid || !g.valid || c.point_step < 4 || base.point_step < 4 ||
        c.header.frame_id != base.header.frame_id || c.is_bigendian != base.is_bigendian) {
      return;
    }
    if (refs.empty()) {
      refs.reserve(base.data.size() / base.point_step);
      for (size_t i = 0; i < base.data.size(); i += base.point_step) {
        refs.emplace(geometry.key(&base.data[i]), i / base.point_step + 1);
      }
    }
    const size_t count = c.data.size() / c.point_step;
    Bytes delta(count * 4 + c.data.size());
    auto* residual = delta.data() + 4 * count;
    std::memcpy(residual, c.data.data(), c.data.size());
    // Store successive reference differences modulo 2^32 in four byte planes.
    uint32_t previous = 0;
    for (size_t i = 0; i < count; ++i) {
      auto* point = residual + i * c.point_step;
      auto found = refs.find(g.key(point));
      uint32_t ref = found == refs.end() ? 0 : found->second;
      uint32_t diff = ref - previous;
      previous = ref;
      for (size_t b = 0; b < 4; ++b) {
        delta[b * count + i] = uint8_t(diff >> (8 * b));
      }
      predict(point, c.point_step, base, ref);
    }
    auto encoded = compress(delta);
    if (encoded.size() < entry.payload.size()) {
      entry.mode = Entry::DELTA;
      entry.payload = std::move(encoded);
    }
  }
};
}  // namespace

msg::Bundle pack(const std::vector<std::string>& topics, const Clouds& clouds) {
  if (topics.size() != clouds.size()) {
    throw std::runtime_error("Topic count mismatch");
  }
  msg::Bundle bundle;
  bundle.version = 1;
  std::optional<Index> index;
  for (size_t i = 0; i < clouds.size(); ++i) {
    if (!clouds[i]) {
      continue;
    }
    auto entry = independent(topics[i], *clouds[i]);
    if (i == 0) {
      index.emplace(*clouds[i]);
    } else if (index) {
      index->tryDelta(entry, *clouds[i]);
    }
    bundle.entries.push_back(std::move(entry));
  }
  return bundle;
}

std::vector<Cloud> unpack(const msg::Bundle& bundle) {
  if (bundle.version != 1 || bundle.entries.empty()) {
    throw std::runtime_error("Invalid bundle");
  }
  std::vector<Cloud> result;
  for (auto& e : bundle.entries) {
    if (!e.layout.data.empty()) {
      throw std::runtime_error("Unexpected layout data");
    }
    Cloud c = e.layout;
    size_t n = sizeOf(c);
    if (e.mode == Entry::CLOUDINI) {
      auto info = profile(c);
      if (!info) {
        throw std::runtime_error("Bad Cloudini layout");
      }
      Cloudini::PointcloudDecoder decoder;
      c.data.resize(n);
      decoder.decode(*info, {e.payload.data(), e.payload.size()}, Cloudini::BufferView(c.data.data(), n));
    } else if (e.mode == Entry::ZSTD) {
      c.data = expand(e.payload, n);
    } else if (e.mode == Entry::DELTA && !result.empty()) {
      auto& base = result.front();
      if (!Geometry(c).valid || !Geometry(base).valid || c.point_step < 4 || base.point_step < 4) {
        throw std::runtime_error("Invalid delta layout");
      }
      size_t count = n / c.point_step;
      auto delta = expand(e.payload, n + 4 * count);
      c.data.assign(delta.begin() + 4 * count, delta.end());
      uint32_t ref = 0;
      for (size_t i = 0; i < count; ++i) {
        for (size_t b = 0; b < 4; ++b) {
          ref += uint32_t(delta[b * count + i]) << (8 * b);
        }
        predict(&c.data[i * c.point_step], c.point_step, base, ref);
      }
    } else {
      throw std::runtime_error("Invalid entry mode");
    }
    result.push_back(std::move(c));
  }
  return result;
}
}  // namespace cloudini_bundle
