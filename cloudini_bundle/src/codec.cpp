#include "codec.hpp"

#include <zstd.h>
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

#include <algorithm>
#include <array>
#include <bit>
#include <cloudini_lib/cloudini.hpp>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <span>
#include <unordered_map>

#include "prediction.hpp"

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

// Negative Zstd levels increase the match search stride without changing the wire format.
constexpr int fastLevel = -512;
Bytes compress(const Bytes& src, int level = 1) {
  Bytes dst(ZSTD_compressBound(src.size()));
  // Reuse the workspace across entries on this encoder thread.
  thread_local std::unique_ptr<ZSTD_CCtx, decltype(&ZSTD_freeCCtx)> context(ZSTD_createCCtx(), ZSTD_freeCCtx);
  if (!context) {
    throw std::bad_alloc();
  }
  auto n = ZSTD_compressCCtx(context.get(), dst.data(), dst.size(), src.data(), src.size(), level);
  if (ZSTD_isError(n)) {
    throw std::runtime_error(ZSTD_getErrorName(n));
  }
  dst.resize(n);
  return dst;
}
Bytes expand(std::span<const uint8_t> src, size_t size) {
  Bytes dst(size);
  if (ZSTD_decompress(dst.data(), size, src.data(), src.size()) != size) {
    throw std::runtime_error("Bad Zstd payload");
  }
  return dst;
}

// V3 predicts and shares integer grid coordinates. Delay conversion to metres
// until all references have been resolved, including affine corrections.
bool gridLayout(const Cloud& c) {
  if (c.is_bigendian || std::endian::native != std::endian::little || !sizeOf(c) || c.point_step < 12 ||
      c.row_step != uint64_t(c.width) * c.point_step || c.fields.size() < 3) {
    return false;
  }
  for (size_t i = 0; i < 3; ++i) {
    auto& f = c.fields[i];
    if (f.name.size() != 1 || f.name[0] != "xyz"[i] || f.offset != 4 * i || f.datatype != 7 || f.count != 1) {
      return false;
    }
  }
  return std::all_of(c.fields.begin() + 3, c.fields.end(), [](auto& f) { return f.offset >= 12; });
}
bool quantize(Cloud& c, double step, const Origin& origin, bool native) {
  for (size_t p = 0; p < c.data.size(); p += c.point_step) {
    for (size_t j = p; j < p + 12; j += 4) {
      float x;
      std::memcpy(&x, c.data.data() + j, 4);
      double offset = origin[(j - p) / 4];
      double q = std::round((double(x) - offset) / step);
      // Grid indices must survive FLOAT32 storage and native Cloudini v6 coding exactly.
      if (!std::isfinite(q) || q < (native ? -8388608 : -8388607) || q > 8388607 ||
          std::abs(offset + q * step) > std::numeric_limits<float>::max()) {
        return false;
      }
      float cell = q == 0 ? 0.f : float(q);
      std::memcpy(c.data.data() + j, &cell, 4);
    }
  }
  return true;
}
// Derive the same header on both ends. Use opaque Zstd for row padding,
// arrays, overlapping fields and other layouts outside this profile.
std::optional<Cloudini::EncodingInfo> profile(const Cloud& c, bool grid) {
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
  // PCL PointXYZ commonly includes a fourth, unnamed word. Encode each
  // trailing byte explicitly so native v6 preserves padding as well.
  while (grid && offset < c.point_step && c.point_step - offset <= 16) {
    info.fields.push_back({"_pad" + std::to_string(offset), offset, Cloudini::FieldType::UINT8, {}});
    ++offset;
  }
  if (offset != c.point_step) {
    return {};
  }
  if (grid) {
    if (!gridLayout(c)) {
      throw std::runtime_error("Invalid lossy profile");
    }
    info.encoding_opt = Cloudini::EncodingOptions::LOSSY;
    for (size_t axis = 0; axis < 3; ++axis) {
      info.fields[axis].resolution = 1.f;
    }
  }
  return info;
}

Entry metadata(const std::string& topic, const Cloud& c) {
  Entry e;
  e.topic = topic;
  auto& m = e.layout;
  m.header = c.header;
  m.width = c.width;
  m.height = c.height;
  m.fields = c.fields;
  m.point_step = c.point_step;
  m.row_step = c.row_step;
  m.is_bigendian = c.is_bigendian;
  m.is_dense = c.is_dense;
  return e;
}

void encodeProfile(Entry& e, const Cloud& c, const Cloudini::EncodingInfo& info, const Axes* axes) {
  e.mode = Entry::CLOUDINI;
  Cloudini::PointcloudEncoder encoder(info);
  e.payload.resize(Cloudini::MaxCompressedSize(info, sizeOf(c) / c.point_step, false));
  Cloudini::BufferView out(e.payload.data(), e.payload.size());
  Cloudini::ConstBufferView records(c.data.data(), c.data.size());
  if (axes) {
    e.payload.resize(encoder.encodeGrid(records, {(*axes)[0], (*axes)[1], (*axes)[2]}, out));
  } else {
    e.payload.resize(encoder.encode(records, out, false));
  }
}

void encodeIndependent(Entry& e, const Cloud& c, bool grid, bool native, const Axes* axes = nullptr) {
  if (auto info = profile(c, grid)) {
    encodeProfile(e, c, *info, axes);
  } else {
    e.mode = Entry::ZSTD;
    if (native && grid) {
      Bytes bytes = c.data;
      for (size_t p = 0; p < bytes.size(); p += c.point_step) {
        for (size_t a = p; a < p + 12; a += 4) {
          int32_t q;
          if (axes) {
            q = (*axes)[(a - p) / 4][p / c.point_step];
          } else {
            float f;
            std::memcpy(&f, &bytes[a], 4);
            q = int32_t(f);
          }
          std::memcpy(&bytes[a], &q, 4);
        }
      }
      e.payload = compress(bytes);
    } else {
      e.payload = compress(c.data);
    }
  }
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

// Version 2 keeps the ROS message definition unchanged. The first five
// bytes select a prior independent entry and a reference/residual layout.
constexpr uint8_t bitmap = 1, residuals = 2, affine = 4;
constexpr size_t prefix = 5;
using Refs = std::vector<uint32_t>;

struct Firing {
  std::optional<size_t> timestamp, line, tag, intensity;
  explicit Firing(const Cloud& c) {
    for (auto& f : c.fields) {
      if (f.count != 1) {
        continue;
      }
      if (f.name == "timestamp" && f.datatype == 8 && uint64_t(f.offset) + 8 <= c.point_step) {
        timestamp = f.offset;
      }
      if (f.name == "intensity" && f.datatype == 7 && uint64_t(f.offset) + 4 <= c.point_step) {
        intensity = f.offset;
      }
      if (f.datatype == 2 && f.offset < c.point_step) {
        if (f.name == "line") {
          line = f.offset;
        }
        if (f.name == "tag") {
          tag = f.offset;
        }
      }
    }
  }
  Key key(const uint8_t* p) const {
    Key k(reinterpret_cast<const char*>(p + *timestamp), 8);
    if (line) {
      k += char(p[*line]);
    }
    if (tag) {
      k += char(p[*tag]);
    }
    return k;
  }
};

// A prediction is an XOR operation and is its own inverse.
void apply(
    Bytes& data, const Cloud& c, const Cloud& base, const Refs& refs, const std::optional<Transform>& matrix,
    bool grid) {
  Geometry src(base), dst(c);
  for (size_t i = 0; i < refs.size(); ++i) {
    uint32_t ref = refs[i];
    if (!ref) {
      continue;
    }
    auto* point = data.data() + i * c.point_step;
    predict(point, c.point_step, base, ref);
    if (matrix) {
      correct(
          point, base.data.data() + size_t(ref - 1) * base.point_step, std::min(c.point_step, base.point_step), *matrix,
          src.offsets, dst.offsets, grid);
    }
  }
}

Bytes references(const Refs& refs, size_t total, bool ordered) {
  if (ordered) {
    Bytes bits((total + 7) / 8);
    for (auto ref : refs) {
      bits[(ref - 1) / 8] |= 1u << ((ref - 1) % 8);
    }
    return bits;
  }
  Bytes planes(4 * refs.size());
  uint32_t previous = 0;
  for (size_t i = 0; i < refs.size(); ++i) {
    uint32_t diff = refs[i] - previous;
    previous = refs[i];
    for (size_t b = 0; b < 4; ++b) {
      planes[b * refs.size() + i] = uint8_t(diff >> (8 * b));
    }
  }
  return planes;
}

// v4 encoder holds exactly representable cell indices in the V6 encoder's
// FLOAT32 input slots. The decoder works directly on the signed int32 slots.
template <bool Decode>
void arithmeticResidual(
    Bytes& data, const Cloud& c, const Cloud& base, const Refs& refs, const std::optional<Transform>& matrix) {
  auto read = [](const uint8_t* p) -> int32_t {
    if constexpr (Decode) {
      int32_t q;
      std::memcpy(&q, p, 4);
      return q;
    } else {
      float q;
      std::memcpy(&q, p, 4);
      return int32_t(q);
    }
  };
  const size_t overlap = std::min(c.point_step, base.point_step);
  for (size_t i = 0; i < refs.size(); ++i) {
    auto* point = data.data() + i * c.point_step;
    int32_t prediction[3]{};
    if (refs[i]) {
      if (refs[i] > base.data.size() / base.point_step) {
        throw std::runtime_error("Invalid reference");
      }
      auto* src = base.data.data() + size_t(refs[i] - 1) * base.point_step;
      for (int j = 0; j < 3; ++j) {
        prediction[j] = read(src + 4 * j);
      }
      if (matrix) {
        auto& m = *matrix;
        auto xyz = std::to_array(prediction);
        for (int j = 0; j < 3; ++j) {
          double v = m[4 * j + 3];
          for (int k = 0; k < 3; ++k) {
            v = std::fma(double(xyz[k]), m[4 * j + k], v);
          }
          if (std::isfinite(v)) {
            prediction[j] = int32_t(std::round(std::clamp(v, -8388608., 8388607.)));
          }
        }
      }
      for (size_t j = 12; j < overlap; ++j) {
        point[j] ^= src[j];
      }
    }
    for (int j = 0; j < 3; ++j) {
      auto* p = point + 4 * j;
      if constexpr (Decode) {
        uint32_t u;
        std::memcpy(&u, p, 4);
        int64_t delta = (u & 1) ? -int64_t(u >> 1) - 1 : int64_t(u >> 1);
        auto value = delta + prediction[j];
        if (value < -8388608 || value > 8388607) {
          throw std::runtime_error("Invalid cell residual");
        }
        int32_t q = value;
        std::memcpy(p, &q, 4);
      } else {
        int32_t d = read(p) - prediction[j];
        uint32_t u = d < 0 ? uint32_t(-2 * d - 1) : uint32_t(2 * d);
        std::memcpy(p, &u, 4);
      }
    }
  }
}

#if defined(__aarch64__) && defined(__ARM_NEON)
// A float32 times 1000 is exactly representable in double. The relative
// error of the binary64 literal .001 is below half an ulp of the quotient
// at exact half-cells. Other float32 inputs are much farther from a tie.
void millimetres(const Cloud& c, Axes& cells) {
  const auto* p = c.data.data();
  uint64x2_t valid = vdupq_n_u64(UINT64_MAX);
  for (size_t i = 0; i < cells[0].size(); ++i, p += c.point_step) {
    float32x2_t xy;
    float z;
    std::memcpy(&xy, p, 8);
    std::memcpy(&z, p + 8, 4);
    auto q = vrndaq_f64(vmulq_n_f64(vcvt_f64_f32(xy), 1000.));
    auto r = std::round(double(z) * 1000.);
    valid = vandq_u64(valid, vandq_u64(vcgeq_f64(q, vdupq_n_f64(-8388608.)), vcleq_f64(q, vdupq_n_f64(8388607.))));
    if (!(r >= -8388608. && r <= 8388607.)) {
      throw std::range_error("Coordinate outside signed 24-bit grid");
    }
    auto v = vcvtq_s64_f64(q);
    cells[0][i] = vgetq_lane_s64(v, 0);
    cells[1][i] = vgetq_lane_s64(v, 1);
    cells[2][i] = int32_t(r);
  }
  if (vminvq_u32(vreinterpretq_u32_u64(valid)) != UINT32_MAX) {
    throw std::range_error("Coordinate outside signed 24-bit grid");
  }
}

// Transpose eight packed records into eight byte planes.
void transpose8(const uint8_t* src, size_t step, uint8_t* out, size_t n) {
  uint8x8x2_t pairs[4];
  for (size_t i = 0; i < 4; ++i) {
    pairs[i] = vzip_u8(vld1_u8(src + 2 * i * step), vld1_u8(src + (2 * i + 1) * step));
  }
  for (size_t i = 0; i < 2; ++i) {
    auto a = vzip_u16(vreinterpret_u16_u8(pairs[0].val[i]), vreinterpret_u16_u8(pairs[1].val[i]));
    auto b = vzip_u16(vreinterpret_u16_u8(pairs[2].val[i]), vreinterpret_u16_u8(pairs[3].val[i]));
    for (size_t j = 0; j < 2; ++j) {
      auto cols = vzip_u32(vreinterpret_u32_u16(a.val[j]), vreinterpret_u32_u16(b.val[j]));
      vst1_u8(out + (4 * i + 2 * j) * n, vreinterpret_u8_u32(cols.val[0]));
      vst1_u8(out + (4 * i + 2 * j + 1) * n, vreinterpret_u8_u32(cols.val[1]));
    }
  }
}
#endif

// Native encoder. Keep attributes in the caller's immutable record buffer.
// Geometry is quantized once and stays in integer columns through matching.
Axes quantizeColumns(const Cloud& c, double resolution, const Origin& origin) {
  Axes cells;
  if (c.data.empty()) {
    if (!c.point_step && c.fields.empty() && (!c.width || !c.height)) {
      return cells;
    }
    Cloud test = c;
    test.width = test.height = 1;
    test.row_step = test.point_step;
    if (!gridLayout(test) || test.point_step > 256) {
      throw std::invalid_argument("Invalid empty grid layout");
    }
    return cells;
  }
  if (!gridLayout(c) || c.point_step > 256) {
    throw std::invalid_argument("Fixed storage requires packed little-endian FLOAT32 XYZ first, stride <= 256");
  }
  size_t count = c.data.size() / c.point_step;
  for (auto& col : cells) {
    col.resize(count);
  }
#if defined(__aarch64__) && defined(__ARM_NEON)
  if (resolution == .001 && origin == Origin{}) {
    millimetres(c, cells);
    return cells;
  }
#endif
  for (size_t i = 0; i < count; ++i) {
    for (size_t a = 0; a < 3; ++a) {
      float x;
      std::memcpy(&x, c.data.data() + i * c.point_step + a * 4, 4);
      double q = std::round((double(x) - origin[a]) / resolution);
      if (!std::isfinite(q) || q < -8388608 || q > 8388607 ||
          std::abs(std::fma(q, resolution, origin[a])) > std::numeric_limits<float>::max()) {
        throw std::range_error("Coordinate outside signed 24-bit grid");
      }
      cells[a][i] = int32_t(q);
    }
  }
  return cells;
}

struct Native {
  const Axes& cells;
  size_t width;
  Key key(size_t i) const {
    int32_t xyz[] = {cells[0][i], cells[1][i], cells[2][i]};
    return Key(reinterpret_cast<const char*>(xyz), sizeof(xyz));
  }
  // Each byte position is a contiguous plane, least significant first.
  Bytes planes(
      const Cloud& c, const Native* parent = nullptr, const Cloud* base = nullptr, const Refs* refs = nullptr,
      const std::optional<Transform>& matrix = {}, std::span<const uint8_t> matchedMask = {}) const {
    size_t n = cells[0].size();
    if (!n) {
      return {};
    }
    Bytes data(matchedMask.size() + n * (c.point_step - 12 + 3 * width));
    std::copy(matchedMask.begin(), matchedMask.end(), data.begin());
    for (size_t a = 0; a < 3; ++a) {
      auto* out = data.data() + matchedMask.size() + a * width * n;
      size_t i = 0;
#if defined(__aarch64__) && defined(__ARM_NEON)
      if (!parent) {
        for (; i + 16 <= n; i += 16) {
          auto bytes = vld4q_u8(reinterpret_cast<const uint8_t*>(cells[a].data() + i));
          for (size_t b = 0; b < width; ++b) {
            vst1q_u8(out + b * n + i, bytes.val[b]);
          }
        }
      }
#endif
      for (; i < n; ++i) {
        int32_t x = cells[a][i];
        uint32_t u = uint32_t(x);
        if (parent) {
          uint32_t ref = (*refs)[i];
          int32_t pred = ref ? parent->cells[a][ref - 1] : 0;
          if (ref && matrix) {
            auto& m = *matrix;
            double v = m[a * 4 + 3];
            for (size_t j = 0; j < 3; ++j) {
              v = std::fma(double(parent->cells[j][ref - 1]), m[a * 4 + j], v);
            }
            if (std::isfinite(v)) {
              pred = int32_t(std::round(std::clamp(v, -8388608., 8388607.)));
            }
          }
          int32_t d = x - pred;
          // Two signed 24-bit cells can differ by 25 bits. Wrap before ZigZag.
          if (width == 3) {
            d = Cloudini::Shared::signed24(uint32_t(d));
          }
          u = d < 0 ? uint32_t(-2 * d - 1) : uint32_t(2 * d);
        }
        out[i] = uint8_t(u);
        out[n + i] = uint8_t(u >> 8);
        out[2 * n + i] = uint8_t(u >> 16);
        if (width == 4) {
          out[3 * n + i] = uint8_t(u >> 24);
        }
      }
    }
    // The buffer is zero initialized, including unchanged attribute residuals.
    if (!matchedMask.empty()) {
      return data;
    }
    size_t start = 0;
#if defined(__aarch64__) && defined(__ARM_NEON)
    if (!base && c.point_step == 26) {
      for (; start + 8 <= n; start += 8) {
        // Two overlapping tiles cover the 14 attribute bytes without overread.
        for (size_t b : {0, 6}) {
          transpose8(c.data.data() + start * 26 + 12 + b, 26, data.data() + (3 * width + b) * n + start, n);
        }
      }
    }
#endif
    for (size_t b = 12; b < c.point_step; ++b) {
      auto* out = data.data() + (3 * width + b - 12) * n;
      for (size_t i = start; i < n; ++i) {
        uint8_t v = c.data[i * c.point_step + b];
        if (base && b < base->point_step && (*refs)[i]) {
          v ^= base->data[size_t((*refs)[i] - 1) * base->point_step + b];
        }
        out[i] = v;
      }
    }
    return data;
  }
};

// The entry tag describes the independent codec. The envelope still
// determines the coordinate width of raw planes and cross-topic corrections.
void encodeGeometry(Entry& e, const Cloud& c, const Native* columns, GeometryCodec codec) {
  if (codec != GeometryCodec::Raw) {
    if (auto info = profile(c, columns != nullptr)) {
      encodeProfile(e, c, *info, columns ? &columns->cells : nullptr);
      if (codec == GeometryCodec::Predictive) {
        return;
      }
    }
  }
  // Unsupported layouts and empty entries use the version's raw encoding.
  auto raw = columns ? compress(columns->planes(c)) : compress(c.data);
  if (e.payload.empty() || raw.size() <= e.payload.size()) {
    e.mode = Entry::ZSTD;
    e.payload = std::move(raw);
  }
}

void storeDelta(
    Entry& entry, uint32_t index, uint8_t flags, const std::optional<Transform>& matrix, const Bytes& compressed) {
  size_t header = prefix + (matrix ? sizeof(Transform) : 0);
  if (!entry.payload.empty() && header + compressed.size() >= entry.payload.size()) {
    return;
  }
  entry.mode = Entry::DELTA;
  entry.payload.resize(header + compressed.size());
  for (size_t i = 0; i < 4; ++i) {
    entry.payload[i] = uint8_t(index >> (8 * i));
  }
  entry.payload[4] = flags;
  if (matrix) {
    std::memcpy(entry.payload.data() + prefix, matrix->data(), sizeof(Transform));
  }
  std::copy(compressed.begin(), compressed.end(), entry.payload.begin() + header);
}

void candidate(
    Entry& entry, const Cloud& c, const Cloud& base, uint32_t index, const Refs& refs,
    const std::optional<Transform>& matrix, bool grid, bool arithmetic, const Native* parent, const Native* native) {
  bool ordered = refs.front() && std::adjacent_find(refs.begin(), refs.end(), std::greater_equal<>()) == refs.end();
  auto block = references(refs, base.data.size() / base.point_step, ordered);
  uint8_t flags = ordered ? bitmap : 0;
  Bytes diff;
  if (native) {
    diff = native->planes(c, parent, &base, &refs, matrix);
  } else {
    diff = c.data;
    if (arithmetic) {
      arithmeticResidual<false>(diff, c, base, refs, matrix);
    } else {
      apply(diff, c, base, refs, matrix, grid);
    }
  }
  if (std::any_of(diff.begin(), diff.end(), [](uint8_t b) { return b != 0; })) {
    flags |= residuals;
    // Group bytes by field position. Unchanged fields become long runs of zeros.
    if (native) {
      block.insert(block.end(), diff.begin(), diff.end());
    } else {
      size_t offset = block.size();
      block.resize(offset + diff.size());
      for (size_t b = 0; b < c.point_step; ++b) {
        for (size_t i = 0; i < refs.size(); ++i) {
          block[offset + b * refs.size() + i] = diff[i * c.point_step + b];
        }
      }
    }
  }
  if (matrix) {
    flags |= affine;
  }
  auto compressed = compress(block);
  storeDelta(entry, index, flags, matrix, compressed);
}

struct Index {
  const Cloud& base;
  uint32_t index;
  const Native* parent;
  Geometry geometry;
  Firing firing;
  std::unordered_map<Key, uint32_t> xyz, times;
  std::unordered_map<Key, Refs> duplicates;

  uint32_t byTime(const Firing& other, const uint8_t* p, size_t next, size_t total) {
    if (times.empty()) {
      times.reserve(total);
      for (size_t i = 0; i < total; ++i) {
        auto key = firing.key(&base.data[i * base.point_step]);
        auto [it, fresh] = times.emplace(key, i + 1);
        if (!fresh) {
          auto& ids = duplicates[key];
          if (ids.empty()) {
            ids.push_back(it->second);
          }
          ids.push_back(i + 1);
        }
      }
    }
    auto key = other.key(p);
    auto first = times.find(key);
    if (first == times.end()) {
      return 0;
    }
    auto it = duplicates.find(key);
    if (it == duplicates.end()) {
      return first->second;
    }
    // Firing times stored as epoch doubles can collide. Prefer unchanged
    // intensity and forward order, bounding work for degenerate timestamps.
    auto& ids = it->second;
    auto start = std::upper_bound(ids.begin(), ids.end(), next);
    if (start == ids.end()) {
      start = ids.begin();
    }
    if (firing.intensity && other.intensity) {
      for (auto pos = start; pos != ids.end() && pos - start < 16; ++pos) {
        auto* original = base.data.data() + size_t(*pos - 1) * base.point_step;
        if (std::memcmp(original + *firing.intensity, p + *other.intensity, 4) == 0) {
          return *pos;
        }
      }
    }
    return *start;
  }

  Index(const Cloud& c, uint32_t i, const Native* source) : base(c), index(i), parent(source), geometry(c), firing(c) {}
  // Match complete records before quantizing same-frame subsets. For a
  // transformed child, prove every attribute byte matches (including padding
  // and intensity). An ambiguous firing is safe because XYZ is corrected.
  bool orderedChild(Entry& entry, const Cloud& c, double resolution, const Origin& origin, size_t width) const {
    if (!gridLayout(c) || c.point_step != base.point_step || c.header.stamp != base.header.stamp ||
        c.data.size() > base.data.size()) {
      return false;
    }
    const bool same = c.header.frame_id == base.header.frame_id;
    if (!same && (!firing.timestamp || Firing(c).timestamp != firing.timestamp)) {
      return false;
    }
    const size_t step = c.point_step, n = c.data.size() / step, total = base.data.size() / step;
    const size_t offset = same ? 0 : 12;
    // Tiny children cost less to encode independently than to scan the parent.
    if (n < 32) {
      return false;
    }
    Bytes mask((total + 7) / 8);
    Refs refs(same ? 0 : n);
    size_t j = 0;
    for (size_t i = 0; i < n; ++i) {
      const auto* point = c.data.data() + i * step + offset;
      for (;; ++j) {
        if (total - j < n - i) {
          return false;
        }
        const auto* source = base.data.data() + j * step + offset;
        // Constant lengths let the compiler inline both Livox comparisons.
        if (step == 26 ? (same ? !std::memcmp(source, point, 26) : !std::memcmp(source, point, 14))
                       : !std::memcmp(source, point, step - offset)) {
          break;
        }
      }
      mask[j / 8] |= uint8_t(1u << (j % 8));
      ++j;
      if (!same) {
        refs[i] = j;
      }
    }
    if (same) {
      storeDelta(entry, index, bitmap, {}, compress(mask, fastLevel));
    } else {
      auto cells = quantizeColumns(c, resolution, origin);
      Native native{cells, width};
      // A sampled fit only changes prediction quality. Residuals are exact.
      auto matrix = fit(
          base, c, refs, geometry.offsets, Geometry(c).offsets, &parent->cells, &cells, std::max<size_t>(1, n / 256));
      auto block = native.planes(c, parent, &base, &refs, matrix, mask);
      storeDelta(entry, index, bitmap | residuals | (matrix ? affine : 0), matrix, compress(block, fastLevel));
    }
    return true;
  }

  // Ordered subsets can be proven directly without building either hash
  // table, allocating residual planes or compressing the full child.
  bool trySubset(Entry& entry, const Cloud& child, const Native& native) const {
    size_t n = native.cells[0].size(), total = parent->cells[0].size();
    if (!n || n > total || child.point_step != base.point_step || child.header.stamp != base.header.stamp ||
        child.header.frame_id != base.header.frame_id) {
      return false;
    }
    Bytes mask((total + 7) / 8);
    size_t j = 0;
    for (size_t i = 0; i < n; ++i) {
      for (;; ++j) {
        if (total - j < n - i) {
          return false;
        }
        if (native.cells[0][i] == parent->cells[0][j] && native.cells[1][i] == parent->cells[1][j] &&
            native.cells[2][i] == parent->cells[2][j] &&
            !std::memcmp(
                child.data.data() + i * child.point_step + 12, base.data.data() + j * base.point_step + 12,
                child.point_step - 12)) {
          break;
        }
      }
      mask[j / 8] |= uint8_t(1u << (j % 8));
      ++j;
    }
    auto compressed = compress(mask);
    // Fall through to the normal size competition for sparse, costly masks.
    if (compressed.size() + prefix > n) {
      return false;
    }
    entry.mode = Entry::DELTA;
    entry.payload.resize(prefix + compressed.size());
    std::memcpy(entry.payload.data(), &index, 4);
    entry.payload[4] = bitmap;
    std::copy(compressed.begin(), compressed.end(), entry.payload.begin() + prefix);
    return true;
  }
  void tryDelta(Entry& entry, const Cloud& c, bool grid, bool arithmetic, const Native* native) {
    Geometry g(c);
    if (!geometry.valid || !g.valid || c.is_bigendian != base.is_bigendian || c.header.stamp != base.header.stamp ||
        c.point_step > 256 || base.point_step > 256) {
      return;
    }
    Firing other(c);
    const bool same = c.header.frame_id == base.header.frame_id;
    const bool timed = firing.timestamp && other.timestamp && firing.line.has_value() == other.line.has_value() &&
                       firing.tag.has_value() == other.tag.has_value();
    if (!same && !timed) {
      return;
    }
    size_t total = base.data.size() / base.point_step;
    auto fill = [&](auto& table, const auto& fields) {
      if (!table.empty()) {
        return;
      }
      table.reserve(total);
      for (size_t j = 0; j < total; ++j) {
        table.emplace(parent ? parent->key(j) : fields.key(&base.data[j * base.point_step]), j + 1);
      }
    };
    Refs refs(c.data.size() / c.point_step);
    size_t next = 0;
    bool used_time = false, matched = false;
    for (size_t i = 0; i < refs.size(); ++i) {
      auto* p = &c.data[i * c.point_step];
      // Prefer the next matching record when duplicate returns are consecutive.
      if (same) {
        auto key = native ? native->key(i) : g.key(p);
        if (next < total && (parent ? parent->key(next) : geometry.key(&base.data[next * base.point_step])) == key) {
          refs[i] = next + 1;
        } else {
          fill(xyz, geometry);
          if (auto it = xyz.find(key); it != xyz.end()) {
            refs[i] = it->second;
          }
        }
      }
      // Quantization can collapse several returns onto one XYZ key.
      if (grid && timed && refs[i] && firing.key(&base.data[size_t(refs[i] - 1) * base.point_step]) != other.key(p)) {
        auto id = byTime(other, p, next, total);
        if (id) {
          refs[i] = id;
        }
      }
      if (!refs[i] && timed) {
        refs[i] = byTime(other, p, next, total);
        if (refs[i]) {
          used_time = true;
        }
      }
      if (refs[i]) {
        matched = true;
        next = refs[i];
      }
    }
    if (!matched) {
      return;
    }
    candidate(entry, c, base, index, refs, {}, grid, arithmetic, parent, native);
    if (used_time && !base.is_bigendian && std::endian::native == std::endian::little) {
      auto matrix =
          fit(base, c, refs, geometry.offsets, g.offsets, parent ? &parent->cells : nullptr,
              native ? &native->cells : nullptr);
      if (matrix) {
        candidate(entry, c, base, index, refs, matrix, grid, arithmetic, parent, native);
      }
    }
  }
};

void restoreDelta(
    Cloud& c, std::span<const uint8_t> payload, const msg::Bundle& bundle, const std::vector<Cloud>& result, bool grid,
    const std::vector<Grid>& grids) {
  if (payload.size() < prefix) {
    throw std::runtime_error("Short delta");
  }
  uint32_t index = 0;
  for (size_t i = 0; i < 4; ++i) {
    index |= uint32_t(payload[i]) << (8 * i);
  }
  auto flags = payload[4];
  if (index >= result.size() || bundle.entries[index].mode == Entry::DELTA || flags > 7) {
    throw std::runtime_error("Invalid base or flags");
  }
  auto& base = result[index];
  if (!Geometry(base).valid || !Geometry(c).valid || base.header.stamp != c.header.stamp || c.point_step > 256 ||
      base.point_step > 256 || c.is_bigendian != base.is_bigendian) {
    throw std::runtime_error("Invalid shared layout");
  }
  size_t header = prefix;
  std::optional<Transform> matrix;
  if (flags & affine) {
    header += sizeof(Transform);
    if (payload.size() < header || c.is_bigendian || std::endian::native != std::endian::little) {
      throw std::runtime_error("Invalid transform");
    }
    matrix.emplace();
    std::memcpy(matrix->data(), payload.data() + prefix, sizeof(Transform));
  }
  size_t n = sizeOf(c), count = n / c.point_step, total = base.data.size() / base.point_step;
  size_t offset = (flags & bitmap) ? (total + 7) / 8 : 4 * count;
  auto block = expand(payload.subspan(header), offset + ((flags & residuals) ? n : 0));
  Refs refs(count);
  if (flags & bitmap) {
    size_t pos = 0;
    for (size_t i = 0; i < offset * 8; ++i) {
      if (block[i / 8] & (1u << (i % 8))) {
        if (pos >= count || i >= total) {
          throw std::runtime_error("Invalid membership bitmap");
        }
        refs[pos++] = i + 1;
      }
    }
    if (pos != count) {
      throw std::runtime_error("Incomplete membership bitmap");
    }
  } else {
    uint32_t ref = 0;
    for (size_t i = 0; i < count; ++i) {
      for (size_t b = 0; b < 4; ++b) {
        ref += uint32_t(block[b * count + i]) << (8 * b);
      }
      refs[i] = ref;
    }
  }
  c.data.resize(n);
  if (flags & residuals) {
    for (size_t b = 0; b < c.point_step; ++b) {
      for (size_t i = 0; i < count; ++i) {
        c.data[i * c.point_step + b] = block[offset + b * count + i];
      }
    }
  }
  if (bundle.version == 4) {
    if (grids.back().resolution != grids[index].resolution || grids.back().origin != grids[index].origin) {
      throw std::runtime_error("Mixed grid reference");
    }
    if (grid) {
      if (!gridLayout(base) || !gridLayout(c)) {
        throw std::runtime_error("Invalid arithmetic layout");
      }
      arithmeticResidual<true>(c.data, c, base, refs, matrix);
      return;
    }
  }
  apply(c.data, c, base, refs, matrix, grid);
}
}  // namespace

msg::Bundle pack(
    const std::vector<std::string>& topics, const Clouds& clouds, const std::vector<size_t>& bases, double resolution,
    Origin origin, bool arithmetic, Storage storage) {
  return pack(topics, clouds, bases, resolution, origin, arithmetic, storage, GeometryCodec::Default);
}

msg::Bundle pack(
    const std::vector<std::string>& topics, const Clouds& clouds, const std::vector<size_t>& bases, double resolution,
    Origin origin, bool arithmetic, Storage storage, GeometryCodec geometry) {
  if (geometry != GeometryCodec::Default && (storage == Storage::Auto || storage == Storage::Predictive)) {
    throw std::invalid_argument("Explicit geometry codec requires float, fixed32 or packed24");
  }
  if (geometry == GeometryCodec::Default) {
    geometry = storage == Storage::Float ? GeometryCodec::Predictive : GeometryCodec::Raw;
  }
  const bool fast = geometry == GeometryCodec::FastRaw;
  if (fast && storage != Storage::Fixed32 && storage != Storage::Packed24) {
    throw std::invalid_argument("fast_raw requires fixed32 or packed24");
  }
  const bool predictive = storage == Storage::Predictive;
  const bool fixed = predictive || storage == Storage::Fixed32 || storage == Storage::Packed24;
  if (storage == Storage::Float && (resolution != 0 || origin != Origin{})) {
    throw std::invalid_argument("float storage requires lossless settings");
  }
  if (fixed && !(resolution > 0)) {
    throw std::invalid_argument("Fixed storage needs a positive resolution");
  }
  if (fixed) {
    arithmetic = true;
  }
  Axes baseCells;
  std::optional<Native> baseColumns;
  for (double v : origin) {
    if (!std::isfinite(v)) {
      throw std::invalid_argument("Nonfinite origin");
    }
  }
  if (origin != Origin{}) {
    arithmetic = true;
  }
  if (!std::isfinite(resolution) || resolution < 0) {
    throw std::invalid_argument("Invalid resolution");
  }
  if (topics.size() != clouds.size()) {
    throw std::runtime_error("Topic count mismatch");
  }
  msg::Bundle bundle;
  bundle.version = resolution > 0 ? (arithmetic ? 4 : 3) : 2;
  if (fixed && !predictive) {
    bundle.version = storage == Storage::Packed24 ? 6 : 5;
  }
  Cloud::ConstSharedPtr parent;
  bool parent_grid = false;
  if (bases.empty() || bases.front() != 0 || bases.back() >= clouds.size() ||
      std::adjacent_find(bases.begin(), bases.end(), std::greater_equal<>()) != bases.end()) {
    throw std::runtime_error("Invalid base order");
  }
  std::optional<Index> index;
  for (size_t i = 0; i < clouds.size(); ++i) {
    bool is_base = std::binary_search(bases.begin(), bases.end(), i);
    if (is_base) {
      index.reset();
    }
    if (!clouds[i]) {
      continue;
    }
    auto cloud = clouds[i];
    if (sizeOf(*cloud) != cloud->data.size()) {
      throw std::runtime_error("Invalid data length");
    }
    auto entry = metadata(topics[i], *cloud);
    const size_t width = storage == Storage::Packed24 ? 3 : 4;
    bool exact = fast && index && index->orderedChild(entry, *cloud, resolution, origin, width);
    bool grid = exact;
    Axes local;
    std::optional<Native> columns;
    if (fixed && !exact) {
      auto& axes = is_base ? baseCells : local;
      axes = quantizeColumns(*cloud, resolution, origin);
      columns.emplace(Native{axes, width});
      grid = !predictive || !cloud->data.empty();
    } else if (!fixed && resolution > 0 && gridLayout(*cloud)) {
      auto copy = std::make_shared<Cloud>(*cloud);
      if (quantize(*copy, resolution, origin, arithmetic)) {
        grid = true;
        cloud = std::move(copy);
      }
    }
    if (!fast && fixed && index) {
      exact = index->trySubset(entry, *cloud, *columns);
    }
    if (!exact) {
      if (fast) {
        entry.mode = Entry::ZSTD;
        entry.payload = compress(columns->planes(*cloud), fastLevel);
      } else if (storage == Storage::Auto || predictive) {
        encodeIndependent(entry, *cloud, grid, arithmetic, predictive ? &columns->cells : nullptr);
      } else {
        encodeGeometry(entry, *cloud, fixed ? &*columns : nullptr, geometry);
      }
    }
    if (is_base) {
      parent = cloud;
      parent_grid = grid;
      if (fixed) {
        baseColumns.emplace(*columns);
      }
      index.emplace(*parent, bundle.entries.size(), fixed ? &*baseColumns : nullptr);
    } else if (!fast && !exact && index && parent_grid == grid) {
      index->tryDelta(entry, *cloud, grid, grid && arithmetic, fixed ? &*columns : nullptr);
    }
    if (bundle.version >= 3) {
      auto append = [&](double value) {
        auto bits = std::bit_cast<uint64_t>(value);
        for (int b = 0; b < 8; ++b) {
          entry.payload.push_back(uint8_t(bits >> (8 * b)));
        }
      };
      if (bundle.version >= 4) {
        for (double v : origin) {
          append(v);
        }
      }
      append(grid ? resolution : 0.);
    }
    bundle.entries.push_back(std::move(entry));
  }
  return bundle;
}

static void validateOptions(const Options& options) {
  if (!std::isfinite(options.resolution) || options.resolution < 0) {
    throw std::invalid_argument("Invalid output resolution");
  }
  if (options.origin) {
    for (double v : *options.origin) {
      if (!std::isfinite(v)) {
        throw std::invalid_argument("Invalid output origin");
      }
    }
  }
}
Decoded decodeSelected(const msg::Bundle& bundle, const std::vector<std::string>& topics, const Options& options) {
  validateOptions(options);
  if (bundle.version < 1 || bundle.version > 6 || bundle.entries.empty()) {
    throw std::runtime_error("Invalid bundle");
  }
  Decoded decoded;
  if (bundle.version >= 5) {
    // All views are consumed here. The borrowed message never escapes this call.
    SharedBundle frame(msg::Bundle::ConstSharedPtr(&bundle, [](const msg::Bundle*) {}));
    for (auto& e : bundle.entries) {
      if (!topics.empty() && std::find(topics.begin(), topics.end(), e.topic) == topics.end()) {
        continue;
      }
      Grid grid;
      decoded.clouds.push_back(frame.materialize(e.topic, frame.view(e.topic), options, &grid));
      decoded.grids.push_back(grid);
    }
    return decoded;
  }
  auto& result = decoded.clouds;
  auto& grids = decoded.grids;
  result.reserve(bundle.entries.size());
  // Keep original entry indices, including when a configured base is absent.
  std::vector<bool> wanted(bundle.entries.size(), topics.empty()), needed = wanted;
  if (!topics.empty()) {
    for (size_t i = 0; i < bundle.entries.size(); ++i) {
      auto& e = bundle.entries[i];
      if (std::find(topics.begin(), topics.end(), e.topic) == topics.end()) {
        continue;
      }
      wanted[i] = needed[i] = true;
      if (e.mode != Entry::DELTA) {
        continue;
      }
      uint32_t base = 0;
      if (bundle.version > 1) {
        if (e.payload.size() < 5) {
          throw std::runtime_error("Short delta");
        }
        for (int j = 0; j < 4; ++j) {
          base |= uint32_t(e.payload[j]) << (8 * j);
        }
      }
      if (base >= i || bundle.entries[base].mode == Entry::DELTA) {
        throw std::runtime_error("Invalid delta base");
      }
      needed[base] = true;
    }
  }
  for (auto& source : bundle.entries) {
    if (!needed[result.size()]) {
      result.emplace_back();
      grids.emplace_back();
      // Preserve the default spacing for empty or lossless selected entries.
      if (bundle.version >= 3 && source.payload.size() >= (bundle.version == 4 ? 32u : 8u)) {
        uint64_t bits = 0;
        for (size_t j = 0; j < 8; ++j) {
          bits |= uint64_t(source.payload[source.payload.size() - 8 + j]) << (8 * j);
        }
        double step = std::bit_cast<double>(bits);
        if (step > 0 && std::isfinite(step)) {
          grids.back().resolution = step;
        }
      }
      continue;
    }

    std::span<const uint8_t> payload(source.payload);
    Grid grid;
    if (bundle.version >= 3) {
      size_t trailer = bundle.version == 4 ? 32 : 8;
      if (source.payload.size() < trailer) {
        throw std::runtime_error("Missing grid metadata");
      }
      size_t pos = source.payload.size() - trailer;
      auto read = [&]() {
        uint64_t bits = 0;
        for (int b = 0; b < 8; ++b) {
          bits |= uint64_t(source.payload[pos++]) << (8 * b);
        }
        double x = std::bit_cast<double>(bits);
        if (!std::isfinite(x)) {
          throw std::runtime_error("Nonfinite grid metadata");
        }
        return x;
      };
      if (bundle.version == 4) {
        for (auto& v : grid.origin) {
          v = read();
        }
      }
      grid.resolution = read();
      if (grid.resolution < 0) {
        throw std::runtime_error("Invalid grid resolution");
      }
      payload = payload.first(payload.size() - trailer);
    }
    grids.push_back(grid);
    double step = grid.resolution;
    auto& e = source;
    if (!e.layout.data.empty()) {
      throw std::runtime_error("Unexpected layout data");
    }
    Cloud c = e.layout;
    size_t n = sizeOf(c);
    if (e.mode == Entry::CLOUDINI) {
      auto info = profile(c, step > 0);
      if (!info) {
        throw std::runtime_error("Bad Cloudini layout");
      }
      Cloudini::PointcloudDecoder decoder;
      c.data.resize(n);
      Cloudini::ConstBufferView input(payload.data(), payload.size());
      Cloudini::BufferView output(c.data.data(), n);
      if (bundle.version == 4 && step) {
        decoder.decodeGrid(*info, input, output);
      } else {
        decoder.decode(*info, input, output);
      }
    } else if (e.mode == Entry::ZSTD) {
      c.data = expand(payload, n);
      if (bundle.version == 4 && step) {
        if (!gridLayout(c)) {
          throw std::runtime_error("Invalid stored grid");
        }
        for (size_t p = 0; p < n; p += c.point_step) {
          for (size_t j = p; j < p + 12; j += 4) {
            int32_t v;
            std::memcpy(&v, c.data.data() + j, 4);
            if (v < -8388608 || v > 8388607) {
              throw std::runtime_error("Invalid stored cell");
            }
          }
        }
      }
    } else if (e.mode == Entry::DELTA && bundle.version >= 2) {
      restoreDelta(c, payload, bundle, result, step > 0, grids);
    } else if (e.mode == Entry::DELTA && !result.empty()) {
      auto& base = result.front();
      if (!Geometry(c).valid || !Geometry(base).valid || c.point_step < 4 || base.point_step < 4) {
        throw std::runtime_error("Invalid delta layout");
      }
      size_t count = n / c.point_step;
      auto delta = expand(payload, n + 4 * count);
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
  Options fallback = options;
  if (!fallback.resolution) {
    for (auto& g : grids) {
      if (g.resolution) {
        fallback.resolution = g.resolution;
        break;
      }
    }
  }
  size_t keep = 0;
  for (size_t i = 0; i < result.size(); ++i) {
    if (!wanted[i]) {
      continue;
    }
    formatOutput(
        result[i], grids[i], bundle.version == 4 && grids[i].resolution > 0, grids[i].resolution ? options : fallback);
    if (keep != i) {
      result[keep] = std::move(result[i]);
      grids[keep] = grids[i];
    }
    ++keep;
  }
  grids.resize(keep);
  result.resize(keep);
  return decoded;
}
Decoded decode(const msg::Bundle& b, const Options& options) {
  return decodeSelected(b, {}, options);
}

namespace {
std::vector<Cloudini::Shared::Entry> describe(const msg::Bundle::ConstSharedPtr& message) {
  if (!message || message->version < 4 || message->version > 6) {
    throw std::invalid_argument("Shared views require signed v4-v6 bundles");
  }
  std::vector<Cloudini::Shared::Entry> entries;
  for (auto& e : message->entries) {
    auto& c = e.layout;
    Cloudini::EncodingInfo info;
    if (!c.data.empty()) {
      throw std::runtime_error("Unexpected layout data");
    }
    auto layout = c;
    if (!sizeOf(c) && c.point_step >= 12 && c.point_step <= 256) {
      layout.width = layout.height = 1;
      layout.row_step = c.point_step;
    }
    if (message->version >= 5 && !sizeOf(c) && !c.point_step && c.fields.empty()) {
      layout.width = layout.height = 1;
      layout.point_step = layout.row_step = 12;
      for (uint32_t a = 0; a < 3; ++a) {
        auto& f = layout.fields.emplace_back();
        f.name = std::string(1, "xyz"[a]);
        f.offset = a * 4;
        f.datatype = 7;
        f.count = 1;
      }
    }
    if (gridLayout(layout) && layout.point_step <= 256) {
      auto p = profile(layout, true);
      if (!p && e.mode != Entry::CLOUDINI) {
        // Opaque layouts may contain arrays, gaps and aliases. Use one column
        // per attribute byte and restore the original schema on materialization.
        layout.fields.resize(3);
        for (uint32_t offset = 12; offset < layout.point_step; ++offset) {
          auto& f = layout.fields.emplace_back();
          f.name = "_byte" + std::to_string(offset);
          f.offset = offset;
          f.count = 1;
          f.datatype = f.UINT8;
        }
        p = profile(layout, true);
      }
      if (p) {
        info = std::move(*p);
        info.width = c.width;
        info.height = c.height;
      }
    }
    auto& t = c.header.stamp;
    entries.push_back(
        {e.topic, int64_t(t.sec) * 1000000000 + t.nanosec, std::move(info),
         static_cast<Cloudini::Shared::Codec>(e.mode), e.payload, message,
         uint8_t(
             message->version == 6   ? 3
             : message->version == 5 ? 4
                                     : 0)});
  }
  return entries;
}
}  // namespace
SharedBundle::SharedBundle(msg::Bundle::ConstSharedPtr message)
    : message_(std::move(message)), frame_(describe(message_)) {}
Cloudini::Shared::View SharedBundle::view(std::string_view topic) const {
  return frame_.view(topic);
}
Cloud SharedBundle::materialize(
    std::string_view topic, const Cloudini::Shared::View& selection, const Options& options, Grid* output_grid) const {
  validateOptions(options);
  auto original = view(topic);
  if (&original.columns() != &selection.columns() || original.grid() != selection.grid() ||
      (selection.mask() - original.mask()).count()) {
    throw std::invalid_argument("Selection does not belong to topic");
  }
  auto it = std::find_if(message_->entries.begin(), message_->entries.end(), [&](auto& e) { return e.topic == topic; });
  auto cloud = it->layout;
  if (selection.size() != size_t(cloud.width) * cloud.height) {
    if (selection.size() > UINT32_MAX / cloud.point_step) {
      throw std::length_error("Too many selected points");
    }
    cloud.width = selection.size();
    cloud.height = 1;
    cloud.row_step = cloud.width * cloud.point_step;
  }
  cloud.data = selection.records();
  Grid grid{selection.grid().resolution, selection.grid().origin};
  formatOutput(cloud, grid, true, options);
  if (output_grid) {
    *output_grid = grid;
  }
  return cloud;
}
std::vector<Cloud> unpack(const msg::Bundle& bundle) {
  return decode(bundle).clouds;
}
}  // namespace cloudini_bundle
