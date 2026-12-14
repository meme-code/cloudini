#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "cloudini_lib/shared.hpp"
#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define CI_NEON
#elif defined(__x86_64__) && (defined(__GNUC__) || defined(__clang__))
#include <immintrin.h>
#define CI_AVX
#endif
namespace Cloudini::Shared {
namespace {
void require(bool ok) {
  if (!ok) {
    throw std::invalid_argument("Invalid shared cloud operation");
  }
}
int32_t floorDiv(int64_t v, int32_t d) {
  return static_cast<int32_t>((v - (v < 0 ? d - 1 : 0)) / d);
}
enum class Op { Box, Height, Range };
struct Predicate {
  Op op;
  Box box;
  int64_t squared;
};
bool scalar(const Columns& s, size_t i, const Predicate& p) {
  if (p.op == Op::Range) {
    int64_t d = 0;
    for (auto& axis : s.xyz) {
      int64_t x = axis[i];
      d += x * x;
    }
    return d <= p.squared;
  }
  for (int a = p.op == Op::Height ? 2 : 0; a < 3; ++a) {
    int32_t x = s.xyz[a][i];
    if (x < p.box.min[a] || x >= p.box.max[a]) {
      return false;
    }
  }
  return true;
}
#ifdef CI_NEON
uint64_t neonMask(const Columns& s, size_t start, size_t end, const Predicate& p) {
  uint64_t bits = 0;
  size_t i = start;
  const uint32x4_t weights = {1, 2, 4, 8};
  for (; i + 4 <= end; i += 4) {
    uint32x4_t ok = vdupq_n_u32(~0u);
    if (p.op == Op::Range) {
      auto lo = vdupq_n_s64(0), hi = lo;
      for (auto& axis : s.xyz) {
        auto x = vld1q_s32(axis.data() + i);
        lo = vmlal_s32(lo, vget_low_s32(x), vget_low_s32(x));
        hi = vmlal_high_s32(hi, x, x);
      }
      auto r = vdupq_n_s64(p.squared);
      ok = vcombine_u32(vmovn_u64(vcleq_s64(lo, r)), vmovn_u64(vcleq_s64(hi, r)));
    } else {
      for (int j = p.op == Op::Height ? 2 : 0; j < 3; ++j) {
        auto v = vld1q_s32(s.xyz[j].data() + i);
        ok = vandq_u32(ok, vandq_u32(vcgeq_s32(v, vdupq_n_s32(p.box.min[j])), vcltq_s32(v, vdupq_n_s32(p.box.max[j]))));
      }
    }
    bits |= uint64_t(vaddvq_u32(vandq_u32(ok, weights))) << (i - start);
  }
  for (; i < end; ++i) {
    bits |= uint64_t(scalar(s, i, p)) << (i - start);
  }
  return bits;
}
#endif
#ifdef CI_AVX
__attribute__((target("avx2"))) uint64_t avxMask(const Columns& s, size_t start, size_t end, const Predicate& p) {
  uint64_t bits = 0;
  size_t i = start;
  for (; i + 8 <= end; i += 8) {
    auto ok = _mm256_set1_epi32(-1);
    if (p.op == Op::Range) {
      auto lo = _mm256_setzero_si256(), hi = lo;
      for (auto& axis : s.xyz) {
        auto v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(axis.data() + i));
        auto w = _mm256_srli_epi64(v, 32);
        lo = _mm256_add_epi64(lo, _mm256_mul_epi32(v, v));
        hi = _mm256_add_epi64(hi, _mm256_mul_epi32(w, w));
      }
      auto r = _mm256_set1_epi64x(p.squared + 1);
      ok = _mm256_blend_epi32(_mm256_cmpgt_epi64(r, lo), _mm256_cmpgt_epi64(r, hi), 0xaa);
    } else {
      for (int j = p.op == Op::Height ? 2 : 0; j < 3; ++j) {
        auto v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(s.xyz[j].data() + i));
        ok = _mm256_andnot_si256(_mm256_cmpgt_epi32(_mm256_set1_epi32(p.box.min[j]), v), ok);
        ok = _mm256_and_si256(ok, _mm256_cmpgt_epi32(_mm256_set1_epi32(p.box.max[j]), v));
      }
    }
    bits |= uint64_t(_mm256_movemask_ps(_mm256_castsi256_ps(ok))) << (i - start);
  }
  for (; i < end; ++i) {
    bits |= uint64_t(scalar(s, i, p)) << (i - start);
  }
  return bits;
}
#endif
Backend resolve(Backend b) {
  require(supported(b));
  return b == Backend::Auto ? availableBackend() : b;
}
uint64_t evaluate(const Columns& s, size_t start, size_t end, const Predicate& p, Backend b) {
#ifdef CI_NEON
  if (b == Backend::Neon) {
    return neonMask(s, start, end, p);
  }
#elif defined(CI_AVX)
  if (b == Backend::Avx2) {
    return avxMask(s, start, end, p);
  }
#else
  (void)b;
#endif
  uint64_t bits = 0;
  for (size_t i = start; i < end; ++i) {
    bits |= uint64_t(scalar(s, i, p)) << (i - start);
  }
  return bits;
}
}  // namespace
Backend availableBackend() {
#ifdef CI_NEON
  return Backend::Neon;
#elif defined(CI_AVX)
  if (__builtin_cpu_supports("avx2")) {
    return Backend::Avx2;
  }
#endif
  return Backend::Portable;
}
bool supported(Backend b) {
  return b == Backend::Auto || b == Backend::Portable || b == availableBackend();
}
size_t Columns::bytes() const {
  size_t total = 0;
  for (auto& a : xyz) {
    total += a.size() * 4;
  }
  for (auto& a : attributes) {
    total += a.bytes.size();
  }
  return total;
}
Mask::Mask(size_t n, bool full) : n_(n), bits_(n / 64 + bool(n % 64), full ? ~uint64_t(0) : 0) {
  if (full && n % 64) {
    bits_.back() = (uint64_t(1) << (n % 64)) - 1;
  }
}
void Mask::check(const Mask& b) const {
  require(n_ == b.n_);
}
size_t Mask::count() const {
  size_t n = 0;
  for (auto x : bits_) {
    n += std::popcount(x);
  }
  return n;
}
bool Mask::test(size_t i) const {
  require(i < n_);
  return (bits_[i / 64] >> (i % 64)) & 1;
}
void Mask::set(size_t i) {
  require(i < n_);
  bits_[i / 64] |= uint64_t(1) << (i % 64);
}
Mask Mask::operator&(const Mask& b) const {
  check(b);
  Mask out = *this;
  for (size_t i = 0; i < bits_.size(); ++i) {
    out.bits_[i] &= b.bits_[i];
  }
  return out;
}
Mask Mask::operator|(const Mask& b) const {
  check(b);
  Mask out = *this;
  for (size_t i = 0; i < bits_.size(); ++i) {
    out.bits_[i] |= b.bits_[i];
  }
  return out;
}
Mask Mask::operator-(const Mask& b) const {
  check(b);
  Mask out = *this;
  for (size_t i = 0; i < bits_.size(); ++i) {
    out.bits_[i] &= ~b.bits_[i];
  }
  return out;
}
View::View(std::shared_ptr<const Columns> c, Grid grid) : columns_(std::move(c)), grid_(grid) {
  require(
      columns_ && columns_->stride >= 12 && columns_->stride <= 256 && grid.resolution > 0 &&
      std::isfinite(grid.resolution));
  for (double v : grid.origin) {
    require(std::isfinite(v));
  }
  count_ = columns_->size();
  require(count_ <= UINT32_MAX);
  for (auto& a : columns_->xyz) {
    require(a.size() == count_);
    for (auto x : a) {
      require(x >= -8388608 && x <= 8388607);
    }
  }
  for (auto& a : columns_->attributes) {
    size_t w = SizeOf(a.field.type);
    require(w && a.field.offset >= 12 && a.field.offset + w <= columns_->stride && a.bytes.size() == count_ * w);
  }
  mask_ = std::make_shared<Mask>(count_, true);
}
size_t View::selectionBytes() const {
  return mask_->words().size_bytes() + (order_ ? order_->size() * 4 : 0);
}
View View::select(const Mask& m) const {
  View out = *this;
  auto bits = std::make_shared<Mask>(*mask_ & m);
  out.mask_ = bits;
  out.count_ = bits->count();
  if (order_) {
    auto ids = std::make_shared<std::vector<uint32_t>>();
    for (auto id : *order_) {
      if (bits->test(id)) {
        ids->push_back(id);
      }
    }
    out.order_ = ids;
    out.count_ = ids->size();
  }
  return out;
}
View View::gather(std::vector<uint32_t> ids) const {
  View out = *this;
  auto bits = std::make_shared<Mask>(columns_->size());
  for (auto i : ids) {
    require(mask_->test(i));
    bits->set(i);
  }
  out.count_ = ids.size();
  out.mask_ = bits;
  out.order_ = std::make_shared<const std::vector<uint32_t>>(std::move(ids));
  return out;
}
View View::compact() const {
  auto c = std::make_shared<Columns>();
  c->stride = columns_->stride;
  for (int a = 0; a < 3; ++a) {
    auto& col = c->xyz[a];
    col.reserve(count_);
    each([&](size_t i) { col.push_back(columns_->xyz[a][i]); });
  }
  for (auto& a : columns_->attributes) {
    auto& col = c->attributes.emplace_back();
    col.field = a.field;
    auto w = SizeOf(a.field.type);
    col.bytes.resize(count_ * w);
    size_t pos = 0;
    each([&](size_t i) {
      std::memcpy(col.bytes.data() + pos, a.bytes.data() + i * w, w);
      pos += w;
    });
  }
  return View(c, grid_);
}
Bytes View::records() const {
  Bytes out(count_ * columns_->stride);
  size_t pos = 0;
  each([&](size_t i) {
    auto* p = out.data() + pos;
    for (int j = 0; j < 3; ++j) {
      std::memcpy(p + j * 4, &columns_->xyz[j][i], 4);
    }
    for (auto& a : columns_->attributes) {
      size_t w = SizeOf(a.field.type);
      std::memcpy(p + a.field.offset, a.bytes.data() + i * w, w);
    }
    pos += columns_->stride;
  });
  return out;
}
Mask View::filter(int op, Box b, int64_t r, Backend backend) const {
  auto use = resolve(backend);
  Mask result = *mask_;
  for (size_t w = 0; w < result.bits_.size(); ++w) {
    if (result.bits_[w]) {
      result.bits_[w] &=
          evaluate(*columns_, w * 64, std::min(columns_->size(), w * 64 + 64), {static_cast<Op>(op), b, r}, use);
    }
  }
  return result;
}
Mask View::cropBox(Box b, Backend backend) const {
  return filter(int(Op::Box), b, 0, backend);
}
Mask View::height(int32_t lo, int32_t hi, Backend backend) const {
  return filter(int(Op::Height), {{0, 0, lo}, {0, 0, hi}}, 0, backend);
}
Mask View::range(int32_t r, Backend backend) const {
  require(r >= 0);
  return filter(int(Op::Range), {}, int64_t(r) * r, backend);
}
Box View::bounds() const {
  require(size() != 0);
  Box b{{INT32_MAX, INT32_MAX, INT32_MAX}, {INT32_MIN, INT32_MIN, INT32_MIN}};
  each([&](size_t i) {
    for (int a = 0; a < 3; ++a) {
      auto x = columns_->xyz[a][i];
      b.min[a] = std::min(b.min[a], x);
      b.max[a] = std::max(b.max[a], x);
    }
  });
  for (auto& v : b.max) {
    require(v < INT32_MAX);
    ++v;
  }
  return b;
}
size_t VoxelHash::operator()(const Cell& c) const noexcept {
  uint64_t h = 14695981039346656037ull;
  for (auto v : c) {
    h = (h ^ uint32_t(v)) * 1099511628211ull;
  }
  return h;
}
Mask View::occupancy(int32_t x0, int32_t y0, int32_t width, size_t cols, size_t rows) const {
  require(width > 0 && cols && rows && rows <= SIZE_MAX / cols);
  Mask out(cols * rows);
  each([&](size_t i) {
    int64_t x = int64_t(columns_->xyz[0][i]) - x0, y = int64_t(columns_->xyz[1][i]) - y0;
    if (x >= 0 && y >= 0 && size_t(x / width) < cols && size_t(y / width) < rows) {
      out.set(size_t(y / width) * cols + size_t(x / width));
    }
  });
  return out;
}
namespace {
#ifdef CI_AVX
__attribute__((target("avx2"))) size_t avxBins(const Columns& c, int32_t width, Cell* out) {
  size_t i = 0;
  for (; i + 8 <= c.size(); i += 8) {
    alignas(32) int32_t lanes[3][8];
    for (int j = 0; j < 3; ++j) {
      auto x = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(&c.xyz[j][i]));
      if (width == 50) {
        auto sign = _mm256_srai_epi32(x, 31);
        auto a = _mm256_xor_si256(x, sign);
        auto factor = _mm256_set1_epi32(42949673);
        auto lo = _mm256_srli_epi64(_mm256_mul_epu32(a, factor), 31);
        auto hi = _mm256_srli_epi64(_mm256_mul_epu32(_mm256_srli_epi64(a, 32), factor), 31);
        x = _mm256_xor_si256(_mm256_or_si256(lo, _mm256_slli_epi64(hi, 32)), sign);
      } else {
        x = _mm256_srav_epi32(x, _mm256_set1_epi32(std::countr_zero(uint32_t(width))));
      }
      _mm256_store_si256(reinterpret_cast<__m256i*>(lanes[j]), x);
    }
    for (int k = 0; k < 8; ++k) {
      out[i + k] = {lanes[0][k], lanes[1][k], lanes[2][k]};
    }
  }
  return i;
}
#endif
}  // namespace
std::vector<Cell> View::voxels(int32_t width, Backend backend) const {
  require(width > 0);
  auto use = resolve(backend);
  std::vector<Cell> out(count_);
  size_t pos = 0;
  auto emit = [&](size_t i) {
    for (int j = 0; j < 3; ++j) {
      out[pos][j] = floorDiv(columns_->xyz[j][i], width);
    }
    ++pos;
  };
  if (order_ || count_ != columns_->size()) {
    each(emit);
    return out;
  }
  if (width == 50 || std::has_single_bit(uint32_t(width))) {
#ifdef CI_NEON
    if (use == Backend::Neon) {
      for (; pos + 4 <= count_; pos += 4) {
        int32x4x3_t bins;
        for (int a = 0; a < 3; ++a) {
          auto x = vld1q_s32(&columns_->xyz[a][pos]);
          if (width == 50) {
            // ceil(2^31/50) is exact for this signed 24-bit domain after flooring.
            auto sign = vshrq_n_s32(x, 31);
            x = veorq_s32(vqdmulhq_n_s32(veorq_s32(x, sign), 42949673), sign);
          } else {
            x = vshlq_s32(x, vdupq_n_s32(-std::countr_zero(uint32_t(width))));
          }
          bins.val[a] = x;
        }
        int32_t lanes[12];
        vst3q_s32(lanes, bins);
        std::memcpy(out.data() + pos, lanes, sizeof(lanes));
      }
    }
#elif defined(CI_AVX)
    if (use == Backend::Avx2) {
      pos = avxBins(*columns_, width, out.data());
    }
#else
    (void)use;
#endif
  }
  while (pos < count_) {
    emit(pos);
  }
  return out;
}
std::vector<size_t> View::voxelHashes(int32_t width, Backend b) const {
  auto keys = voxels(width, b);
  std::vector<size_t> out;
  out.reserve(keys.size());
  for (auto& key : keys) {
    out.push_back(VoxelHash{}(key));
  }
  return out;
}
}  // namespace Cloudini::Shared
