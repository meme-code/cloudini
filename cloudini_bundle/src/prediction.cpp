#include "prediction.hpp"

#include <Eigen/Cholesky>
#include <cmath>
#include <cstring>

namespace cloudini_bundle {
namespace {
Eigen::Vector3d read(const uint8_t* p, const Offsets& xyz) {
  Eigen::Vector3d v;
  for (int j = 0; j < 3; ++j) {
    float x;
    std::memcpy(&x, p + xyz[j], 4);
    v[j] = x;
  }
  return v;
}
}  // namespace
// Estimate a predictor, never a calibration. Deskew and fit errors remain in the residual.
std::optional<Transform> fit(
    const Cloud& base, const Cloud& target, const std::vector<uint32_t>& refs, const Offsets& xyz, const Offsets& dest,
    const Axes* from, const Axes* to, size_t stride) {
  Eigen::Matrix4d normal = Eigen::Matrix4d::Zero();
  Eigen::Matrix<double, 4, 3> rhs = Eigen::Matrix<double, 4, 3>::Zero();
  for (size_t i = 0; i < refs.size(); i += stride) {
    if (!refs[i]) {
      continue;
    }
    auto column = [](const Axes& cells, size_t j) { return Eigen::Vector3d(cells[0][j], cells[1][j], cells[2][j]); };
    size_t j = refs[i] - 1;
    auto x = from ? column(*from, j) : read(base.data.data() + j * base.point_step, xyz);
    auto y = to ? column(*to, i) : read(target.data.data() + i * target.point_step, dest);
    if (!x.allFinite() || !y.allFinite()) {
      continue;
    }
    Eigen::Vector4d a;
    a << x, 1.;
    normal.noalias() += a * a.transpose();
    rhs.noalias() += a * y.transpose();
  }
  if (normal(3, 3) < 16) {
    return {};
  }
  normal.diagonal().array() += 1e-9;
  Eigen::Matrix<double, 4, 3> coeff = normal.ldlt().solve(rhs);
  if (!coeff.allFinite()) {
    return {};
  }
  Transform t;
  std::copy_n(coeff.data(), 12, t.begin());
  return t;
}

// Replace the ordinary XOR predictor for XYZ only. Explicit fma order keeps
// encoder and decoder identical on IEEE-754 hosts with round-to-nearest.
void correct(
    uint8_t* point, const uint8_t* base, size_t overlap, const Transform& matrix, const Offsets& xyz,
    const Offsets& dest, bool grid) {
  auto v = read(base, xyz);
  if (!v.allFinite()) {
    return;
  }
  for (int j = 0; j < 3; ++j) {
    double x = matrix[4 * j + 3];
    for (int k = 0; k < 3; ++k) {
      x = std::fma(v[k], matrix[4 * j + k], x);
    }
    if (!std::isfinite(x) || std::abs(x) > std::numeric_limits<float>::max()) {
      continue;
    }
    if (grid) {
      x = std::round(x);
    }
    float predicted = static_cast<float>(x);
    if (grid && predicted == 0) {
      predicted = 0.f;
    }
    uint8_t bytes[4];
    std::memcpy(bytes, &predicted, 4);
    for (int k = 0; k < 4; ++k) {
      size_t pos = dest[j] + k;
      point[pos] ^= bytes[k] ^ (pos < overlap ? base[pos] : 0);
    }
  }
}
}  // namespace cloudini_bundle
