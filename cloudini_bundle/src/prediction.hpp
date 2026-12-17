#pragma once
#include <array>
#include <optional>

#include "codec.hpp"
namespace cloudini_bundle {
using Axes = std::array<std::vector<int32_t>, 3>;
using Transform = std::array<double, 12>;
using Offsets = std::array<uint32_t, 3>;
std::optional<Transform> fit(
    const Cloud& base, const Cloud& target, const std::vector<uint32_t>& refs, const Offsets& xyz, const Offsets& dest,
    const Axes* from = nullptr, const Axes* to = nullptr, size_t stride = 1);
void correct(
    uint8_t* point, const uint8_t* base, size_t overlap, const Transform& matrix, const Offsets& xyz,
    const Offsets& dest, bool grid);
}  // namespace cloudini_bundle
