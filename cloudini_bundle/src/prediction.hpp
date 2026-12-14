#pragma once
#include <array>
#include <optional>

#include "codec.hpp"
namespace cloudini_bundle {
using Transform = std::array<double, 12>;
using Offsets = std::array<uint32_t, 3>;
std::optional<Transform> fit(
    const Cloud& base, const Cloud& target, const std::vector<uint32_t>& refs, const Offsets& xyz, const Offsets& dest);
void correct(
    uint8_t* point, const uint8_t* base, size_t overlap, const Transform& matrix, const Offsets& xyz,
    const Offsets& dest, bool grid);
}  // namespace cloudini_bundle
