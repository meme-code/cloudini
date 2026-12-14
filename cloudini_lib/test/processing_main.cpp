#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

#include "cloudini_lib/shared.hpp"

using namespace Cloudini::Shared;
static void check(bool ok) {
  if (!ok) {
    throw std::runtime_error("Processing mismatch");
  }
}
int main() {
  std::mt19937 rng(72);
  for (size_t n : {0, 1, 3, 4, 7, 8, 13, 63, 64, 65, 193, 32771}) {
    auto c = std::make_shared<Columns>();
    for (auto& axis : c->xyz) {
      for (size_t i = 0; i < n; ++i) {
        axis.push_back(int32_t(rng() % 16777216) - 8388608);
      }
    }
    if (n > 4) {
      for (auto& axis : c->xyz) {
        axis[0] = -8388608;
        axis[1] = 8388607;
        axis[2] = -50;
        axis[3] = 0;
      }
    }
    Grid g{.001, {0, 0, 0}};
    View v(c, g);
    auto box = v.cropBox({{-4200000, -5300000, -7200000}, {4200000, 6500000, 8100000}});
    auto height = v.height(-2000000, 2500000);
    auto range = v.range(6100000);
    for (size_t i = 0; i < n; ++i) {
      int64_t x = c->xyz[0][i], y = c->xyz[1][i], z = c->xyz[2][i];
      check(
          box.test(i) ==
          (x >= -4200000 && x < 4200000 && y >= -5300000 && y < 6500000 && z >= -7200000 && z < 8100000));
      check(height.test(i) == (z >= -2000000 && z < 2500000));
      check(range.test(i) == (x * x + y * y + z * z <= 6100000LL * 6100000));
    }
    check((range | box).count() == range.count() + (box - range).count());
    check((range & height).count() == range.count() - (range - height).count());
    auto cut = v.select(range & box);
    check(cut.records() == cut.compact().records());
    if (cut.size()) {
      check(cut.cropBox(cut.bounds()).count() == cut.size());
    }
    for (int w : {1, 3, 50, 64, 128, 1025}) {
      auto cells = v.voxels(w);
      check(cells == v.voxels(w, Backend::Portable));
      auto hashes = v.voxelHashes(w);
      for (size_t i = 0; i < n; ++i) {
        for (size_t a = 0; a < 3; ++a) {
          check(cells[i][a] == std::floor(double(c->xyz[a][i]) / w));
        }
        check(hashes[i] == VoxelHash{}(cells[i]));
      }
    }
    if (n > 4) {
      auto gather = v.gather({3, 2, 3});
      check(gather.size() == 3 && gather.mask().count() == 2);
      check(gather.occupancy(-50, -50, 50, 2, 2).count() == 2);
      check(gather.voxels(50) == std::vector<Cell>{{0, 0, 0}, {-1, -1, -1}, {0, 0, 0}});
      check(gather.select(v.range(0)).size() == 2);
    }
  }
  std::cout << "Processing checks passed. backend " << int(availableBackend()) << "\n";
}
