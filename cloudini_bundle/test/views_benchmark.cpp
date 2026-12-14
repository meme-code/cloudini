#include <algorithm>
#include <atomic>
#include <ctime>
#include <iomanip>

#include "fixtures.hpp"
double cpu() {
  timespec t{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
  return t.tv_sec * 1e6 + t.tv_nsec * .001;
}
using Packet = msg::Bundle::ConstSharedPtr;
using namespace Cloudini::Shared;
size_t process(const View& v, Backend backend) {
  auto crop = v.cropBox({{-5000, -5000, -2000}, {10000, 5000, 2000}}, backend);
  auto range = v.range(10000, backend);
  auto cells = v.voxels(50, backend);
  size_t answer = v.select(crop & range).size();
  for (auto& c : cells) {
    answer += uint32_t(c[0]) ^ uint32_t(c[1]) ^ uint32_t(c[2]);
  }
  return answer;
}
size_t aos(const Cloud& c) {
  size_t n = 0;
  for (size_t i = 0; i < c.data.size(); i += c.point_step) {
    int32_t x, y, z;
    std::memcpy(&x, &c.data[i], 4);
    std::memcpy(&y, &c.data[i + 4], 4);
    std::memcpy(&z, &c.data[i + 8], 4);
    n += (x >= -5000) & (x < 10000) & (y >= -5000) & (y < 5000) & (z >= -2000) & (z < 2000) &
         (int64_t(x) * x + int64_t(y) * y + int64_t(z) * z <= 100000000LL);
    auto bin = [](int32_t x) { return uint32_t((x - (x < 0 ? 49 : 0)) / 50); };
    n += bin(x) ^ bin(y) ^ bin(z);
  }
  return n;
}
int main(int argc, char** argv) {
  check(argc > 2);
  bool obb = std::string(argv[1]) == "--obb";
  std::vector<std::string> names = {"/livox/lidar",           "/lidar/points_cropped",
                                    "/lidar/points_filtered", "/ground_segmentation/raw_points",
                                    "/lidar/points_ground",   "/lidar/points_obstacle"};
  std::vector<size_t> bases = {0, 3};
  if (obb) {
    names = {names[0], names[4], names[5], "/lidar/points_unknown"};
    bases = {0};
  }
  auto selected = obb ? names[2] : names[5];
  check((argc - 2) % names.size() == 0);
  std::vector<Packet> packets;
  size_t plain = 0, shared = 0, one = 0, reused = 0, points = 0;
  for (size_t first = 2; first < size_t(argc); first += names.size()) {
    Clouds clouds;
    for (size_t i = 0; i < names.size(); ++i) {
      clouds.push_back(readCloud(argv[first + i]));
    }
    auto p = std::make_shared<msg::Bundle>(pack(names, clouds, bases, .001, {}, true));
    packets.push_back(p);
    auto lazy = decodeShared(p);
    auto single = lazy.view(selected);
    one += lazy.storageBytes();
    check(lazy.decodedCount() <= 2);
    for (Output mode : {Output::Fixed32, Output::PointCloud2, Output::Packed24}) {
      auto expected = decode(*p, {mode});
      for (size_t i = 0; i < names.size(); ++i) {
        auto v = lazy.view(names[i]);
        auto rebuilt = lazy.materialize(names[i], v, {mode});
        check(rebuilt == expected.clouds[i]);
        if (mode == Output::Fixed32) {
          points += v.size();
          plain += rebuilt.data.size();
          auto reference = aos(rebuilt);
          check(reference == process(v, Backend::Portable) && reference == process(v, Backend::Auto));
          if (i && &v.columns() == &lazy.view(names[i >= 3 && !obb ? 3 : 0]).columns() && !(i == 3 && !obb)) {
            ++reused;
          }
        }
      }
    }
    shared += lazy.storageBytes();
  }
  std::cout << argv[1] << " frames " << packets.size() << " points " << points << " plain " << plain << " shared "
            << shared << " single " << one << " reused " << reused << " backend " << int(availableBackend())
            << std::endl;
  constexpr size_t N = 7;
  std::array<std::vector<double>, N> samples;
  size_t checksum = 0;
  for (int r = 0; r < 9; ++r) {
    for (size_t j = 0; j < N; ++j) {
      size_t mode = (r + j) % N;
      auto start = cpu();
      for (auto& packet : packets) {
        if (mode == 0 || mode == 1) {
          auto eager = decode(*packet, {Output::Fixed32});
          for (auto& c : eager.clouds) {
            checksum += mode ? aos(c) : c.width;
          }
        } else {
          auto lazy = decodeShared(packet);
          if (mode == 2) {
            checksum += lazy.view(selected).size();
          } else {
            for (auto& t : names) {
              auto v = lazy.view(t);
              if (mode == 3) {
                checksum += v.size();
              }
              if (mode == 4 || mode == 5) {
                checksum += process(v, mode == 4 ? Backend::Portable : Backend::Auto);
              }
              if (mode == 6) {
                checksum += lazy.materialize(t, v, {Output::Fixed32}).width;
              }
            }
          }
        }
      }
      std::atomic_signal_fence(std::memory_order_seq_cst);
      double elapsed = cpu() - start;
      if (r >= 2) {
        samples[mode].push_back(elapsed / packets.size());
      }
    }
  }
  for (size_t i = 0; i < N; ++i) {
    auto& v = samples[i];
    std::sort(v.begin(), v.end());
    std::cout << std::array{"eager",          "eager+ops",  "obstacle_only",    "all_views",
                            "views+portable", "views+auto", "views+all_records"}[i]
              << " " << v[3] << " us" << std::endl;
  }
  std::cout << "checksum " << checksum << std::endl;
}
