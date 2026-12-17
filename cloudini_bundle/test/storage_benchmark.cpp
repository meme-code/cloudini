#include <algorithm>
#include <ctime>

#include "fixtures.hpp"
double cpu() {
  timespec t{};
  check(clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) == 0);
  return t.tv_sec * 1000. + t.tv_nsec * 1e-6;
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
  check((argc - 2) % names.size() == 0);
  std::vector<Clouds> frames;
  size_t points = 0;
  for (size_t first = 2; first < size_t(argc); first += names.size()) {
    auto& f = frames.emplace_back();
    for (size_t i = 0; i < names.size(); ++i) {
      f.push_back(readCloud(argv[first + i]));
    }
    points += size_t(f[0]->width) * f[0]->height;
  }
  const std::array modes = {Storage::Float, Storage::Auto, Storage::Fixed32, Storage::Packed24};
  auto encode = [&](const Clouds& f, size_t k) { return pack(names, f, bases, k ? .001 : 0, {}, k == 1, modes[k]); };
  size_t bytes[4]{}, deltas[4]{};
  for (auto& f : frames) {
    auto reference = encode(f, 1);
    for (size_t k = 0; k < 4; k++) {
      auto packet = encode(f, k);
      bytes[k] += wire(packet);
      for (auto& e : packet.entries) {
        deltas[k] += e.mode == msg::Entry::DELTA;
      }
      if (!k) {
        auto restored = unpack(packet);
        for (size_t i = 0; i < f.size(); i++) {
          check(restored.at(i) == *f[i]);
        }
      } else if (k > 1) {
        for (auto format : {Output::PointCloud2, Output::Fixed32, Output::Packed24}) {
          check(decode(packet, {format}).clouds == decode(reference, {format}).clouds);
        }
      }
    }
  }
  std::vector<double> samples[4];
  size_t checksum = 0;
  for (size_t r = 0; r < 8; r++) {
    for (size_t j = 0; j < 4; j++) {
      size_t k = (r + j) % 4;
      double start = cpu();
      for (auto& f : frames) {
        auto packet = encode(f, k);
        checksum += packet.entries[0].payload.size();
      }
      if (r) {
        samples[k].push_back((cpu() - start) / frames.size());
      }
    }
  }
  std::cout << argv[1] << " groups " << frames.size() << " sensor points " << points << " checksum " << checksum
            << std::endl;
  for (size_t k = 0; k < 4; k++) {
    auto& t = samples[k];
    std::sort(t.begin(), t.end());
    std::cout << std::array{"float", "v4", "fixed32", "packed24"}[k] << " CDR " << bytes[k] << " bytes/point "
              << double(bytes[k]) / points << " ms/group " << t[3] << " deltas " << deltas[k] << std::endl;
  }
}
