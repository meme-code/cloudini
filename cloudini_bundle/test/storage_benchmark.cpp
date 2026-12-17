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
  if (std::string(argv[1]) == "--livox-six") {
    names = {names[0], names[1], names[2], names[4], names[5], "/lidar/points_unknown"};
    bases = {0};
  } else if (obb) {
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
  struct Mode {
    const char* name;
    Storage storage;
    GeometryCodec codec;
  };
  using G = GeometryCodec;
  constexpr Mode modes[] = {
      {"v4", Storage::Auto, G::Default},
      {"native-v4", Storage::Predictive, G::Default},
      {"float/raw", Storage::Float, G::Raw},
      {"float/predictive", Storage::Float, G::Predictive},
      {"float/adaptive", Storage::Float, G::Adaptive},
      {"fixed32/raw", Storage::Fixed32, G::Raw},
      {"fixed32/predictive", Storage::Fixed32, G::Predictive},
      {"fixed32/adaptive", Storage::Fixed32, G::Adaptive},
      {"packed24/raw", Storage::Packed24, G::Raw},
      {"packed24/predictive", Storage::Packed24, G::Predictive},
      {"packed24/adaptive", Storage::Packed24, G::Adaptive},
      {"fixed32/fast_raw", Storage::Fixed32, G::FastRaw},
      {"packed24/fast_raw", Storage::Packed24, G::FastRaw}};
  constexpr size_t N = std::size(modes);
  auto encode = [&](const Clouds& f, size_t k) {
    auto mode = modes[k];
    return pack(names, f, bases, mode.storage == Storage::Float ? 0 : .001, {}, k == 0, mode.storage, mode.codec);
  };
  size_t bytes[N]{}, deltas[N]{}, predicted[N]{}, identical = 0;
  for (auto& f : frames) {
    auto reference = encode(f, 0);
    std::vector<size_t> minimum;
    for (size_t k = 0; k < N; k++) {
      auto mode = modes[k];
      auto packet = encode(f, k);
      check(
          packet.version == (mode.storage == Storage::Float      ? 2
                             : mode.storage == Storage::Fixed32  ? 5
                             : mode.storage == Storage::Packed24 ? 6
                                                                 : 4));
      if (mode.storage == Storage::Predictive) {
        identical += packet == reference;
      }
      if (mode.storage == Storage::Predictive || (mode.storage != Storage::Float && mode.codec == G::Predictive)) {
        for (auto i : bases) {
          check(packet.entries[i] == reference.entries[i]);
        }
      }
      bytes[k] += wire(packet);
      if (mode.codec == G::Raw) {
        minimum.assign(names.size(), SIZE_MAX);
      }
      for (size_t i = 0; i < packet.entries.size(); ++i) {
        auto& e = packet.entries[i];
        deltas[k] += e.mode == msg::Entry::DELTA;
        predicted[k] += e.mode == msg::Entry::CLOUDINI;
        if (mode.codec == G::Adaptive) {
          check(e.payload.size() == minimum[i]);
        } else if (mode.codec == G::Raw || mode.codec == G::Predictive) {
          minimum[i] = std::min(minimum[i], e.payload.size());
        }
      }
      if (mode.storage == Storage::Float) {
        auto restored = unpack(packet);
        for (size_t i = 0; i < f.size(); ++i) {
          check(restored.at(i) == *f[i]);
        }
      } else if (k) {
        for (auto format : {Output::PointCloud2, Output::Fixed32, Output::Packed24}) {
          check(decode(packet, {format}).clouds == decode(reference, {format}).clouds);
        }
      }
    }
  }
  std::cout << "Identical v4 bundles " << identical << "/" << frames.size() << std::endl;
  std::vector<double> samples[N];
  size_t checksum = 0;
  // Warm up once and rotate every mode through each position once.
  for (size_t r = 0; r <= N; r++) {
    for (size_t j = 0; j < N; j++) {
      size_t k = (r + j) % N;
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
  for (size_t k = 0; k < N; k++) {
    auto& t = samples[k];
    std::sort(t.begin(), t.end());
    std::cout << modes[k].name << " CDR " << bytes[k] << " bytes/point " << double(bytes[k]) / points << " ms/group "
              << t[N / 2] << " deltas " << deltas[k] << " predicted " << predicted[k] << std::endl;
  }
}
