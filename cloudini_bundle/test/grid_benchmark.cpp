#include <algorithm>
#include <atomic>
#include <ctime>
#include <iomanip>

#include "fixtures.hpp"

double cpu() {
  timespec t{};
  check(clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) == 0);
  return t.tv_sec * 1000. + t.tv_nsec * 1.e-6;
}

struct Stats {
  size_t bytes = 0, axes = 0;
  double sq = 0, peak = 0, wall = 0;
  std::vector<double> ms;
  std::vector<uint8_t> stream;
  // A separate streaming copy of the decoded records measures application
  // bandwidth. Count one read and one write, without assuming a cache policy.
  double bandwidth() {
    auto dest = stream;
    std::vector<double> times;
    for (int i = 0; i < 9; ++i) {
      auto begin = std::chrono::steady_clock::now();
      std::memcpy(dest.data(), stream.data(), stream.size());
      std::atomic_signal_fence(std::memory_order_seq_cst);
      times.push_back(std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count());
    }
    check(dest == stream);
    std::sort(times.begin(), times.end());
    return 2. * stream.size() / times[4] / 1e9;
  }
  void verify(const Cloud& in, Cloud& out, const Grid& grid, Output mode, double step) {
    bool packed = mode == Output::Packed24;
    size_t stride = in.point_step - (packed ? 3 : 0);
    check(
        in.header == out.header && in.height == out.height && in.width == out.width && in.is_dense == out.is_dense &&
        in.is_bigendian == out.is_bigendian && out.point_step == stride && out.row_step == stride * in.width &&
        out.data.size() == stride * in.width * in.height && out.fields.size() == in.fields.size() &&
        (grid.resolution == step || (mode == Output::PointCloud2 && in.data.empty())) && grid.origin == Origin{});
    for (size_t j = 0; j < in.fields.size(); ++j) {
      auto f = in.fields[j];
      if (j < 3 && mode != Output::PointCloud2) {
        f.offset = j * (packed ? 3 : 4);
        f.datatype = packed ? 2 : 5;
        f.count = packed ? 3 : 1;
      } else if (packed) {
        f.offset -= 3;
      }
      check(f == out.fields[j]);
    }
    bytes += out.data.size();
    stream.insert(stream.end(), out.data.begin(), out.data.end());
    for (size_t i = 0; i < in.data.size() / in.point_step; ++i) {
      auto* s = in.data.data() + i * in.point_step;
      auto* p = out.data.data() + i * stride;
      check(!std::memcmp(s + 12, p + (packed ? 9 : 12), in.point_step - 12));
      for (int a = 0; a < 3; ++a) {
        float x;
        std::memcpy(&x, s + 4 * a, 4);
        auto q = int32_t(std::round(double(x) / step));
        double y;
        if (mode == Output::PointCloud2) {
          float v;
          std::memcpy(&v, p + 4 * a, 4);
          check(v == float(q * step));
          y = v;
        } else {
          int32_t cell = 0;
          std::memcpy(&cell, p + a * (packed ? 3 : 4), packed ? 3 : 4);
          if (packed && cell >= 8388608) {
            cell -= 16777216;
          }
          check(q == cell);
          y = grid.origin[a] + cell * grid.resolution;
        }
        double error = std::abs(double(x) - y);
        peak = std::max(peak, error);
        sq += error * error;
        ++axes;
      }
    }
  }
};

int main(int argc, char** argv) {
  if (argc < 4) {
    throw std::runtime_error("grid_benchmark --six|--obb resolution files...");
  }
  bool obb = std::string(argv[1]) == "--obb";
  std::vector<std::string> names = {"/livox/lidar",           "/lidar/points_cropped",
                                    "/lidar/points_filtered", "/ground_segmentation/raw_points",
                                    "/lidar/points_ground",   "/lidar/points_obstacle"};
  std::vector<size_t> bases = {0, 3};
  if (obb) {
    names = {names[0], names[4], names[5], "/lidar/points_unknown"};
    bases = {0};
  }
  size_t n = names.size();
  check((argc - 3) % n == 0);
  double step = std::stod(argv[2]);
  std::vector<Clouds> frames;
  size_t raw = 0;
  for (int i = 3; i < argc; i += n) {
    auto& group = frames.emplace_back();
    for (size_t j = 0; j < n; ++j) {
      group.push_back(readCloud(argv[i + j]));
      check(group.front()->header.stamp == group.back()->header.stamp);
      raw += wire(*group.back());
    }
  }
  constexpr int runs = 5;
  std::cout << std::fixed << std::setprecision(6);
  for (bool arithmetic : {false, true}) {
    size_t wire_size = 0, delta_bytes = 0;
    double enc = 0;
    std::array<Stats, 3> stats;
    for (auto& st : stats) {
      st.stream.reserve(raw);
    }
    for (int pass = -1; pass < runs; ++pass) {
      for (auto& group : frames) {
        auto t = cpu();
        auto b = pack(names, group, bases, step, {}, arithmetic);
        if (pass >= 0) {
          enc += cpu() - t;
        }
        if (pass == 0) {
          wire_size += wire(b);
          for (auto& e : b.entries) {
            if (e.mode == msg::Entry::DELTA) {
              delta_bytes += e.payload.size();
            }
          }
        }
        for (int k = 0; k < 3; ++k) {
          int m = (k + pass + 3) % 3;
          auto mode = static_cast<Output>(m);
          auto& st = stats[m];
          auto start = std::chrono::steady_clock::now();
          auto t0 = cpu();
          auto out = decode(b, {mode});
          double elapsed = cpu() - t0;
          if (pass >= 0) {
            st.wall += std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            st.ms.push_back(elapsed);
          }
          if (pass == 0) {
            for (size_t i = 0; i < n; ++i) {
              st.verify(*group[i], out.clouds[i], out.grids[i], mode, step);
            }
          }
        }
      }
    }
    for (int m = 0; m < 3; ++m) {
      auto& s = stats[m];
      std::sort(s.ms.begin(), s.ms.end());
      std::cout << argv[1] << " " << step << " " << (arithmetic ? "signed" : "xor") << " "
                << std::array{"pointcloud2", "fixed32", "packed24"}[m] << " raw " << raw << " wire " << wire_size
                << " ratio " << double(raw) / wire_size << " delta " << delta_bytes << " enc " << enc / s.ms.size()
                << " dec " << std::accumulate(s.ms.begin(), s.ms.end(), 0.) / s.ms.size() << " p95 "
                << s.ms[size_t(.95 * s.ms.size())] << " bytes " << s.bytes << " GBps " << s.bytes * runs / s.wall / 1e9
                << " copy_GBps " << s.bandwidth() << " peak_mm " << s.peak * 1000 << " rms_mm "
                << std::sqrt(s.sq / s.axes) * 1000 << std::endl;
    }
  }
}
