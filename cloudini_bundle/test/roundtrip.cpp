#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

#include "codec.hpp"
using namespace cloudini_bundle;
void check(bool ok) {
  if (!ok) {
    throw std::runtime_error("roundtrip check failed");
  }
}
auto readCloud(const char* path) {
  std::ifstream f(path, std::ios::binary | std::ios::ate);
  check(bool(f));
  size_t n = f.tellg();
  rclcpp::SerializedMessage msg(n);
  auto& raw = msg.get_rcl_serialized_message();
  f.seekg(0);
  f.read(reinterpret_cast<char*>(raw.buffer), n);
  raw.buffer_length = n;
  auto c = std::make_shared<Cloud>();
  rclcpp::Serialization<Cloud>().deserialize_message(&msg, c.get());
  return c;
}
const std::vector<std::string> topics = {"/base", "/subset"};
size_t wire(const msg::Bundle& b) {
  rclcpp::SerializedMessage out;
  rclcpp::Serialization<msg::Bundle>().serialize_message(&b, &out);
  return out.size();
}
int main(int argc, char** argv) {
  double resolution = 0, max_error = 0;
  if (argc > 3 && std::string(argv[1]) == "--resolution") {
    resolution = std::stod(argv[2]);
    argc -= 2;
    argv += 2;
    check(std::string(argv[1]) == "--six" || std::string(argv[1]) == "--obb");
  }
  bool obb = argc > 2 && std::string(argv[1]) == "--obb";
  if (obb || (argc > 2 && std::string(argv[1]) == "--six")) {
    std::vector<std::string> names = {"/livox/lidar",           "/lidar/points_cropped",
                                      "/lidar/points_filtered", "/ground_segmentation/raw_points",
                                      "/lidar/points_ground",   "/lidar/points_obstacle"};
    if (obb) {
      names = {"/livox/lidar", "/lidar/points_ground", "/lidar/points_obstacle", "/lidar/points_unknown"};
    }
    int count = names.size();
    check((argc - 2) % count == 0);
    std::vector<size_t> bases = {0}, all(count);
    if (!obb) {
      bases.push_back(3);
    }
    std::iota(all.begin(), all.end(), 0);
    double elapsed = 0;
    size_t transforms[6] = {};
    size_t full = 0, shared = 0;
    size_t before[6] = {}, after[6] = {}, masks[6] = {}, deltas[6] = {};
    for (int i = 2; i < argc; i += count) {
      Clouds group;
      for (int j = 0; j < count; ++j) {
        group.push_back(readCloud(argv[i + j]));
      }
      auto start = std::chrono::steady_clock::now();
      auto bundle = pack(names, group, bases, resolution);
      elapsed += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
      auto independent = pack(names, group, all, resolution);
      auto out = unpack(bundle);
      check(out == unpack(independent));
      shared += wire(bundle);
      full += wire(independent);
      for (int j = 0; j < count; ++j) {
        if (resolution > 0) {
          auto& original = *group[j];
          for (size_t p = 0; p < original.data.size(); p += original.point_step) {
            for (size_t axis = 0; axis < 12; axis += 4) {
              float x, y;
              std::memcpy(&x, &original.data[p + axis], 4);
              std::memcpy(&y, &out[j].data.at(p + axis), 4);
              double err = std::abs(double(x) - y);
              max_error = std::max(max_error, err);
              check(err <= resolution / 2 + std::abs(y) * std::numeric_limits<float>::epsilon());
            }
            std::memcpy(&out[j].data[p], &original.data[p], 12);
          }
        }
        check(group[0]->header.stamp == group[j]->header.stamp && out.at(j) == *group[j]);
        before[j] += independent.entries[j].payload.size();
        auto& entry = bundle.entries[j];
        after[j] += entry.payload.size();
        if (entry.mode == msg::Entry::DELTA) {
          ++deltas[j];
          transforms[j] += bool(entry.payload.at(4) & 4);
          masks[j] += entry.payload.at(4) & 1;
        }
      }
    }
    for (int j = 0; j < count; ++j) {
      std::cout << names[j] << " " << before[j] << " -> " << after[j] << " delta " << deltas[j] << " bitmap "
                << masks[j] << " affine " << transforms[j] << "\n";
    }
    std::cout << argv[1] << " mean pack ms " << elapsed * count / (argc - 2) << " full " << full << " shared " << shared
              << " max_error_m " << max_error << "\n";
    return 0;
  }
  if (argc > 2) {
    size_t full = 0, shared = 0, delta = 0, derived = 0, saved = 0;
    for (int i = 1; i + 1 < argc; i += 2) {
      auto a = readCloud(argv[i]), b = readCloud(argv[i + 1]);
      check(a->header.stamp == b->header.stamp);
      auto bundle = pack(topics, {a, b});
      if (i == 1) {
        std::cout << "base mode " << int(bundle.entries.front().mode) << "\n";
      }
      auto out = unpack(bundle);
      check(out.at(0) == *a && out.at(1) == *b);
      shared += wire(bundle);
      delta += bundle.entries[1].mode == msg::Entry::DELTA;
      auto independent = pack(topics, {nullptr, b});
      if (i == 1) {
        std::cout << "independent mode " << int(independent.entries.front().mode) << "\n";
      }
      saved += independent.entries.front().payload.size() - bundle.entries[1].payload.size();
      bundle.entries[1] = independent.entries.front();
      derived += bundle.entries[1].payload.size();
      full += wire(bundle);
    }
    std::cout << "pairs " << (argc - 1) / 2 << " delta " << delta << " full " << full << " shared " << shared
              << " derived " << derived << " saved " << saved << "\n";
    return 0;
  }
  auto a = std::make_shared<Cloud>();
  if (argc == 2) {
    a = readCloud(argv[1]);
  } else {
    a->height = 1;
    a->width = 4096;
    a->point_step = 16;
    a->row_step = a->width * 16;
    a->data.resize(a->row_step);
    std::mt19937 rng(42);
    for (auto& b : a->data) {
      b = uint8_t(rng());
    }
    for (auto name : {"x", "y", "z", "intensity"}) {
      sensor_msgs::msg::PointField f;
      f.name = name;
      f.offset = a->fields.size() * 4;
      f.datatype = 7;
      f.count = 1;
      a->fields.push_back(f);
    }
  }
  auto b = std::make_shared<Cloud>(*a);
  b->width /= 2;
  b->row_step = b->width * b->point_step;
  b->data.resize(b->row_step);
  std::copy_n(a->data.begin() + a->point_step, a->point_step, b->data.begin());
  b->data[12] ^= 13;
  b->data[2 * b->point_step] ^= 3;
  auto bundle = pack(topics, {a, b});
  auto out = unpack(bundle);
  check(out.at(0) == *a && out.at(1) == *b && bundle.entries[1].mode == msg::Entry::DELTA);
  auto independent = pack(topics, {nullptr, b});
  std::cout << "base mode " << int(bundle.entries[0].mode) << " base " << bundle.entries[0].payload.size()
            << " derived " << independent.entries[0].payload.size() << " delta " << bundle.entries[1].payload.size()
            << "\n";
  check(unpack(independent).at(0) == *b);
  bundle.entries[1].payload.pop_back();
  try {
    unpack(bundle);
    return 1;
  } catch (const std::runtime_error&) {}
  b->header.frame_id = "other";
  for (auto& f : b->fields) {
    if (f.name == "timestamp") {
      f.name = "unrelated";
    }
  }
  check(pack(topics, {a, b}).entries[1].mode != msg::Entry::DELTA);
  b->row_step += 5;
  b->data.resize(b->row_step);
  check(unpack(pack(topics, {a, b})).at(1) == *b);
  *b = Cloud{};
  check(unpack(pack(topics, {a, b})).at(1) == *b);
}
