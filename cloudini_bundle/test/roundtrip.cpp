#include <fstream>
#include <iostream>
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
  check(pack(topics, {a, b}).entries[1].mode != msg::Entry::DELTA);
  b->row_step += 5;
  b->data.resize(b->row_step);
  check(unpack(pack(topics, {a, b})).at(1) == *b);
  *b = Cloud{};
  check(unpack(pack(topics, {a, b})).at(1) == *b);
}
