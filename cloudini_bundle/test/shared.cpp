#include <zstd.h>

#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <random>

#include "codec.hpp"

using namespace cloudini_bundle;
using msg::Entry;
void check(bool ok) {
  if (!ok) {
    throw std::runtime_error("Shared codec regression");
  }
}
void reject(const msg::Bundle& bundle) {
  try {
    unpack(bundle);
  } catch (const std::runtime_error&) {
    return;
  }
  throw std::runtime_error("Accepted malformed bundle");
}

int main() {
  auto raw = std::make_shared<Cloud>();
  raw->header.frame_id = "livox_frame";
  raw->width = 4096;
  raw->height = 1;
  raw->point_step = 26;
  raw->row_step = 26 * raw->width;
  auto field = [&](const char* name, int offset, int type) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    raw->fields.push_back(f);
  };
  field("x", 0, 7);
  field("y", 4, 7);
  field("z", 8, 7);
  field("intensity", 12, 7);
  field("tag", 16, 2);
  field("line", 17, 2);
  field("timestamp", 18, 8);
  auto body = std::make_shared<Cloud>(*raw);
  body->header.frame_id = "base_link";
  std::mt19937 rng(13);
  std::uniform_real_distribution<float> dist(-20, 20);
  for (size_t i = 0; i < raw->width; ++i) {
    float xyz[] = {dist(rng), dist(rng), dist(rng), float(rng() % 256)};
    uint8_t point[26] = {};
    std::memcpy(point, xyz, 16);
    point[17] = i % 4;
    double time = 1.79e18 + i * 5000;
    std::memcpy(point + 18, &time, 8);
    raw->data.insert(raw->data.end(), point, point + 26);
    float moved[] = {xyz[1] + 1.f + float(i) * 1e-7f, -xyz[0] + .2f, xyz[2] + .5f};
    std::memcpy(point, moved, 12);
    body->data.insert(body->data.end(), point, point + 26);
  }
  std::vector<std::string> topics = {"/raw", "/crop", "/body", "/ground"};
  auto packet = pack(topics, {raw, raw, body, body}, {0, 2});
  check(packet.entries[1].payload.at(4) == 1 && packet.entries[3].payload.at(0) == 2);
  check(unpack(packet) == std::vector<Cloud>{*raw, *raw, *body, *body});
  auto missing = pack(topics, {nullptr, raw, body, body}, {0, 2});
  check(missing.entries[0].mode != Entry::DELTA && missing.entries[2].payload.at(0) == 1);
  check(unpack(missing) == std::vector<Cloud>{*raw, *body, *body});
  packet.entries[3].payload[0] = 1;
  reject(packet);
  packet.entries[3].payload[0] = 3;
  reject(packet);
  packet.entries[3].payload[0] = 2;
  packet.entries[3].layout.width--;
  packet.entries[3].layout.row_step -= 26;
  reject(packet);

  auto deskew = pack({"/raw", "/deskew"}, {raw, body});
  auto& e = deskew.entries.at(1);
  check(e.mode == Entry::DELTA && e.payload.at(4) == 7);
  check(unpack(deskew).at(1) == *body);
  std::cout << "Synthetic affine residual bytes " << e.payload.size() << " independent "
            << packet.entries[2].payload.size() << "\n";
  // A derived view is snapped exactly once, even with a fitted predictor.
  auto lossy = pack(topics, {raw, raw, body, body}, {0}, 0.01);
  check(lossy.version == 3 && lossy.entries[1].mode == Entry::DELTA && lossy.entries[2].mode == Entry::DELTA);
  auto decoded = unpack(lossy);
  check(decoded == unpack(pack(topics, {raw, raw, body, body}, {0, 1, 2, 3}, 0.01)));
  for (size_t i = 0; i < decoded.size(); ++i) {
    auto expected = i < 2 ? *raw : *body;
    for (size_t p = 0; p < expected.data.size(); p += 26) {
      for (size_t j = p; j < p + 12; j += 4) {
        float x;
        std::memcpy(&x, &expected.data[j], 4);
        float y = float(std::round(double(x) / 0.01) * 0.01);
        if (y == 0) {
          y = 0;
        }
        std::memcpy(&expected.data[j], &y, 4);
      }
    }
    check(decoded[i] == expected);
  }
  auto invalid = std::make_shared<Cloud>(*raw);
  uint32_t nan = 0x7fc12345;
  std::memcpy(invalid->data.data(), &nan, 4);
  auto fallback = pack({"/invalid", "/view"}, {invalid, raw}, {0}, 0.01);
  check(unpack(fallback) == std::vector<Cloud>{*invalid, decoded[0]});
  check(unpack(pack({"/fine"}, {raw}, {0}, 1e-15))[0] == *raw);
  auto broken = lossy;
  broken.entries.front().payload.resize(7);
  reject(broken);
  std::fill_n(lossy.entries[0].payload.end() - 8, 8, 0xff);
  reject(lossy);
  for (double bad : {-1., std::numeric_limits<double>::infinity(), std::numeric_limits<double>::quiet_NaN()}) {
    try {
      pack({"/invalid"}, {raw}, {0}, bad);
      check(false);
    } catch (const std::invalid_argument&) {}
  }

  // Repeated firing keys, a literal and changed reflectivity.
  std::copy_n(body->data.begin() + 16, 10, body->data.begin() + 42);
  body->data[70] ^= 1;
  body->data[90] ^= 1;
  auto mixed = pack({"/raw", "/mixed"}, {raw, body});
  check(mixed.entries[1].mode == Entry::DELTA && !(mixed.entries[1].payload.at(4) & 1));
  check(unpack(mixed).at(1) == *body);
  body->header.stamp.nanosec = 1;
  check(pack({"/raw", "/late"}, {raw, body}).entries[1].mode != Entry::DELTA);

  // v1 decoder: identity refs with zero XOR residual.
  auto legacy = pack({"/raw", "/copy"}, {raw, raw});
  legacy.version = 1;
  std::vector<uint8_t> bytes((4 + raw->point_step) * raw->width);
  std::fill_n(bytes.begin(), raw->width, 1);
  auto& payload = legacy.entries[1].payload;
  payload.resize(ZSTD_compressBound(bytes.size()));
  payload.resize(ZSTD_compress(payload.data(), payload.size(), bytes.data(), bytes.size(), 1));
  check(unpack(legacy).at(1) == *raw);
}
