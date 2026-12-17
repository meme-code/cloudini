#include <zstd.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "codec.hpp"

using namespace cloudini_bundle;
static void require(bool ok) {
  if (!ok) {
    throw std::runtime_error("fixed output regression");
  }
}
template <class F>
void rejects(F fn) {
  try {
    fn();
  } catch (const std::runtime_error&) {
    return;
  }
  throw std::runtime_error("Expected invalid grid rejection");
}

static void fastRaw() {
  auto base = std::make_shared<Cloud>();
  base->height = 1;
  base->width = 73;  // Include scalar tails after both NEON loops.
  base->point_step = 26;
  base->row_step = base->width * base->point_step;
  base->data.resize(base->row_step);
  for (auto name : {"x", "y", "z", "intensity", "timestamp"}) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.count = 1;
    f.offset = f.name == "timestamp" ? 18 : base->fields.size() * 4;
    f.datatype = f.offset == 18 ? 8 : 7;
    base->fields.push_back(f);
  }
  for (size_t i = 0; i < base->width; ++i) {
    auto* p = base->data.data() + 26 * i;
    float values[] = {float(i) * .0625f, -float(i) * .0625f, float(i * i) * .001f, float(i)};
    double stamp = i / 2;
    std::memcpy(p, values, 16);
    std::memcpy(p + 18, &stamp, 8);
  }
  auto body = std::make_shared<Cloud>(*base);
  body->header.frame_id = "body";
  for (size_t i = 0; i < body->width; ++i) {
    float x = float(i) * .0625f + 1;
    std::memcpy(body->data.data() + i * 26, &x, 4);
  }
  auto reordered = std::make_shared<Cloud>(*body);
  std::swap_ranges(reordered->data.begin(), reordered->data.begin() + 26, reordered->data.begin() + 26);
  for (auto storage : {Storage::Fixed32, Storage::Packed24}) {
    auto encode = [&](GeometryCodec codec) {
      return pack(
          {"/base", "/subset", "/absent", "/body", "/reordered"}, {base, base, nullptr, body, reordered}, {0}, .001, {},
          false, storage, codec);
    };
    auto fast = encode(GeometryCodec::FastRaw);
    require(fast.entries.size() == 4 && fast.entries[1].payload[4] == 1);
    require(fast.entries[2].mode == msg::Entry::DELTA && fast.entries[3].mode == msg::Entry::ZSTD);
    auto raw = encode(GeometryCodec::Raw);
    for (auto format : {Output::PointCloud2, Output::Fixed32, Output::Packed24}) {
      require(decode(fast, {format}).clouds == decode(raw, {format}).clouds);
    }
    auto cloud = decode(fast, {Output::Fixed32}).clouds.at(0);
    for (size_t i = 0; i < base->width; ++i) {
      for (size_t j = 0; j < 3; ++j) {
        float v;
        int32_t q;
        std::memcpy(&v, base->data.data() + i * 26 + j * 4, 4);
        std::memcpy(&q, cloud.data.data() + i * 26 + j * 4, 4);
        require(q == std::round(double(v) / .001));
      }
      require(!std::memcmp(base->data.data() + i * 26 + 12, cloud.data.data() + i * 26 + 12, 14));
    }
  }
  float nan = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(body->data.data(), &nan, 4);
  rejects(
      [&] { pack({"/base", "/body"}, {base, body}, {0}, .001, {}, false, Storage::Fixed32, GeometryCodec::FastRaw); });
}

int main() {
  fastRaw();
  auto a = std::make_shared<Cloud>();
  a->header.frame_id = "sensor";
  a->header.stamp.sec = 123;
  a->header.stamp.nanosec = 456;
  a->height = 2;
  a->width = 512;
  a->point_step = 20;
  a->row_step = 20 * a->width;
  for (auto name : {"x", "y", "z", "timestamp"}) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = a->fields.size() * 4;
    f.datatype = f.offset == 12 ? 8 : 7;
    f.count = 1;
    a->fields.push_back(f);
  }
  Origin origin = {32., -16., 64.};
  const int32_t cells[] = {-8388608, 8388607, -1, 0, 1, 65535, 65536, -65537};
  for (int i = 0; i < 1024; ++i) {
    uint8_t record[20];
    for (int j = 0; j < 3; ++j) {
      float x = origin[j] + .25 * cells[(i + j) % 8];
      std::memcpy(record + 4 * j, &x, 4);
    }
    double stamp = 1.e12 + i;
    std::memcpy(record + 12, &stamp, 8);
    a->data.insert(a->data.end(), record, record + 20);
  }
  auto wire = pack({"/a", "/b"}, {a, a}, {0}, .25, origin, true);
  auto predictive = pack({"/a", "/b"}, {a, a}, {0}, .25, origin, false, Storage::Predictive);
  require(predictive.entries[0] == wire.entries[0] && unpack(predictive) == unpack(wire));
  rejects([&] { pack({"/a"}, {a}, {0}, .000001, origin, false, Storage::Predictive); });
  require(wire.version == 4 && wire.entries[1].mode == msg::Entry::DELTA);
  require(unpack(wire) == std::vector<Cloud>{*a, *a});
  for (auto mode : {Output::Fixed32, Output::Packed24}) {
    auto decoded = decode(wire, {mode});
    size_t size = mode == Output::Fixed32 ? 4 : 3;
    require(decoded.grids[0].origin == origin && decoded.grids[0].resolution == .25);
    for (auto& b : decoded.clouds) {
      require(b.header == a->header && b.height == 2 && b.point_step == 3 * size + 8 && b.fields[3].offset == 3 * size);
      for (size_t i = 0; i < 1024; ++i) {
        auto* p = b.data.data() + b.point_step * i;
        for (int j = 0; j < 3; ++j) {
          require(!std::memcmp(p + j * size, &cells[(i + j) % 8], size));
        }
        require(!std::memcmp(p + 3 * size, a->data.data() + 20 * i + 12, 8));
      }
    }
    auto adjusted = decode(wire, {mode, .5, Origin{}});
    require(adjusted.grids[0].origin == Origin{} && adjusted.grids[0].resolution == .5);
    int32_t first = -4194240;
    require(!std::memcmp(adjusted.clouds.front().data.data(), &first, size));
    rejects([&] { decode(wire, {mode, .01}); });
  }
  for (auto mode : {Storage::Fixed32, Storage::Packed24}) {
    size_t w = mode == Storage::Fixed32 ? 4 : 3;
    auto changed = std::make_shared<Cloud>(*a);
    std::memcpy(changed->data.data(), a->data.data() + 20, 4);
    changed->data[33] ^= 1;
    auto empty = std::make_shared<Cloud>();
    auto b =
        std::make_shared<msg::Bundle>(pack({"/a", "/b", "/empty"}, {a, changed, empty}, {0}, .25, origin, false, mode));
    require(b->version == (w == 4 ? 5 : 6));
    auto encode = [&](GeometryCodec codec) {
      return pack({"/a", "/b", "/empty"}, {a, changed, empty}, {0}, .25, origin, false, mode, codec);
    };
    require(encode(GeometryCodec::Raw) == *b);
    require(unpack(encode(GeometryCodec::FastRaw)) == unpack(*b));
    auto predicted = encode(GeometryCodec::Predictive);
    require(predicted.version == b->version && predicted.entries[0] == wire.entries[0]);
    require(predicted.entries[1].mode == msg::Entry::DELTA && predicted.entries[2].mode == msg::Entry::ZSTD);
    require(decodeSelected(predicted, {"/b"}).clouds.at(0) == *changed);
    auto adaptive = encode(GeometryCodec::Adaptive);
    require(unpack(adaptive) == unpack(predicted));
    for (size_t i = 0; i < 3; ++i) {
      require(
          adaptive.entries[i].payload.size() ==
          std::min(b->entries[i].payload.size(), predicted.entries[i].payload.size()));
    }
    predicted.entries.front().payload.resize(33);
    rejects([&] { unpack(predicted); });
    auto& e = b->entries[0];
    require(e.mode == msg::Entry::ZSTD && b->entries[1].mode == msg::Entry::DELTA);
    std::vector<uint8_t> planes(1024 * (3 * w + 8));
    require(ZSTD_decompress(planes.data(), planes.size(), e.payload.data(), e.payload.size() - 32) == planes.size());
    for (size_t j = 0; j < w; j++) {
      for (size_t i = 0; i < 1024; i++) {
        require(planes[j * 1024 + i] == uint8_t(uint32_t(cells[i % 8]) >> (8 * j)));
      }
    }
    require(unpack(*b) == std::vector<Cloud>{*a, *changed, *empty});
    require(decodeSelected(*b, {"/b"}).clouds.at(0) == *changed);
    require(decodeShared(b).view("/b").columns().xyz[0][0] == 8388607);
    for (auto out : {Output::Fixed32, Output::Packed24}) {
      require(decode(*b, {out}).clouds[0] == decode(wire, {out}).clouds[0]);
    }
    auto same = std::make_shared<msg::Bundle>(pack({"/a", "/b"}, {a, a}, {0}, .25, origin, false, mode));
    auto views = decodeShared(same);
    require(same->entries[1].mode == msg::Entry::DELTA && same->entries[1].payload[4] == 1);
    require(&views.view("/a").columns() == &views.view("/b").columns());
    e.payload.erase(e.payload.begin());
    rejects([&] { unpack(*b); });
    rejects([&] { pack({"/a"}, {a}, {0}, .000001, origin, false, mode); });
  }
  auto padded = std::make_shared<Cloud>(*a);
  padded->data.insert(padded->data.begin() + a->row_step, 5, 11);
  padded->data.insert(padded->data.end(), 5, 12);
  padded->row_step += 5;
  auto lossless = pack({"/p"}, {padded});
  auto packed = decode(lossless, {Output::Packed24, .25, origin});
  auto& p = packed.clouds[0];
  require(p.row_step == 17 * 512 + 5 && p.data[p.row_step - 1] == 11 && p.data.back() == 12);
  float inf = std::numeric_limits<float>::infinity();
  std::memcpy(padded->data.data(), &inf, 4);
  rejects([&] { decode(pack({"/bad"}, {padded}), {Output::Fixed32, .25, origin}); });
  wire.entries.front().payload.resize(31);
  rejects([&] { decode(wire, {Output::Fixed32}); });
}
