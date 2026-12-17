#include "fixtures.hpp"
using namespace Cloudini::Shared;
using Bundle = cloudini_bundle::msg::Bundle;
template <class F>
void reject(F fn) {
  try {
    fn();
  } catch (const std::exception&) {
    return;
  }
  throw std::runtime_error("Expected rejection");
}
int main() {
  auto base = std::make_shared<Cloud>();
  base->header.frame_id = "sensor";
  base->header.stamp.sec = 77;
  base->point_step = 22;
  base->width = 39001;
  base->height = 1;
  base->row_step = base->width * 22;
  auto field = [&](std::string name, int offset, int type) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = type;
    f.count = 1;
    base->fields.push_back(f);
  };
  field("x", 0, 7);
  field("y", 4, 7);
  field("z", 8, 7);
  field("ring", 12, 4);
  field("timestamp", 14, 8);
  std::mt19937 rng(75);
  for (size_t i = 0; i < base->width; ++i) {
    float p[3] = {float(i), float(int(rng() % 3000) - 1500), float(i % 200)};
    if (i % 7 == 0) {
      p[0] = p[1] = p[2] = 0;
    }
    uint16_t ring = i % 8;
    double t = 1.1e18 + i * 5000;
    uint8_t point[22];
    std::memcpy(point, p, 12);
    std::memcpy(point + 12, &ring, 2);
    std::memcpy(point + 14, &t, 8);
    base->data.insert(base->data.end(), point, point + 22);
  }
  auto subset = std::make_shared<Cloud>(*base);
  subset->width = 14001;
  subset->row_step = subset->width * 22;
  subset->data.resize(subset->row_step);
  auto reverse = std::make_shared<Cloud>(*subset);
  for (size_t i = 0; i < reverse->width; ++i) {
    std::memcpy(&reverse->data[22 * i], &subset->data[22 * (reverse->width - 1 - i)], 22);
  }
  auto changed = std::make_shared<Cloud>(*subset);
  changed->data[12] ^= 5;
  std::vector<std::string> names = {"/base", "/subset", "/reverse", "/changed", "/other"};
  Clouds inputs = {base, subset, reverse, changed, base};
  auto packet = std::make_shared<Bundle>(pack(names, inputs, {0, 4}, .125, {1., 2., 3.}, true));
  // Two chunks, including masked zeros and an unaligned timestamp column.
  for (auto origin : {Origin{}, Origin{1., 2., 3.}}) {
    auto expected = pack(names, inputs, {0, 4}, .125, origin, true);
    auto native = std::make_shared<Bundle>(pack(names, inputs, {0, 4}, .125, origin, false, Storage::Predictive));
    check(native->version == 4 && native->entries[0] == expected.entries[0]);
    check(unpack(*native) == unpack(expected));
    auto frame = decodeShared(native);
    check(&frame.view("/base").columns() == &frame.view("/subset").columns());
    check(frame.materialize("/reverse", frame.view("/reverse")) == *reverse);
  }
  auto lazy = decodeShared(packet);
  check(lazy.decodedCount() == 0);
  auto view = lazy.view("/subset");
  check(lazy.decodedCount() == 2 && view.size() == subset->width);
  auto parent = lazy.view("/base");
  check(&view.columns() == &parent.columns());
  check(lazy.materialize("/subset", view) == *subset);
  auto reversed = lazy.view("/reverse");
  check(&reversed.columns() == &parent.columns());
  check(lazy.materialize("/reverse", reversed) == *reverse);
  auto filter = view.select(view.height(-100, 50));
  check(lazy.materialize("/subset", filter).width == filter.size());
  check(lazy.materialize("/changed", lazy.view("/changed")) == *changed);
  check(lazy.decodedCount() == 4);
  reject([&] { lazy.view("/missing"); });
  reject([&] { lazy.materialize("/subset", parent); });
  auto bad = std::make_shared<Bundle>(*packet);
  bad->entries[4].payload.resize(1);
  auto partial = decodeShared(bad);
  check(partial.view("/base").size() == base->width);
  reject([&] { partial.view("/other"); });
  check(decodeSelected(*bad, {"/reverse"}).clouds.front() == *reverse);
  bad = std::make_shared<Bundle>(*packet);
  bad->entries[1].payload[0] = 1;
  reject([&] { decodeShared(bad).view("/subset"); });
  for (bool lossless : {false, true}) {
    auto old = pack(names, inputs, {0, 4}, lossless ? 0 : .125);
    auto selected = decodeSelected(old, {"/subset", "/changed"});
    check(selected.clouds == std::vector<Cloud>({*subset, *changed}));
  }
  auto opaque = std::make_shared<Cloud>(*subset);
  opaque->fields.resize(4);
  opaque->fields.back().count = 5;
  auto empty = std::make_shared<Cloud>(*opaque);
  empty->width = empty->row_step = 0;
  empty->data.clear();
  auto raw = std::make_shared<Bundle>(pack({"/array", "/empty"}, {opaque, empty}, {0}, .125, {}, true));
  check(pack({"/array", "/empty"}, {opaque, empty}, {0}, .125, {}, false, Storage::Predictive) == *raw);
  auto bytes = decodeShared(raw);
  check(bytes.materialize("/array", bytes.view("/array")) == *opaque);
  check(bytes.view("/empty").grid().resolution == .125);
  check(decodeSelected(*raw, {"/empty"}, {Output::Fixed32}).grids.at(0).resolution == .125);
  reject([&] { lazy.materialize("/subset", view, {Output::Fixed32, -1}); });
  auto retained = [&] {
    auto local = std::make_shared<Bundle>(*packet);
    return decodeShared(local).view("/reverse");
  }();
  check(retained.records() == reversed.records());
}
