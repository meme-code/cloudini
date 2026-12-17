#include <emscripten/bind.h>

#include <cloudini_bundle/codec.hpp>
#include <set>
using emscripten::val;
using namespace cloudini_bundle;
namespace {
val decodeBundle(val input) {
  try {
    msg::Bundle bundle;
    bundle.version = input["version"].as<unsigned>();
    auto entries = input["entries"];
    auto n = entries["length"].as<unsigned>();
    if (n > 256) {
      throw std::runtime_error("Too many bundle entries");
    }
    std::set<std::string> names;
    uint64_t bytes = 0;
    for (unsigned i = 0; i < n; ++i) {
      auto item = entries[i], layout = item["layout"], fields = layout["fields"], payload = item["payload"];
      auto& e = bundle.entries.emplace_back();
      e.topic = item["topic"].as<std::string>();
      if (e.topic.empty() || !names.insert(e.topic).second) {
        throw std::runtime_error("Invalid bundle topic");
      }
      e.mode = item["mode"].as<unsigned>();
      auto& c = e.layout;
      c.width = layout["width"].as<unsigned>();
      c.height = layout["height"].as<unsigned>();
      c.row_step = layout["row_step"].as<unsigned>();
      c.point_step = layout["point_step"].as<unsigned>();
      c.is_bigendian = layout["is_bigendian"].as<bool>();
      auto stamp = layout["header"]["stamp"];
      c.header.stamp.sec = stamp["sec"].as<int>();
      c.header.stamp.nanosec = (stamp["nsec"].isUndefined() ? stamp["nanosec"] : stamp["nsec"]).as<unsigned>();
      auto nf = fields["length"].as<unsigned>();
      auto len = payload["length"].as<unsigned>();
      constexpr uint64_t limit = 128ull << 20;
      auto size = uint64_t(c.row_step) * c.height;
      if (nf > 1024 || size > limit || (bytes += size + len) > limit || layout["data"]["length"].as<unsigned>()) {
        throw std::runtime_error("Invalid or oversized bundle layout");
      }
      for (unsigned j = 0; j < nf; ++j) {
        auto f = fields[j];
        c.fields.push_back(
            {f["name"].as<std::string>(), f["offset"].as<unsigned>(), f["datatype"].as<unsigned>(),
             f["count"].as<unsigned>()});
      }
      e.payload.resize(len);
      if (len) {
        val(emscripten::typed_memory_view(len, e.payload.data())).call<void>("set", payload);
      }
    }
    auto result = decode(bundle);
    val arrays = val::array();
    for (auto& cloud : result.clouds) {
      auto& d = cloud.data;
      arrays.call<void>("push", val(emscripten::typed_memory_view(d.size(), d.data())).call<val>("slice"));
    }
    return arrays;
  } catch (const std::exception& ex) {
    return val(std::string(ex.what()));
  }
}
}  // namespace
EMSCRIPTEN_BINDINGS(shared_cloudini) {
  emscripten::function("decodeBundle", &decodeBundle);
}
