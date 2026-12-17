#include <cmath>
#include <map>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <set>

#include "codec.hpp"

namespace cloudini_bundle {
using Bundle = msg::Bundle;
using Clock = std::chrono::steady_clock;
class BundleNode : public rclcpp::Node {
  struct Group {
    Clock::time_point start;
    Clouds clouds;
  };
  std::map<int64_t, Group> pending_;
  std::vector<std::string> topics_;
  std::vector<size_t> bases_{0};
  std::set<size_t> optional_;
  std::vector<rclcpp::Subscription<Cloud>::SharedPtr> inputs_;
  std::vector<rclcpp::Publisher<Cloud>::SharedPtr> outputs_;
  rclcpp::Publisher<Bundle>::SharedPtr publisher_;
  rclcpp::Subscription<Bundle>::SharedPtr subscriber_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::milliseconds timeout_{100};
  Options options_;
  std::vector<std::string> selected_;
  GeometryCodec geometry_ = GeometryCodec::Default;
  Storage storage_ = Storage::Auto;
  bool arithmetic_ = false;
  std::vector<rclcpp::Publisher<msg::FixedCloud>::SharedPtr> fixed_;
  double resolution_ = 0;
  size_t capacity_ = 16;

  void flush(int64_t key) {
    auto group = pending_.extract(key);
    try {
      publisher_->publish(
          std::make_unique<Bundle>(pack(
              topics_, group.mapped().clouds, bases_, resolution_, options_.origin.value_or(Origin{}), arithmetic_,
              storage_, geometry_)));
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Encoding failed: %s", e.what());
    }
  }
  void receive(size_t i, Cloud::ConstSharedPtr cloud) {
    auto key = int64_t(cloud->header.stamp.sec) * 1000000000 + cloud->header.stamp.nanosec;
    if (pending_.count(key) && pending_.at(key).clouds[i]) {
      flush(key);
    }
    if (!pending_.count(key) && pending_.size() >= capacity_) {
      auto oldest = std::min_element(
          pending_.begin(), pending_.end(), [](auto& a, auto& b) { return a.second.start < b.second.start; });
      flush(oldest->first);
    }
    auto& group = pending_.try_emplace(key, Group{Clock::now(), Clouds(topics_.size())}).first->second;
    group.clouds[i] = std::move(cloud);
    for (size_t k = 0; k < group.clouds.size(); ++k) {
      if (!group.clouds[k] && !optional_.count(k)) {
        return;
      }
    }
    flush(key);
  }
  void restore(const Bundle& bundle) {
    try {
      std::set<size_t> used;
      std::vector<size_t> destinations;
      for (auto& e : bundle.entries) {
        auto it = std::find(topics_.begin(), topics_.end(), e.topic);
        size_t i = it - topics_.begin();
        if (it == topics_.end() || !used.insert(i).second) {
          throw std::runtime_error("Unexpected bundle topic");
        }
        if (selected_.empty() || std::find(selected_.begin(), selected_.end(), e.topic) != selected_.end()) {
          destinations.push_back(i);
        }
      }
      auto result = decodeSelected(bundle, selected_, options_);
      auto& clouds = result.clouds;
      for (size_t i = 0; i < clouds.size(); ++i) {
        if (options_.mode == Output::PointCloud2) {
          outputs_[destinations[i]]->publish(std::make_unique<Cloud>(std::move(clouds[i])));
        } else {
          msg::FixedCloud out;
          out.format = options_.mode == Output::Fixed32 ? msg::FixedCloud::FIXED32 : msg::FixedCloud::PACKED24;
          out.origin = result.grids[i].origin;
          out.resolution = result.grids[i].resolution;
          out.cloud = std::move(clouds[i]);
          fixed_[destinations[i]]->publish(std::make_unique<msg::FixedCloud>(std::move(out)));
        }
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Decoding failed: %s", e.what());
    }
  }

 public:
  explicit BundleNode(const rclcpp::NodeOptions& options) : Node("cloudini_bundle", options) {
    topics_ = declare_parameter<std::vector<std::string>>("topics", std::vector<std::string>{});
    if (topics_.size() < 2 || std::set<std::string>(topics_.begin(), topics_.end()).size() != topics_.size()) {
      throw std::runtime_error("Set topics to distinct absolute names, base first");
    }
    for (auto& topic : topics_) {
      if (topic.empty() || topic.front() != '/') {
        throw std::runtime_error("Use absolute topics");
      }
    }
    auto stream = declare_parameter<std::string>("bundle_topic", "/cloudini/bundle");
    auto mode = declare_parameter<std::string>("mode", "encode");
    auto origin = declare_parameter<std::vector<double>>("origin", std::vector<double>{});
    if (!origin.empty()) {
      if (origin.size() != 3 || !std::all_of(origin.begin(), origin.end(), [](double x) { return std::isfinite(x); })) {
        throw std::runtime_error("origin must be three finite coordinates");
      }
      options_.origin = Origin{origin[0], origin[1], origin[2]};
    }
    if (mode == "encode") {
      auto storage = declare_parameter<std::string>("storage_mode", "auto");
      auto format = declare_parameter<std::string>("coordinate_format", "auto");
      auto codec = declare_parameter<std::string>("geometry_codec", "default");
      if (format != "auto") {
        if (storage != "auto" || (format != "float" && format != "fixed32" && format != "packed24")) {
          throw std::invalid_argument("Use coordinate_format float, fixed32 or packed24 with storage_mode auto");
        }
        storage = format;
      }
      if (codec == "raw") {
        geometry_ = GeometryCodec::Raw;
      } else if (codec == "fast_raw") {
        if (storage != "fixed32" && storage != "packed24") {
          throw std::invalid_argument("fast_raw requires fixed32 or packed24");
        }
        geometry_ = GeometryCodec::FastRaw;
      } else if (codec == "predictive") {
        geometry_ = GeometryCodec::Predictive;
      } else if (codec == "adaptive") {
        geometry_ = GeometryCodec::Adaptive;
      } else if (codec != "default") {
        throw std::invalid_argument("Expected default, raw, fast_raw, predictive or adaptive geometry_codec");
      }
      if (geometry_ != GeometryCodec::Default && (storage == "auto" || storage == "predictive")) {
        throw std::invalid_argument("Set coordinate_format when selecting geometry_codec");
      }
      if (storage == "float") {
        storage_ = Storage::Float;
      } else if (storage == "fixed32") {
        storage_ = Storage::Fixed32;
      } else if (storage == "packed24") {
        storage_ = Storage::Packed24;
      } else if (storage == "predictive") {
        storage_ = Storage::Predictive;
      } else if (storage != "auto") {
        throw std::invalid_argument("Expected auto, float, fixed32, packed24 or predictive storage_mode");
      }
      bool fixed = storage_ == Storage::Fixed32 || storage_ == Storage::Packed24 || storage_ == Storage::Predictive;
      auto residual = declare_parameter<std::string>("residual_mode", fixed ? "signed" : "xor");
      if (residual != "xor" && residual != "signed") {
        throw std::runtime_error("Expected xor or signed");
      }
      arithmetic_ = residual == "signed";
      auto indices = [&](const std::string& name) {
        auto names = declare_parameter<std::vector<std::string>>(name, std::vector<std::string>{});
        std::set<size_t> indices;
        for (auto& topic : names) {
          auto it = std::find(topics_.begin(), topics_.end(), topic);
          if (it == topics_.end()) {
            throw std::runtime_error("Unknown " + name + " topic: " + topic);
          }
          indices.insert(it - topics_.begin());
        }
        return indices;
      };
      auto starts = indices("base_topics");
      starts.insert(0);
      bases_.assign(starts.begin(), starts.end());
      optional_ = indices("optional_topics");
      if (optional_.size() == topics_.size()) {
        throw std::runtime_error("Need a required topic");
      }
      resolution_ = declare_parameter<double>("resolution", 0.0);
      if (!std::isfinite(resolution_) || resolution_ < 0) {
        throw std::runtime_error("Expected finite nonnegative resolution in metres");
      }
      if (fixed && (!arithmetic_ || resolution_ <= 0)) {
        throw std::invalid_argument("Fixed storage requires signed residuals and positive resolution");
      }
      if (storage_ == Storage::Float && (resolution_ != 0 || options_.origin.value_or(Origin{}) != Origin{})) {
        throw std::invalid_argument("float storage requires zero resolution and origin");
      }
      auto ms = declare_parameter<int>("timeout_ms", 100);
      auto capacity = declare_parameter<int>("max_pending", 16);
      if (ms < 1 || capacity < 1) {
        throw std::runtime_error("Invalid queue limits");
      }
      timeout_ = std::chrono::milliseconds(ms);
      capacity_ = capacity;
      publisher_ = create_publisher<Bundle>(stream, 5);
      for (size_t i = 0; i < topics_.size(); ++i) {
        inputs_.push_back(
            create_subscription<Cloud>(
                topics_[i], rclcpp::SensorDataQoS(), [this, i](Cloud::ConstSharedPtr c) { receive(i, c); }));
      }
      timer_ = create_wall_timer(std::chrono::milliseconds(std::min<int64_t>(ms, 10)), [this] {
        auto now = Clock::now();
        for (auto it = pending_.begin(); it != pending_.end();) {
          auto current = it++;
          if (now - current->second.start >= timeout_) {
            flush(current->first);
          }
        }
      });
    } else if (mode == "decode") {
      selected_ = declare_parameter<std::vector<std::string>>("output_topics", std::vector<std::string>{});
      for (auto& t : selected_) {
        if (std::find(topics_.begin(), topics_.end(), t) == topics_.end()) {
          throw std::invalid_argument("Unknown output topic " + t);
        }
      }
      auto format = declare_parameter<std::string>("output_mode", "pointcloud2");
      if (format == "packed24") {
        options_.mode = Output::Packed24;
      } else if (format == "fixed32") {
        options_.mode = Output::Fixed32;
      } else if (format != "pointcloud2") {
        throw std::runtime_error("Expected pointcloud2, fixed32 or packed24");
      }
      options_.resolution = declare_parameter<double>("resolution", 0.);
      if (!std::isfinite(options_.resolution) || options_.resolution < 0) {
        throw std::runtime_error("Invalid resolution");
      }
      auto prefix = declare_parameter<std::string>("prefix", "/restored");
      outputs_.resize(topics_.size());
      fixed_.resize(topics_.size());
      for (size_t i = 0; i < topics_.size(); ++i) {
        auto& topic = topics_[i];
        if (!selected_.empty() && std::find(selected_.begin(), selected_.end(), topic) == selected_.end()) {
          continue;
        }
        if (options_.mode == Output::PointCloud2) {
          outputs_[i] = create_publisher<Cloud>(prefix + topic, 5);
        } else {
          fixed_[i] = create_publisher<msg::FixedCloud>(prefix + topic, 5);
        }
      }
      subscriber_ =
          create_subscription<Bundle>(stream, 5, [this](Bundle::ConstSharedPtr b, const rclcpp::MessageInfo& info) {
            if (info.get_rmw_message_info().from_intra_process) {
              RCLCPP_INFO_ONCE(get_logger(), "Received intra-process Cloudini bundle");
            }
            restore(*b);
          });
    } else {
      throw std::runtime_error("Expected encode or decode");
    }
  }
};
}  // namespace cloudini_bundle
RCLCPP_COMPONENTS_REGISTER_NODE(cloudini_bundle::BundleNode)
