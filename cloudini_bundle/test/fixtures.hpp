#pragma once
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <source_location>

#include "codec.hpp"
using namespace cloudini_bundle;
inline void check(bool ok, std::source_location loc = std::source_location::current()) {
  if (!ok) {
    throw std::runtime_error("roundtrip check failed at line " + std::to_string(loc.line()));
  }
}

inline auto readCloud(const char* path) {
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
template <class Message>
size_t wire(const Message& b) {
  rclcpp::SerializedMessage out;
  rclcpp::Serialization<Message>().serialize_message(&b, &out);
  return out.size();
}
