// Copyright 2026 Honu Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "cloudini_output.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

CloudiniSettings cloudini_settings(const Settings & settings)
{
  // read_settings() only lets valid values through.
  CloudiniSettings c;
  c.resolution = static_cast<float>(settings.cloudini_resolution);
  parse_cloudini_compression(settings.cloudini_compression, c);
  parse_cloudini_nonfinite(settings.nonfinite, c);
  return c;
}

void CloudiniCpuEncoder::encode(const Input & in, std::vector<uint8_t> & out, std::string & format)
{
  if (!in.cloud) {
    throw std::runtime_error("cloudini encodes point clouds only");
  }
  const auto & c = *in.cloud;
  if (in.size() < size_t(c.point_step) * c.width * c.height) {
    throw std::runtime_error("point cloud data smaller than its size");
  }
  encoder_.encode(c, in.host_bytes(), out);
  format = "cloudini";
}

CompressedCloudSink::CompressedCloudSink(
  rclcpp::Node & node, const std::string & raw_topic, const rclcpp::QoS & qos)
: pub_(node.create_publisher<point_cloud_interfaces::msg::CompressedPointCloud2>(
      raw_topic + "/cloudini", qos))
{
}

void CompressedCloudSink::publish(
  const Input & in, std::vector<uint8_t> && payload, const std::string & format)
{
  auto msg = std::make_unique<point_cloud_interfaces::msg::CompressedPointCloud2>();
  CloudiniEncoder::fill(*in.cloud, *msg);
  msg->format = format;
  msg->compressed_data = rosidl::Buffer<uint8_t>(std::move(payload));
  pub_->publish(std::move(msg));
}

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer
