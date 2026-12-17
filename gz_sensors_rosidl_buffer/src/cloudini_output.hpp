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
//
// The point clouds' compressed twin, <cloud>/cloudini: the CPU cloudini encoder
// (cloudini_encoder.hpp) as a compression::Encoder, and the sink that publishes
// point_cloud_interfaces/CompressedPointCloud2 as point_cloud_transport's cloudini plugin.

#ifndef CLOUDINI_OUTPUT_HPP_
#define CLOUDINI_OUTPUT_HPP_

#include <string>
#include <vector>

#include "cloudini_encoder.hpp"
#include "compression.hpp"
#include "point_cloud_interfaces/msg/compressed_point_cloud2.hpp"
#include "rclcpp/rclcpp.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

/// The cloudini settings of a <compression> (resolution, compression, nonfinite).
CloudiniSettings cloudini_settings(const Settings & settings);

/// cloudini_lib on the CPU. In the gpu mode it reads Input::host_bytes(): the cloud copied
/// to the CPU in the worker thread.
class CloudiniCpuEncoder : public Encoder
{
public:
  explicit CloudiniCpuEncoder(const CloudiniSettings & settings)
  : encoder_(settings) {}
  std::string describe() const override {return encoder_.describe() + " (cpu)";}
  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override;

private:
  CloudiniEncoder encoder_;
};

/// point_cloud_interfaces/CompressedPointCloud2 on `<raw topic>/cloudini`: the raw cloud's
/// header, size, fields and steps, the payload as compressed_data, format "cloudini".
class CompressedCloudSink : public Sink
{
public:
  CompressedCloudSink(rclcpp::Node & node, const std::string & raw_topic, const rclcpp::QoS & qos);
  std::string topic() const override {return pub_->get_topic_name();}
  size_t subscribers() const override {return pub_->get_subscription_count();}
  void publish(const Input & in, std::vector<uint8_t> && payload, const std::string & format)
  override;

private:
  rclcpp::Publisher<point_cloud_interfaces::msg::CompressedPointCloud2>::SharedPtr pub_;
};

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer

#endif  // CLOUDINI_OUTPUT_HPP_
