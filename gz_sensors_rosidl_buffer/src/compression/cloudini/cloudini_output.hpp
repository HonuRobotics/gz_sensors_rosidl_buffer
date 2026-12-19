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
// (cloudini_encoder.hpp) and the GPU one (cloudini_gpu.hpp, builds with cuda_buffer and a
// CUDA compiler) as compression::Encoders, and the sink that publishes
// point_cloud_interfaces/CompressedPointCloud2 as point_cloud_transport's cloudini plugin.
// Both encoders write the same format and decode to the same values.

#ifndef COMPRESSION__CLOUDINI__CLOUDINI_OUTPUT_HPP_
#define COMPRESSION__CLOUDINI__CLOUDINI_OUTPUT_HPP_

#include <string>
#include <vector>

#include "compression/cloudini/cloudini_encoder.hpp"
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CLOUDINI_GPU
#include "compression/cloudini/gpu/cloudini_gpu.hpp"
#endif
#include "compression/compression.hpp"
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
  /// An encoder with these settings.
  explicit CloudiniCpuEncoder(const CloudiniSettings & settings)
  : encoder_(settings) {}
  std::string describe() const override {return encoder_.describe() + " (cpu)";}
  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override;

private:
  CloudiniEncoder encoder_;
};

/// Whether this build has the GPU cloudini encoder.
bool have_cloudini_gpu();

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CLOUDINI_GPU
/// cloudini with stage 1 on the GPU, reading the cloud's cuda_buffer in place (a ReadHandle
/// on the encoder's stream waits on the producer's event); only stage 1's output is copied
/// to the CPU, where ZSTD / LZ4 run. A cloud in another backend, or of a layout the GPU
/// encoder does not take (CloudiniGpuEncoder::supports), goes to the CPU encoder (logged
/// once).
class CloudiniGpuOutputEncoder : public Encoder
{
public:
  explicit CloudiniGpuOutputEncoder(const CloudiniSettings & settings)
  : gpu_(settings), cpu_(settings) {}
  std::string describe() const override {return gpu_.describe() + " (gpu stage 1)";}
  bool device_input() const override {return true;}
  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override;
  size_t copied_to_host() const override {return copied_;}

private:
  CloudiniGpuEncoder gpu_;
  CloudiniEncoder cpu_;
  bool logged_fallback_ = false;
  size_t copied_ = 0;
};
#endif

/// point_cloud_interfaces/CompressedPointCloud2 on `<raw topic>/cloudini`: the raw cloud's
/// header, size, fields and steps, the payload as compressed_data, format "cloudini".
class CompressedCloudSink : public Sink
{
public:
  /// Publishes on <raw_topic>/cloudini with `qos`.
  CompressedCloudSink(rclcpp::Node & node, const std::string & raw_topic, const rclcpp::QoS & qos);
  /// See Sink.
  std::string topic() const override {return pub_->get_topic_name();}
  /// See Sink.
  size_t subscribers() const override {return pub_->get_subscription_count();}
  void publish(const Input & in, std::vector<uint8_t> && payload, const std::string & format)
  override;

private:
  rclcpp::Publisher<point_cloud_interfaces::msg::CompressedPointCloud2>::SharedPtr pub_;
};

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__CLOUDINI__CLOUDINI_OUTPUT_HPP_
