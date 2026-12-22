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

#include "plugin/sensor_config.hpp"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <exception>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"

namespace gz_sensors_rosidl_buffer
{

const char * to_string(SensorType type)
{
  switch (type) {
    case SensorType::kCamera:
      return "camera";
    case SensorType::kRgbdCamera:
      return "rgbd_camera";
    case SensorType::kDepthCamera:
      return "depth_camera";
    case SensorType::kWideAngleCamera:
      return "wide_angle_camera";
    case SensorType::kLidar:
      return "lidar";
    case SensorType::kThermalCamera:
      return "thermal_camera";
    case SensorType::kSegmentationCamera:
      return "segmentation_camera";
    case SensorType::kBoundingBoxCamera:
      return "bounding_box_camera";
  }
  return "";
}

const char * to_string(Mode mode)
{
  switch (mode) {
    case Mode::kCpu:
      return "cpu";
    case Mode::kGpu:
      return "gpu";
  }
  return "";
}

bool sensor_type_of(const std::string & name, SensorType & type)
{
  for (const SensorType t : kSensorTypes) {
    if (name == to_string(t)) {
      type = t;
      return true;
    }
  }
  return false;
}

bool mode_of(const std::string & name, Mode & mode)
{
  for (const Mode m : {Mode::kCpu, Mode::kGpu}) {
    if (name == to_string(m)) {
      mode = m;
      return true;
    }
  }
  return false;
}

bool qos_from(int depth, const std::string & reliability, Qos & qos, std::string & error)
{
  if (depth < 1) {
    error = "the <depth> of <qos> must be at least 1 (" + std::to_string(depth) + ")";
    return false;
  }
  if (reliability != "reliable" && reliability != "best_effort") {
    error = "the <reliability> of <qos> must be reliable or best_effort, not [" +
      reliability + "]";
    return false;
  }
  qos.depth = depth;
  qos.reliable = reliability == "reliable";
  return true;
}

bool read_qos(const sdf::Element & parent, const Qos & defaults, Qos & qos, std::string & error)
{
  qos = defaults;
  const auto el = parent.FindElement("qos");
  if (!el) {
    return true;
  }
  return qos_from(
    el->Get<int>("depth", defaults.depth).first,
    el->Get<std::string>("reliability", defaults.reliable ? "reliable" : "best_effort").first,
    qos, error);
}

std::vector<std::string> unknown_qos_elements(const sdf::Element & parent)
{
  std::vector<std::string> unknown;
  const auto qos = parent.FindElement("qos");
  for (auto el = qos ? qos->GetFirstElement() : nullptr; el; el = el->GetNextElement()) {
    if (el->GetName() != "depth" && el->GetName() != "reliability") {
      unknown.push_back(el->GetName());
    }
  }
  return unknown;
}

rclcpp::QoS ros_qos(const Qos & qos)
{
  rclcpp::QoS ros(rclcpp::KeepLast(static_cast<size_t>(qos.depth)));
  return qos.reliable ? ros.reliable() : ros.best_effort();
}

int64_t to_ns(const std::chrono::steady_clock::duration & t)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(t).count();
}

int64_t period_of(double rate)
{
  if (!(rate > 0.0)) {
    return 0;
  }
  return std::max<int64_t>(1, std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::duration<double>(1.0 / rate)).count());
}

int64_t slot_of(int64_t t, int64_t origin, int64_t period)
{
  return period > 0 ? (t - origin) / period : t - origin;
}

int64_t next_due(int64_t t, int64_t origin, int64_t period)
{
  return period > 0 ? origin + (slot_of(t, origin, period) + 1) * period : t + 1;
}

bool box_type_of(const std::string & box, gz::rendering::BoundingBoxType & type)
{
  if (box == "full_2d" || box == "full_box_2d") {
    type = gz::rendering::BoundingBoxType::BBT_FULLBOX2D;
  } else if (box == "2d" || box == "visible_2d" || box == "visible_box_2d") {
    type = gz::rendering::BoundingBoxType::BBT_VISIBLEBOX2D;
  } else if (box == "3d") {
    type = gz::rendering::BoundingBoxType::BBT_BOX3D;
  } else {
    return false;
  }
  return true;
}

bool panoptic_of(std::string seg, bool & panoptic)
{
  std::transform(seg.begin(), seg.end(), seg.begin(), ::tolower);
  panoptic = seg != "semantic";
  return seg == "semantic" || seg == "panoptic" || seg == "instance";
}

bool visibility_mask_of(const std::string & text, uint32_t & mask)
{
  const bool hex = text.size() > 2 && text[0] == '0' && (text[1] == 'x' || text[1] == 'X');
  const size_t first = hex ? 2 : 0;
  if (text.size() == first) {
    return false;
  }
  uint64_t value = 0;
  for (size_t i = first; i < text.size(); ++i) {
    const auto ch = static_cast<unsigned char>(text[i]);
    if (hex ? !std::isxdigit(ch) : !std::isdigit(ch)) {
      return false;
    }
    const int digit = std::isdigit(ch) ? ch - '0' : std::tolower(ch) - 'a' + 10;
    value = value * (hex ? 16 : 10) + digit;
    if (value > std::numeric_limits<uint32_t>::max()) {
      return false;
    }
  }
  mask = static_cast<uint32_t>(value);
  return true;
}

bool applies_visibility_mask(SensorType type)
{
  return type != SensorType::kDepthCamera && type != SensorType::kRgbdCamera &&
         type != SensorType::kThermalCamera && type != SensorType::kSegmentationCamera;
}

int default_anti_aliasing(SensorType type)
{
  return type == SensorType::kCamera ? 4 : type == SensorType::kBoundingBoxCamera ? 0 : 2;
}

double ambient_range_of(const Config & c, double gradient)
{
  const double vfov = 2.0 * std::atan(std::tan(c.hfov / 2.0) * c.height / c.width);
  return std::fabs(gradient * std::tan(vfov / 2.0) * c.far * 2.0);
}

std::string ros_topic(const std::string & topic)
{
  std::string out;
  for (size_t i = 0; i < topic.size(); ++i) {
    const char ch = topic[i];
    if (ch == '/' && (out.empty() || out.back() != '/')) {
      out += ch;
    } else if (ch != '/') {
      if (std::isdigit(static_cast<unsigned char>(ch)) && (out.empty() || out.back() == '/')) {
        out += '_';
      }
      out += std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' ? ch : '_';
    }
  }
  while (out.size() > 1 && out.back() == '/') {
    out.pop_back();
  }
  return out.empty() || out.front() != '/' ? "/" + out : out;
}

std::string default_info_topic(const Config & c)
{
  std::string base;
  if (c.type == SensorType::kSegmentationCamera) {
    base = c.topic;
  } else if (c.type == SensorType::kRgbdCamera || c.type == SensorType::kBoundingBoxCamera) {
    base = "/" + c.name;  // their outputs are /<name>/...
  } else {
    base = c.topic.substr(0, c.topic.rfind('/'));
  }
  return base + "/camera_info";
}

gz::math::Matrix4d projection_matrix(
  double width, double height, double fx, double fy, double cx, double cy, double s,
  double near, double far)
{
  const double iw = 1.0 / width, ih = 1.0 / height, id = 1.0 / (far - near);
  const gz::math::Matrix4d ndc(
    2.0 * iw, 0.0, 0.0, -width * iw,
    0.0, 2.0 * ih, 0.0, -height * ih,
    0.0, 0.0, -2.0 * id, -(far + near) * id,
    0.0, 0.0, 0.0, 1.0);
  const gz::math::Matrix4d perspective(
    fx, s, -cx, 0.0,
    0.0, fy, -(height - cy), 0.0,
    0.0, 0.0, near + far, near * far,
    0.0, 0.0, -1.0, 0.0);
  return ndc * perspective;
}

const std::string & frame_of(const Config & c)
{
  return c.frame_id.empty() ? c.name : c.frame_id;
}

std::string link_frame(const std::string & parent)
{
  const size_t scope = parent.rfind("::");
  return scope == std::string::npos ? parent : parent.substr(scope + 2);
}

std::vector<std::string> topics_of(const Config & c)
{
  std::vector<std::string> topics;
  if (c.type == SensorType::kLidar) {
    topics.push_back(c.topic);
    if (c.laser_scan) {
      topics.push_back(c.scan_topic);
    }
    return topics;
  }
  switch (c.type) {
    case SensorType::kRgbdCamera:
      topics = {c.image_topic, c.depth_topic};
      break;
    case SensorType::kBoundingBoxCamera:
      topics = {c.image_topic, c.boxes_topic};
      break;
    case SensorType::kSegmentationCamera:
      topics = {c.topic + "/colored_map", c.topic + "/labels_map"};
      break;
    case SensorType::kCamera:
    case SensorType::kDepthCamera:
    case SensorType::kWideAngleCamera:
    case SensorType::kThermalCamera:
    case SensorType::kLidar:  // returned above
      topics = {c.topic};
      break;
  }
  if (c.points && (c.type == SensorType::kRgbdCamera || c.type == SensorType::kDepthCamera)) {
    topics.push_back(c.points_topic);
  }
  topics.push_back(c.info_topic);
  return topics;
}

std::string invalid_reason(const Config & c, Mode mode, Storage storage)
{
  if (c.name.empty()) {
    return "a sensor needs a name";
  }
  if (c.qos.depth < 1) {
    return "the <depth> of <qos> must be at least 1 (" + std::to_string(c.qos.depth) + ")";
  }
  const bool lidar = c.type == SensorType::kLidar;
  // The comparisons are false for NaN too.
  if (lidar) {
    if (c.samples < 1 || c.vertical_samples < 1) {
      return "samples and vertical_samples must be at least 1 (" + std::to_string(c.samples) +
             " x " + std::to_string(c.vertical_samples) + ")";
    }
    if (!(c.near >= 0.0) || !(c.far > c.near) || !std::isfinite(c.far)) {
      return "the range must be 0 <= near < far (near " + std::to_string(c.near) + ", far " +
             std::to_string(c.far) + ")";
    }
  } else {
    if (c.width < 1 || c.height < 1) {
      return "width and height must be at least 1 (" + std::to_string(c.width) + " x " +
             std::to_string(c.height) + ")";
    }
    if (!(c.near > 0.0) || !(c.far > c.near) || !std::isfinite(c.far)) {
      return "the clip planes must be 0 < near < far (near " + std::to_string(c.near) +
             ", far " + std::to_string(c.far) + ")";
    }
    if (!(c.hfov > 0.0) || !std::isfinite(c.hfov)) {
      return "horizontal_fov must be positive (" + std::to_string(c.hfov) + ")";
    }
    // A pinhole projection has no field of view of 180 degrees or more (its focal length
    // is width / (2 tan(hfov / 2))); a wide angle camera's lens does.
    if (c.type != SensorType::kWideAngleCamera && !(c.hfov < M_PI)) {
      return "horizontal_fov must be less than pi (" + std::to_string(c.hfov) +
             "): a wide_angle_camera has more";
    }
    if (c.type == SensorType::kThermalCamera && !(c.resolution > 0.0)) {
      return "resolution must be positive (" + std::to_string(c.resolution) + ")";
    }
    if (c.type == SensorType::kWideAngleCamera && c.env_texture_size < 1) {
      return "env_texture_size must be at least 1 (" + std::to_string(c.env_texture_size) + ")";
    }
  }
  for (const auto & topic : topics_of(c)) {
    try {
      // What the node does with the name of a publisher; "/" is the plugin node's namespace.
      rclcpp::expand_topic_or_service_name(topic, "node", "/");
    } catch (const std::exception & e) {
      return "[" + topic + "] is not a ROS topic name (" + e.what() + ")";
    }
  }
  if (mode != Mode::kGpu) {
    return "";
  }
  // Bytes per pixel of a camera's narrowest output: an rgbd_camera's rgb8 rows decide over
  // its depth and points rows (4 and 16 bytes a pixel).
  const int pixel_bytes = c.type == SensorType::kThermalCamera ? (c.eight_bit ? 1 : 2) :
    c.type == SensorType::kDepthCamera ? 4 : 3;
  if (!lidar && (c.width * pixel_bytes) % 4 != 0) {
    return "in the gpu mode width * " + std::to_string(pixel_bytes) +
           " (bytes per pixel) must be a multiple of 4";
  }
  const int row_bytes = lidar ? c.samples * 24 : c.width * pixel_bytes;
  if (storage == Storage::kQc && row_bytes % 64 != 0) {
    return "with qc storage a row must be a multiple of 64 bytes (" +
           std::to_string(row_bytes) + "): use a width that is a multiple of " +
           std::to_string(64 / std::gcd(64, pixel_bytes)) +
           " pixels, or a multiple of 8 lidar samples";
  }
  return "";
}

}  // namespace gz_sensors_rosidl_buffer
