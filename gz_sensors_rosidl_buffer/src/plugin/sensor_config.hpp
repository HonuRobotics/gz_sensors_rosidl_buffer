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
// What a sensor of the system is asked to be (Config, from a plugin element or an SDF
// <sensor>) and what follows from it without rendering anything: when it renders, its
// topics and frames, whether it can be made, its projection. Apart from the system itself
// so that it is tested on its own (test/plugin/test_sensor_config.cpp).

#ifndef PLUGIN__SENSOR_CONFIG_HPP_
#define PLUGIN__SENSOR_CONFIG_HPP_

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <sdf/Element.hh>

#include "compression/compression.hpp"
#include "rclcpp/qos.hpp"
#include "storage.hpp"

namespace gz_sensors_rosidl_buffer
{

/// The kinds of sensor: the names of their elements in the plugin's (see to_string).
enum class SensorType
{
  kCamera,
  kRgbdCamera,
  kDepthCamera,
  kWideAngleCamera,
  kLidar,
  kThermalCamera,
  kSegmentationCamera,
  kBoundingBoxCamera,
};

/// Every kind, in the order the plugin reads their elements (and so makes their sensors).
inline constexpr std::array<SensorType, 8> kSensorTypes = {
  SensorType::kCamera, SensorType::kRgbdCamera, SensorType::kDepthCamera,
  SensorType::kWideAngleCamera, SensorType::kLidar, SensorType::kThermalCamera,
  SensorType::kSegmentationCamera, SensorType::kBoundingBoxCamera};

/// <mode>: where a message's data is when it is published.
enum class Mode
{
  kCpu,  ///< Read back to CPU memory.
  kGpu,  ///< Converted on the GPU into accelerator memory (see Storage).
};

/// The name of a kind of sensor as its element, the logs and the messages spell it
/// ("rgbd_camera") and of a mode ("cpu", "gpu"): the one place that spells them (a
/// storage's: storage.hpp).
const char * to_string(SensorType type);
const char * to_string(Mode mode);

/// The kind or mode of a name as to_string spells it (case sensitive); false, and the
/// value left as it was, if there is none.
bool sensor_type_of(const std::string & name, SensorType & type);
bool mode_of(const std::string & name, Mode & mode);

/// The QoS of a sensor's publishers (<qos>): its images, clouds, scans, boxes, CameraInfo
/// and their compressed twins. The history is the last `depth` messages; the rest is
/// rclcpp's default (volatile).
struct Qos
{
  int depth = 3;  // <depth>, at least 1
  bool reliable = true;  // <reliability>: reliable | best_effort
};

/// A <qos>'s values into `qos`: false, with the reason in `error` and `qos` as it was, if
/// the depth is less than 1 or the reliability is not `reliable` or `best_effort`.
bool qos_from(int depth, const std::string & reliability, Qos & qos, std::string & error);

/// The <qos> of an element (the plugin's, or a sensor's), `defaults` for what it does not
/// say and if it has none; false as qos_from, with `qos` then the defaults.
bool read_qos(const sdf::Element & parent, const Qos & defaults, Qos & qos, std::string & error);

/// The elements of an element's <qos> that are not known (anything but <depth> and
/// <reliability>, e.g. a <durability>): they do nothing, which the user should be told,
/// since a QoS that is not the one expected is hard to see from the subscriber's side.
std::vector<std::string> unknown_qos_elements(const sdf::Element & parent);

/// The rclcpp QoS of a Qos: the one place that makes it.
rclcpp::QoS ros_qos(const Qos & qos);

/// Simulation time in nanoseconds.
int64_t to_ns(const std::chrono::steady_clock::duration & t);

/// The period of a rate as gz-sensors' Sensor computes it: 1 / rate truncated to the
/// clock's ticks (nanoseconds), at least one. 0 for a rate of 0 or less: as in SDF, the
/// sensor then updates at every simulation step.
int64_t period_of(double rate);

/// The period a sim time `t` is in, counted from `origin`. A sensor renders at the first
/// time of each period: the same times as gz-sensors' Sensor::Update, whose
/// nextUpdateTime starts at the origin (0, or the time of a reset) and advances by whole
/// periods, catching up to the current time. Rates that do not divide the step (7 Hz
/// with 1 ms steps) still give `rate` frames per sim second, each at the first step of
/// its period, never drifting.
int64_t slot_of(int64_t t, int64_t origin, int64_t period);

/// The start of the period after the one `t` is in: when the sensor is due again.
int64_t next_due(int64_t t, int64_t origin, int64_t period);

/// A sensor as configured: by an element of the plugin, or by an SDF <sensor>.
struct Config
{
  SensorType type = SensorType::kCamera;
  std::string name;
  std::string parent;  // <model>::<link>, empty: the world
  gz::math::Pose3d pose;
  // The frame_id of the messages, the name if empty; publish_tf: the pose from the parent
  // link's frame to it in /tf_static (an SDF sensor with its own <frame_id> has it in the
  // robot's TF tree already).
  std::string frame_id;
  bool publish_tf = true;
  double rate = 30.0;  // <update_rate>, Hz; the plugin's <rate> by default
  int64_t period_ns = 0;  // of `rate`, see period_of
  int width = 1280, height = 720;  // pixels (cameras)
  double hfov = 1.5, near = 0.1, far = 30.0;  // radians; meters (a lidar's range too)
  // rgbd_camera, depth_camera: the depth's own range (an SDF sensor's
  // <depth_camera><clip>), m; 0 for none, the depth then clipped at near and far. As
  // gz-sensors, what lies outside is marked so by gz-rendering's depth camera.
  double depth_near = 0.0, depth_far = 0.0;
  int anti_aliasing = 4;  // samples; see default_anti_aliasing
  // What it sees, as SDF's <visibility_mask>: the visuals whose <visibility_flags> share a
  // bit with it. None: gz-rendering's default (GZ_VISIBILITY_ALL), as before masks.
  std::optional<uint32_t> visibility_mask;
  bool points = true;  // rgbd_camera, depth_camera: also publish the point cloud
  // camera, depth_camera, wide_angle_camera, thermal_camera: the image; lidar: the points;
  // segmentation_camera: the base of its two topics.
  std::string topic;
  // rgbd_camera: image, depth and points; depth_camera: points; bounding_box_camera: image
  // and boxes.
  std::string image_topic, depth_topic, points_topic, boxes_topic;
  std::string info_topic;  // cameras: sensor_msgs/CameraInfo
  // An SDF camera's stereo baseline, as Gazebo's Sensors system sets it (P's tx).
  bool has_baseline = false;
  double baseline = 0;
  bool panoptic = false;  // segmentation_camera
  // bounding_box_camera
  gz::rendering::BoundingBoxType box_type = gz::rendering::BoundingBoxType::BBT_VISIBLEBOX2D;
  // lidar
  int samples = 1800, vertical_samples = 1;
  double min_angle = -M_PI, max_angle = M_PI, vertical_min = 0, vertical_max = 0;  // radians
  bool laser_scan = false;
  std::string scan_topic;
  // Cameras: the <lens> element (wide_angle_camera: its mapping; the others: <intrinsics>
  // and <projection>); a wide angle camera's cube map face size, gz-rendering's default
  sdf::ElementConstPtr lens;
  int env_texture_size = 512;
  // thermal_camera
  bool eight_bit = false;  // L8, else L16
  double resolution = 0.01, ambient = 288.15, ambient_range = 0;  // Kelvin (per unit)
  double min_temp = -std::numeric_limits<double>::infinity();
  double max_temp = std::numeric_limits<double>::infinity();
  // <noise>, Gaussian: camera, rgbd_camera, depth_camera (a render pass), lidar (ranges;
  // with the bias, sampled once, and the precision)
  bool noise = false;
  double noise_mean = 0, noise_stddev = 0, noise_bias = 0, noise_precision = 0;
  // <compression>: the compressed twins of its image and point cloud outputs.
  compression::Settings compression;
  // <qos> of its publishers; the plugin's by default.
  Qos qos;
};

/// A <box_type> as gz-sensors' BoundingBoxCameraSensor reads it; false if unknown.
bool box_type_of(const std::string & box, gz::rendering::BoundingBoxType & type);

/// A <segmentation_type>: false if unknown, else whether it is panoptic (or instance).
bool panoptic_of(std::string seg, bool & panoptic);

/// A <visibility_mask>: a number from 0 to 4294967295, decimal or hexadecimal after 0x;
/// false if it is not one.
bool visibility_mask_of(const std::string & text, uint32_t & mask);

/// Whether gz-rendering's sensor of a kind applies its visibility mask. Its depth camera
/// (so the depth and RGB-D cameras), thermal camera and segmentation camera render every
/// visual whatever their mask, and so do Gazebo's own sensors of those kinds. (Its bounding
/// box camera applies it to the boxes since gz-rendering pull request 1434.)
bool applies_visibility_mask(SensorType type);

/// The anti-aliasing of the camera of a kind of sensor when it gives none, as Gazebo's
/// sensors have it: a camera 4, the bounding box sensor's camera none, the others 2.
int default_anti_aliasing(SensorType type);

/// The ambient temperature range of a thermal camera, as Gazebo's Sensors system computes
/// it: the atmosphere's gradient over the height the camera sees at its far plane.
double ambient_range_of(const Config & c, double gradient);

/// A gz-transport topic as a ROS 2 topic name: Gazebo allows characters (`-`, `.`, ...)
/// and tokens starting with a digit that ROS does not; those become `_`, or get one.
std::string ros_topic(const std::string & topic);

/// Where a camera's CameraInfo goes by default, as gz-sensors advertises it: next to the
/// image (CameraSensor::AdvertiseInfo: the image topic's last part replaced), or, for the
/// sensors whose topic is the base of theirs (RGB-D, segmentation), under it.
std::string default_info_topic(const Config & c);

/// gz-sensors' buildProjectionMatrix (CameraSensorUtil): the OpenGL projection of a
/// pinhole camera with these intrinsics. Computed as it does, to the last bit.
gz::math::Matrix4d projection_matrix(
  double width, double height, double fx, double fy, double cx, double cy, double s,
  double near, double far);

/// The frame_id of a sensor's messages.
const std::string & frame_of(const Config & c);

/// The TF frame of a sensor's parent: the link's name alone, the last part of the scoped
/// `<model>::<link>` (the whole of a parent with no `::`), as robot_state_publisher names
/// a URDF's links.
std::string link_frame(const std::string & parent);

/// The topics a sensor publishes on (not the compressed twins, which are under these).
std::vector<std::string> topics_of(const Config & c);

/// Why a sensor cannot be made as configured, empty if it can: no name; a <qos> depth
/// under 1; a size, range or count that is not positive; a field of view of pi or more
/// (but a wide angle camera's); a topic that is not a ROS name (as the node that would
/// publish it checks it); and, in the gpu mode (with its `storage`), rows the GPU
/// conversion cannot write: it writes 4 bytes at a time, and qc storage is imported into GL
/// as a dma-buf, which takes rows of a multiple of 64 bytes.
std::string invalid_reason(const Config & c, Mode mode, Storage storage);

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__SENSOR_CONFIG_HPP_
