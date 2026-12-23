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
// RosidlBufferSensors (rosidl_buffer_sensors.hpp; described in rosidl_buffer_sensors.cpp):
// the SDF <sensor>s of the world or of a model, which of them the plugin takes and their
// configuration.

#include "plugin/rosidl_buffer_sensors.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <sdf/Camera.hh>
#include <sdf/Element.hh>
#include <sdf/Lidar.hh>
#include <sdf/Sensor.hh>

#include "plugin/sensor_config.hpp"
#include "plugin/stereo_baselines.hpp"
#include "plugin/topic_names.hpp"

namespace gz_sensors_rosidl_buffer
{

namespace
{

/// The last part of the default topic of an SDF sensor, as gz-sim's RenderUtil names it
/// (an RGB-D camera: none).
const char * sdf_topic_suffix(SensorType type)
{
  switch (type) {
    case SensorType::kCamera:
    case SensorType::kThermalCamera:
    case SensorType::kWideAngleCamera:
      return "image";
    case SensorType::kDepthCamera:
      return "depth_image";
    case SensorType::kLidar:
      return "scan";
    case SensorType::kSegmentationCamera:
      return "segmentation";
    case SensorType::kBoundingBoxCamera:
      return "boundingbox";
    case SensorType::kRgbdCamera:
      return "";
  }
  return "";
}

/// An SDF sensor's <visibility_mask>, but SDF's default (every bit) as none: the sensor
/// keeps gz-rendering's default, which differs only in the bits gz-rendering keeps for
/// the GUI's selection visuals, and Ogre2Camera does not warn of its reserved bits.
std::optional<uint32_t> sdf_visibility_mask(uint32_t mask)
{
  if (mask == std::numeric_limits<uint32_t>::max()) {
    return std::nullopt;
  }
  return mask;
}

/// Whether `is` holds for an entity or for one it is in (its link, its model, ...).
template<typename PredicateT>
bool self_or_ancestor(
  const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e, PredicateT is)
{
  for (; e != gz::sim::kNullEntity; ) {
    if (is(e)) {
      return true;
    }
    auto parent = ecm.Component<gz::sim::components::ParentEntity>(e);
    e = parent ? parent->Data() : gz::sim::kNullEntity;
  }
  return false;
}

}  // namespace

std::string RosidlBufferSensors::scoped_name(
  const gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity)
{
  return gz::sim::removeParentScope(gz::sim::scopedName(entity, ecm, "::", false), "::");
}

void RosidlBufferSensors::check_thermal_resolution(Config & c)
{
  if (c.eight_bit && c.resolution < 1.0) {
    // As ThermalCameraSensor: 255 steps of 0.01 K would span 2.55 K only.
    gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": an L8 thermal camera needs a "
           << "resolution of at least 1 K; using 3 (0 to 765 K)\n";
    c.resolution = 3.0;
  }
}

bool RosidlBufferSensors::in_scope(
  const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e) const
{
  return scope_ == gz::sim::kNullEntity ||
         self_or_ancestor(ecm, e, [this](gz::sim::Entity in) {return in == scope_;});
}

bool RosidlBufferSensors::in_own_model(
  const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e)
{
  std::lock_guard<std::mutex> lock(models_mutex());
  return self_or_ancestor(ecm, e, [](gz::sim::Entity in) {return own_models().count(in) > 0;});
}

void RosidlBufferSensors::stereo_baselines(
  const gz::sim::EntityComponentManager & ecm,
  std::vector<std::pair<gz::sim::Entity, Config>> & found)
{
  stereo_.forget_if([&ecm](gz::sim::Entity link) {return !ecm.HasEntity(link);});
  std::vector<StereoCamera> cameras;
  std::vector<Config *> configs;  // of each of `cameras`
  for (auto & [e, c] : found) {
    if (c.type == SensorType::kLidar) {
      continue;
    }
    // The link find() took the sensor from.
    const auto * link = ecm.Component<gz::sim::components::ParentEntity>(e);
    cameras.push_back({link ? link->Data() : gz::sim::kNullEntity, c.pose.Pos().Y(), c.topic});
    configs.push_back(&c);
  }
  std::vector<size_t> late;
  for (const auto & b : stereo_.pair(cameras, &late)) {
    configs[b.camera]->has_baseline = true;
    configs[b.camera]->baseline = b.baseline;
  }
  for (const size_t camera : late) {
    gzwarn << "[gz_sensors_rosidl_buffer] SDF sensor " << configs[camera]->name
           << ": the stereo baseline of the right camera of its link, made earlier, is "
           << "not set\n";
  }
}

bool RosidlBufferSensors::sdf_config(
  const gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity, gz::sim::Entity link,
  const sdf::Sensor & sensor, SensorType type, Config & c) const
{
  c.type = type;
  // As gz-sim's RenderUtil names Gazebo's sensor (<model>::<link>::<sensor>, unique) and
  // SceneManager the link's visual (<model>::<link>, with any nested models).
  c.name = scoped_name(ecm, entity);
  c.parent = scoped_name(ecm, link);
  // In the link, resolved from the SDF pose and its relative_to by gz-sim.
  if (auto pose = ecm.Component<gz::sim::components::Pose>(entity)) {
    c.pose = pose->Data();
  }
  // As gz-sensors' Sensor: <frame_id>, the deprecated <gz_frame_id>, else the name.
  auto el = sensor.Element();
  c.frame_id = sensor.FrameId();
  if (c.frame_id.empty() && el && el->HasElement("gz_frame_id")) {
    c.frame_id = el->Get<std::string>("gz_frame_id");
  }
  c.publish_tf = c.frame_id.empty();
  c.compression = compression_;
  c.qos = qos_;
  // As Gazebo: 0 (SDF's default) updates at every simulation step.
  c.rate = sensor.UpdateRate();
  c.period_ns = period_of(c.rate);
  auto warn = [&c](const std::string & what) {
      gzwarn << "[gz_sensors_rosidl_buffer] SDF sensor " << c.name << ": " << what << "\n";
    };

  // The base topic, as gz-sim's RenderUtil (AddNewSensor): <topic>, relative to the
  // model's namespace, or /world/<world>/model/<model>/link/<link>/sensor/<name>/<suffix>
  // (an RGB-D camera: without suffix).
  const std::string suffix = sdf_topic_suffix(type);
  TopicNameOptions topic_options;
  topic_options.sdfElementName = "topic";
  topic_options.topicNamespace = scopedNamespace(ecm, entity);
  const std::string prefix = gz::sim::scopedName(entity, ecm);
  if (!suffix.empty()) {
    topic_options.defaultTopicPrefix = prefix;
    topic_options.defaultTopicSuffix = suffix;
  } else if (topic_options.topicNamespace.empty()) {
    topic_options.defaultTopicSuffix = prefix;
  } else if (topic_options.topicNamespace != "/") {
    const auto & ns = topic_options.topicNamespace;
    topic_options.defaultTopicSuffix = ns.front() == '/' ? ns : "/" + ns;
  }
  if (!el) {
    el = std::make_shared<sdf::Element>();
  }
  const std::string base = resolved_topic_name(el, topic_options);
  if (base.empty()) {
    warn("no valid topic");
    return false;
  }
  // The topics of each gz-sensors sensor, from the base one.
  auto topic = [&base](const std::string & s) {return ros_topic(base + s);};
  c.topic = topic("");
  if (type == SensorType::kRgbdCamera) {
    c.image_topic = topic("/image");
    c.depth_topic = topic("/depth_image");
    c.points_topic = topic("/points");
  } else if (type == SensorType::kBoundingBoxCamera) {
    c.boxes_topic = topic("");
    c.image_topic = topic("_image");
  } else if (type == SensorType::kLidar) {
    c.scan_topic = topic("");
    c.topic = topic("/points");
    c.laser_scan = true;
  } else if (type == SensorType::kDepthCamera) {
    c.points_topic = topic("/points");
  }

  if (type == SensorType::kLidar) {
    const sdf::Lidar * lidar = sensor.LidarSensor();
    if (!lidar) {
      warn("no <lidar> element");
      return false;
    }
    // As gz-sensors' GpuLidarSensor: a ray per sample.
    c.samples = static_cast<int>(lidar->HorizontalScanSamples());
    c.min_angle = lidar->HorizontalScanMinAngle().Radian();
    c.max_angle = lidar->HorizontalScanMaxAngle().Radian();
    c.vertical_samples = static_cast<int>(lidar->VerticalScanSamples());
    c.vertical_min = lidar->VerticalScanMinAngle().Radian();
    c.vertical_max = lidar->VerticalScanMaxAngle().Radian();
    c.visibility_mask = sdf_visibility_mask(lidar->VisibilityMask());
    c.near = lidar->RangeMin();
    c.far = lidar->RangeMax();
    if (lidar->HorizontalScanResolution() != 1.0 || lidar->VerticalScanResolution() != 1.0) {
      warn("<resolution> other than 1 is not applied (a ray per sample)");
    }
    if (lidar->Element()) {
      configure_noise(*lidar->Element(), c);
    }
    return true;
  }

  const sdf::Camera * cam = sensor.CameraSensor();
  if (!cam) {
    warn("no <camera> element");
    return false;
  }
  c.width = static_cast<int>(cam->ImageWidth());
  c.height = static_cast<int>(cam->ImageHeight());
  c.hfov = cam->HorizontalFov().Radian();
  c.visibility_mask = sdf_visibility_mask(cam->VisibilityMask());
  c.near = cam->NearClip();
  c.far = cam->FarClip();
  // As the plugin's elements: Gazebo's camera takes <anti_aliasing>, its other sensors
  // their own.
  c.anti_aliasing = type == SensorType::kCamera ? static_cast<int>(cam->AntiAliasingValue()) :
    default_anti_aliasing(type);
  if (cam->Element()) {
    configure_noise(*cam->Element(), c);
    // <intrinsics> and <projection> (the projection, and CameraInfo); a wide angle
    // camera's mapping.
    if (cam->Element()->HasElement("lens")) {
      c.lens = cam->Element()->FindElement("lens");
      c.env_texture_size = c.lens->Get<int>("env_texture_size", c.env_texture_size).first;
    }
  }
  // CameraInfo, as gz-sim (<camera_info_topic>, relative to the namespace) and
  // gz-sensors: RGB-D and segmentation cameras under their base topic, the others next
  // to it (its last part replaced).
  const std::string info = cam->CameraInfoTopic();
  std::string info_base;
  if (!info.empty() && info != "__default__" && cam->Element()) {
    TopicNameOptions info_options;
    info_options.sdfElementName = "camera_info_topic";
    info_options.topicNamespace = topic_options.topicNamespace;
    info_base = resolved_topic_name(cam->Element(), info_options);
  }
  if (!info_base.empty()) {
    c.info_topic = ros_topic(info_base);
  } else if (type == SensorType::kRgbdCamera || type == SensorType::kSegmentationCamera) {
    c.info_topic = topic("/camera_info");
  } else {
    c.info_topic = ros_topic(base.substr(0, base.rfind('/')) + "/camera_info");
  }
  if (cam->DistortionK1() != 0 || cam->DistortionK2() != 0 || cam->DistortionK3() != 0 ||
    cam->DistortionP1() != 0 || cam->DistortionP2() != 0)
  {
    warn("<distortion> is not applied");
  }
  if (cam->Triggered()) {
    warn("<triggered> is not supported: it publishes at its rate");
  }
  // The depth's own range, as gz-sensors' RGB-D and depth cameras take it; where
  // gz-rendering's depth camera has none (gz-rendering 10), not applied.
  if (cam->HasDepthCamera() &&
    (type == SensorType::kRgbdCamera || type == SensorType::kDepthCamera))
  {
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_DEPTH_CLIP
    if (cam->HasDepthNearClip()) {
      c.depth_near = cam->DepthNearClip();
    }
    if (cam->HasDepthFarClip()) {
      c.depth_far = cam->DepthFarClip();
    }
#else
    if (cam->HasDepthNearClip() || cam->HasDepthFarClip()) {
      warn("<depth_camera><clip> is not applied with this gz-rendering (the depth is "
        "clipped at <clip>)");
    }
#endif
  }
  if (type == SensorType::kCamera && cam->PixelFormat() != sdf::PixelFormatType::RGB_INT8) {
    warn("image format " + cam->PixelFormatStr() + " is not supported: it publishes rgb8");
  }
  if (type == SensorType::kSegmentationCamera && cam->HasSegmentationType() &&
    !panoptic_of(cam->SegmentationType(), c.panoptic))
  {
    warn("unknown segmentation_type " + cam->SegmentationType());
    return false;
  }
  if (type == SensorType::kBoundingBoxCamera && cam->HasBoundingBoxType() &&
    !box_type_of(cam->BoundingBoxType(), c.box_type))
  {
    warn("unknown box_type " + cam->BoundingBoxType());
    return false;
  }
  if (type == SensorType::kThermalCamera) {
    // As ThermalCameraSensor: L8 or else L16; the resolution and the temperature range
    // of gz-sim's ThermalSensor system, if the sensor has it.
    c.eight_bit = cam->PixelFormat() == sdf::PixelFormatType::L_INT8;
    c.resolution = 0.01;
    for (auto p = el->FindElement("plugin"); p; p = p->GetNextElement("plugin")) {
      const auto file = p->Get<std::string>("filename");
      const auto name = p->Get<std::string>("name");
      if (file.find("thermal-sensor") != std::string::npos ||
        name.find("ThermalSensor") != std::string::npos)
      {
        c.resolution = p->Get<double>("resolution", c.resolution).first;
        c.min_temp = p->Get<double>("min_temp", c.min_temp).first;
        c.max_temp = p->Get<double>("max_temp", c.max_temp).first;
      }
    }
    check_thermal_resolution(c);
    c.ambient = ambient_;
    c.ambient_range = ambient_range_of(c, gradient_);
  }
  return true;
}

}  // namespace gz_sensors_rosidl_buffer
