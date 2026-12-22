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
// What follows from a sensor's configuration without rendering: its schedule, topics and
// frames, its projection, and whether it can be made at all.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "plugin/sensor_config.hpp"

using gz_sensors_rosidl_buffer::Config;
using gz_sensors_rosidl_buffer::invalid_reason;
using gz_sensors_rosidl_buffer::kSensorTypes;
using gz_sensors_rosidl_buffer::link_frame;
using gz_sensors_rosidl_buffer::Mode;
using gz_sensors_rosidl_buffer::mode_of;
using gz_sensors_rosidl_buffer::next_due;
using gz_sensors_rosidl_buffer::period_of;
using gz_sensors_rosidl_buffer::ros_topic;
using gz_sensors_rosidl_buffer::sensor_type_of;
using gz_sensors_rosidl_buffer::SensorType;
using gz_sensors_rosidl_buffer::slot_of;
using gz_sensors_rosidl_buffer::Storage;
using gz_sensors_rosidl_buffer::storage_of;
using gz_sensors_rosidl_buffer::to_string;
using gz_sensors_rosidl_buffer::topics_of;

namespace
{

/// A sensor of `type` as the plugin fills in the topics of its element <type name="s">.
Config config(SensorType type, const std::string & name = "s")
{
  Config c;
  c.type = type;
  c.name = name;
  const std::string base = "/" + name;
  c.topic = base + (type == SensorType::kLidar ? "/points" :
    type == SensorType::kDepthCamera ? "/depth" :
    type == SensorType::kSegmentationCamera ? "" : "/image");
  c.image_topic = base + "/image";
  c.depth_topic = base + "/depth";
  c.points_topic = base + "/points";
  c.boxes_topic = base + "/boxes";
  c.scan_topic = base + "/scan";
  if (type != SensorType::kLidar) {
    c.info_topic = gz_sensors_rosidl_buffer::default_info_topic(c);
  }
  return c;
}

bool has(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

}  // namespace

TEST(SensorConfig, PeriodAsGzSensors)
{
  EXPECT_EQ(33333333, period_of(30.0));  // truncated, as std::chrono does
  EXPECT_EQ(100000000, period_of(10.0));
  EXPECT_EQ(1, period_of(1e12));  // at least a tick
  EXPECT_EQ(0, period_of(0.0));   // every step
  EXPECT_EQ(0, period_of(-5.0));
  EXPECT_EQ(0, period_of(std::nan("")));
  EXPECT_EQ(1500000000, gz_sensors_rosidl_buffer::to_ns(std::chrono::milliseconds(1500)));
}

TEST(SensorConfig, OneFramePerPeriodFromTheOrigin)
{
  const int64_t period = period_of(10.0);
  EXPECT_EQ(0, slot_of(0, 0, period));
  EXPECT_EQ(0, slot_of(99999999, 0, period));
  EXPECT_EQ(1, slot_of(100000000, 0, period));
  // After a reset at 250 ms the periods start there.
  EXPECT_EQ(0, slot_of(250000000, 250000000, period));
  EXPECT_EQ(1, slot_of(350000000, 250000000, period));
  // No period: a slot per nanosecond, so every step is a new one.
  EXPECT_NE(slot_of(1000000, 0, 0), slot_of(2000000, 0, 0));
}

TEST(SensorConfig, ARateThatDoesNotDivideTheStepKeepsItsMeanRate)
{
  // 7 Hz with 1 ms steps: 7 frames in each simulated second, 142 or 143 ms apart.
  const int64_t period = period_of(7.0), step = 1000000;
  int frames = 0;
  int64_t last_slot = -1, last_frame = 0;
  for (int64_t t = 0; t < 10 * 1000000000ll; t += step) {
    const int64_t slot = slot_of(t, 0, period);
    if (slot == last_slot) {
      continue;
    }
    if (frames > 0) {
      EXPECT_GE(t - last_frame, 142 * step);
      EXPECT_LE(t - last_frame, 143 * step);
    }
    last_slot = slot;
    last_frame = t;
    ++frames;
  }
  EXPECT_EQ(70, frames);
}

TEST(SensorConfig, NextDueIsTheStartOfTheNextPeriod)
{
  const int64_t period = period_of(10.0);
  EXPECT_EQ(100000000, next_due(0, 0, period));
  EXPECT_EQ(100000000, next_due(99999999, 0, period));
  EXPECT_EQ(200000000, next_due(100000000, 0, period));
  EXPECT_EQ(350000000, next_due(250000000, 250000000, period));
  EXPECT_EQ(5001, next_due(5000, 0, 0));  // every step: as soon as time moves
  // The sensor renders at the first step at or after it, and not before.
  for (int64_t t : {0ll, 33000000ll, 100000000ll, 123456789ll}) {
    const int64_t due = next_due(t, 0, period);
    EXPECT_EQ(slot_of(t, 0, period), slot_of(due - 1, 0, period));
    EXPECT_EQ(slot_of(t, 0, period) + 1, slot_of(due, 0, period));
  }
}

TEST(SensorConfig, GazeboTopicsAsRosNames)
{
  EXPECT_EQ("/camera/image", ros_topic("/camera/image"));
  EXPECT_EQ("/camera/image", ros_topic("camera/image"));
  EXPECT_EQ("/a/b", ros_topic("//a///b/"));
  EXPECT_EQ("/my_robot/front_cam", ros_topic("/my-robot/front.cam"));
  EXPECT_EQ("/world/w/model/_2wd/link/l", ros_topic("/world/w/model/2wd/link/l"));
  EXPECT_EQ("/", ros_topic(""));
  for (const char * topic : {"/my-robot/front.cam", "world/1/2x", "/a b/c~d", "/x/9"}) {
    Config c = config(SensorType::kCamera);
    c.topic = ros_topic(topic);
    c.info_topic = gz_sensors_rosidl_buffer::default_info_topic(c);
    EXPECT_EQ("", invalid_reason(c, Mode::kCpu, Storage::kCpu)) << topic;
  }
}

TEST(SensorConfig, TheLinkFrameIsTheLastPartOfTheScopedName)
{
  EXPECT_EQ("base_link", link_frame("robot::base_link"));
  EXPECT_EQ("link", link_frame("world_model::arm::link"));
  // No scope: the whole name (it lost its first character).
  EXPECT_EQ("robot", link_frame("robot"));
  EXPECT_EQ("", link_frame(""));
  EXPECT_EQ("", link_frame("robot::"));
}

TEST(SensorConfig, FrameAndDefaultInfoTopic)
{
  Config c = config(SensorType::kCamera, "cam0");
  EXPECT_EQ("cam0", gz_sensors_rosidl_buffer::frame_of(c));
  c.frame_id = "optical";
  EXPECT_EQ("optical", gz_sensors_rosidl_buffer::frame_of(c));
  EXPECT_EQ("/cam0/camera_info", c.info_topic);
  c.topic = "/front/left/image_raw";
  EXPECT_EQ("/front/left/camera_info", gz_sensors_rosidl_buffer::default_info_topic(c));
  EXPECT_EQ("/r/camera_info", config(SensorType::kRgbdCamera, "r").info_topic);
  EXPECT_EQ("/b/camera_info", config(SensorType::kBoundingBoxCamera, "b").info_topic);
  Config seg = config(SensorType::kSegmentationCamera, "seg");
  seg.topic = "/perception/seg";
  EXPECT_EQ("/perception/seg/camera_info", gz_sensors_rosidl_buffer::default_info_topic(seg));
}

TEST(SensorConfig, TopicsOfEachKindOfSensor)
{
  using Topics = std::vector<std::string>;
  EXPECT_EQ((Topics{"/s/image", "/s/camera_info"}), topics_of(config(SensorType::kCamera)));
  EXPECT_EQ((Topics{"/s/image", "/s/camera_info"}),
    topics_of(config(SensorType::kWideAngleCamera)));
  EXPECT_EQ((Topics{"/s/image", "/s/camera_info"}), topics_of(config(SensorType::kThermalCamera)));
  EXPECT_EQ((Topics{"/s/image", "/s/depth", "/s/points", "/s/camera_info"}),
    topics_of(config(SensorType::kRgbdCamera)));
  EXPECT_EQ((Topics{"/s/depth", "/s/points", "/s/camera_info"}),
    topics_of(config(SensorType::kDepthCamera)));
  EXPECT_EQ((Topics{"/s/colored_map", "/s/labels_map", "/s/camera_info"}),
    topics_of(config(SensorType::kSegmentationCamera)));
  EXPECT_EQ((Topics{"/s/image", "/s/boxes", "/s/camera_info"}),
    topics_of(config(SensorType::kBoundingBoxCamera)));
  Config depth = config(SensorType::kDepthCamera);
  depth.points = false;
  EXPECT_EQ((Topics{"/s/depth", "/s/camera_info"}), topics_of(depth));
  Config lidar = config(SensorType::kLidar);
  EXPECT_EQ((Topics{"/s/points"}), topics_of(lidar));
  lidar.laser_scan = true;
  EXPECT_EQ((Topics{"/s/points", "/s/scan"}), topics_of(lidar));
}

TEST(SensorConfig, EveryKindIsValidWithItsDefaults)
{
  for (const SensorType type : kSensorTypes) {
    EXPECT_EQ("", invalid_reason(config(type), Mode::kCpu, Storage::kCpu)) << to_string(type);
    EXPECT_EQ("", invalid_reason(config(type), Mode::kGpu, Storage::kCuda)) << to_string(type);
  }
}

TEST(SensorConfig, ASensorNeedsANameAndRosTopics)
{
  EXPECT_TRUE(has(invalid_reason(config(SensorType::kCamera, ""), Mode::kCpu, Storage::kCpu),
    "name"));
  // As the plugin makes the topics of <camera name="front-cam">.
  const std::string reason = invalid_reason(config(SensorType::kCamera, "front-cam"), Mode::kCpu,
    Storage::kCpu);
  EXPECT_TRUE(has(reason, "/front-cam/image")) << reason;
  EXPECT_TRUE(has(reason, "not a ROS topic name")) << reason;
  // Only the topics the sensor publishes on are looked at.
  Config lidar = config(SensorType::kLidar);
  lidar.scan_topic = "/not a name";
  EXPECT_EQ("", invalid_reason(lidar, Mode::kCpu, Storage::kCpu));
  lidar.laser_scan = true;
  EXPECT_TRUE(has(invalid_reason(lidar, Mode::kCpu, Storage::kCpu), "/not a name"));
  Config rgbd = config(SensorType::kRgbdCamera);
  rgbd.points_topic = "/9points";
  EXPECT_TRUE(has(invalid_reason(rgbd, Mode::kCpu, Storage::kCpu), "/9points"));
  rgbd.points = false;
  EXPECT_EQ("", invalid_reason(rgbd, Mode::kCpu, Storage::kCpu));
  Config camera = config(SensorType::kCamera);
  camera.info_topic = "/camera info";
  EXPECT_TRUE(has(invalid_reason(camera, Mode::kCpu, Storage::kCpu), "/camera info"));
}

TEST(SensorConfig, SizesAndRangesMustBePositive)
{
  const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
  auto camera = [](void (* change)(Config &)) {
      Config c = config(SensorType::kCamera);
      change(c);
      return invalid_reason(c, Mode::kCpu, Storage::kCpu);
    };
  EXPECT_TRUE(has(camera([](Config & c) {c.width = 0;}), "width"));
  EXPECT_TRUE(has(camera([](Config & c) {c.height = 0;}), "height"));
  EXPECT_TRUE(has(camera([](Config & c) {c.height = -480;}), "height"));
  EXPECT_TRUE(has(camera([](Config & c) {c.near = 0;}), "near"));
  EXPECT_TRUE(has(camera([](Config & c) {c.far = c.near;}), "far"));
  EXPECT_TRUE(has(camera([](Config & c) {c.far = 0.01;}), "far"));
  EXPECT_TRUE(has(camera([](Config & c) {c.hfov = 0;}), "horizontal_fov"));
  Config c = config(SensorType::kCamera);
  c.near = nan;
  EXPECT_NE("", invalid_reason(c, Mode::kCpu, Storage::kCpu));
  c = config(SensorType::kCamera);
  c.far = inf;
  EXPECT_NE("", invalid_reason(c, Mode::kCpu, Storage::kCpu));
  c = config(SensorType::kCamera);
  c.hfov = nan;
  EXPECT_NE("", invalid_reason(c, Mode::kCpu, Storage::kCpu));

  Config lidar = config(SensorType::kLidar);
  lidar.samples = 0;
  EXPECT_TRUE(has(invalid_reason(lidar, Mode::kCpu, Storage::kCpu), "samples"));
  lidar = config(SensorType::kLidar);
  lidar.vertical_samples = 0;
  EXPECT_TRUE(has(invalid_reason(lidar, Mode::kCpu, Storage::kCpu), "vertical_samples"));
  lidar = config(SensorType::kLidar);
  lidar.near = 0;  // a lidar can start at 0, as SDF's <range><min>
  EXPECT_EQ("", invalid_reason(lidar, Mode::kCpu, Storage::kCpu));
  lidar.far = 0;
  EXPECT_TRUE(has(invalid_reason(lidar, Mode::kCpu, Storage::kCpu), "near < far"));
  // A lidar has no image: its (unused) camera fields are not looked at.
  lidar = config(SensorType::kLidar);
  lidar.width = 0;
  lidar.hfov = 0;
  EXPECT_EQ("", invalid_reason(lidar, Mode::kCpu, Storage::kCpu));

  Config thermal = config(SensorType::kThermalCamera);
  thermal.resolution = 0;
  EXPECT_TRUE(has(invalid_reason(thermal, Mode::kCpu, Storage::kCpu), "resolution"));
  Config wide = config(SensorType::kWideAngleCamera);
  wide.env_texture_size = 0;
  EXPECT_TRUE(has(invalid_reason(wide, Mode::kCpu, Storage::kCpu), "env_texture_size"));
  wide = config(SensorType::kWideAngleCamera);
  wide.hfov = 3.4;  // over pi: what a wide angle camera is for
  EXPECT_EQ("", invalid_reason(wide, Mode::kCpu, Storage::kCpu));
  // The others are pinhole cameras: less than pi.
  for (const SensorType type : {SensorType::kCamera, SensorType::kRgbdCamera,
      SensorType::kDepthCamera, SensorType::kThermalCamera, SensorType::kSegmentationCamera,
      SensorType::kBoundingBoxCamera})
  {
    const std::string name = to_string(type);
    Config pinhole = config(type);
    pinhole.hfov = 3.4;
    EXPECT_TRUE(has(invalid_reason(pinhole, Mode::kCpu, Storage::kCpu), "less than pi")) << name;
    pinhole.hfov = M_PI;
    EXPECT_TRUE(has(invalid_reason(pinhole, Mode::kCpu, Storage::kCpu), "less than pi")) << name;
    pinhole.hfov = 3.1;
    EXPECT_EQ("", invalid_reason(pinhole, Mode::kCpu, Storage::kCpu)) << name;
  }
}

TEST(SensorConfig, RowsTheGpuConversionCanWrite)
{
  // rgb8 rows of 4 bytes at a time: widths that are multiples of 4, in the gpu mode only.
  Config camera = config(SensorType::kCamera);
  camera.width = 1278;
  EXPECT_EQ("", invalid_reason(camera, Mode::kCpu, Storage::kCpu));
  EXPECT_TRUE(has(invalid_reason(camera, Mode::kGpu, Storage::kCuda), "multiple of 4"));
  Config depth = config(SensorType::kDepthCamera);
  depth.width = 641;  // 4 bytes a pixel: any width
  EXPECT_EQ("", invalid_reason(depth, Mode::kGpu, Storage::kCuda));
  Config thermal = config(SensorType::kThermalCamera);
  thermal.width = 322;  // mono16: even widths
  EXPECT_EQ("", invalid_reason(thermal, Mode::kGpu, Storage::kCuda));
  thermal.eight_bit = true;
  EXPECT_TRUE(has(invalid_reason(thermal, Mode::kGpu, Storage::kCuda), "multiple of 4"));
  // An RGB-D camera's rgb8 rows decide.
  Config rgbd = config(SensorType::kRgbdCamera);
  rgbd.width = 642;
  EXPECT_TRUE(has(invalid_reason(rgbd, Mode::kGpu, Storage::kCuda), "multiple of 4"));

  // qc: rows of a multiple of 64 bytes.
  camera = config(SensorType::kCamera);
  camera.width = 1280;
  EXPECT_EQ("", invalid_reason(camera, Mode::kGpu, Storage::kQc));
  camera.width = 1000;
  EXPECT_EQ("", invalid_reason(camera, Mode::kGpu, Storage::kCuda));
  EXPECT_TRUE(has(invalid_reason(camera, Mode::kGpu, Storage::kQc), "multiple of 64 pixels"));
  depth.width = 632;
  EXPECT_TRUE(has(invalid_reason(depth, Mode::kGpu, Storage::kQc), "multiple of 16 pixels"));
  depth.width = 640;
  EXPECT_EQ("", invalid_reason(depth, Mode::kGpu, Storage::kQc));
  thermal = config(SensorType::kThermalCamera);
  thermal.width = 320;
  EXPECT_EQ("", invalid_reason(thermal, Mode::kGpu, Storage::kQc));
  thermal.width = 336;
  EXPECT_TRUE(has(invalid_reason(thermal, Mode::kGpu, Storage::kQc), "multiple of 32 pixels"));
  Config lidar = config(SensorType::kLidar);
  lidar.samples = 1800;
  EXPECT_EQ("", invalid_reason(lidar, Mode::kGpu, Storage::kQc));
  lidar.samples = 1801;
  EXPECT_EQ("", invalid_reason(lidar, Mode::kGpu, Storage::kCuda));
  EXPECT_TRUE(has(invalid_reason(lidar, Mode::kGpu, Storage::kQc), "8 lidar samples"));
}

TEST(SensorConfig, BoxAndSegmentationTypes)
{
  using gz::rendering::BoundingBoxType;
  BoundingBoxType type = BoundingBoxType::BBT_BOX3D;
  EXPECT_TRUE(gz_sensors_rosidl_buffer::box_type_of("2d", type));
  EXPECT_EQ(BoundingBoxType::BBT_VISIBLEBOX2D, type);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::box_type_of("full_2d", type));
  EXPECT_EQ(BoundingBoxType::BBT_FULLBOX2D, type);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::box_type_of("3d", type));
  EXPECT_EQ(BoundingBoxType::BBT_BOX3D, type);
  EXPECT_FALSE(gz_sensors_rosidl_buffer::box_type_of("4d", type));
  bool panoptic = true;
  EXPECT_TRUE(gz_sensors_rosidl_buffer::panoptic_of("Semantic", panoptic));
  EXPECT_FALSE(panoptic);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::panoptic_of("panoptic", panoptic));
  EXPECT_TRUE(panoptic);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::panoptic_of("instance", panoptic));
  EXPECT_TRUE(panoptic);
  EXPECT_FALSE(gz_sensors_rosidl_buffer::panoptic_of("depth", panoptic));
}

TEST(SensorConfig, TheAntiAliasingOfEachKindOfSensor)
{
  using gz_sensors_rosidl_buffer::default_anti_aliasing;
  EXPECT_EQ(4, default_anti_aliasing(SensorType::kCamera));
  EXPECT_EQ(0, default_anti_aliasing(SensorType::kBoundingBoxCamera));
  EXPECT_EQ(2, default_anti_aliasing(SensorType::kRgbdCamera));
  EXPECT_EQ(2, default_anti_aliasing(SensorType::kDepthCamera));
  EXPECT_EQ(2, default_anti_aliasing(SensorType::kWideAngleCamera));
  EXPECT_EQ(2, default_anti_aliasing(SensorType::kLidar));
  EXPECT_EQ(2, default_anti_aliasing(SensorType::kThermalCamera));
  EXPECT_EQ(2, default_anti_aliasing(SensorType::kSegmentationCamera));
}

TEST(SensorConfig, AmbientRangeOverTheViewAtTheFarPlane)
{
  Config c = config(SensorType::kThermalCamera);
  c.width = 320;
  c.height = 240;
  c.hfov = 1.2;
  c.far = 50;
  // The view is 2 far tan(vfov / 2) high there, and tan(vfov / 2) = tan(hfov / 2) h / w.
  const double height = 2 * 50 * std::tan(0.6) * 240 / 320;
  EXPECT_NEAR(0.0065 * height, gz_sensors_rosidl_buffer::ambient_range_of(c, -0.0065), 1e-9);
  EXPECT_EQ(0.0, gz_sensors_rosidl_buffer::ambient_range_of(c, 0.0));
}

TEST(SensorConfig, ProjectionOfPinholeIntrinsics)
{
  // A camera of 640 x 480 with its principal point at the center and fx = fy = 320 sees
  // 90 degrees horizontally: OpenGL's symmetric perspective projection.
  const double near = 0.1, far = 100;
  const auto m = gz_sensors_rosidl_buffer::projection_matrix(640, 480, 320, 320, 320, 240, 0,
      near, far);
  EXPECT_NEAR(1.0, m(0, 0), 1e-12);            // 1 / tan(45 deg)
  EXPECT_NEAR(640.0 / 480.0, m(1, 1), 1e-12);  // by the aspect ratio
  EXPECT_NEAR(0.0, m(0, 2), 1e-12);
  EXPECT_NEAR(0.0, m(1, 2), 1e-12);
  EXPECT_NEAR(-(far + near) / (far - near), m(2, 2), 1e-12);
  EXPECT_NEAR(-2 * far * near / (far - near), m(2, 3), 1e-12);
  EXPECT_NEAR(-1.0, m(3, 2), 1e-12);
  EXPECT_NEAR(0.0, m(3, 3), 1e-12);
  // A principal point off the center shifts the view; the skew shears it.
  const auto off = gz_sensors_rosidl_buffer::projection_matrix(640, 480, 320, 320, 352, 240,
      2, near, far);
  EXPECT_NEAR(-0.1, off(0, 2), 1e-12);  // 1 - 2 cx / width
  EXPECT_NEAR(2.0 * 2 / 640, off(0, 1), 1e-12);
}

TEST(SensorConfig, QosOfTheSensorsPublishers)
{
  using gz_sensors_rosidl_buffer::Qos;
  using gz_sensors_rosidl_buffer::qos_from;
  using gz_sensors_rosidl_buffer::ros_qos;
  // The defaults are what the publishers always had: the last 3 messages, reliable.
  const rclcpp::QoS defaults = ros_qos(Qos());
  EXPECT_EQ(rclcpp::QoS(3), defaults);
  EXPECT_EQ(3u, defaults.depth());
  EXPECT_EQ(rclcpp::ReliabilityPolicy::Reliable, defaults.reliability());
  EXPECT_EQ(rclcpp::HistoryPolicy::KeepLast, defaults.history());
  EXPECT_EQ(rclcpp::DurabilityPolicy::Volatile, defaults.durability());

  Qos qos;
  std::string error;
  EXPECT_TRUE(qos_from(1, "best_effort", qos, error));
  EXPECT_EQ(1, qos.depth);
  EXPECT_FALSE(qos.reliable);
  EXPECT_EQ(rclcpp::QoS(1).best_effort(), ros_qos(qos));
  EXPECT_TRUE(qos_from(10, "reliable", qos, error));
  EXPECT_EQ(rclcpp::QoS(10).reliable(), ros_qos(qos));
  EXPECT_EQ("", error);

  // What is not valid says why, and changes nothing.
  EXPECT_FALSE(qos_from(0, "reliable", qos, error));
  EXPECT_TRUE(has(error, "<depth>")) << error;
  EXPECT_FALSE(qos_from(-2, "best_effort", qos, error));
  EXPECT_FALSE(qos_from(5, "sometimes", qos, error));
  EXPECT_TRUE(has(error, "[sometimes]")) << error;
  EXPECT_FALSE(qos_from(5, "Reliable", qos, error));
  EXPECT_FALSE(qos_from(5, "", qos, error));
  EXPECT_EQ(10, qos.depth);
  EXPECT_TRUE(qos.reliable);

  // A sensor's is checked with the rest of it.
  Config c = config(SensorType::kCamera);
  EXPECT_EQ(3, c.qos.depth);
  c.qos.depth = 0;
  EXPECT_TRUE(has(invalid_reason(c, Mode::kCpu, Storage::kCpu), "<depth>"));
}

TEST(SensorConfig, QosOfAnElement)
{
  using gz_sensors_rosidl_buffer::Qos;
  using gz_sensors_rosidl_buffer::read_qos;
  // An element with the children the plugin's and the sensors' have.
  auto element = [](const std::string & depth, const std::string & reliability, bool has_qos) {
      auto parent = std::make_shared<sdf::Element>();
      parent->SetName("camera");
      if (has_qos) {
        auto qos = std::make_shared<sdf::Element>();
        qos->SetName("qos");
        auto child = [&qos](const std::string & name, const std::string & value) {
            auto el = std::make_shared<sdf::Element>();
            el->SetName(name);
            el->AddValue("string", value, false);
            qos->InsertElement(el);
          };
        if (!depth.empty()) {
          child("depth", depth);
        }
        if (!reliability.empty()) {
          child("reliability", reliability);
        }
        parent->InsertElement(qos);
      }
      return parent;
    };
  Qos plugin;
  plugin.depth = 1;
  plugin.reliable = false;
  Qos qos;
  std::string error;
  // None: the defaults given (the plugin's).
  EXPECT_TRUE(read_qos(*element("", "", false), plugin, qos, error));
  EXPECT_EQ(1, qos.depth);
  EXPECT_FALSE(qos.reliable);
  // What it says is over them, the rest stays.
  EXPECT_TRUE(read_qos(*element("", "reliable", true), plugin, qos, error));
  EXPECT_EQ(1, qos.depth);
  EXPECT_TRUE(qos.reliable);
  EXPECT_TRUE(read_qos(*element("7", "", true), plugin, qos, error));
  EXPECT_EQ(7, qos.depth);
  EXPECT_FALSE(qos.reliable);
  EXPECT_FALSE(read_qos(*element("0", "", true), plugin, qos, error));
  EXPECT_FALSE(read_qos(*element("2", "maybe", true), plugin, qos, error));
  EXPECT_TRUE(has(error, "[maybe]")) << error;
}

TEST(SensorConfig, WhatAQosDoesNotHave)
{
  using gz_sensors_rosidl_buffer::unknown_qos_elements;
  auto parent = std::make_shared<sdf::Element>();
  parent->SetName("camera");
  // No <qos>: nothing to say.
  EXPECT_TRUE(unknown_qos_elements(*parent).empty());
  auto qos = std::make_shared<sdf::Element>();
  qos->SetName("qos");
  for (const char * name : {"depth", "durability", "reliability", "history"}) {
    auto el = std::make_shared<sdf::Element>();
    el->SetName(name);
    el->AddValue("string", "1", false);
    qos->InsertElement(el, true);  // with its parent: siblings are found through it
  }
  parent->InsertElement(qos);
  EXPECT_EQ((std::vector<std::string>{"durability", "history"}), unknown_qos_elements(*parent));
}

TEST(SensorConfig, EverySensorTypeHasOneName)
{
  // The elements of the plugin, in the order it reads them.
  const std::vector<std::string> names = {"camera", "rgbd_camera", "depth_camera",
    "wide_angle_camera", "lidar", "thermal_camera", "segmentation_camera",
    "bounding_box_camera"};
  ASSERT_EQ(names.size(), kSensorTypes.size());
  for (size_t i = 0; i < names.size(); ++i) {
    EXPECT_EQ(names[i], to_string(kSensorTypes[i]));
    // Another kind than the one asked for, so that a parse that writes nothing is seen.
    SensorType type = kSensorTypes[(i + 1) % names.size()];
    EXPECT_TRUE(sensor_type_of(names[i], type)) << names[i];
    EXPECT_EQ(kSensorTypes[i], type) << names[i];
  }
}

TEST(SensorConfig, AnUnknownSensorTypeIsRefusedAndLeavesTheValue)
{
  for (const char * name : {"", "Camera", "LIDAR", "camera ", " camera", "gpu_lidar",
      "rgbd", "cameras", "cpu"})
  {
    SensorType type = SensorType::kThermalCamera;
    EXPECT_FALSE(sensor_type_of(name, type)) << "[" << name << "]";
    EXPECT_EQ(SensorType::kThermalCamera, type) << "[" << name << "]";
  }
}

TEST(SensorConfig, ModesByName)
{
  EXPECT_STREQ("cpu", to_string(Mode::kCpu));
  EXPECT_STREQ("gpu", to_string(Mode::kGpu));
  Mode mode = Mode::kGpu;
  EXPECT_TRUE(mode_of("cpu", mode));
  EXPECT_EQ(Mode::kCpu, mode);
  EXPECT_TRUE(mode_of("gpu", mode));
  EXPECT_EQ(Mode::kGpu, mode);
  // Case sensitive, nothing trimmed, and a storage is not a mode.
  for (const char * name : {"", "GPU", "Gpu", "gpu ", "cuda", "auto"}) {
    EXPECT_FALSE(mode_of(name, mode)) << "[" << name << "]";
    EXPECT_EQ(Mode::kGpu, mode) << "[" << name << "]";
  }
}

TEST(SensorConfig, StoragesByName)
{
  EXPECT_STREQ("cpu", to_string(Storage::kCpu));
  EXPECT_STREQ("cuda", to_string(Storage::kCuda));
  EXPECT_STREQ("qc", to_string(Storage::kQc));
  Storage storage = Storage::kQc;
  EXPECT_TRUE(storage_of("cpu", storage));
  EXPECT_EQ(Storage::kCpu, storage);
  EXPECT_TRUE(storage_of("cuda", storage));
  EXPECT_EQ(Storage::kCuda, storage);
  EXPECT_TRUE(storage_of("qc", storage));
  EXPECT_EQ(Storage::kQc, storage);
  // Case sensitive, nothing trimmed, and a mode is not a storage.
  for (const char * name : {"", "CUDA", "Qc", "cuda ", "gpu", "cuda_buffer", "qc_buffer"}) {
    EXPECT_FALSE(storage_of(name, storage)) << "[" << name << "]";
    EXPECT_EQ(Storage::kQc, storage) << "[" << name << "]";
  }
}

// A <visibility_mask> is a 32-bit number, decimal or after 0x; the kinds whose
// gz-rendering sensor applies it.
TEST(SensorConfig, VisibilityMasks)
{
  using gz_sensors_rosidl_buffer::visibility_mask_of;
  uint32_t mask = 1;
  EXPECT_TRUE(visibility_mask_of("7", mask));
  EXPECT_EQ(7u, mask);
  EXPECT_TRUE(visibility_mask_of("0", mask));
  EXPECT_EQ(0u, mask);
  EXPECT_TRUE(visibility_mask_of("4294967295", mask));
  EXPECT_EQ(0xFFFFFFFFu, mask);
  EXPECT_TRUE(visibility_mask_of("0x0FFFFFFF", mask));
  EXPECT_EQ(0x0FFFFFFFu, mask);
  EXPECT_TRUE(visibility_mask_of("0xff", mask));
  EXPECT_EQ(255u, mask);
  for (const char * text : {"", "-1", "4294967296", "0x100000000", "0x", "7 ", "seven",
      "+7", "1e3", "0xg"})
  {
    mask = 1;
    EXPECT_FALSE(visibility_mask_of(text, mask)) << "[" << text << "]";
    EXPECT_EQ(1u, mask) << "[" << text << "]";
  }
  using gz_sensors_rosidl_buffer::applies_visibility_mask;
  for (const SensorType type : kSensorTypes) {
    const bool applies = type == SensorType::kCamera || type == SensorType::kWideAngleCamera ||
      type == SensorType::kBoundingBoxCamera || type == SensorType::kLidar;
    EXPECT_EQ(applies, applies_visibility_mask(type)) << to_string(type);
  }
}
