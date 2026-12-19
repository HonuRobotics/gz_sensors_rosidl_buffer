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
using gz_sensors_rosidl_buffer::link_frame;
using gz_sensors_rosidl_buffer::next_due;
using gz_sensors_rosidl_buffer::period_of;
using gz_sensors_rosidl_buffer::ros_topic;
using gz_sensors_rosidl_buffer::slot_of;
using gz_sensors_rosidl_buffer::topics_of;

namespace
{

/// A sensor of `type` as the plugin fills in the topics of its element <type name="s">.
Config config(const std::string & type, const std::string & name = "s")
{
  Config c;
  c.type = type;
  c.name = name;
  const std::string base = "/" + name;
  c.topic = base + (type == "lidar" ? "/points" : type == "depth_camera" ? "/depth" :
    type == "segmentation_camera" ? "" : "/image");
  c.image_topic = base + "/image";
  c.depth_topic = base + "/depth";
  c.points_topic = base + "/points";
  c.boxes_topic = base + "/boxes";
  c.scan_topic = base + "/scan";
  if (type != "lidar") {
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
    Config c = config("camera");
    c.topic = ros_topic(topic);
    c.info_topic = gz_sensors_rosidl_buffer::default_info_topic(c);
    EXPECT_EQ("", invalid_reason(c, false, "cpu")) << topic;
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
  Config c = config("camera", "cam0");
  EXPECT_EQ("cam0", gz_sensors_rosidl_buffer::frame_of(c));
  c.frame_id = "optical";
  EXPECT_EQ("optical", gz_sensors_rosidl_buffer::frame_of(c));
  EXPECT_EQ("/cam0/camera_info", c.info_topic);
  c.topic = "/front/left/image_raw";
  EXPECT_EQ("/front/left/camera_info", gz_sensors_rosidl_buffer::default_info_topic(c));
  EXPECT_EQ("/r/camera_info", config("rgbd_camera", "r").info_topic);
  EXPECT_EQ("/b/camera_info", config("bounding_box_camera", "b").info_topic);
  Config seg = config("segmentation_camera", "seg");
  seg.topic = "/perception/seg";
  EXPECT_EQ("/perception/seg/camera_info", gz_sensors_rosidl_buffer::default_info_topic(seg));
}

TEST(SensorConfig, TopicsOfEachKindOfSensor)
{
  using Topics = std::vector<std::string>;
  EXPECT_EQ((Topics{"/s/image", "/s/camera_info"}), topics_of(config("camera")));
  EXPECT_EQ((Topics{"/s/image", "/s/camera_info"}), topics_of(config("wide_angle_camera")));
  EXPECT_EQ((Topics{"/s/image", "/s/camera_info"}), topics_of(config("thermal_camera")));
  EXPECT_EQ((Topics{"/s/image", "/s/depth", "/s/points", "/s/camera_info"}),
    topics_of(config("rgbd_camera")));
  EXPECT_EQ((Topics{"/s/depth", "/s/points", "/s/camera_info"}),
    topics_of(config("depth_camera")));
  EXPECT_EQ((Topics{"/s/colored_map", "/s/labels_map", "/s/camera_info"}),
    topics_of(config("segmentation_camera")));
  EXPECT_EQ((Topics{"/s/image", "/s/boxes", "/s/camera_info"}),
    topics_of(config("bounding_box_camera")));
  Config depth = config("depth_camera");
  depth.points = false;
  EXPECT_EQ((Topics{"/s/depth", "/s/camera_info"}), topics_of(depth));
  Config lidar = config("lidar");
  EXPECT_EQ((Topics{"/s/points"}), topics_of(lidar));
  lidar.laser_scan = true;
  EXPECT_EQ((Topics{"/s/points", "/s/scan"}), topics_of(lidar));
}

TEST(SensorConfig, EveryKindIsValidWithItsDefaults)
{
  for (const char * type : {"camera", "rgbd_camera", "depth_camera", "wide_angle_camera",
      "lidar", "thermal_camera", "segmentation_camera", "bounding_box_camera"})
  {
    EXPECT_EQ("", invalid_reason(config(type), false, "cpu")) << type;
    EXPECT_EQ("", invalid_reason(config(type), true, "cuda")) << type;
  }
}

TEST(SensorConfig, ASensorNeedsANameAndRosTopics)
{
  EXPECT_TRUE(has(invalid_reason(config("camera", ""), false, "cpu"), "name"));
  // As the plugin makes the topics of <camera name="front-cam">.
  const std::string reason = invalid_reason(config("camera", "front-cam"), false, "cpu");
  EXPECT_TRUE(has(reason, "/front-cam/image")) << reason;
  EXPECT_TRUE(has(reason, "not a ROS topic name")) << reason;
  // Only the topics the sensor publishes on are looked at.
  Config lidar = config("lidar");
  lidar.scan_topic = "/not a name";
  EXPECT_EQ("", invalid_reason(lidar, false, "cpu"));
  lidar.laser_scan = true;
  EXPECT_TRUE(has(invalid_reason(lidar, false, "cpu"), "/not a name"));
  Config rgbd = config("rgbd_camera");
  rgbd.points_topic = "/9points";
  EXPECT_TRUE(has(invalid_reason(rgbd, false, "cpu"), "/9points"));
  rgbd.points = false;
  EXPECT_EQ("", invalid_reason(rgbd, false, "cpu"));
  Config camera = config("camera");
  camera.info_topic = "/camera info";
  EXPECT_TRUE(has(invalid_reason(camera, false, "cpu"), "/camera info"));
}

TEST(SensorConfig, SizesAndRangesMustBePositive)
{
  const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
  auto camera = [](void (* change)(Config &)) {
      Config c = config("camera");
      change(c);
      return invalid_reason(c, false, "cpu");
    };
  EXPECT_TRUE(has(camera([](Config & c) {c.width = 0;}), "width"));
  EXPECT_TRUE(has(camera([](Config & c) {c.height = 0;}), "height"));
  EXPECT_TRUE(has(camera([](Config & c) {c.height = -480;}), "height"));
  EXPECT_TRUE(has(camera([](Config & c) {c.near = 0;}), "near"));
  EXPECT_TRUE(has(camera([](Config & c) {c.far = c.near;}), "far"));
  EXPECT_TRUE(has(camera([](Config & c) {c.far = 0.01;}), "far"));
  EXPECT_TRUE(has(camera([](Config & c) {c.hfov = 0;}), "horizontal_fov"));
  Config c = config("camera");
  c.near = nan;
  EXPECT_NE("", invalid_reason(c, false, "cpu"));
  c = config("camera");
  c.far = inf;
  EXPECT_NE("", invalid_reason(c, false, "cpu"));
  c = config("camera");
  c.hfov = nan;
  EXPECT_NE("", invalid_reason(c, false, "cpu"));

  Config lidar = config("lidar");
  lidar.samples = 0;
  EXPECT_TRUE(has(invalid_reason(lidar, false, "cpu"), "samples"));
  lidar = config("lidar");
  lidar.vertical_samples = 0;
  EXPECT_TRUE(has(invalid_reason(lidar, false, "cpu"), "vertical_samples"));
  lidar = config("lidar");
  lidar.near = 0;  // a lidar can start at 0, as SDF's <range><min>
  EXPECT_EQ("", invalid_reason(lidar, false, "cpu"));
  lidar.far = 0;
  EXPECT_TRUE(has(invalid_reason(lidar, false, "cpu"), "near < far"));
  // A lidar has no image: its (unused) camera fields are not looked at.
  lidar = config("lidar");
  lidar.width = 0;
  lidar.hfov = 0;
  EXPECT_EQ("", invalid_reason(lidar, false, "cpu"));

  Config thermal = config("thermal_camera");
  thermal.resolution = 0;
  EXPECT_TRUE(has(invalid_reason(thermal, false, "cpu"), "resolution"));
  Config wide = config("wide_angle_camera");
  wide.env_texture_size = 0;
  EXPECT_TRUE(has(invalid_reason(wide, false, "cpu"), "env_texture_size"));
  wide = config("wide_angle_camera");
  wide.hfov = 3.4;  // over pi: what a wide angle camera is for
  EXPECT_EQ("", invalid_reason(wide, false, "cpu"));
  // The others are pinhole cameras: less than pi.
  for (const char * type : {"camera", "rgbd_camera", "depth_camera", "thermal_camera",
      "segmentation_camera", "bounding_box_camera"})
  {
    Config pinhole = config(type);
    pinhole.hfov = 3.4;
    EXPECT_TRUE(has(invalid_reason(pinhole, false, "cpu"), "less than pi")) << type;
    pinhole.hfov = M_PI;
    EXPECT_TRUE(has(invalid_reason(pinhole, false, "cpu"), "less than pi")) << type;
    pinhole.hfov = 3.1;
    EXPECT_EQ("", invalid_reason(pinhole, false, "cpu")) << type;
  }
}

TEST(SensorConfig, RowsTheGpuConversionCanWrite)
{
  // rgb8 rows of 4 bytes at a time: widths that are multiples of 4, in the gpu mode only.
  Config camera = config("camera");
  camera.width = 1278;
  EXPECT_EQ("", invalid_reason(camera, false, "cpu"));
  EXPECT_TRUE(has(invalid_reason(camera, true, "cuda"), "multiple of 4"));
  Config depth = config("depth_camera");
  depth.width = 641;  // 4 bytes a pixel: any width
  EXPECT_EQ("", invalid_reason(depth, true, "cuda"));
  Config thermal = config("thermal_camera");
  thermal.width = 322;  // mono16: even widths
  EXPECT_EQ("", invalid_reason(thermal, true, "cuda"));
  thermal.eight_bit = true;
  EXPECT_TRUE(has(invalid_reason(thermal, true, "cuda"), "multiple of 4"));
  // An RGB-D camera's rgb8 rows decide.
  Config rgbd = config("rgbd_camera");
  rgbd.width = 642;
  EXPECT_TRUE(has(invalid_reason(rgbd, true, "cuda"), "multiple of 4"));

  // qc: rows of a multiple of 64 bytes.
  camera = config("camera");
  camera.width = 1280;
  EXPECT_EQ("", invalid_reason(camera, true, "qc"));
  camera.width = 1000;
  EXPECT_EQ("", invalid_reason(camera, true, "cuda"));
  EXPECT_TRUE(has(invalid_reason(camera, true, "qc"), "multiple of 64 pixels"));
  depth.width = 632;
  EXPECT_TRUE(has(invalid_reason(depth, true, "qc"), "multiple of 16 pixels"));
  depth.width = 640;
  EXPECT_EQ("", invalid_reason(depth, true, "qc"));
  thermal = config("thermal_camera");
  thermal.width = 320;
  EXPECT_EQ("", invalid_reason(thermal, true, "qc"));
  thermal.width = 336;
  EXPECT_TRUE(has(invalid_reason(thermal, true, "qc"), "multiple of 32 pixels"));
  Config lidar = config("lidar");
  lidar.samples = 1800;
  EXPECT_EQ("", invalid_reason(lidar, true, "qc"));
  lidar.samples = 1801;
  EXPECT_EQ("", invalid_reason(lidar, true, "cuda"));
  EXPECT_TRUE(has(invalid_reason(lidar, true, "qc"), "8 lidar samples"));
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

TEST(SensorConfig, AmbientRangeOverTheViewAtTheFarPlane)
{
  Config c = config("thermal_camera");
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
  Config c = config("camera");
  EXPECT_EQ(3, c.qos.depth);
  c.qos.depth = 0;
  EXPECT_TRUE(has(invalid_reason(c, false, "cpu"), "<depth>"));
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
