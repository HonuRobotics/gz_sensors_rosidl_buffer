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
// What a plugin element can ask of its sensor beyond its size, in one world: compressed
// twins of the images and of the clouds, noise, a lens (intrinsics, and each mapping of a
// wide angle camera), an 8-bit thermal camera, the boxes of labelled models in 2d and 3d,
// a panoptic segmentation, a LaserScan, a rate of its own, a parent link that comes
// later, the timing log; and the simulation reset. The mode is that of
// SENSORS_TEST_MODE (cpu; gpu with SENSORS_TEST_STORAGE on a machine with the
// accelerator).

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gz/common/Console.hh"
#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/world_control.pb.h"
#include "gz/transport/Node.hh"
#include "plugin/sensors_test_utils.hpp"
#include "plugin/spawn_test_utils.hpp"
#include "point_cloud_interfaces/msg/compressed_point_cloud2.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

using gz_sensors_rosidl_buffer_test::CapturedConsole;
using gz_sensors_rosidl_buffer_test::has;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Messages;
using gz_sensors_rosidl_buffer_test::model;
using gz_sensors_rosidl_buffer_test::plugin;
using gz_sensors_rosidl_buffer_test::remove_model;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::spawn_model;
using gz_sensors_rosidl_buffer_test::spawn_world;
using gz_sensors_rosidl_buffer_test::test_storage;
using gz_sensors_rosidl_buffer_test::testing_gpu;
using point_cloud_interfaces::msg::CompressedPointCloud2;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::CompressedImage;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using vision_msgs::msg::Detection2DArray;
using vision_msgs::msg::Detection3DArray;

namespace
{

/// The mappings of a wide angle camera's <lens><type>; the last one is not one.
const char * const kLenses[] = {
  "custom", "equidistant", "equisolid_angle", "orthographic", "gnomonical", "nope"};

/// A wide angle camera named after its lens type, small and slow (six faces a frame).
std::string wide(const std::string & type)
{
  return "<wide_angle_camera name=\"wide_" + type + "\"><width>64</width><height>32</height>"
         "<update_rate>5</update_rate><lens><type>" + type + "</type><custom_function>"
         "<c1>1.05</c1><c2>4</c2><f>1</f><fun>tan</fun></custom_function>"
         "<scale_to_hfov>true</scale_to_hfov><cutoff_angle>1.5</cutoff_angle>"
         "<env_texture_size>64</env_texture_size></lens>"
         "<compression><enabled>false</enabled></compression></wide_angle_camera>";
}

/// The sensors of the world's plugin. Its <compression> is every sensor's unless the
/// sensor has its own.
std::string sensors()
{
  const std::string off = "<compression><enabled>false</enabled></compression>";
  std::string all =
    "<log_timing>true</log_timing><compression><format>jpeg</format>"
    "<jpeg_quality>80</jpeg_quality></compression><compression_threads>2</compression_threads>"
    // At every step of the simulation, and not compressed.
    "<camera name=\"fast\">" + std::string(kSize) + "<update_rate>0</update_rate>" + off +
    "</camera>"
    "<camera name=\"lens\">" + kSize +
    "<lens><intrinsics><fx>70</fx><fy>71</fy><cx>31</cx><cy>23</cy><s>0</s></intrinsics>"
    "<projection><p_fx>72</p_fx><p_fy>73</p_fy><p_cx>33</p_cx><p_cy>25</p_cy><tx>1</tx>"
    "<ty>2</ty></projection></lens>"
    "<noise><type>gaussian</type><mean>0</mean><stddev>0.02</stddev></noise>"
    "<compression><format>png</format><encoder>gpu</encoder></compression></camera>"
    // 8 bits with a resolution they cannot have; Gazebo's thermal camera has no noise.
    "<thermal_camera name=\"warm\">" + kSize + "<format>L8</format>"
    "<resolution>0.5</resolution><noise><type>gaussian</type><stddev>1</stddev></noise>"
    "</thermal_camera>"
    "<bounding_box_camera name=\"flat\">" + kSize +
    "<compression><encoder>gpu</encoder></compression></bounding_box_camera>"
    "<bounding_box_camera name=\"solid\">" + kSize + "<box_type>3d</box_type>" + off +
    "</bounding_box_camera>"
    "<segmentation_camera name=\"things\">" + kSize +
    "<segmentation_type>panoptic</segmentation_type></segmentation_camera>"
    "<depth_camera name=\"deep\">" + kSize + "<points>true</points></depth_camera>"
    "<lidar name=\"ring\"><samples>64</samples><vertical_samples>4</vertical_samples>"
    "<laser_scan>true</laser_scan><noise><type>gaussian</type><mean>0</mean>"
    "<stddev>0.01</stddev><bias_mean>0.02</bias_mean><bias_stddev>0.001</bias_stddev>"
    "<precision>0.001</precision><dynamic_bias_stddev>0.1</dynamic_bias_stddev></noise>"
    "<compression><encoder>gpu</encoder><cloudini_compression>lz4</cloudini_compression>"
    "</compression></lidar>"
    // Only Gaussian noise is Gazebo's.
    "<lidar name=\"plain\"><samples>64</samples><vertical_samples>2</vertical_samples>"
    "<noise><type>uniform</type></noise>" + off + "</lidar>"
    // Its link is of a model that is not there yet.
    "<camera name=\"waiting\"><parent>late::link</parent>" + kSize + off + "</camera>";
  for (const char * type : kLenses) {
    all += wide(type);
  }
  return all;
}

/// A model in front of the cameras with a label and a temperature.
std::string labelled(const std::string & name, double y, int label, double kelvin)
{
  return "<model name=\"" + name + "\"><static>true</static><pose>2.5 " + std::to_string(y) +
         " 0 0 0 0</pose><link name=\"link\"><visual name=\"v\"><geometry><box>"
         "<size>0.5 0.5 0.5</size></box></geometry><plugin filename=\"gz-sim-thermal-system\" "
         "name=\"gz::sim::systems::Thermal\"><temperature>" + std::to_string(kelvin) +
         "</temperature></plugin></visual></link><plugin filename=\"gz-sim-label-system\" "
         "name=\"gz::sim::systems::Label\"><label>" + std::to_string(label) +
         "</label></plugin></model>";
}

class SensorOptions : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // The plugin's messages are part of what is tested.
    gz::common::Console::SetVerbosity(3);
    CapturedConsole console;
    sim_ = std::make_unique<Simulation>(
      spawn_world(plugin(sensors()) + labelled("crate", 0.6, 10, 330) +
        labelled("drum", -0.6, 20, 400)));
    // Every sensor is made in the first render event: one frame of one of the last.
    Messages<Image> first(sim_->node(), "/wide_nope/image");
    sim_->spin_until([&]() {return first.count >= 1;});
    log_ = std::make_unique<const std::string>(console.text());
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
    log_.reset();
  }

  /// Three messages of a topic; the latest, or null.
  template<typename MessageT>
  static std::shared_ptr<const MessageT> latest(const std::string & topic)
  {
    Messages<MessageT> messages(sim_->node(), topic);
    EXPECT_TRUE(sim_->spin_until([&]() {return messages.count >= 3;})) << topic;
    return messages.last;
  }

  static size_t publishers(const std::string & topic)
  {
    return sim_->node().count_publishers(topic);
  }

  static std::unique_ptr<Simulation> sim_;
  static std::unique_ptr<const std::string> log_;  // the console until every sensor was made
};

std::unique_ptr<Simulation> SensorOptions::sim_;
std::unique_ptr<const std::string> SensorOptions::log_;

}  // namespace

// <compression>: the plugin's is every sensor's (JPEG), a sensor's own replaces it (PNG),
// and a sensor can have none. A compressed image is its raw one's twin.
TEST_F(SensorOptions, ImagesAreAlsoCompressed)
{
  const auto png = latest<CompressedImage>("/lens/image/compressed");
  ASSERT_TRUE(png);
  EXPECT_EQ("rgb8; png compressed bgr8", png->format);
  ASSERT_GE(png->data.size(), 8u);
  EXPECT_EQ(0x89, png->data[0]);
  EXPECT_EQ('P', png->data[1]);
  const auto jpeg = latest<CompressedImage>("/flat/image/compressed");
  ASSERT_TRUE(jpeg);
  EXPECT_EQ("rgb8; jpeg compressed bgr8", jpeg->format);
  ASSERT_GE(jpeg->data.size(), 2u);
  EXPECT_EQ(0xff, jpeg->data[0]);
  EXPECT_EQ(0xd8, jpeg->data[1]);
  const auto mono = latest<CompressedImage>("/warm/image/compressed");
  ASSERT_TRUE(mono);
  EXPECT_EQ("mono8; jpeg compressed mono8", mono->format);
  const auto raw = latest<Image>("/lens/image");
  ASSERT_TRUE(raw);
  EXPECT_EQ(raw->header.frame_id, png->header.frame_id);
  EXPECT_EQ(0u, publishers("/fast/image/compressed"));
  EXPECT_EQ(0u, publishers("/solid/image/compressed"));
  // <encoder>gpu</encoder>: PNG has none; JPEG's is nvJPEG where the build has it (the
  // frames of the cpu mode are uploaded for it), else the CPU's, with a warning.
  EXPECT_TRUE(has(*log_, "PNG has no GPU encoder: the CPU one"));
  EXPECT_TRUE(has(*log_, "flat: /flat/image: <encoder>gpu</encoder> but") ||
    has(*log_, "flat: /flat/image/compressed (jpeg q80, nvJPEG"));
}

// The clouds' twins are cloudini's, with the size of the cloud.
TEST_F(SensorOptions, CloudsAreAlsoCompressed)
{
  const auto ring = latest<CompressedPointCloud2>("/ring/points/cloudini");
  ASSERT_TRUE(ring);
  EXPECT_EQ("cloudini", ring->format);
  EXPECT_EQ(64u, ring->width);
  EXPECT_EQ(4u, ring->height);
  EXPECT_GT(ring->compressed_data.size(), 0u);
  const auto deep = latest<CompressedPointCloud2>("/deep/points/cloudini");
  ASSERT_TRUE(deep);
  EXPECT_EQ(64u, deep->width);
  EXPECT_EQ(48u, deep->height);
  EXPECT_EQ(0u, publishers("/plain/points/cloudini"));
  // <encoder>gpu</encoder>: cloudini's is for the clouds of the gpu mode with cuda storage,
  // in a build that has it. Anywhere else the plugin says so and uses the CPU one.
  const std::string needs = "ring: /ring/points: the GPU cloudini encoder needs ";
  if (testing_gpu() && test_storage() == "cuda") {
    EXPECT_FALSE(has(*log_, needs + "the gpu mode with cuda storage"));
  } else {
    EXPECT_TRUE(has(*log_, needs));
  }
}

// <lens>: the intrinsics and the projection are CameraInfo's K and P.
TEST_F(SensorOptions, TheLensIsInCameraInfo)
{
  const auto info = latest<CameraInfo>("/lens/camera_info");
  ASSERT_TRUE(info);
  EXPECT_DOUBLE_EQ(70, info->k[0]);
  EXPECT_DOUBLE_EQ(31, info->k[2]);
  EXPECT_DOUBLE_EQ(71, info->k[4]);
  EXPECT_DOUBLE_EQ(23, info->k[5]);
  EXPECT_DOUBLE_EQ(72, info->p[0]);
  EXPECT_DOUBLE_EQ(33, info->p[2]);
  EXPECT_DOUBLE_EQ(1, info->p[3]);
  EXPECT_DOUBLE_EQ(73, info->p[5]);
  EXPECT_DOUBLE_EQ(25, info->p[6]);
  EXPECT_DOUBLE_EQ(2, info->p[7]);
}

// <noise>: Gaussian, on the sensors of Gazebo that have it; the rest is said and ignored.
TEST_F(SensorOptions, NoiseIsGazebos)
{
  EXPECT_TRUE(has(*log_, "lens: Gaussian noise, mean 0, stddev 0.02"));
  EXPECT_TRUE(has(*log_, "ring: range noise, mean 0 m, stddev 0.01 m, bias "));
  EXPECT_TRUE(has(*log_, "ring: a lidar's noise has no dynamic bias in Gazebo"));
  EXPECT_TRUE(has(*log_, "warm: Gazebo's thermal_camera has no noise; <noise> ignored"));
  EXPECT_TRUE(has(*log_, "plain: only Gaussian noise is supported"));
  // The noisy image is not that of a flat color: its pixels differ.
  const auto image = latest<Image>("/lens/image");
  ASSERT_TRUE(image);
  const auto [low, high] = std::minmax_element(image->data.begin(), image->data.end());
  EXPECT_LT(*low, *high);
}

// A thermal camera of 8 bits: mono8, with a resolution it can have, and the warm models
// in it.
TEST_F(SensorOptions, AThermalCameraOfEightBits)
{
  EXPECT_TRUE(has(*log_, "warm: an L8 thermal camera needs a resolution of at least 1 K"));
  const auto image = latest<Image>("/warm/image");
  ASSERT_TRUE(image);
  EXPECT_EQ("mono8", image->encoding);
  EXPECT_EQ(64u * 48u, image->data.size());
  const auto [low, high] = std::minmax_element(image->data.begin(), image->data.end());
  EXPECT_GT(*low, 0);
  // 400 K at 3 K a step is 133; the background is colder.
  EXPECT_NEAR(133, *high, 2);
  EXPECT_LT(*low, *high);
}

// The boxes of the labelled models, with their labels: in the image (2d) and in space
// (3d).
TEST_F(SensorOptions, BoxesOfTheLabelledModels)
{
  Messages<Detection2DArray> flat(sim_->node(), "/flat/boxes");
  Messages<Detection3DArray> solid(sim_->node(), "/solid/boxes");
  ASSERT_TRUE(sim_->spin_until([&]() {
      return flat.count >= 3 && solid.count >= 3 && flat.last->detections.size() == 2 &&
             solid.last->detections.size() == 2;
    }));
  for (const auto & d : flat.last->detections) {
    ASSERT_EQ(1u, d.results.size());
    const std::string label = d.results[0].hypothesis.class_id;
    EXPECT_TRUE(label == "10" || label == "20") << label;
    EXPECT_GT(d.bbox.size_x, 1.0);
    EXPECT_GT(d.bbox.size_y, 1.0);
    EXPECT_GT(d.bbox.center.position.x, 0.0);
    EXPECT_LT(d.bbox.center.position.x, 64.0);
  }
  for (const auto & d : solid.last->detections) {
    ASSERT_EQ(1u, d.results.size());
    const std::string label = d.results[0].hypothesis.class_id;
    EXPECT_TRUE(label == "10" || label == "20") << label;
    EXPECT_NEAR(0.5, d.bbox.size.x, 0.05);
    EXPECT_NEAR(0.5, d.bbox.size.y, 0.05);
    EXPECT_NEAR(0.5, d.bbox.size.z, 0.05);
  }
  EXPECT_TRUE(latest<Image>("/flat/image"));
  EXPECT_TRUE(latest<Image>("/solid/image"));
}

// A panoptic segmentation: the labels map has the labels of the models (its first
// channel) and the background.
TEST_F(SensorOptions, APanopticSegmentationHasTheLabels)
{
  const auto labels = latest<Image>("/things/labels_map");
  ASSERT_TRUE(labels);
  ASSERT_EQ(64u * 48u * 3u, labels->data.size());
  bool crate = false, drum = false, background = false;
  for (size_t i = 0; i < labels->data.size(); i += 3) {
    // Panoptic: the label in the last channel, the instance in the first two.
    const uint8_t label = labels->data[i + 2];
    crate = crate || label == 10;
    drum = drum || label == 20;
    background = background || label == 0;
  }
  EXPECT_TRUE(crate);
  EXPECT_TRUE(drum);
  EXPECT_TRUE(background);
  EXPECT_TRUE(latest<Image>("/things/colored_map"));
}

// <laser_scan>: the middle ring of the lidar as a LaserScan, next to its cloud.
TEST_F(SensorOptions, ALidarAlsoPublishesALaserScan)
{
  const auto scan = latest<LaserScan>("/ring/scan");
  ASSERT_TRUE(scan);
  EXPECT_EQ(64u, scan->ranges.size());
  EXPECT_EQ(64u, scan->intensities.size());
  const auto cloud = latest<PointCloud2>("/ring/points");
  ASSERT_TRUE(cloud);
  EXPECT_EQ(scan->header.frame_id, cloud->header.frame_id);
  EXPECT_EQ(0u, publishers("/plain/scan"));
}

// Each mapping of a wide angle camera's lens; one that is none is the default's, said.
TEST_F(SensorOptions, EachLensOfAWideAngleCamera)
{
  for (const char * type : kLenses) {
    SCOPED_TRACE(type);
    const auto image = latest<Image>("/wide_" + std::string(type) + "/image");
    ASSERT_TRUE(image);
    EXPECT_EQ(64u, image->width);
    EXPECT_EQ(32u, image->height);
    // The scene is in it: not one color.
    const auto [low, high] = std::minmax_element(image->data.begin(), image->data.end());
    EXPECT_LT(*low, *high);
  }
  EXPECT_TRUE(has(*log_, "unknown lens type [nope], using stereographic"));
  // An equidistant lens has a distortion model in ROS; the others have no exact one.
  const auto equidistant = latest<CameraInfo>("/wide_equidistant/camera_info");
  ASSERT_TRUE(equidistant);
  EXPECT_EQ("equidistant", equidistant->distortion_model);
  EXPECT_EQ(4u, equidistant->d.size());
}

// <update_rate>0: a frame at every step of the simulation (1 ms); the others at theirs.
TEST_F(SensorOptions, ASensorHasItsOwnRate)
{
  EXPECT_TRUE(has(*log_, "fast every step"));
  EXPECT_TRUE(has(*log_, "wide_custom 5 Hz"));
  // The stamps of 50 frames: a frame lost on the way widens a gap, and nothing narrows
  // one, so the narrowest is the sensor's period: one step, not two.
  std::vector<rclcpp::Time> stamps;
  const auto sub = sim_->node().create_subscription<Image>(
    "/fast/image", 100, [&stamps](Image::ConstSharedPtr image) {
      stamps.emplace_back(image->header.stamp);
    });
  ASSERT_TRUE(sim_->spin_until([&]() {return stamps.size() >= 50;}));
  int64_t narrowest = std::numeric_limits<int64_t>::max();
  for (size_t i = 1; i < stamps.size(); ++i) {
    narrowest = std::min(narrowest, (stamps[i] - stamps[i - 1]).nanoseconds());
  }
  EXPECT_EQ(1000000, narrowest);
  // <log_timing>: a line every 300 frames of the sensors.
  CapturedConsole console;
  Messages<Image> more(sim_->node(), "/fast/image");
  ASSERT_TRUE(sim_->spin_until([&]() {return more.count >= 400;}));
  const std::string log = console.text();
  EXPECT_TRUE(has(log, "mean per sensor frame over"));
  // The raw messages are published off the render thread (<publish_threads>, 1 by
  // default): posted in its time, and its waits for a busy publisher logged.
  EXPECT_TRUE(has(log, "convert + post"));
  EXPECT_TRUE(has(log, "publish threads: 1; the render thread waited for a publish"));
}

// A sensor whose parent link is not in the scene waits for it: for a model spawned later.
TEST_F(SensorOptions, ASensorWaitsForItsLink)
{
  EXPECT_TRUE(has(*log_, "waiting for link [late::link] in the render scene"));
  EXPECT_EQ(0u, publishers("/waiting/image"));
  ASSERT_TRUE(spawn_model(model("late", 2)));
  const auto image = latest<Image>("/waiting/image");
  ASSERT_TRUE(image);
  EXPECT_EQ("waiting", image->header.frame_id);
  ASSERT_TRUE(remove_model("late"));
  EXPECT_TRUE(sim_->spin_until([&]() {return publishers("/waiting/image") == 0;}));
}

// The simulation reset: time starts again, and so do the sensors' frames.
TEST_F(SensorOptions, TheSensorsGoOnAfterAReset)
{
  const auto before = latest<Image>("/lens/image");
  ASSERT_TRUE(before);
  // Well into the simulation, so that a stamp after the reset is an earlier one.
  Messages<Image> later(sim_->node(), "/lens/image");
  ASSERT_TRUE(sim_->spin_until([&]() {
      return later.last && rclcpp::Time(later.last->header.stamp).seconds() > 1.0;
    }));
  gz::msgs::WorldControl request;
  request.mutable_reset()->set_all(true);
  gz::msgs::Boolean reply;
  bool result = false;
  gz::transport::Node node;
  ASSERT_TRUE(node.Request("/world/test/control", request, 5000, reply, result));
  ASSERT_TRUE(result);
  Messages<Image> after(sim_->node(), "/lens/image");
  ASSERT_TRUE(sim_->spin_until([&]() {
      return after.last && rclcpp::Time(after.last->header.stamp).seconds() < 1.0;
    }));
  // And on from there.
  const rclcpp::Time restart(after.last->header.stamp);
  ASSERT_TRUE(sim_->spin_until([&]() {
      return rclcpp::Time(after.last->header.stamp) > restart;
    }));
  EXPECT_TRUE(latest<LaserScan>("/ring/scan"));
  EXPECT_TRUE(latest<Image>("/fast/image"));
  EXPECT_TRUE(sim_->server().Running());
}
