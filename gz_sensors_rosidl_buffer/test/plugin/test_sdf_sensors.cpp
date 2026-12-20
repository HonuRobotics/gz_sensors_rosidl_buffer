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
// The standard SDF <sensor>s of a robot, taken by the plugin (<sdf_sensors>): one of each
// type, with what the plugin reads of them (topics, frames, lens, noise, the thermal
// system's range, the stereo baseline), published on the topics Gazebo's sensors would
// have; a model whose own plugin takes its sensors, which the world's plugin leaves to
// it; and models spawned and removed while the simulation runs. The mode is that of
// SENSORS_TEST_MODE (cpu; gpu with SENSORS_TEST_STORAGE on a machine with the
// accelerator).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "gz/common/Console.hh"
#include "plugin/sensors_test_utils.hpp"
#include "plugin/spawn_test_utils.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

using gz_sensors_rosidl_buffer_test::env;
using gz_sensors_rosidl_buffer_test::Messages;
using gz_sensors_rosidl_buffer_test::model;
using gz_sensors_rosidl_buffer_test::plugin;
using gz_sensors_rosidl_buffer_test::remove_model;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::spawn_model;
using gz_sensors_rosidl_buffer_test::spawn_world;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using vision_msgs::msg::Detection3DArray;

namespace
{

/// A <camera> of the tests' size, with `inside`.
std::string camera(const std::string & inside = "", const std::string & format = "")
{
  return "<camera><horizontal_fov>1.2</horizontal_fov><image><width>64</width>"
         "<height>48</height>" + (format.empty() ? "" : "<format>" + format + "</format>") +
         "</image><clip><near>0.1</near><far>20</far></clip>" + inside + "</camera>";
}

/// An SDF sensor at `y` in its link; `topic` empty: Gazebo's default one.
std::string sensor(
  const std::string & name, const std::string & type, double y, const std::string & topic,
  const std::string & inside)
{
  return "<sensor name=\"" + name + "\" type=\"" + type + "\"><pose>0.2 " +
         std::to_string(y) + " 0.1 0 0 0</pose><update_rate>30</update_rate>" +
         (topic.empty() ? "" : "<topic>" + topic + "</topic>") + inside + "</sensor>";
}

/// The intrinsics of the left camera, which are not those of its field of view.
const char kLens[] =
  "<lens><intrinsics><fx>70</fx><fy>71</fy><cx>31</cx><cy>23</cy><s>0</s></intrinsics>"
  "<projection><p_fx>72</p_fx><p_fy>73</p_fy><p_cx>33</p_cx><p_cy>25</p_cy><tx>0</tx>"
  "<ty>0</ty></projection></lens>";

/// A robot of two links with a sensor of each type. On `base`: a stereo pair (the left
/// camera first, the right one 0.1 m to its right) and a lidar. On `head`: the others.
std::string robot()
{
  const std::string noise =
    "<noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>";
  const std::string base =
    sensor("left", "camera", 0.05, "left/image", camera(std::string(kLens) + noise)) +
    sensor("right", "camera", -0.05, "right/image",
      camera("<distortion><k1>0.1</k1></distortion><noise><type>none</type></noise>",
        "L8")) +
    sensor("lidar", "gpu_lidar", 0, "lidar",
      "<lidar><scan><horizontal><samples>64</samples><resolution>2</resolution>"
      "<min_angle>-1</min_angle><max_angle>1</max_angle></horizontal><vertical>"
      "<samples>4</samples><min_angle>-0.2</min_angle><max_angle>0.2</max_angle></vertical>"
      "</scan><range><min>0.1</min><max>30</max></range>" + noise + "</lidar>");
  const std::string head =
    sensor("thermal", "thermal_camera", 0, "", camera("", "L16") +
      "<plugin filename=\"gz-sim-thermal-sensor-system\" "
      "name=\"gz::sim::systems::ThermalSensor\"><min_temp>253.15</min_temp>"
      "<max_temp>673.15</max_temp><resolution>0.01</resolution></plugin>") +
    sensor("thermal8", "thermal_camera", 0, "thermal8/image",
      "<gz_frame_id>thermal8_optical</gz_frame_id>" + camera("", "L8")) +
    sensor("depth", "depth_camera", 0, "depth",
      "<frame_id>depth_optical</frame_id>" +
      camera("<camera_info_topic>depth/camera_info</camera_info_topic><depth_camera><clip>"
        "<near>0.2</near><far>10</far></clip></depth_camera>", "R_FLOAT32")) +
    sensor("rgbd", "rgbd_camera", 0, "rgbd", camera()) +
    sensor("fisheye", "wideanglecamera", 0, "fisheye/image",
      camera("<lens><type>equidistant</type><scale_to_hfov>true</scale_to_hfov>"
        "<cutoff_angle>1.5</cutoff_angle><env_texture_size>64</env_texture_size></lens>")) +
    sensor("segmentation", "segmentation_camera", 0, "segmentation",
      camera("<segmentation_type>panoptic</segmentation_type>")) +
    sensor("boxes", "boundingbox_camera", 0, "boxes",
      camera("<camera_info_topic>boxes/camera_info</camera_info_topic>"
        "<box_type>3d</box_type>"));
  return "<model name=\"robot\"><static>true</static><pose>0 0 0.5 0 0 0</pose>"
         "<link name=\"base\">" + base + "</link><link name=\"head\">"
         "<pose>0 0 0.3 0 0 0</pose>" + head + "</link></model>";
}

/// A model with a camera on its link `mast`, as a file to spawn; `inside` goes in the
/// model (its own plugin).
std::string with_camera(const std::string & name, double y, const std::string & inside = "")
{
  return model(name, y, "<link name=\"mast\">" +
           sensor("camera", "camera", 0, name + "/image", camera()) + "</link>" + inside);
}

/// The model `own` of the world, whose plugin takes its camera (a model's plugin takes
/// the model's SDF sensors unless told not to).
std::string own()
{
  const std::string file = with_camera("own", -2, plugin(""));
  // Without the file's <?xml?> and <sdf>: it goes in the world.
  const size_t from = file.find("<model"), to = file.rfind("</sdf>");
  return file.substr(from, to - from);
}

class SdfSensors : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    gz::common::Console::SetVerbosity(std::stoi(env("SENSORS_TEST_VERBOSITY", "1")));
    sim_ = std::make_unique<Simulation>(
      spawn_world(plugin("<sdf_sensors>true</sdf_sensors>") + robot() + own()));
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
  }

  /// Three messages of a topic, and the latest in `last`.
  template<typename MessageT>
  static void expect_published(const std::string & topic, std::shared_ptr<const MessageT> & last)
  {
    Messages<MessageT> messages(sim_->node(), topic);
    EXPECT_TRUE(sim_->spin_until([&]() {return messages.count >= 3;})) << topic;
    last = messages.last;
  }

  static Image::ConstSharedPtr image(const std::string & topic)
  {
    Image::ConstSharedPtr last;
    expect_published<Image>(topic, last);
    return last;
  }

  static CameraInfo::ConstSharedPtr info(const std::string & topic)
  {
    CameraInfo::ConstSharedPtr last;
    expect_published<CameraInfo>(topic, last);
    return last;
  }

  static size_t publishers(const std::string & topic)
  {
    return sim_->node().count_publishers(topic);
  }

  static bool has_node(const std::string & name)
  {
    const auto names = sim_->node().get_node_names();
    return std::find(names.begin(), names.end(), "/" + name) != names.end();
  }

  static std::unique_ptr<Simulation> sim_;
};

std::unique_ptr<Simulation> SdfSensors::sim_;

}  // namespace

// Each camera on the topic Gazebo's sensor would have, with its encoding and size.
TEST_F(SdfSensors, EachCameraPublishesOnItsGazeboTopic)
{
  struct Topic {const char * name; const char * encoding;};
  const std::vector<Topic> topics = {
    {"/left/image", "rgb8"},
    {"/right/image", "rgb8"},  // its L8 is not supported: rgb8, with a warning
    {"/world/test/model/robot/link/head/sensor/thermal/image", "mono16"},
    {"/thermal8/image", "mono8"},
    {"/depth", "32FC1"},
    {"/rgbd/image", "rgb8"},
    {"/rgbd/depth_image", "32FC1"},
    {"/fisheye/image", "rgb8"},
    {"/segmentation/colored_map", "rgb8"},
    {"/segmentation/labels_map", "rgb8"},
    {"/boxes_image", "rgb8"},
  };
  for (const Topic & t : topics) {
    SCOPED_TRACE(t.name);
    const auto msg = image(t.name);
    ASSERT_TRUE(msg);
    EXPECT_EQ(t.encoding, msg->encoding);
    EXPECT_EQ(64u, msg->width);
    EXPECT_EQ(48u, msg->height);
    EXPECT_EQ(1u, publishers(t.name));
  }
}

// The frame of a sensor is its scoped name, or its <frame_id>.
TEST_F(SdfSensors, TheFrameIsTheSensorsOrItsFrameId)
{
  const auto left = image("/left/image");
  ASSERT_TRUE(left);
  EXPECT_EQ("robot::base::left", left->header.frame_id);
  const auto depth = image("/depth");
  ASSERT_TRUE(depth);
  EXPECT_EQ("depth_optical", depth->header.frame_id);
  // The name of <frame_id> before SDF had it.
  const auto thermal = image("/thermal8/image");
  ASSERT_TRUE(thermal);
  EXPECT_EQ("thermal8_optical", thermal->header.frame_id);
}

// CameraInfo next to each camera's topic or where <camera_info_topic> says; the <lens>
// intrinsics and projection are the left camera's K and P.
TEST_F(SdfSensors, CameraInfoHasTheLens)
{
  const auto left = info("/left/camera_info");
  ASSERT_TRUE(left);
  EXPECT_EQ(64u, left->width);
  EXPECT_DOUBLE_EQ(70, left->k[0]);
  EXPECT_DOUBLE_EQ(71, left->k[4]);
  EXPECT_DOUBLE_EQ(31, left->k[2]);
  EXPECT_DOUBLE_EQ(23, left->k[5]);
  EXPECT_DOUBLE_EQ(72, left->p[0]);
  EXPECT_DOUBLE_EQ(73, left->p[5]);
  EXPECT_DOUBLE_EQ(33, left->p[2]);
  EXPECT_DOUBLE_EQ(25, left->p[6]);
  for (const char * topic : {"/depth/camera_info", "/boxes/camera_info", "/rgbd/camera_info",
      "/segmentation/camera_info", "/fisheye/camera_info", "/thermal8/camera_info",
      "/world/test/model/robot/link/head/sensor/thermal/camera_info"})
  {
    SCOPED_TRACE(topic);
    EXPECT_TRUE(info(topic));
  }
}

// The first camera of a link is the left one of a stereo pair; the one made after it has
// the baseline between them in its projection (Tx = -fx * baseline), as Gazebo's.
TEST_F(SdfSensors, TheRightCameraHasTheStereoBaseline)
{
  const auto left = info("/left/camera_info");
  const auto right = info("/right/camera_info");
  ASSERT_TRUE(left);
  ASSERT_TRUE(right);
  EXPECT_DOUBLE_EQ(0, left->p[3]);
  EXPECT_NEAR(right->p[0] * 0.1, std::abs(right->p[3]), 1e-6);
}

// A lidar: its scan on the sensor's topic and its cloud on <topic>/points.
TEST_F(SdfSensors, TheLidarPublishesItsScanAndItsCloud)
{
  LaserScan::ConstSharedPtr scan;
  expect_published<LaserScan>("/lidar", scan);
  ASSERT_TRUE(scan);
  EXPECT_EQ(64u, scan->ranges.size());
  EXPECT_FLOAT_EQ(-1.0f, scan->angle_min);
  EXPECT_FLOAT_EQ(1.0f, scan->angle_max);
  EXPECT_FLOAT_EQ(0.1f, scan->range_min);
  EXPECT_FLOAT_EQ(30.0f, scan->range_max);
  PointCloud2::ConstSharedPtr cloud;
  expect_published<PointCloud2>("/lidar/points", cloud);
  ASSERT_TRUE(cloud);
  EXPECT_EQ(64u, cloud->width);
  EXPECT_EQ(4u, cloud->height);
  EXPECT_EQ("robot::base::lidar", cloud->header.frame_id);
}

// The clouds of the depth and RGB-D cameras, and the boxes of a 3d bounding box camera.
TEST_F(SdfSensors, TheCloudsAndTheBoxes)
{
  for (const char * topic : {"/depth/points", "/rgbd/points"}) {
    SCOPED_TRACE(topic);
    PointCloud2::ConstSharedPtr cloud;
    expect_published<PointCloud2>(topic, cloud);
    ASSERT_TRUE(cloud);
    EXPECT_EQ(64u, cloud->width);
    EXPECT_EQ(48u, cloud->height);
  }
  Detection3DArray::ConstSharedPtr boxes;
  expect_published<Detection3DArray>("/boxes", boxes);
  EXPECT_TRUE(boxes);
}

// The camera of a model with its own plugin is that plugin's, with a node of the model's
// name: the world's plugin does not take it too.
TEST_F(SdfSensors, AModelsOwnPluginTakesItsSensors)
{
  EXPECT_TRUE(image("/own/image"));
  EXPECT_EQ(1u, publishers("/own/image"));
  EXPECT_TRUE(has_node("gz_sensors_rosidl_buffer_own"));
  EXPECT_TRUE(has_node("gz_sensors_rosidl_buffer"));
}

// A model spawned while the simulation runs: the world's plugin takes its camera, or the
// model's own plugin does; removed, its topic goes; and again under the same name.
TEST_F(SdfSensors, SensorsOfModelsSpawnedLaterAreTaken)
{
  for (int round = 0; round < 2; ++round) {
    SCOPED_TRACE("round " + std::to_string(round));
    ASSERT_TRUE(spawn_model(with_camera("late", 2)));
    ASSERT_TRUE(spawn_model(with_camera("late_own", 3, plugin(""))));
    for (const char * topic : {"/late/image", "/late_own/image"}) {
      SCOPED_TRACE(topic);
      const auto msg = image(topic);
      ASSERT_TRUE(msg);
      EXPECT_EQ(64u, msg->width);
      EXPECT_EQ(1u, publishers(topic));
    }
    EXPECT_EQ("late::mast::camera", image("/late/image")->header.frame_id);
    ASSERT_TRUE(remove_model("late"));
    ASSERT_TRUE(remove_model("late_own"));
    EXPECT_TRUE(sim_->spin_until([&]() {
        return publishers("/late/image") == 0 && publishers("/late_own/image") == 0;
      }));
    // What was there before goes on.
    EXPECT_TRUE(image("/left/image"));
    EXPECT_TRUE(image("/own/image"));
    EXPECT_TRUE(sim_->server().Running());
  }
}
