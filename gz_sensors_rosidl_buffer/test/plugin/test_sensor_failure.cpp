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
// A sensor whose frame fails stops alone: the plugin's other sensors go on. The failure is
// a real one of the gpu mode: a lidar of 6000 samples is made and rendered (the cpu mode
// publishes it), but the texture its points are converted into would be 36000 texels
// wide (24 bytes a point, 4 a texel), more than an OpenGL texture can be (32768 at most
// on today's GPUs), so what the storage needs of it cannot be made. The mode is that of
// SENSORS_TEST_MODE (cpu; gpu with SENSORS_TEST_STORAGE on a machine with the
// accelerator): in the cpu mode nothing fails, and the test says that the lidar is good.

#include <gtest/gtest.h>

#include <cstdlib>
#include <memory>
#include <string>
#include <utility>

#include "gz/common/Console.hh"
#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/entity.pb.h"
#include "gz/msgs/entity_factory.pb.h"
#include "gz/transport/Node.hh"
#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::Simulation;
using sensor_msgs::msg::PointCloud2;

namespace
{

std::string env(const char * name, const char * otherwise)
{
  const char * value = std::getenv(name);
  return value ? value : otherwise;
}

const bool kGpu = env("SENSORS_TEST_MODE", "cpu") == "gpu";

/// The plugin with `elements`, in the mode under test.
std::string plugin(const std::string & elements)
{
  return std::string("<plugin filename=\"gz_sensors_rosidl_buffer-system\" ") +
         "name=\"gz_sensors_rosidl_buffer::RosidlBufferSensors\"><mode>" +
         env("SENSORS_TEST_MODE", "cpu") + "</mode><storage>" +
         env("SENSORS_TEST_STORAGE", "cuda") + "</storage><rate>30</rate>" + elements +
         "</plugin>";
}

/// A lidar whose cloud the gpu mode cannot convert (see the top of the file).
std::string wide_lidar(const std::string & name, const std::string & inside = "")
{
  return "<lidar name=\"" + name + "\">" + inside +
         "<samples>6000</samples><vertical_samples>2</vertical_samples></lidar>";
}

/// A mast whose own plugin has such a lidar, with a camera before it and a bounding box
/// camera after it in the order the sensors are made and rendered in.
std::string mast()
{
  const std::string on = "<parent>mast::link</parent>";
  return std::string("<?xml version=\"1.0\"?><sdf version=\"1.9\"><model name=\"mast\">") +
         "<static>true</static><pose>0 2 0.5 0 0 0</pose><link name=\"link\">" +
         "<visual name=\"v\"><geometry><box><size>0.2 0.2 0.2</size></box></geometry>" +
         "</visual></link>" +
         plugin("<sdf_sensors>false</sdf_sensors><camera name=\"top\">" + on + kSize +
           "</camera>" + wide_lidar("sweep", on) + "<bounding_box_camera name=\"boxes\">" +
           on + kSize + "</bounding_box_camera>") +
         "</model></sdf>";
}

/// The world's plugin has a camera: another instance, which goes on too.
std::string world()
{
  return std::string(
      R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="test">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    )")
         +
         plugin(
    std::string("<camera name=\"keep\">") + kSize + "</camera>") +
         R"(
    <light type="directional" name="sun">
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="box">
      <static>true</static>
      <pose>3 0 0 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual>
      </link>
    </model>
  </world>
</sdf>)";
}

/// Counts the clouds of a topic and keeps the last.
struct Clouds
{
  Clouds(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<PointCloud2>(
        topic, 10, [this](PointCloud2::ConstSharedPtr m) {
          last = std::move(m);
          ++count;
        }))
  {
  }
  PointCloud2::ConstSharedPtr last;
  int count = 0;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub;
};

class SensorFailure : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // SENSORS_TEST_VERBOSITY=3 shows the plugin's messages (the error of the sensor).
    gz::common::Console::SetVerbosity(std::stoi(env("SENSORS_TEST_VERBOSITY", "1")));
    sim_ = std::make_unique<Simulation>(world());
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
  }

  static bool spawn(const std::string & sdf)
  {
    gz::msgs::EntityFactory request;
    request.set_sdf(sdf);
    gz::msgs::Boolean reply;
    bool result = false;
    gz::transport::Node node;
    return node.Request("/world/test/create", request, 5000, reply, result) && result &&
           reply.data();
  }

  static bool remove(const std::string & name)
  {
    gz::msgs::Entity request;
    request.set_name(name);
    request.set_type(gz::msgs::Entity::MODEL);
    gz::msgs::Boolean reply;
    bool result = false;
    gz::transport::Node node;
    return node.Request("/world/test/remove", request, 5000, reply, result) && result &&
           reply.data();
  }

  /// `more` new frames of each of the topics: their sensors go on.
  static bool keep_publishing(const std::string & a, const std::string & b, int more = 5)
  {
    Listener first(sim_->node(), a), second(sim_->node(), b);
    return sim_->spin_until([&]() {return first.count >= more && second.count >= more;});
  }

  /// What the lidar of `topic` does next to the two sensors of the image topics: in the
  /// gpu mode it stops, its publisher goes, and they go on; in the cpu mode it publishes.
  static void expect_alone(const std::string & topic, const std::string & a, const std::string & b)
  {
    Clouds clouds(sim_->node(), topic);
    ASSERT_TRUE(keep_publishing(a, b));
    if (kGpu) {
      EXPECT_TRUE(sim_->spin_until([&]() {return sim_->node().count_publishers(topic) == 0;}));
      EXPECT_EQ(0, clouds.count);
    } else {
      ASSERT_TRUE(sim_->spin_until([&]() {return clouds.count >= 2;}));
      EXPECT_EQ(6000u, clouds.last->width);
      EXPECT_EQ(2u, clouds.last->height);
    }
    // The sensor made before it and the one made after it, in frames after its end.
    EXPECT_TRUE(keep_publishing(a, b));
    EXPECT_EQ(1u, sim_->node().count_publishers(a));
    EXPECT_EQ(1u, sim_->node().count_publishers(b));
    EXPECT_TRUE(sim_->server().Running());
  }

  static std::unique_ptr<Simulation> sim_;
};

std::unique_ptr<Simulation> SensorFailure::sim_;

}  // namespace

// The lidar stops alone, in the gpu mode. A model spawned again is other sensors: it is
// tried again, fails again, alone again, and what it had made the first time went with it.
TEST_F(SensorFailure, TheSensorStopsAndTheOthersGoOn)
{
  for (int round = 0; round < 3; ++round) {
    SCOPED_TRACE("round " + std::to_string(round));
    ASSERT_TRUE(spawn(mast()));
    expect_alone("/sweep/points", "/top/image", "/boxes/image");
    EXPECT_TRUE(keep_publishing("/keep/image", "/top/image"));
    ASSERT_TRUE(remove("mast"));
    ASSERT_TRUE(sim_->spin_until([&]() {
        return sim_->node().count_publishers("/top/image") == 0 &&
               sim_->node().count_publishers("/boxes/image") == 0 &&
               sim_->node().count_publishers("/sweep/points") == 0;
      }));
    EXPECT_TRUE(keep_publishing("/keep/image", "/keep/image"));
  }
}
