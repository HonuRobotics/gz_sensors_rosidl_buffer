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
// Sensors that go while the simulation runs: those of a model's own plugin, with the
// model (the instance is destroyed in the simulation thread, and what it made in the
// render thread is handed to the next render event of another instance), and those of
// the world's plugin whose link goes. The model comes back, with sensors of the same
// names, again and again. The mode is that of SENSORS_TEST_MODE (cpu; gpu with
// SENSORS_TEST_STORAGE on a machine with the accelerator), so that the gpu mode's
// textures, CUDA registrations and packer take the same way.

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
#include "sensor_msgs/msg/image.hpp"

using gz_sensors_rosidl_buffer_test::Simulation;
using sensor_msgs::msg::Image;

namespace
{

std::string env(const char * name, const char * otherwise)
{
  const char * value = std::getenv(name);
  return value ? value : otherwise;
}

/// The plugin with `elements`, in the mode under test.
std::string plugin(const std::string & elements)
{
  return std::string("<plugin filename=\"gz_sensors_rosidl_buffer-system\" ") +
         "name=\"gz_sensors_rosidl_buffer::RosidlBufferSensors\"><mode>" +
         env("SENSORS_TEST_MODE", "cpu") + "</mode><storage>" +
         env("SENSORS_TEST_STORAGE", "cuda") + "</storage><rate>30</rate>" + elements +
         "</plugin>";
}

const char * kSize = "<width>64</width><height>48</height>";

/// A model of one link; `inside` goes in the <model>.
std::string model(const std::string & name, double y, const std::string & inside = "")
{
  return "<?xml version=\"1.0\"?><sdf version=\"1.9\"><model name=\"" + name +
         "\"><static>true</static><pose>0 " + std::to_string(y) + " 0.5 0 0 0</pose>" +
         "<link name=\"link\"><visual name=\"v\"><geometry><box><size>0.2 0.2 0.2</size>" +
         "</box></geometry></visual></link>" + inside + "</model></sdf>";
}

/// A robot whose own plugin has a camera, a depth camera (image, points), a lidar and a
/// bounding box camera (the gpu mode's overlay texture) on its link. The bounding box
/// camera has a name of its own each time (`boxes`): gz-rendering cannot make a second
/// one of a name, even after the first is destroyed (Ogre2BoundingBoxCamera leaves its
/// compositor node definition, and Ogre throws in the scene's PreRender, which nothing
/// catches).
std::string robot(const std::string & boxes)
{
  const std::string on = "<parent>robot::link</parent>";
  return model("robot", 0, plugin(
             std::string("<sdf_sensors>false</sdf_sensors>") +
             "<camera name=\"eye\">" + on + kSize + "</camera>" +
             "<depth_camera name=\"deep\">" + on + kSize + "</depth_camera>" +
             "<bounding_box_camera name=\"" + boxes + "\">" + on + kSize +
      "</bounding_box_camera>" +
             "<lidar name=\"scan\">" + on +
             "<samples>64</samples><vertical_samples>4</vertical_samples></lidar>"));
}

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
    std::string("<camera name=\"keep\">") + kSize + "</camera>" +
    "<camera name=\"held\"><parent>prop::link</parent>" + kSize + "</camera>") +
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
    <model name="prop">
      <static>true</static>
      <pose>0 1 0.5 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>0.2 0.2 0.2</size></box></geometry></visual>
      </link>
    </model>
  </world>
</sdf>)";
}

/// The messages of an image topic: how many, and the latest.
struct Listener
{
  Listener(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<Image>(
        topic, 3, [this](Image::ConstSharedPtr msg) {
          image = std::move(msg);
          ++count;
        })) {}
  Image::ConstSharedPtr image;
  int count = 0;
  rclcpp::Subscription<Image>::SharedPtr sub;
};

class SensorRemoval : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // SENSORS_TEST_VERBOSITY=3 shows the plugin's messages (the gpu mode's checks).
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

  /// `more` new frames of the camera that stays: the render thread goes on.
  static bool keeps_publishing(int more = 3)
  {
    Listener keep(sim_->node(), "/keep/image");
    return sim_->spin_until([&]() {return keep.count >= more;});
  }

  static std::unique_ptr<Simulation> sim_;
};

std::unique_ptr<Simulation> SensorRemoval::sim_;

}  // namespace

TEST_F(SensorRemoval, ASensorGoesWithItsLink)
{
  Listener held(sim_->node(), "/held/image");
  ASSERT_TRUE(sim_->spin_until([&]() {return held.count >= 2;}));
  ASSERT_TRUE(remove("prop"));
  EXPECT_TRUE(sim_->spin_until([&]() {
      return sim_->node().count_publishers("/held/image") == 0;
    }));
  // A message of it that is still held is whole.
  ASSERT_NE(nullptr, held.image);
  EXPECT_EQ(64u * 48u * 3u, held.image->data.size());
  EXPECT_TRUE(keeps_publishing());
  EXPECT_TRUE(sim_->server().Running());
}

TEST_F(SensorRemoval, AModelWithItsOwnPluginGoesAndComesBack)
{
  for (int round = 0; round < 5; ++round) {
    SCOPED_TRACE("round " + std::to_string(round));
    Image::ConstSharedPtr last;
    {
      const std::string name = "boxes" + std::to_string(round);
      Listener eye(sim_->node(), "/eye/image"), deep(sim_->node(), "/deep/depth"),
      boxes(sim_->node(), "/" + name + "/image");
      ASSERT_TRUE(spawn(robot(name)));
      // The sensors of the same names as the last round's publish again.
      ASSERT_TRUE(sim_->spin_until([&]() {
          return eye.count >= 3 && deep.count >= 3 && boxes.count >= 3;
        }));
      EXPECT_EQ(1u, sim_->node().count_publishers("/eye/image"));
      EXPECT_EQ(1u, sim_->node().count_publishers("/scan/points"));
      ASSERT_TRUE(remove("robot"));
      ASSERT_TRUE(sim_->spin_until([&]() {
          return sim_->node().count_publishers("/eye/image") == 0 &&
                 sim_->node().count_publishers("/deep/depth") == 0 &&
                 sim_->node().count_publishers("/" + name + "/image") == 0 &&
                 sim_->node().count_publishers("/scan/points") == 0;
        }));
      last = eye.image;
    }
    // The world's instance destroys what the model's left, in its render events, and
    // goes on; a message of a sensor that is gone is whole.
    EXPECT_TRUE(keeps_publishing(5));
    ASSERT_NE(nullptr, last);
    EXPECT_EQ(64u * 48u * 3u, last->data.size());
    EXPECT_TRUE(sim_->server().Running());
  }
}
