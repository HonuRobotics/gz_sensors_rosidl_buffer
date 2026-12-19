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
#include "plugin/sensors_test_utils.hpp"
#include "plugin/spawn_test_utils.hpp"
#include "sensor_msgs/msg/image.hpp"

using gz_sensors_rosidl_buffer_test::env;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::model;
using gz_sensors_rosidl_buffer_test::plugin;
using gz_sensors_rosidl_buffer_test::remove_model;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::spawn_model;
using sensor_msgs::msg::Image;

namespace
{

/// A robot whose own plugin has a camera, a depth camera (image, points), a lidar and a
/// bounding box camera (the gpu mode's overlay texture) on its link, each with the same
/// name every time it is spawned.
std::string robot()
{
  const std::string on = "<parent>robot::link</parent>";
  return model("robot", 0, plugin(
             std::string("<sdf_sensors>false</sdf_sensors>") +
             "<camera name=\"eye\">" + on + kSize + "</camera>" +
             "<depth_camera name=\"deep\">" + on + kSize + "</depth_camera>" +
             "<bounding_box_camera name=\"boxes\">" + on + kSize + "</bounding_box_camera>" +
             "<lidar name=\"scan\">" + on +
             "<samples>64</samples><vertical_samples>4</vertical_samples></lidar>"));
}

std::string world()
{
  return gz_sensors_rosidl_buffer_test::spawn_world(
    plugin(
      std::string("<camera name=\"keep\">") + kSize + "</camera>" +
      "<camera name=\"held\"><parent>prop::link</parent>" + kSize + "</camera>") +
    R"(
    <model name="prop">
      <static>true</static>
      <pose>0 1 0.5 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>0.2 0.2 0.2</size></box></geometry></visual>
      </link>
    </model>)");
}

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
  ASSERT_TRUE(remove_model("prop"));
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
      Listener eye(sim_->node(), "/eye/image"), deep(sim_->node(), "/deep/depth"),
      boxes(sim_->node(), "/boxes/image");
      ASSERT_TRUE(spawn_model(robot()));
      // The sensors of the same names as the last round's publish again.
      ASSERT_TRUE(sim_->spin_until([&]() {
          return eye.count >= 3 && deep.count >= 3 && boxes.count >= 3;
        }));
      EXPECT_EQ(1u, sim_->node().count_publishers("/eye/image"));
      EXPECT_EQ(1u, sim_->node().count_publishers("/scan/points"));
      ASSERT_TRUE(remove_model("robot"));
      ASSERT_TRUE(sim_->spin_until([&]() {
          return sim_->node().count_publishers("/eye/image") == 0 &&
                 sim_->node().count_publishers("/deep/depth") == 0 &&
                 sim_->node().count_publishers("/boxes/image") == 0 &&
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
