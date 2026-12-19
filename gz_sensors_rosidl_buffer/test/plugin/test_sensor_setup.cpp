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
// A sensor that cannot be created is left out, with an error: the simulation and the
// other sensors go on. (The sensors are created in Gazebo's render thread, which does not
// catch what a system throws: it would end the server.)

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/image.hpp"

using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;
using sensor_msgs::msg::Image;

namespace
{

const char * kSize = "<width>64</width><height>48</height>";

/// The latest image of a topic.
struct Listener
{
  Listener(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<Image>(
        topic, 3, [this](Image::ConstSharedPtr msg) {image = std::move(msg);})) {}
  Image::ConstSharedPtr image;
  rclcpp::Subscription<Image>::SharedPtr sub;
};

void expect_frame(const Image & image, const std::string & encoding, size_t pixel_bytes)
{
  EXPECT_EQ(64u, image.width);
  EXPECT_EQ(48u, image.height);
  EXPECT_EQ(encoding, image.encoding);
  EXPECT_EQ(64u * 48u * pixel_bytes, image.data.size());
}

/// One simulation for all the tests (see Simulation): sensors that cannot be created
/// next to sensors that can.
class SensorSetup : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    sim_ = std::make_unique<Simulation>(world(
          // Its name gives a topic that is not a ROS name: making its publisher throws.
          std::string("<camera name=\"not-a-ros-name\">") + kSize + "</camera>" +
          "<camera name=\"good\">" + kSize + "</camera>" +
          // The scene makes no second object of a name: the first sensor keeps it.
          "<camera name=\"twin\">" + kSize + "</camera>" +
          "<depth_camera name=\"twin\">" + kSize + "</depth_camera>" +
          // A bounding box camera's name is taken, and takes, like any other: by the
          // name of its image camera (its own render camera has a name of the plugin's
          // making, see setup()). The plugin makes the bounding box cameras last.
          "<bounding_box_camera name=\"twin\">" + kSize + "</bounding_box_camera>" +
          "<bounding_box_camera name=\"pair\">" + kSize + "</bounding_box_camera>" +
          "<bounding_box_camera name=\"pair\">" + kSize + "</bounding_box_camera>" +
          "<depth_camera name=\"after\">" + kSize + "</depth_camera>"));
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
  }

  static std::unique_ptr<Simulation> sim_;
};

std::unique_ptr<Simulation> SensorSetup::sim_;

}  // namespace

TEST_F(SensorSetup, TheSensorsThatCanBeCreatedPublish)
{
  Listener good(sim_->node(), "/good/image"), twin(sim_->node(), "/twin/image"),
  after(sim_->node(), "/after/depth");
  ASSERT_TRUE(sim_->spin_until([&]() {return good.image && twin.image && after.image;}));
  expect_frame(*good.image, "rgb8", 3);
  expect_frame(*twin.image, "rgb8", 3);
  // Queued after the two that failed.
  expect_frame(*after.image, "32FC1", 4);
}

TEST_F(SensorSetup, TheOnesThatCannotAreLeftOut)
{
  Listener good(sim_->node(), "/good/image");
  ASSERT_TRUE(sim_->spin_until([&]() {return good.image != nullptr;}));
  // The depth camera whose name was taken is refused before anything of it is made (the
  // scene is asked for the name first): it has no publishers. The camera with the bad
  // topic is the one that is undone: its render object was made, then its publisher
  // threw. That its render object is gone is not seen from here (the scene is the
  // server's); that nothing of it is rendered or crashes later is TheServerGoesOn.
  EXPECT_EQ(0u, sim_->node().count_publishers("/twin/depth"));
  EXPECT_EQ(0u, sim_->node().count_publishers("/twin/points"));
  EXPECT_EQ(1u, sim_->node().count_publishers("/twin/image"));
  // The bounding box camera named as a camera is refused; of the two of one name the
  // first stays, and the camera named as it is refused: one publisher of each topic.
  Listener pair(sim_->node(), "/pair/image");
  ASSERT_TRUE(sim_->spin_until([&]() {
      return pair.image && sim_->node().count_publishers("/pair/boxes") > 0;
    }));
  expect_frame(*pair.image, "rgb8", 3);
  // The bounding box camera named as a camera is refused; of the two of one name the
  // first stays: one publisher of each of its topics.
  EXPECT_EQ(0u, sim_->node().count_publishers("/twin/boxes"));
  EXPECT_EQ(1u, sim_->node().count_publishers("/pair/boxes"));
  EXPECT_EQ(1u, sim_->node().count_publishers("/pair/image"));
}

TEST_F(SensorSetup, TheServerGoesOn)
{
  // Frames keep coming, well after the sensors were created.
  for (int i = 0; i < 3; ++i) {
    Listener good(sim_->node(), "/good/image");
    ASSERT_TRUE(sim_->spin_until([&]() {return good.image != nullptr;}));
  }
  EXPECT_TRUE(sim_->server().Running());
}
