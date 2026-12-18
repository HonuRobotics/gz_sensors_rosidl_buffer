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

}  // namespace

// Its name gives a topic that is not a ROS name: making its publisher throws.
TEST(SensorSetup, ASensorWithAnInvalidTopicIsLeftOut)
{
  Simulation sim(world(
      std::string("<camera name=\"not-a-ros-name\">") + kSize + "</camera>" +
      "<camera name=\"good\">" + kSize + "</camera>"));
  Listener good(sim.node(), "/good/image");
  ASSERT_TRUE(sim.spin_until([&]() {return good.image != nullptr;}));
  expect_frame(*good.image, "rgb8", 3);
  EXPECT_TRUE(sim.server().Running());
}

// The scene gives no object for a name it already has: the first sensor keeps it.
TEST(SensorSetup, ASensorWithATakenNameIsLeftOut)
{
  Simulation sim(world(
      std::string("<camera name=\"twin\">") + kSize + "</camera>" +
      "<depth_camera name=\"twin\">" + kSize + "</depth_camera>" +
      "<depth_camera name=\"good\">" + kSize + "</depth_camera>"));
  Listener twin(sim.node(), "/twin/image"), good(sim.node(), "/good/depth");
  ASSERT_TRUE(sim.spin_until([&]() {return twin.image && good.image;}));
  expect_frame(*twin.image, "rgb8", 3);
  expect_frame(*good.image, "32FC1", 4);
  EXPECT_EQ(0u, sim.node().count_publishers("/twin/depth"));
  EXPECT_TRUE(sim.server().Running());
}
