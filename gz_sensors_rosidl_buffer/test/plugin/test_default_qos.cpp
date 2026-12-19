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
// Without a <qos> the publishers are what they always were: reliable. (A world of its
// own, so a process of its own: see Simulation.)

#include <gtest/gtest.h>

#include <string>
#include <utility>

#include "plugin/qos_test_utils.hpp"
#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/image.hpp"

using gz_sensors_rosidl_buffer_test::reliability_of;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;
using sensor_msgs::msg::Image;
using Reliability = rclcpp::ReliabilityPolicy;

TEST(DefaultQos, EveryPublisherIsReliable)
{
  Simulation sim(world(
      std::string("<camera name=\"cam\">") + kSize +
      "<compression><enabled>true</enabled></compression></camera>" +
      "<lidar name=\"scanner\"><samples>64</samples><vertical_samples>1</vertical_samples>" +
      "<laser_scan>true</laser_scan></lidar>"));
  Image::ConstSharedPtr image;
  // A reliable subscriber only matches a reliable publisher.
  auto sub = sim.node().create_subscription<Image>(
    "/cam/image", rclcpp::QoS(3).reliable(),
    [&image](Image::ConstSharedPtr msg) {image = std::move(msg);});
  ASSERT_TRUE(sim.spin_until([&]() {return image != nullptr;}));
  for (const char * topic : {"/cam/image", "/cam/camera_info", "/cam/image/compressed",
      "/scanner/points", "/scanner/scan"})
  {
    EXPECT_EQ(Reliability::Reliable, reliability_of(sim.node(), topic)) << topic;
  }
}
