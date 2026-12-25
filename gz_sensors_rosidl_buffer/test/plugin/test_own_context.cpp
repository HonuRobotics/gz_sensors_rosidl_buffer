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
// The plugin's node is in a ROS context of the plugin's own. rclcpp's default context is
// whoever's initialized it (another system of the server, as gz_ros2_control): the plugin
// neither initializes it nor shuts it down, whichever of the two comes first. (The other
// tests initialize the default context before the plugin is configured; here it comes
// after, as a system that is loaded after the plugin.)

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

#include "plugin/sensors_test_utils.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Messages;
using gz_sensors_rosidl_buffer_test::world;
using sensor_msgs::msg::Image;

TEST(OwnContext, TheDefaultContextIsLeftToWhoeverInitializesIt)
{
  ASSERT_FALSE(rclcpp::ok());
  setenv("GZ_SIM_SYSTEM_PLUGIN_PATH", SYSTEM_PLUGIN_DIR, 1);
  gz::sim::ServerConfig config;
  config.SetSdfString(world(std::string("<camera name=\"only\">") + kSize + "</camera>"));
  config.SetHeadlessRendering(true);
  auto server = std::make_unique<gz::sim::Server>(config);
  // Configured, with its node: the default context is not the plugin's to initialize.
  EXPECT_FALSE(rclcpp::ok());
  // Another user of ROS in the process, loaded after the plugin, as they do it.
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  server->Run(false, 0, false);
  {
    // The plugin publishes from its own context: a node of the default one receives.
    auto node = rclcpp::Node::make_shared("own_context_test");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    Messages<Image> images(*node, "/only/image");
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (images.count < 3 && std::chrono::steady_clock::now() < end) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_GE(images.count, 3);
  }
  server->Stop();
  server.reset();
  // The plugin's last instance is gone: the other user's context is still up.
  EXPECT_TRUE(rclcpp::ok());
  rclcpp::shutdown();
}
