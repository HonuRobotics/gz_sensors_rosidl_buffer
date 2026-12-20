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
// The ROS context is the plugin's when nothing of the process made one before it (as in
// `gz sim`): the plugin initializes it, publishes with it, and shuts it down with its
// last instance. (The other tests make theirs first: the plugin then leaves it alone.)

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

TEST(OwnContext, ThePluginInitializesRosAndShutsItDown)
{
  ASSERT_FALSE(rclcpp::ok());
  setenv("GZ_SIM_SYSTEM_PLUGIN_PATH", SYSTEM_PLUGIN_DIR, 1);
  gz::sim::ServerConfig config;
  config.SetSdfString(world(std::string("<camera name=\"only\">") + kSize + "</camera>"));
  config.SetHeadlessRendering(true);
  auto server = std::make_unique<gz::sim::Server>(config);
  // Configured: the context is up, and it is the plugin's.
  ASSERT_TRUE(rclcpp::ok());
  server->Run(false, 0, false);
  {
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
  // Its last instance gone, so is the context it made.
  EXPECT_FALSE(rclcpp::ok());
}
