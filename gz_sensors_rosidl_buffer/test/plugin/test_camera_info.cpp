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
// The CameraInfo of each kind of camera is that of its <horizontal_fov>, from its first
// message on. gz-rendering's thermal, segmentation and bounding box cameras set their
// field of view only in their first render. (A world of its own, so a process of its own:
// see Simulation.)

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;
using sensor_msgs::msg::CameraInfo;

namespace
{
constexpr int kW = 128, kH = 96;
constexpr double kHfov = 1.2;  // not the 1.0 rad of gz-rendering's default
constexpr size_t kMessages = 5;  // of each camera, the first included
}  // namespace

TEST(CameraInfo, EachKindOfCameraHasItsFieldOfViewFromItsFirstMessage)
{
  const std::string size = "<width>" + std::to_string(kW) + "</width><height>" +
    std::to_string(kH) + "</height><horizontal_fov>" + std::to_string(kHfov) +
    "</horizontal_fov>";
  const std::vector<std::pair<std::string, std::string>> cameras = {
    {"camera", "cam"}, {"thermal_camera", "heat"}, {"segmentation_camera", "seg"},
    {"bounding_box_camera", "boxes"}};
  std::string elements;
  for (const auto & [element, name] : cameras) {
    elements += "<" + element + " name=\"" + name + "\">" + size + "</" + element + ">";
  }
  Simulation sim(world(elements));

  std::map<std::string, std::vector<CameraInfo::ConstSharedPtr>> received;
  std::vector<rclcpp::Subscription<CameraInfo>::SharedPtr> subs;
  for (const auto & camera : cameras) {
    const std::string name = camera.second;
    subs.push_back(
      sim.node().create_subscription<CameraInfo>(
        "/" + name + "/camera_info", rclcpp::QoS(10).reliable(),
        [&received, name](CameraInfo::ConstSharedPtr msg) {
          received[name].push_back(std::move(msg));
        }));
  }
  ASSERT_TRUE(
    sim.spin_until(
      [&]() {
        for (const auto & camera : cameras) {
          if (received[camera.second].size() < kMessages) {
            return false;
          }
        }
        return true;
      }));
  subs.clear();

  const double fx = kW / 2.0 / std::tan(kHfov / 2.0);  // 93.5, square pixels: fy too
  for (const auto & camera : cameras) {
    const std::string & name = camera.second;
    for (size_t i = 0; i < received[name].size(); ++i) {
      SCOPED_TRACE(name + ", message " + std::to_string(i));
      const CameraInfo & info = *received[name][i];
      EXPECT_EQ(static_cast<uint32_t>(kW), info.width);
      EXPECT_EQ(static_cast<uint32_t>(kH), info.height);
      EXPECT_NEAR(fx, info.k[0], 1e-3 * fx);
      EXPECT_NEAR(fx, info.k[4], 1e-3 * fx);
      EXPECT_NEAR(kW / 2.0, info.k[2], 0.5);
      EXPECT_NEAR(kH / 2.0, info.k[5], 0.5);
      EXPECT_DOUBLE_EQ(info.k[0], info.p[0]);
      EXPECT_DOUBLE_EQ(info.k[4], info.p[5]);
    }
  }
}
