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
// The plugin's render cameras are named rosidl_buffer#<n>_<sensor>: systems that add a
// render pass to a sensor's camera find them by it (README, "Render passes of other
// systems"). The server runs in this process, so its render scene is this test's too.

#include <gtest/gtest.h>

#include <regex>
#include <set>
#include <string>

#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Sensor.hh>

#include "plugin/sensors_test_utils.hpp"

using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;

TEST(RenderCameraNames, TheCamerasAreNamedAfterTheirSensor)
{
  Simulation sim(world(std::string("<camera name=\"cam\">") + kSize + "</camera>" +
    "<bounding_box_camera name=\"boxes\">" + kSize + "</bounding_box_camera>"));
  Listener cam(sim.node(), "/cam/image"), boxes(sim.node(), "/boxes_image");
  ASSERT_TRUE(sim.spin_until([&]() {return cam.image && boxes.image;}));
  auto scene = gz::rendering::sceneFromFirstRenderEngine();
  ASSERT_NE(nullptr, scene);
  // Every sensor of the scene whose name is the plugin's, with its number taken out
  std::set<std::string> names;
  const std::regex ours("rosidl_buffer#[0-9]+_(.*)");
  for (unsigned int i = 0; i < scene->SensorCount(); ++i) {
    std::smatch m;
    const std::string name = scene->SensorByIndex(i)->Name();
    if (std::regex_match(name, m, ours)) {
      names.insert(m[1]);
    }
  }
  EXPECT_EQ(1u, names.count("cam"));
  EXPECT_EQ(1u, names.count("boxes"));  // the bounding box camera's image
  EXPECT_EQ(1u, names.count("boxes_boxes"));  // its boxes
}
