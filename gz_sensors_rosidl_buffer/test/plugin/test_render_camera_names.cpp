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
// The plugin's render sensors are named rosidl_buffer#<n>_<sensor> (and a bounding box
// camera's boxes rosidl_buffer#<n>_<sensor>_boxes): systems that add a render pass to a
// sensor's camera find them by it (README, "Render passes of other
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
  std::string sensors = "<lidar name=\"lidar\"><samples>32</samples>"
    "<vertical_samples>1</vertical_samples><near>0.1</near><far>10</far></lidar>";
  for (const char * kind : {"camera", "bounding_box_camera", "rgbd_camera", "depth_camera",
      "wide_angle_camera", "thermal_camera", "segmentation_camera"})
  {
    sensors += std::string("<") + kind + " name=\"" + kind + "\">" + kSize + "</" + kind + ">";
  }
  Simulation sim(world(sensors));
  Listener cam(sim.node(), "/camera/image"), boxes(sim.node(), "/bounding_box_camera/image");
  ASSERT_TRUE(sim.spin_until([&]() {return cam.image && boxes.image;}));
  // The plugin's sensors are all made, and none is added or removed while the scene is read.
  // (It is read with the server running: stopping it unloads the render engine and its
  // scene.)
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
  for (const char * sensor : {"camera", "rgbd_camera", "depth_camera", "wide_angle_camera",
      "thermal_camera", "segmentation_camera", "lidar",
      "bounding_box_camera",  // the bounding box camera's image
      "bounding_box_camera_boxes"})  // its boxes
  {
    EXPECT_EQ(1u, names.count(sensor)) << sensor;
  }
}
