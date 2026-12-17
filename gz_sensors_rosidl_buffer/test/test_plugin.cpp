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

// The system is a Gazebo plugin with the interfaces a world needs from it. No
// rendering: this runs anywhere.

#include <gtest/gtest.h>

#include <string>

#include <gz/plugin/Loader.hh>
#include <gz/sim/System.hh>

TEST(RosidlBufferSensors, IsAGazeboSystem)
{
  gz::plugin::Loader loader;
  const auto names = loader.LoadLib(PLUGIN_PATH);
  ASSERT_EQ(1u, names.count("gz_sensors_rosidl_buffer::RosidlBufferSensors"));
  auto plugin = loader.Instantiate("gz_sensors_rosidl_buffer::RosidlBufferSensors");
  ASSERT_TRUE(plugin);
  EXPECT_NE(nullptr, plugin->QueryInterface<gz::sim::System>());
  EXPECT_NE(nullptr, plugin->QueryInterface<gz::sim::ISystemConfigure>());
  EXPECT_NE(nullptr, plugin->QueryInterface<gz::sim::ISystemPreUpdate>());
  // The SDF sensors (<sdf_sensors>) are found after each step.
  EXPECT_NE(nullptr, plugin->QueryInterface<gz::sim::ISystemPostUpdate>());
  EXPECT_NE(nullptr, plugin->QueryInterface<gz::sim::ISystemReset>());
}
