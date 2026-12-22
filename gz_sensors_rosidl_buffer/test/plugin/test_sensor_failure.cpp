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
// A sensor whose frame fails stops alone: the plugin's other sensors go on. The failure is
// a real one of the gpu mode: a lidar of 6000 samples is made and rendered (the cpu mode
// publishes it), but the texture its points are converted into would be 36000 texels
// wide (24 bytes a point, 4 a texel), more than an OpenGL texture can be on today's GPUs
// (GL_MAX_TEXTURE_SIZE: 32768 on NVIDIA's, less on others), so what the storage needs of
// it cannot be made. The mode is that of SENSORS_TEST_MODE (cpu; gpu with
// SENSORS_TEST_STORAGE on a machine with the accelerator): in the cpu mode nothing fails,
// and the test says that the lidar is good.

#include <gtest/gtest.h>

#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

#include "gz/common/Console.hh"
#include "plugin/sensors_test_utils.hpp"
#include "plugin/spawn_test_utils.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

using gz_sensors_rosidl_buffer_test::env;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::model;
using gz_sensors_rosidl_buffer_test::plugin;
using gz_sensors_rosidl_buffer_test::remove_model;
using gz_sensors_rosidl_buffer_test::spawn_model;
using gz_sensors_rosidl_buffer_test::spawn_world;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::testing_gpu;
using sensor_msgs::msg::PointCloud2;

namespace
{

const bool kGpu = testing_gpu();

/// A lidar whose cloud the gpu mode cannot convert (see the top of the file).
std::string wide_lidar(const std::string & name, const std::string & inside = "")
{
  return "<lidar name=\"" + name + "\">" + inside +
         "<samples>6000</samples><vertical_samples>2</vertical_samples></lidar>";
}

/// A mast whose own plugin has such a lidar, with a camera before it and a bounding box
/// camera after it in the order the sensors are made and rendered in.
std::string mast()
{
  const std::string on = "<parent>mast::link</parent>";
  return model("mast", 2, plugin("<sdf_sensors>false</sdf_sensors><camera name=\"top\">" +
           on + kSize + "</camera>" + wide_lidar("sweep", on) +
           "<bounding_box_camera name=\"boxes\">" + on + kSize + "</bounding_box_camera>"));
}

/// The world's plugin has a camera: another instance, which goes on too.
std::string world()
{
  return spawn_world(plugin(std::string("<camera name=\"keep\">") + kSize + "</camera>"));
}

/// The error of a sensor that stops alone (the end of it).
const char kStops[] = "the sensor stops, the plugin's other sensors go on";

/// How many times `what` is in `text`.
int count(const std::string & text, const std::string & what)
{
  int n = 0;
  for (size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) {
    ++n;
  }
  return n;
}

/// Counts the clouds of a topic and keeps the last.
struct Clouds
{
  Clouds(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<PointCloud2>(
        topic, 10, [this](PointCloud2::ConstSharedPtr m) {
          last = std::move(m);
          ++count;
        }))
  {
  }
  PointCloud2::ConstSharedPtr last;
  int count = 0;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub;
};

class SensorFailure : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    // SENSORS_TEST_VERBOSITY=3 shows the plugin's messages (the error of the sensor).
    gz::common::Console::SetVerbosity(std::stoi(env("SENSORS_TEST_VERBOSITY", "1")));
    sim_ = std::make_unique<Simulation>(world());
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
  }

  /// `more` new frames of each of the topics: their sensors go on.
  static bool keep_publishing(const std::string & a, const std::string & b, int more = 5)
  {
    Listener first(sim_->node(), a), second(sim_->node(), b);
    return sim_->spin_until([&]() {return first.count >= more && second.count >= more;});
  }

  /// What the lidar of `topic` does next to the two sensors of the image topics, which go
  /// on: it publishes at its size (the cpu mode, and the gpu mode on a GPU whose textures
  /// take its row), or it stops and its publisher goes (`stopped`).
  static void expect_alone(
    const std::string & topic, const std::string & a, const std::string & b, bool & stopped)
  {
    Clouds clouds(sim_->node(), topic);
    ASSERT_TRUE(keep_publishing(a, b));
    ASSERT_TRUE(sim_->spin_until([&]() {
        return clouds.count >= 2 || (kGpu && sim_->node().count_publishers(topic) == 0);
      }));
    stopped = clouds.count == 0;
    if (!stopped) {
      EXPECT_EQ(6000u, clouds.last->width);
      EXPECT_EQ(2u, clouds.last->height);
    }
    // The sensor made before it and the one made after it, in frames after its end.
    EXPECT_TRUE(keep_publishing(a, b));
    EXPECT_EQ(stopped ? 0u : 1u, sim_->node().count_publishers(topic));
    EXPECT_EQ(1u, sim_->node().count_publishers(a));
    EXPECT_EQ(1u, sim_->node().count_publishers(b));
    EXPECT_TRUE(sim_->server().Running());
  }

  static std::unique_ptr<Simulation> sim_;
};

std::unique_ptr<Simulation> SensorFailure::sim_;

}  // namespace

// The lidar stops alone, in the gpu mode, with one error. A model spawned again is other
// sensors: it is tried again, fails again, alone again, and what it had made the first
// time went with it. The test cannot ask the GPU of the server for its limit (the context
// is the render thread's): it goes by what the lidar does, and a GPU whose textures take
// the row makes it a test of the cpu mode's kind, which it says.
TEST_F(SensorFailure, TheSensorStopsAndTheOthersGoOn)
{
  bool failed = false;
  for (int round = 0; round < 3; ++round) {
    SCOPED_TRACE("round " + std::to_string(round));
    testing::internal::CaptureStderr();
    bool stopped = false;
    ASSERT_TRUE(spawn_model(mast()));
    expect_alone("/sweep/points", "/top/image", "/boxes/image", stopped);
    EXPECT_TRUE(keep_publishing("/keep/image", "/top/image"));
    ASSERT_TRUE(remove_model("mast"));
    EXPECT_TRUE(sim_->spin_until([&]() {
        return sim_->node().count_publishers("/top/image") == 0 &&
               sim_->node().count_publishers("/boxes/image") == 0 &&
               sim_->node().count_publishers("/sweep/points") == 0;
      }));
    EXPECT_TRUE(keep_publishing("/keep/image", "/keep/image"));
    // Said once for a sensor that stops, not once a frame; and not at all otherwise.
    const std::string errors = testing::internal::GetCapturedStderr();
    std::cerr << errors;
    EXPECT_EQ(stopped ? 1 : 0, count(errors, kStops));
    EXPECT_EQ(stopped ? 1 : 0, count(errors, "sweep: "));
    failed = failed || stopped;
  }
  if (kGpu && !failed) {
    GTEST_SKIP() << "this GPU's textures take a row of 36000 texels: nothing failed";
  }
}
