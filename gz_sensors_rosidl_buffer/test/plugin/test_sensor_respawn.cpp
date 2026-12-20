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
// A model whose own plugin has one sensor is removed and spawned again under the same
// name, for each kind of sensor, while sensors of the world's plugin go on. gz-rendering's
// sensors do not all take that: some leave things named after them when they are
// destroyed, and a second one of the name fails or ends the server (render_name()); the
// depth and thermal cameras destroy a material Ogre may still draw with, and the next
// full screen pass of any sensor crashes (destroy()). SENSORS_TEST_ONLY=<case> runs one
// case alone (its model's name); SENSORS_TEST_WORLD=<elements> replaces the other sensors
// of the world's plugin (empty: none).

#include <gtest/gtest.h>

#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "gz/common/Console.hh"
#include "plugin/sensors_test_utils.hpp"
#include "plugin/spawn_test_utils.hpp"
#include "rclcpp/rclcpp.hpp"

using gz_sensors_rosidl_buffer_test::env;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::model;
using gz_sensors_rosidl_buffer_test::plugin;
using gz_sensors_rosidl_buffer_test::remove_model;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::spawn_model;
using gz_sensors_rosidl_buffer_test::spawn_world;

namespace
{

/// A model whose own plugin has the sensors under test, on its link.
struct Case
{
  std::string name;      // the model's, and the start of its sensors' names
  std::string elements;  // the sensors, each with its name and parent
  size_t topics;         // those of the sensors
};

/// A sensor's element: `tag` named `name`, on the link of the model `of`, with `inside`.
std::string sensor(
  const std::string & tag, const std::string & name, const std::string & of,
  const std::string & inside)
{
  return "<" + tag + " name=\"" + name + "\"><parent>" + of + "::link</parent>" + inside +
         "</" + tag + ">";
}

std::vector<Case> cases()
{
  const std::string size = kSize;
  const std::string rings = "<samples>64</samples><vertical_samples>4</vertical_samples>";
  const std::string row = "<samples>64</samples><vertical_samples>1</vertical_samples>";
  auto one = [](const std::string & name, const std::string & tag, const std::string & inside,
    size_t topics) {
      return Case{name, sensor(tag, name, name, inside), topics};
    };
  return {
    one("cam", "camera", size, 2),
    one("rgbd", "rgbd_camera", size + "<points>true</points>", 4),
    one("depth", "depth_camera", size + "<points>true</points>", 3),
    one("wide", "wide_angle_camera", size, 2),
    one("lidar", "lidar", rings, 1),
    one("laser", "lidar", row + "<laser_scan>true</laser_scan>", 2),
    one("thermal", "thermal_camera", size, 2),
    one("semantic", "segmentation_camera", size, 3),
    one("panoptic", "segmentation_camera",
      size + "<segmentation_type>panoptic</segmentation_type>", 3),
    one("boxes", "bounding_box_camera", size, 3),
    one("cuboid", "bounding_box_camera", size + "<box_type>3d</box_type>", 3),
    // The kinds the world's plugin has too (see the world).
    {"pair", sensor("lidar", "pair_scan", "pair", rings) +
      sensor("thermal_camera", "pair_heat", "pair", size) +
      sensor("depth_camera", "pair_deep", "pair", size), 1 + 2 + 3},
  };
}

/// The model of a case.
std::string model_of(const Case & c)
{
  return model(c.name, 0, plugin("<sdf_sensors>false</sdf_sensors>" + c.elements));
}

/// The topics that start with `prefix` and have a publisher, with their types.
std::map<std::string, std::string> topics(rclcpp::Node & node, const std::string & prefix)
{
  std::map<std::string, std::string> found;
  for (const auto & [topic, types] : node.get_topic_names_and_types()) {
    // Not those rosidl::Buffer's backends add to a topic (<topic>/_buf_<backend>).
    if (topic.rfind(prefix, 0) == 0 && topic.find("/_buf_") == std::string::npos &&
      !types.empty() && node.count_publishers(topic) > 0)
    {
      found[topic] = types.front();
    }
  }
  return found;
}

class SensorRespawn : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    gz::common::Console::SetVerbosity(std::stoi(env("SENSORS_TEST_VERBOSITY", "1")));
    // The world's own sensors go on rendering while a model's are destroyed: a thermal
    // camera, a depth camera and a lidar, whose full screen passes are what a material
    // destroyed under Ogre's shared triangle breaks (see destroy()).
    const std::string size = kSize;
    const std::string others =
      "<thermal_camera name=\"warm\">" + size + "</thermal_camera>" +
      "<depth_camera name=\"far\">" + size + "</depth_camera>" +
      "<lidar name=\"sweep\"><samples>64</samples><vertical_samples>4</vertical_samples>" +
      "</lidar>";
    sim_ = std::make_unique<Simulation>(
      spawn_world(
        plugin(
          "<camera name=\"keep\">" + size + "</camera>" +
          env("SENSORS_TEST_WORLD", others.c_str()))));
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
  }

  /// `more` new frames of the camera that stays: the render thread goes on.
  static bool keeps_publishing(int more = 3)
  {
    Listener keep(sim_->node(), "/keep/image");
    return sim_->spin_until([&]() {return keep.count >= more;});
  }

  /// Spawns the model of `c`, waits for `messages` of each of its sensors' topics, and
  /// removes it, until its topics are gone.
  static void come_and_go(const Case & c, int messages = 2)
  {
    auto & node = sim_->node();
    const std::string prefix = "/" + c.name;
    ASSERT_TRUE(spawn_model(model_of(c)));
    ASSERT_TRUE(sim_->spin_until([&]() {return topics(node, prefix).size() >= c.topics;}));
    const auto found = topics(node, prefix);
    std::string names;
    for (const auto & [topic, type] : found) {
      names += " " + topic;
    }
    ASSERT_EQ(c.topics, found.size()) << names;
    std::map<std::string, int> counts;
    std::vector<rclcpp::GenericSubscription::SharedPtr> subs;
    for (const auto & [topic, type] : found) {
      counts[topic] = 0;
      int * count = &counts[topic];
      subs.push_back(node.create_generic_subscription(
          topic, type, rclcpp::QoS(3),
          [count](std::shared_ptr<const rclcpp::SerializedMessage>) {++*count;}));
    }
    EXPECT_TRUE(sim_->spin_until([&]() {
        for (const auto & [topic, count] : counts) {
          if (count < messages) {
            return false;
          }
        }
        return true;
      }));
    for (const auto & [topic, count] : counts) {
      EXPECT_GE(count, messages) << topic;
    }
    subs.clear();
    ASSERT_TRUE(remove_model(c.name));
    ASSERT_TRUE(sim_->spin_until([&]() {return topics(node, prefix).empty();}));
  }

  static std::unique_ptr<Simulation> sim_;
};

std::unique_ptr<Simulation> SensorRespawn::sim_;

}  // namespace

TEST_F(SensorRespawn, EachKindOfSensorComesBackUnderItsName)
{
  const std::string only = env("SENSORS_TEST_ONLY", "");
  // In the gpu mode with qc storage a lidar of one row is not converted (#14: its dma-buf
  // is not imported into GL, eglCreateImageKHR 0x3003) and the sensor stops alone (#29):
  // its case would wait in vain for its messages. Left out there until #14 is fixed.
  const bool qc = env("SENSORS_TEST_MODE", "cpu") == "gpu" &&
    env("SENSORS_TEST_STORAGE", "cuda") == "qc";
  for (const Case & c : cases()) {
    if (!only.empty() && only != c.name) {
      continue;
    }
    if (qc && c.elements.find("<vertical_samples>1</vertical_samples>") != std::string::npos) {
      std::cout << "[ SKIPPED  ] " << c.name << ": a lidar of one row with qc storage (#14)\n";
      continue;
    }
    for (int round = 0; round < 3; ++round) {
      SCOPED_TRACE(c.name + ", round " + std::to_string(round));
      come_and_go(c);
      if (::testing::Test::HasFatalFailure()) {
        return;
      }
      EXPECT_TRUE(keeps_publishing());
      ASSERT_TRUE(sim_->server().Running());
    }
  }
}
