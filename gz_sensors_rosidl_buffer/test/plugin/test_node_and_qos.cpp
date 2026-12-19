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
// The plugin's node and the QoS of its publishers, in a running simulation: a <qos> of
// the plugin, one of a sensor over it, and one that is not valid.

#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <string>
#include <utility>

#include "plugin/qos_test_utils.hpp"
#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/image.hpp"

using gz_sensors_rosidl_buffer_test::reliability_of;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;
using sensor_msgs::msg::Image;
using Reliability = rclcpp::ReliabilityPolicy;

namespace
{

const char * kSize = "<width>64</width><height>48</height>";

class NodeAndQos : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    sim_ = std::make_unique<Simulation>(world(
          std::string("<qos><reliability>best_effort</reliability><depth>1</depth></qos>") +
          // The plugin's QoS, also for its compressed twin and its CameraInfo.
          "<camera name=\"fast\">" + kSize +
          "<compression><enabled>true</enabled></compression></camera>" +
          "<lidar name=\"scanner\"><samples>64</samples><vertical_samples>1</vertical_samples>" +
          "<laser_scan>true</laser_scan></lidar>" +
          // Its own, over the plugin's; the depth it does not give is the plugin's.
          "<camera name=\"sure\">" + kSize +
          "<qos><reliability>reliable</reliability></qos></camera>" +
          // Not a reliability: the sensor is left out.
          "<camera name=\"wrong\">" + kSize +
          "<qos><reliability>sometimes</reliability></qos></camera>"));
    // Frames from both cameras: the publishers are there, and matched.
    Image::ConstSharedPtr fast, sure;
    auto fast_sub = sim_->node().create_subscription<Image>(
      "/fast/image", rclcpp::QoS(1).best_effort(),
      [&fast](Image::ConstSharedPtr msg) {fast = std::move(msg);});
    auto sure_sub = sim_->node().create_subscription<Image>(
      "/sure/image", rclcpp::QoS(3).reliable(),
      [&sure](Image::ConstSharedPtr msg) {sure = std::move(msg);});
    frames_ = sim_->spin_until([&]() {return fast && sure;});
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
  }

  static std::unique_ptr<Simulation> sim_;
  static bool frames_;
};

std::unique_ptr<Simulation> NodeAndQos::sim_;
bool NodeAndQos::frames_ = false;

}  // namespace

TEST_F(NodeAndQos, ABestEffortSubscriberGetsFrames)
{
  // And a reliable one those of the sensor that asked for reliable.
  EXPECT_TRUE(frames_);
}

TEST_F(NodeAndQos, ThePluginsQosIsThatOfEveryPublisher)
{
  ASSERT_TRUE(frames_);
  for (const char * topic : {"/fast/image", "/fast/camera_info", "/fast/image/compressed",
      "/scanner/points", "/scanner/scan"})
  {
    EXPECT_EQ(Reliability::BestEffort, reliability_of(sim_->node(), topic)) << topic;
  }
}

TEST_F(NodeAndQos, ASensorsQosIsOverThePlugins)
{
  ASSERT_TRUE(frames_);
  for (const char * topic : {"/sure/image", "/sure/camera_info"}) {
    EXPECT_EQ(Reliability::Reliable, reliability_of(sim_->node(), topic)) << topic;
  }
}

TEST_F(NodeAndQos, ASensorWithAnUnknownReliabilityIsLeftOut)
{
  ASSERT_TRUE(frames_);
  EXPECT_EQ(0u, sim_->node().count_publishers("/wrong/image"));
  EXPECT_EQ(0u, sim_->node().count_publishers("/wrong/camera_info"));
  EXPECT_TRUE(sim_->server().Running());
}

TEST_F(NodeAndQos, TheNodeOffersNoServices)
{
  ASSERT_TRUE(frames_);
  // It is never spun: a service of it would never answer. No parameter services, no type
  // description service.
  const auto nodes = sim_->node().get_node_names();
  ASSERT_NE(nodes.end(), std::find(nodes.begin(), nodes.end(), "/gz_sensors_rosidl_buffer"));
  const auto services = sim_->node().get_service_names_and_types_by_node(
    "gz_sensors_rosidl_buffer", "/");
  std::string names;
  for (const auto & [name, types] : services) {
    (void)types;
    names += name + " ";
  }
  EXPECT_TRUE(services.empty()) << names;
  // Nor the topics nobody writes to.
  for (const char * topic : {"/rosout", "/parameter_events"}) {
    for (const auto & publisher : sim_->node().get_publishers_info_by_topic(topic)) {
      EXPECT_NE("gz_sensors_rosidl_buffer", publisher.node_name()) << topic;
    }
  }
}
