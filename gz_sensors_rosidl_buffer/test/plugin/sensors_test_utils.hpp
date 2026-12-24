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
// What the tests of the system in a running simulation share: a small world with the
// Sensors system and the plugin (its elements given by the test), a Gazebo server that
// runs it in this process with headless rendering, and a ROS 2 node to receive from.
// They render for real (ogre2; a software GL is enough for the cpu mode).

#ifndef PLUGIN__SENSORS_TEST_UTILS_HPP_
#define PLUGIN__SENSORS_TEST_UTILS_HPP_

#include <gtest/gtest.h>

#include <chrono>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace gz_sensors_rosidl_buffer_test
{

/// An environment variable's value, or `otherwise` without it.
inline std::string env(const char * name, const char * otherwise)
{
  const char * value = std::getenv(name);
  return value ? value : otherwise;
}

/// The mode under test (SENSORS_TEST_MODE: cpu, the default, or gpu) and the storage of the
/// gpu mode (SENSORS_TEST_STORAGE: cuda, the default, qc, or cpu, which needs no
/// accelerator).
inline std::string test_mode() {return env("SENSORS_TEST_MODE", "cpu");}
inline std::string test_storage() {return env("SENSORS_TEST_STORAGE", "cuda");}
inline bool testing_gpu() {return test_mode() == "gpu";}

/// The size of the tests' images, as elements of a sensor.
inline const char * const kSize = "<width>64</width><height>48</height>";

/// The messages of an image topic: how many, and the latest.
struct Listener
{
  Listener(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<sensor_msgs::msg::Image>(
        topic, 3, [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {
          image = std::move(msg);
          ++count;
        })) {}
  sensor_msgs::msg::Image::ConstSharedPtr image;
  int count = 0;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub;
};

/// The messages of a topic of any type: how many, and the latest.
template<typename MessageT>
struct Messages
{
  Messages(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<MessageT>(
        topic, 3, [this](std::shared_ptr<const MessageT> msg) {
          last = std::move(msg);
          ++count;
        })) {}
  std::shared_ptr<const MessageT> last;
  int count = 0;
  typename rclcpp::Subscription<MessageT>::SharedPtr sub;
};

/// What is written to stdout and stderr (Gazebo's console among it) from the making of
/// this to text(), which also writes it back where it was going. A test that ends before
/// its text() (a failed ASSERT) gives both back as well: gtest has one capturer of each.
class CapturedConsole
{
public:
  CapturedConsole()
  {
    testing::internal::CaptureStdout();
    testing::internal::CaptureStderr();
  }

  ~CapturedConsole()
  {
    if (capturing_) {
      text();
    }
  }

  CapturedConsole(const CapturedConsole &) = delete;
  CapturedConsole & operator=(const CapturedConsole &) = delete;

  /// What was written since the making of this; once, and nothing is captured after it.
  std::string text()
  {
    if (!capturing_) {
      return {};
    }
    capturing_ = false;
    const std::string out = testing::internal::GetCapturedStdout();
    const std::string err = testing::internal::GetCapturedStderr();
    std::cout << out << std::flush;
    std::cerr << err << std::flush;
    return out + err;
  }

private:
  bool capturing_ = true;
};

/// Whether `text` has `what`.
inline bool has(const std::string & text, const std::string & what)
{
  return text.find(what) != std::string::npos;
}

/// A world with a lit box in front of the origin, the Sensors system and the plugin with
/// `plugin_elements` (the sensors, and anything else of its <plugin>) in the mode under
/// test (test_mode(), test_storage()).
inline std::string world(const std::string & plugin_elements)
{
  return
    R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="test">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz_sensors_rosidl_buffer-system"
            name="gz_sensors_rosidl_buffer::RosidlBufferSensors">
      <mode>)"
    +
    test_mode() + "</mode><storage>" + test_storage() + R"(</storage>
      <rate>30</rate>)"
    +
    plugin_elements +
    R"(
    </plugin>
    <light type="directional" name="sun">
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="box">
      <static>true</static>
      <pose>3 0 0 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual>
      </link>
    </model>
  </world>
</sdf>)";
}

/// A Gazebo server running a world (see world()) in the background, and a node.
/// One per process: a second server in a process loads the render engine again, which
/// is not reliable (a test with several cases shares one, made in SetUpTestSuite).
/// It must be destroyed before main() returns (in TearDownTestSuite, or as a local of
/// the test), after every subscription made with its node: see its destructor.
class Simulation
{
public:
  /// `before_run`, if given, is called with the server before it runs (to add systems).
  explicit Simulation(
    const std::string & sdf,
    const std::function<void(gz::sim::Server &)> & before_run = {})
  {
    // The system under test, from the build tree (SYSTEM_PLUGIN_DIR, set by CMake).
    const char * path = std::getenv("GZ_SIM_SYSTEM_PLUGIN_PATH");
    const std::string paths = std::string(SYSTEM_PLUGIN_DIR) +
      (path ? ":" + std::string(path) : "");
    setenv("GZ_SIM_SYSTEM_PLUGIN_PATH", paths.c_str(), 1);
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
      owns_context_ = true;
    }
    node_ = rclcpp::Node::make_shared("sensors_test");
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    gz::sim::ServerConfig config;
    config.SetSdfString(sdf);
    config.SetHeadlessRendering(true);
    server_ = std::make_unique<gz::sim::Server>(config);
    if (before_run) {
      before_run(*server_);
    }
    server_->Run(false, 0, false);
  }

  /// Nothing of ROS is left for exit(): the server first (the plugin's destructor lets
  /// its publishers and node go, and the plugin does not shut down a context that is not
  /// its own), then the executor and the node, then the context. A context still up at
  /// exit() is shut down by rclcpp from an exit handler, among the destructors of the
  /// other libraries' statics, in an order that is not this program's to choose: the
  /// rosidl::Buffer backends, which the middleware loaded for this context, may be
  /// unloaded before it (class_loader warns, and the heap is corrupted).
  ~Simulation()
  {
    server_->Stop();
    server_.reset();
    executor_.reset();
    node_.reset();
    if (owns_context_ && rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  rclcpp::Node & node() {return *node_;}
  gz::sim::Server & server() {return *server_;}

  /// Spins the node until `done` or `timeout`; whether it was done.
  bool spin_until(
    const std::function<bool()> & done,
    std::chrono::seconds timeout = std::chrono::seconds(60))
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (!done() && std::chrono::steady_clock::now() < end) {
      executor_->spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return done();
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  std::unique_ptr<gz::sim::Server> server_;
  bool owns_context_ = false;  // rclcpp::init was this object's: so is the shutdown
};

}  // namespace gz_sensors_rosidl_buffer_test

#endif  // PLUGIN__SENSORS_TEST_UTILS_HPP_
