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
// Where gz-sim renders on demand (gz-sim pull request 4405), the plugin asks only for the
// frames its sensors need: a camera at 30 Hz gets its 30 frames per simulated second, and
// the Sensors system renders about as many, not one per step (1000 per second); and none
// once nobody listens to it.
// The frames are counted by a system connected to events::OnDemandPostRender, which is
// emitted in every frame rendered and, unlike PostRender, does not make Gazebo render.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/sim/System.hh>
#include <gz/sim/rendering/Events.hh>

#include "plugin/sensors_test_utils.hpp"

using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;

namespace
{

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
/// Counts the frames the Sensors system renders, and the simulation steps.
class FrameCounter
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPostUpdate
{
public:
  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &,
    gz::sim::EntityComponentManager &, gz::sim::EventManager & events) override
  {
    connection_ = events.Connect<gz::sim::events::OnDemandPostRender>([this]() {++frames;});
  }

  void PostUpdate(
    const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager &) override
  {
    if (!info.paused) {
      sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count();
      ++steps;
    }
  }

  std::atomic<int> frames{0};
  std::atomic<int> steps{0};
  std::atomic<int64_t> sim_ns{0};  // the last step's simulation time

private:
  gz::common::ConnectionPtr connection_;
};
#endif

TEST(RenderOnDemand, OnlyTheFramesOfTheSensorsAreRendered)
{
#ifndef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
  GTEST_SKIP() << "this gz-sim has no on demand rendering (gz-sim pull request 4405): "
    "the Sensors system renders at every step for the plugin";
#else
  auto counter = std::make_shared<FrameCounter>();
  Simulation sim(
    world(std::string("<camera name=\"cam\">") + kSize + "</camera>"),
    [&counter](gz::sim::Server & server) {
      ASSERT_TRUE(server.AddSystem(counter).value_or(false));
    });
  // The stamps of the camera's images: those of the frames of the window counted.
  std::vector<int64_t> stamps;
  std::mutex mutex;
  auto sub = sim.node().create_subscription<sensor_msgs::msg::Image>(
    "/cam/image", 100, [&](sensor_msgs::msg::Image::ConstSharedPtr msg) {
      std::lock_guard<std::mutex> lock(mutex);
      stamps.push_back(rclcpp::Time(msg->header.stamp).nanoseconds());
    });
  auto images = [&] {std::lock_guard<std::mutex> lock(mutex); return stamps.size();};
  // Started: the camera publishes.
  ASSERT_TRUE(sim.spin_until([&] {return images() > 0;}));
  // Two simulated seconds from here: 2000 steps of 1 ms, 60 camera frames.
  const int frames = counter->frames, steps = counter->steps;
  const int64_t from = counter->sim_ns;
  ASSERT_TRUE(sim.spin_until([&] {return counter->steps - steps >= 2000;},
    std::chrono::seconds(240)));
  const int rendered = counter->frames - frames, ran = counter->steps - steps;
  const int64_t to = counter->sim_ns;
  // The messages of the window's frames still on their way.
  sim.spin_until([] {return false;}, std::chrono::seconds(1));
  int published = 0;
  {
    std::lock_guard<std::mutex> lock(mutex);
    for (int64_t t : stamps) {
      published += t > from && t <= to;
    }
  }
  RecordProperty("steps", ran);
  RecordProperty("frames", rendered);
  RecordProperty("images", published);
  // 30 Hz over the `ran` ms of simulated time (steps run while counting: past the 2000),
  // give or take the ends. The images come out of those frames; the simulation runs
  // faster than real time, and the publisher keeps only its last 3 (the default
  // <depth>) for a subscriber that falls behind, so a few may be lost.
  const int expected = ran * 30 / 1000;
  EXPECT_GE(published, expected / 2) << ran << " steps";
  EXPECT_LE(published, expected + 2) << ran << " steps";
  EXPECT_GE(rendered, expected - 2) << ran << " steps";
  // Every step would be 1000 per second; allow a few frames more than the camera's.
  EXPECT_LE(rendered, expected + 10) << ran << " steps, " << published << " images";

  // Nobody listens any more: the camera asks for no frames, and the Sensors system renders
  // none (but the frame or two of the period the subscriber went in).
  sub.reset();
  sim.spin_until([] {return false;}, std::chrono::seconds(1));
  const int idle_frames = counter->frames, idle_steps = counter->steps;
  ASSERT_TRUE(sim.spin_until([&] {return counter->steps - idle_steps >= 2000;},
    std::chrono::seconds(240)));
  const int idle = counter->frames - idle_frames;
  RecordProperty("idle_frames", idle);
  EXPECT_LE(idle, 2) << counter->steps - idle_steps << " steps with nobody listening";
#endif
}

}  // namespace
