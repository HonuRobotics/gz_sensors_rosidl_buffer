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
// A sensor is rendered only while one of its topics has a subscriber, as Gazebo's: with
// nobody listening it costs the GPU nothing. Built twice: as is, and with
// TEST_ALWAYS_RENDER, whose <always_render> renders it whatever the subscribers.
//
// The frames rendered are counted by the plugin's <log_timing>, which logs a line every
// 300 rendered sensor frames: a camera at 30 Hz renders 300 frames in 10 s of simulation
// time if it renders at every period. The world runs at real time, so that the render
// thread keeps up with every period (unthrottled, gz-sim drops the frames it cannot
// render in time, and the count would say nothing).

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>

#include <gz/common/Console.hh>

#include "plugin/sensors_test_utils.hpp"

using gz_sensors_rosidl_buffer_test::CapturedConsole;
using gz_sensors_rosidl_buffer_test::has;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;

namespace
{

#ifdef TEST_ALWAYS_RENDER
const char * const kAlways = "<always_render>true</always_render>";
#else
const char * const kAlways = "";
#endif

// What <log_timing> writes after 300 rendered sensor frames.
const char * const k300 = "mean per sensor frame over 300:";

/// The test world, run at real time.
std::string real_time_world(const std::string & elements)
{
  std::string sdf = world(elements);
  const std::string unthrottled = "<real_time_factor>0</real_time_factor>";
  sdf.replace(sdf.find(unthrottled), unthrottled.size(), "<real_time_factor>1</real_time_factor>");
  return sdf;
}

/// The simulation steps run (1 ms each).
uint64_t steps(Simulation & sim)
{
  const std::optional<uint64_t> n = sim.server().IterationCount();
  return n ? *n : 0;
}

/// Spins until `count` more steps (ms of simulation time) have run.
bool run_for(Simulation & sim, uint64_t count)
{
  const uint64_t end = steps(sim) + count;
  return sim.spin_until([&]() {return steps(sim) >= end;}, std::chrono::seconds(120));
}

}  // namespace

TEST(RenderWhenSubscribed, OnlyWhileSomeoneListens)
{
  // <log_timing>'s lines are gzmsg
  gz::common::Console::SetVerbosity(3);
  CapturedConsole before;
  Simulation sim(real_time_world(std::string("<log_timing>true</log_timing>") + kAlways +
    "<camera name=\"cam\">" + kSize + "</camera>"));
  // 12 s of simulation time with nobody on its topics: 360 periods of 30 Hz.
  ASSERT_TRUE(run_for(sim, 12000));
  const std::string idle = before.text();
#ifdef TEST_ALWAYS_RENDER
  EXPECT_TRUE(has(idle, k300)) << "<always_render> did not render without a subscriber";
#else
  EXPECT_FALSE(has(idle, k300)) << "rendered with nobody listening";

  // A subscriber gets frames from the next period on.
  {
    Listener cam(sim.node(), "/cam/image");
    ASSERT_TRUE(sim.spin_until([&]() {return cam.count >= 20;}))
      << "a subscriber that came got " << cam.count << " frames";
    EXPECT_EQ(64u, cam.image->width);
  }

  // Gone again: no more frames rendered. Fewer than 300 were (the first, and those the
  // subscriber had), so another 12 s without one must not reach 300.
  CapturedConsole after;
  ASSERT_TRUE(run_for(sim, 12000));
  EXPECT_FALSE(has(after.text(), k300)) << "still rendered after the subscriber went";
#endif
}
