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
// An SDF depth camera's <depth_camera><clip>, the depth's own range, is applied as
// Gazebo's sensor applies it: three depth cameras look at the box, whose face is 2.5 m
// ahead, one with no range of its own, one whose range ends at 2 m and one that starts at
// 3 m. The middle of each depth image is what Gazebo's own sensor of it gives (over
// gz-transport), and only the first sees the box. Skipped where gz-rendering's depth camera
// has no range of its own (gz-rendering 10, Jetty), where the plugin does not apply it.

#include <gtest/gtest.h>

#include <gz/msgs/image.pb.h>

#include <cmath>
#include <cstring>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <gz/transport/Node.hh>

#include "plugin/sensors_test_utils.hpp"

using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::world;

namespace
{

/// A depth camera of the model, looking along +x at the box; `range` goes in <camera>.
std::string depth_camera(const std::string & name, const std::string & range)
{
  return "<sensor name=\"" + name + "\" type=\"depth_camera\"><update_rate>30</update_rate>"
         "<topic>" + name + "</topic><camera><horizontal_fov>0.5</horizontal_fov>"
         "<image><width>16</width><height>12</height><format>R_FLOAT32</format></image>"
         "<clip><near>0.1</near><far>20</far></clip>" + range + "</camera></sensor>";
}

/// The test world, with a model of the three cameras at the origin whose plugin takes them.
std::string clip_world()
{
  std::string sdf = world("");
  const std::string eye =
    "<model name=\"eye\"><static>true</static><link name=\"l\">" +
    depth_camera("plain", "") +
    depth_camera("far2", "<depth_camera><clip><near>0.1</near><far>2</far></clip>"
      "</depth_camera>") +
    depth_camera("near3", "<depth_camera><clip><near>3</near><far>20</far></clip>"
      "</depth_camera>") +
    "</link><plugin filename=\"gz_sensors_rosidl_buffer-system\" "
    "name=\"gz_sensors_rosidl_buffer::RosidlBufferSensors\"><mode>" +
    gz_sensors_rosidl_buffer_test::test_mode() + "</mode><storage>" +
    gz_sensors_rosidl_buffer_test::test_storage() + "</storage></plugin></model>";
  sdf.insert(sdf.rfind("</world>"), eye);
  return sdf;
}

/// The middle value of a 32FC1 image's data.
float middle(const std::string & data, unsigned int width, unsigned int height)
{
  float value = 0.0f;
  const size_t at = (static_cast<size_t>(height / 2) * width + width / 2) * sizeof(float);
  std::memcpy(&value, data.data() + at, sizeof(float));
  return value;
}

/// The latest middle value of Gazebo's own sensor of each camera, over gz-transport.
class GazeboDepths
{
public:
  void listen(const std::string & topic)
  {
    node_.Subscribe("/" + topic, std::function<void(const gz::msgs::Image &)>(
        [this, topic](const gz::msgs::Image & msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          values_[topic] = middle(msg.data(), msg.width(), msg.height());
        }));
  }

  std::optional<float> value(const std::string & topic)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto it = values_.find(topic);
    return it == values_.end() ? std::nullopt : std::optional<float>(it->second);
  }

private:
  std::mutex mutex_;
  std::map<std::string, float> values_;
  gz::transport::Node node_;
};

/// Whether two depths are the same: both the same infinity, or both NaN, or within 1 cm.
bool same(float a, float b)
{
  if (std::isnan(a) || std::isnan(b)) {
    return std::isnan(a) && std::isnan(b);
  }
  if (std::isinf(a) || std::isinf(b)) {
    return a == b;
  }
  return std::abs(a - b) < 0.01f;
}

}  // namespace

TEST(DepthClip, TheDepthsOwnRangeAsGazebos)
{
#ifndef GZ_SENSORS_ROSIDL_BUFFER_HAVE_DEPTH_CLIP
  // Nor does Gazebo's own depth camera there: gz-sensors 10 applies the range only to its
  // RGB-D camera, so there is nothing to compare with.
  GTEST_SKIP() << "this gz-rendering's depth camera has no depth range of its own "
    "(gz-rendering pull request 1418): <depth_camera><clip> is not applied";
#endif
  Simulation sim(clip_world());
  GazeboDepths gazebo;
  std::map<std::string, std::unique_ptr<Listener>> plugin;
  for (const char * name : {"plain", "far2", "near3"}) {
    gazebo.listen(name);
    plugin[name] = std::make_unique<Listener>(sim.node(), std::string("/") + name);
  }
  ASSERT_TRUE(sim.spin_until([&]() {
      for (const char * name : {"plain", "far2", "near3"}) {
        if (!plugin[name]->image || !gazebo.value(name)) {
          return false;
        }
      }
      return true;
    }));

  std::map<std::string, float> ours;
  for (const char * name : {"plain", "far2", "near3"}) {
    const auto & msg = *plugin[name]->image;
    const std::string data(msg.data.begin(), msg.data.end());
    ours[name] = middle(data, msg.width, msg.height);
    std::cout << name << ": the plugin " << ours[name] << ", Gazebo " << *gazebo.value(name)
              << "\n";
    EXPECT_TRUE(same(ours[name], *gazebo.value(name))) << name;
  }
  // Without a range of its own it sees the box; the others do not.
  EXPECT_NEAR(2.5f, ours["plain"], 0.05f);
  EXPECT_FALSE(std::isfinite(ours["far2"])) << "seen beyond the depth's far clip";
  EXPECT_FALSE(std::isfinite(ours["near3"])) << "seen nearer than the depth's near clip";
}
