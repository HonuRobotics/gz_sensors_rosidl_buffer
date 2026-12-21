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
// A sensor sees only the visuals whose <visibility_flags> share a bit with its
// <visibility_mask>, as Gazebo's: the plugin's own sensors and the SDF ones. (A world can
// hide a surface from a lidar this way: VRX hides the sea from its lidars.)

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <set>
#include <string>

#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Listener;
using gz_sensors_rosidl_buffer_test::Simulation;
using sensor_msgs::msg::LaserScan;

namespace
{

/// A lidar of the plugin, along x, a LaserScan of 32 rays 2.5 m from the box.
std::string lidar(const std::string & name, const std::string & mask)
{
  return "<lidar name=\"" + name + "\"><samples>32</samples>"
         "<min_angle>-0.2</min_angle><max_angle>0.2</max_angle>"
         "<near>0.1</near><far>10</far><laser_scan>true</laser_scan>" + mask + "</lidar>";
}

/// The world of sensors_test_utils, its box seen only by flag 8, with an SDF lidar
/// masked as VRX's (7) next to the plugin's sensors.
std::string world()
{
  std::string sdf = gz_sensors_rosidl_buffer_test::world(
    "<sdf_sensors>true</sdf_sensors>" +
    lidar("masked", "<visibility_mask>7</visibility_mask>") + lidar("open", "") +
    std::string("<camera name=\"masked_camera\">") + kSize +
    "<visibility_mask>7</visibility_mask></camera>" +
    "<camera name=\"open_camera\">" + kSize + "</camera>");
  const std::string visual = "<visual name=\"v\">";
  sdf.replace(sdf.find(visual), visual.size(),
    visual + "<visibility_flags>8</visibility_flags>");
  const std::string sdf_lidar =
    R"(
    <model name="robot">
      <static>true</static>
      <link name="link">
        <sensor name="sdf_lidar" type="gpu_lidar">
          <topic>/sdf_lidar</topic>
          <update_rate>30</update_rate>
          <lidar>
            <scan>
              <horizontal><samples>32</samples><min_angle>-0.2</min_angle>
                <max_angle>0.2</max_angle></horizontal>
            </scan>
            <range><min>0.1</min><max>10</max></range>
            <visibility_mask>7</visibility_mask>
          </lidar>
        </sensor>
      </link>
    </model>
  </world>)";
  sdf.replace(sdf.rfind("</world>"), std::string("</world>").size(), sdf_lidar);
  return sdf;
}

struct Scans
{
  Scans(rclcpp::Node & node, const std::string & topic)
  : sub(node.create_subscription<LaserScan>(
        topic, 3, [this](LaserScan::ConstSharedPtr msg) {scan = std::move(msg);})) {}
  LaserScan::ConstSharedPtr scan;
  rclcpp::Subscription<LaserScan>::SharedPtr sub;
};

int hits(const LaserScan & scan)
{
  int n = 0;
  for (float r : scan.ranges) {
    n += std::isfinite(r) && r < scan.range_max;
  }
  return n;
}

size_t colors(const sensor_msgs::msg::Image & image)
{
  std::set<uint32_t> seen;
  for (size_t i = 0; i + 2 < image.data.size(); i += 3) {
    seen.insert(image.data[i] << 16 | image.data[i + 1] << 8 | image.data[i + 2]);
  }
  return seen.size();
}

}  // namespace

TEST(VisibilityMask, ASensorSeesOnlyTheVisualsItsMaskShares)
{
  Simulation sim(world());
  Scans masked(sim.node(), "/masked/scan"), open(sim.node(), "/open/scan"),
  sdf_lidar(sim.node(), "/sdf_lidar");
  Listener masked_camera(sim.node(), "/masked_camera/image"),
  open_camera(sim.node(), "/open_camera/image");
  ASSERT_TRUE(sim.spin_until([&]() {
      return masked.scan && open.scan && sdf_lidar.scan && masked_camera.image &&
             open_camera.image;
    }));
  // Every ray of the lidar with no mask hits the box, 2.5 m away.
  EXPECT_EQ(32, hits(*open.scan));
  EXPECT_NEAR(2.5, open.scan->ranges[16], 0.05);
  // Mask 7 has no bit of flag 8: nothing there.
  EXPECT_EQ(0, hits(*masked.scan));
  EXPECT_EQ(0, hits(*sdf_lidar.scan));
  // The camera with no mask sees the lit box on the background; the masked one only
  // the background.
  EXPECT_GT(colors(*open_camera.image), 1u);
  EXPECT_EQ(1u, colors(*masked_camera.image));
}
