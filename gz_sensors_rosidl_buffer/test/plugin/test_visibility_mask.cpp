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
// hide a surface from a lidar this way: VRX hides the sea from its lidars.) Each kind, with
// a mask and without, in front of a box seen only by flag 8: gz-rendering applies the mask
// to the camera, the wide angle camera and the lidar, and to the bounding box camera's boxes
// since its pull request 1434; its depth (so the depth and RGB-D cameras), thermal and
// segmentation cameras see every visual, and the plugin says so.

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <gz/common/Console.hh>

#include "plugin/sensors_test_utils.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

using gz_sensors_rosidl_buffer_test::CapturedConsole;
using gz_sensors_rosidl_buffer_test::has;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Messages;
using gz_sensors_rosidl_buffer_test::Simulation;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::LaserScan;
using vision_msgs::msg::Detection2DArray;

namespace
{

const char kMask[] = "<visibility_mask>7</visibility_mask>";  // no bit of the box's 8

/// A lidar of the plugin, along x, a LaserScan of 32 rays 2.5 m from the box.
std::string lidar(const std::string & name, const std::string & mask)
{
  return "<lidar name=\"" + name + "\"><samples>32</samples>"
         "<min_angle>-0.2</min_angle><max_angle>0.2</max_angle>"
         "<near>0.1</near><far>10</far><laser_scan>true</laser_scan>" + mask + "</lidar>";
}

/// The kinds of cameras, each made <kind>_masked and <kind>_open.
const std::vector<std::string> & cameras()
{
  static const std::vector<std::string> kinds = {"camera", "wide_angle_camera",
    "bounding_box_camera", "rgbd_camera", "depth_camera", "thermal_camera",
    "segmentation_camera"};
  return kinds;
}

/// The world of sensors_test_utils, its box seen only by flag 8, with a temperature and a
/// label (for the thermal, segmentation and bounding box cameras), and an SDF lidar
/// masked as VRX's (7) next to the plugin's sensors.
std::string world()
{
  std::string sensors = "<sdf_sensors>true</sdf_sensors>" + lidar("masked", kMask) +
    lidar("open", "");
  for (const std::string & kind : cameras()) {
    sensors += "<" + kind + " name=\"" + kind + "_masked\">" + kSize + kMask + "</" + kind +
      "><" + kind + " name=\"" + kind + "_open\">" + kSize + "</" + kind + ">";
  }
  std::string sdf = gz_sensors_rosidl_buffer_test::world(sensors);
  const std::string visual_end = "</geometry></visual>";
  sdf.replace(sdf.find(visual_end), visual_end.size(),
    "</geometry><visibility_flags>8</visibility_flags>"
    "<plugin filename=\"gz-sim-thermal-system\" name=\"gz::sim::systems::Thermal\">"
    "<temperature>310</temperature></plugin>"
    "<plugin filename=\"gz-sim-label-system\" name=\"gz::sim::systems::Label\">"
    "<label>10</label></plugin></visual>");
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

int hits(const LaserScan & scan)
{
  int n = 0;
  for (float r : scan.ranges) {
    n += std::isfinite(r) && r < scan.range_max;
  }
  return n;
}

/// How many different pixels an image has, of any encoding: 1 for the background alone
/// (no ground, no noise), more with the box.
size_t pixels(const Image & image)
{
  const size_t bytes = image.width ? image.step / image.width : 0;
  std::set<std::string> seen;
  for (size_t row = 0; bytes && row < image.height; ++row) {
    for (size_t col = 0; col < image.width; ++col) {
      seen.emplace(reinterpret_cast<const char *>(image.data.data()) + row * image.step +
        col * bytes, bytes);
    }
  }
  return seen.size();
}

}  // namespace

TEST(VisibilityMask, ASensorSeesOnlyTheVisualsItsMaskShares)
{
  gz::common::Console::SetVerbosity(3);
  CapturedConsole console;
  Simulation sim(world());
  Messages<LaserScan> masked(sim.node(), "/masked/scan"), open(sim.node(), "/open/scan"),
  sdf_lidar(sim.node(), "/sdf_lidar");
  // The images that show the box, by sensor.
  struct Shown
  {
    std::string sensor;
    std::unique_ptr<Messages<Image>> image;
  };
  std::vector<Shown> shown;
  for (const std::string & kind : cameras()) {
    for (const char * which : {"_masked", "_open"}) {
      const std::string name = kind + which;
      std::vector<std::string> topics = {"/" + name + "/image"};
      if (kind == "depth_camera") {
        topics = {"/" + name + "/depth"};
      } else if (kind == "rgbd_camera") {
        topics.push_back("/" + name + "/depth");
      } else if (kind == "segmentation_camera") {
        topics = {"/" + name + "/labels_map"};
      }
      for (const std::string & topic : topics) {
        shown.push_back({name, std::make_unique<Messages<Image>>(sim.node(), topic)});
      }
    }
  }
  Messages<Detection2DArray> masked_boxes(sim.node(), "/bounding_box_camera_masked/boxes"),
  open_boxes(sim.node(), "/bounding_box_camera_open/boxes");
  ASSERT_TRUE(sim.spin_until([&]() {
      for (const Shown & s : shown) {
        if (s.image->count < 3) {
          return false;
        }
      }
      return masked.last && open.last && sdf_lidar.last && masked_boxes.count >= 3 &&
             open_boxes.count >= 3;
    }));
  const std::string log = console.text();

  // Every ray of the lidar with no mask hits the box, 2.5 m away.
  EXPECT_EQ(32, hits(*open.last));
  EXPECT_NEAR(2.5, open.last->ranges[16], 0.05);
  // Mask 7 has no bit of flag 8: nothing there.
  EXPECT_EQ(0, hits(*masked.last));
  EXPECT_EQ(0, hits(*sdf_lidar.last));

  // Each camera with no mask sees the box on the background; with the mask, the kinds that
  // apply it see only the background, and the others see the box still, with a warning.
  // (If one of those does not see it, gz-rendering applies the mask now: change
  // applies_visibility_mask, its warning and the README.)
  const Image * masked_boxes_image = nullptr;
  for (const Shown & s : shown) {
    SCOPED_TRACE(s.image->sub->get_topic_name());
    const std::string kind = s.sensor.substr(0, s.sensor.rfind('_'));
    const bool applies = kind == "camera" || kind == "wide_angle_camera" ||
      kind == "bounding_box_camera";
    const bool masked_sensor = s.sensor.ends_with("_masked");
    if (masked_sensor && kind == "bounding_box_camera") {
      masked_boxes_image = s.image->last.get();  // below
    } else if (masked_sensor && applies) {
      EXPECT_EQ(1u, pixels(*s.image->last));
    } else {
      EXPECT_GT(pixels(*s.image->last), 1u);
    }
    const std::string warning = s.sensor + ": gz-rendering's " + kind +
      " does not apply <visibility_mask>";
    EXPECT_EQ(masked_sensor && !applies, has(log, warning)) << warning;
  }
  // The bounding box camera's image is the masked camera's, with the boxes drawn on it.
  // gz-rendering applies the mask to the boxes since its pull request 1434 (in Gazebo
  // Rotary's main; not in Rolling's gz_rendering_vendor 0.5.3): before, the box is
  // detected still, and drawn on the background. Once every gz-rendering the plugin supports
  // has 1434, expect masked_boxes' detections empty and its image of one pixel instead.
  EXPECT_EQ(1u, open_boxes.last->detections.size());
  EXPECT_LE(masked_boxes.last->detections.size(), 1u);
  ASSERT_TRUE(masked_boxes_image);
  EXPECT_EQ(masked_boxes.last->detections.empty(), pixels(*masked_boxes_image) == 1u);
}
