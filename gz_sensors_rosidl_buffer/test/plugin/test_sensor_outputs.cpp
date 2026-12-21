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
// What every kind of sensor publishes, in the mode under test (SENSORS_TEST_MODE, cpu by
// default; gpu with SENSORS_TEST_STORAGE on a machine with that accelerator), in a world
// where its content is known: a box (label 10, 310 K) straight ahead, 2.5 m from the
// sensors, a cylinder (20, 373.15 K) and a sphere (30, 500 K) beside it, the sky behind.
// The sensors are 0.1 m above the shapes' centers: no image is the same upside down, so
// the gpu mode's check tells every output's row order from its first frame.
//
// - Every output: its layout (encoding, size, step, fields), frame_id and stamps; the
//   CameraInfo's K and P; the transform of each sensor on /tf_static.
// - Its content where the scene fixes it: the box at the image's center, its distance in
//   the depth image, the point clouds, the lidar and the LaserScan, its temperature in the
//   thermal images, its label in the labels maps and the boxes.
// - The compressed topics of the sensors with <compression>: the camera's JPEG decodes to
//   its raw frame of the same stamp (PSNR), the lidar's cloudini to its points (within
//   half the resolution, the non-finite ones exact).
// - In the gpu mode, that the data is the cpu mode's: the test runs itself in the cpu mode
//   in a child process (one Gazebo server per process) on the same world, which writes its
//   messages of a window of sim time, and compares those of the same stamp, byte for byte
//   (the floats of the lidar's points within the first-frame check's tolerance). And the
//   plugin's own check of each output's first message (logged) must have found 0
//   differences, with no sensor stopped.

#include <gtest/gtest.h>
#include <spdlog/sinks/ostream_sink.h>
#include <sys/prctl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <regex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "gz/common/Console.hh"
#include "opencv2/imgcodecs.hpp"
#include "plugin/sensors_test_utils.hpp"
#include "point_cloud_interfaces/msg/compressed_point_cloud2.hpp"
#include "rclcpp/serialization.hpp"
#include "rendering/first_frame_check.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

using gz_sensors_rosidl_buffer_test::env;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::test_mode;
using gz_sensors_rosidl_buffer_test::test_storage;
using gz_sensors_rosidl_buffer_test::testing_gpu;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;

namespace
{

// The images' size: rows of a multiple of 64 bytes, as the qc storage needs.
constexpr int kW = 128, kH = 96;
constexpr double kHfov = 1.2;
// The box's face that the sensors see, from the rig (sensors at its origin, looking +x).
constexpr double kBoxDistance = 2.5;
// The window of sim time whose messages the two modes compare.
constexpr int64_t kFromNs = 1000000000, kToNs = 1400000000;
// How long a run may take to record the window. In the gpu mode the cpu mode's run (a child
// process) comes first: both, and their servers' start, fit in ctest's 300 s.
constexpr std::chrono::seconds kWindowTimeout(120);

/// A sensor's size, as elements.
std::string size(int w = kW, int h = kH)
{
  return "<width>" + std::to_string(w) + "</width><height>" + std::to_string(h) +
         "</height><horizontal_fov>" + std::to_string(kHfov) + "</horizontal_fov>";
}

/// A shape with a label and a temperature, at (3, y, 0.5).
std::string shape(
  const std::string & name, double y, const std::string & geometry, int label,
  double kelvin)
{
  return "<model name=\"" + name + "\"><static>true</static><pose>3 " + std::to_string(y) +
         " 0.5 0 0 0</pose><link name=\"link\"><visual name=\"v\"><geometry>" + geometry +
         "</geometry>"
         "<plugin filename=\"gz-sim-thermal-system\" name=\"gz::sim::systems::Thermal\">"
         "<temperature>" + std::to_string(kelvin) + "</temperature></plugin>"
         "<plugin filename=\"gz-sim-label-system\" name=\"gz::sim::systems::Label\">"
         "<label>" + std::to_string(label) + "</label></plugin>"
         "</visual></link></model>";
}

/// The world: the rig with every kind of sensor on its link, and the three shapes.
std::string sensors_world()
{
  const std::string on = "<parent>rig::link</parent><pose>0 0 0 0 0 0</pose>";
  const std::string rings =
    "<samples>64</samples><vertical_samples>4</vertical_samples>"
    "<vertical_min_angle>-0.2</vertical_min_angle><vertical_max_angle>0.2</vertical_max_angle>"
    "<near>0.1</near><far>20</far>";
  const std::string row = "<samples>64</samples><vertical_samples>1</vertical_samples>"
    "<near>0.1</near><far>20</far><laser_scan>true</laser_scan>";
  const std::string sensors =
    "<camera name=\"cam\">" + on + size() + "<compression><enabled>true</enabled></compression>"
    "</camera>"
    "<rgbd_camera name=\"rgbd\">" + on + size() + "<points>true</points></rgbd_camera>"
    "<depth_camera name=\"depth\">" + on + size() + "<points>true</points></depth_camera>"
    "<wide_angle_camera name=\"wide\">" + on + "<width>128</width><height>128</height>"
    "<horizontal_fov>2.5</horizontal_fov><env_texture_size>128</env_texture_size>"
    "</wide_angle_camera>"
    "<thermal_camera name=\"heat16\">" + on + size(64, 48) + "</thermal_camera>"
    "<thermal_camera name=\"heat8\">" + on + size(64, 48) + "<format>L8</format>"
    "</thermal_camera>"
    "<segmentation_camera name=\"seg\">" + on + size() + "</segmentation_camera>"
    "<segmentation_camera name=\"pan\">" + on + size() +
    "<segmentation_type>panoptic</segmentation_type></segmentation_camera>"
    "<bounding_box_camera name=\"boxes\">" + on + size() + "</bounding_box_camera>"
    "<bounding_box_camera name=\"cuboids\">" + on + size() + "<box_type>3d</box_type>"
    "</bounding_box_camera>"
    "<lidar name=\"lidar\">" + on + rings + "<compression><enabled>true</enabled></compression>"
    "</lidar>"
    "<lidar name=\"laser\">" + on + row + "</lidar>";
  return std::string(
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
      <mode>)")
         +
         test_mode() + "</mode><storage>" + test_storage() +
         "</storage><rate>30</rate><qos><depth>20</depth></qos>" + sensors +
         R"(</plugin>
    <light type="directional" name="sun">
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="rig">
      <static>true</static>
      <pose>0 0 0.6 0 0 0</pose>
      <link name="link"/>
    </model>)"
         +
         shape("box", 0, "<box><size>1 1 1</size></box>", 10, 310) +
         shape("cylinder", 1.2, "<cylinder><radius>0.3</radius><length>1</length></cylinder>",
         20, 373.15) +
         shape("sphere", -1.2, "<sphere><radius>0.3</radius></sphere>", 30, 500) +
         R"(
  </world>
</sdf>)";
}

/// The outputs, by topic, and their message types.
const std::map<std::string, std::string> & image_topics()
{
  static const std::map<std::string, std::string> t = {
    {"/cam/image", "rgb8"}, {"/rgbd/image", "rgb8"}, {"/rgbd/depth", "32FC1"},
    {"/depth/depth", "32FC1"}, {"/wide/image", "rgb8"}, {"/heat16/image", "mono16"},
    {"/heat8/image", "mono8"}, {"/seg/colored_map", "rgb8"}, {"/seg/labels_map", "rgb8"},
    {"/pan/colored_map", "rgb8"}, {"/pan/labels_map", "rgb8"}, {"/boxes/image", "rgb8"},
    {"/cuboids/image", "rgb8"}};
  return t;
}
const std::vector<std::string> & cloud_topics()
{
  static const std::vector<std::string> t = {
    "/rgbd/points", "/depth/points", "/lidar/points", "/laser/points"};
  return t;
}
const std::vector<std::string> & info_topics()
{
  static const std::vector<std::string> t = {
    "/cam/camera_info", "/rgbd/camera_info", "/depth/camera_info", "/wide/camera_info",
    "/heat16/camera_info", "/heat8/camera_info", "/seg/camera_info", "/pan/camera_info",
    "/boxes/camera_info", "/cuboids/camera_info"};
  return t;
}

/// In the gpu mode with qc storage the one-row lidar's dma-buf is not imported into GL on
/// the IQ-9075 (issue 14): it is converted into a texture and copied into the buffer.
bool one_row_lidar_copied() {return testing_gpu() && test_storage() == "qc";}

int64_t ns(const builtin_interfaces::msg::Time & t)
{
  return static_cast<int64_t>(t.sec) * 1000000000 + t.nanosec;
}

/// Every message of every output, by topic and stamp, serialized (as the child writes them
/// and the parent reads them back), and the latest of each.
class Recorder
{
public:
  explicit Recorder(rclcpp::Node & node)
  {
    const auto qos = rclcpp::QoS(100);
    for (const auto & [topic, encoding] : image_topics()) {
      (void)encoding;
      subscribe<Image>(node, topic, qos);
    }
    for (const auto & topic : cloud_topics()) {
      subscribe<PointCloud2>(node, topic, qos);
    }
    for (const auto & topic : info_topics()) {
      subscribe<CameraInfo>(node, topic, qos);
    }
    subscribe<LaserScan>(node, "/laser/scan", qos);
    subs_.push_back(node.create_subscription<vision_msgs::msg::Detection2DArray>(
        "/boxes/boxes", qos, [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          boxes2d_ = m;
        }));
    subs_.push_back(node.create_subscription<vision_msgs::msg::Detection3DArray>(
        "/cuboids/boxes", qos, [this](vision_msgs::msg::Detection3DArray::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          boxes3d_ = m;
        }));
    subs_.push_back(node.create_subscription<sensor_msgs::msg::CompressedImage>(
        "/cam/image/compressed", qos, [this](sensor_msgs::msg::CompressedImage::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          jpeg_[ns(m->header.stamp)] = m;
        }));
    subs_.push_back(node.create_subscription<point_cloud_interfaces::msg::CompressedPointCloud2>(
        "/lidar/points/cloudini", qos,
        [this](point_cloud_interfaces::msg::CompressedPointCloud2::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          cloudini_[ns(m->header.stamp)] = m;
        }));
    subs_.push_back(node.create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).transient_local(),
        [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lock(mutex_);
          for (const auto & t : m->transforms) {
            tf_[t.child_frame_id] = t;
          }
        }));
  }

  /// Whether every output that is expected to publish has messages up to `until` (sim ns).
  bool reached(int64_t until)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto & topic : all_topics()) {
      auto it = messages_.find(topic);
      if (it == messages_.end() || it->second.empty() || it->second.rbegin()->first < until) {
        return false;
      }
    }
    return boxes2d_ && boxes3d_ && !jpeg_.empty() && !cloudini_.empty();
  }

  static std::vector<std::string> all_topics()
  {
    std::vector<std::string> t;
    for (const auto & [topic, encoding] : image_topics()) {
      (void)encoding;
      t.push_back(topic);
    }
    t.insert(t.end(), cloud_topics().begin(), cloud_topics().end());
    t.insert(t.end(), info_topics().begin(), info_topics().end());
    t.push_back("/laser/scan");
    return t;
  }

  template<typename MsgT>
  std::shared_ptr<MsgT> latest(const std::string & topic)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = messages_.find(topic);
    if (it == messages_.end() || it->second.empty()) {
      return nullptr;
    }
    return deserialize<MsgT>(it->second.rbegin()->second);
  }

  /// The serialized messages of a topic with a stamp in [from, to).
  std::map<int64_t, std::vector<uint8_t>> window(
    const std::string & topic, int64_t from, int64_t to)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::map<int64_t, std::vector<uint8_t>> out;
    for (const auto & [stamp, bytes] : messages_[topic]) {
      if (stamp >= from && stamp < to) {
        out[stamp] = bytes;
      }
    }
    return out;
  }

  /// The stamps of every message of a topic, in order.
  std::vector<int64_t> stamps(const std::string & topic)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<int64_t> s;
    for (const auto & [stamp, bytes] : messages_[topic]) {
      (void)bytes;
      s.push_back(stamp);
    }
    return s;
  }

  std::map<std::string, geometry_msgs::msg::TransformStamped> transforms()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return tf_;
  }
  std::map<int64_t, sensor_msgs::msg::CompressedImage::ConstSharedPtr> jpegs()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return jpeg_;
  }
  std::map<int64_t, point_cloud_interfaces::msg::CompressedPointCloud2::ConstSharedPtr> cloudinis()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return cloudini_;
  }
  /// The serialized message of a topic at a stamp, if it was received.
  std::vector<uint8_t> at(const std::string & topic, int64_t stamp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto it = messages_[topic].find(stamp);
    return it == messages_[topic].end() ? std::vector<uint8_t>() : it->second;
  }
  vision_msgs::msg::Detection2DArray::ConstSharedPtr boxes2d()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return boxes2d_;
  }
  vision_msgs::msg::Detection3DArray::ConstSharedPtr boxes3d()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return boxes3d_;
  }

  template<typename MsgT>
  static std::shared_ptr<MsgT> deserialize(const std::vector<uint8_t> & bytes)
  {
    rclcpp::SerializedMessage serialized(bytes.size());
    auto & raw = serialized.get_rcl_serialized_message();
    std::memcpy(raw.buffer, bytes.data(), bytes.size());
    raw.buffer_length = bytes.size();
    auto msg = std::make_shared<MsgT>();
    rclcpp::Serialization<MsgT>().deserialize_message(&serialized, msg.get());
    return msg;
  }

private:
  template<typename MsgT>
  void subscribe(rclcpp::Node & node, const std::string & topic, const rclcpp::QoS & qos)
  {
    subs_.push_back(node.create_subscription<MsgT>(
        topic, qos, [this, topic](typename MsgT::ConstSharedPtr msg) {
          rclcpp::SerializedMessage serialized;
          rclcpp::Serialization<MsgT>().serialize_message(msg.get(), &serialized);
          const auto & raw = serialized.get_rcl_serialized_message();
          std::lock_guard<std::mutex> lock(mutex_);
          messages_[topic][ns(msg->header.stamp)] =
          std::vector<uint8_t>(raw.buffer, raw.buffer + raw.buffer_length);
        }));
  }

  std::mutex mutex_;
  std::map<std::string, std::map<int64_t, std::vector<uint8_t>>> messages_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> tf_;
  vision_msgs::msg::Detection2DArray::ConstSharedPtr boxes2d_;
  vision_msgs::msg::Detection3DArray::ConstSharedPtr boxes3d_;
  std::map<int64_t, sensor_msgs::msg::CompressedImage::ConstSharedPtr> jpeg_;
  std::map<int64_t, point_cloud_interfaces::msg::CompressedPointCloud2::ConstSharedPtr> cloudini_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
};

/// Gazebo's console, kept: what the plugin logged (its check of the first messages).
class ConsoleLog
{
public:
  ConsoleLog()
  {
    gz::common::Console::SetVerbosity(3);
    sink_ = std::make_shared<spdlog::sinks::ostream_sink_mt>(text_);
    gz::common::Console::Root().RawLogger().sinks().push_back(sink_);
  }
  ~ConsoleLog()
  {
    auto & sinks = gz::common::Console::Root().RawLogger().sinks();
    for (auto it = sinks.begin(); it != sinks.end(); ++it) {
      if (*it == sink_) {
        sinks.erase(it);
        break;
      }
    }
  }
  std::vector<std::string> lines_with(const std::string & part)
  {
    sink_->flush();
    std::vector<std::string> out;
    std::istringstream in(text_.str());
    for (std::string line; std::getline(in, line); ) {
      if (line.find(part) != std::string::npos) {
        out.push_back(line);
      }
    }
    return out;
  }

private:
  std::ostringstream text_;
  std::shared_ptr<spdlog::sinks::ostream_sink_mt> sink_;
};

/// The run of the world in the mode under test, shared by the tests (one server per
/// process), with its recorder and console.
class SensorOutputs : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (testing_gpu() && env("SENSORS_TEST_REFERENCE", "").empty()) {
      reference_dir_ = std::make_unique<std::string>(run_cpu_reference());
    }
    console_ = std::make_unique<ConsoleLog>();
    sim_ = std::make_unique<Simulation>(sensors_world());
    recorder_ = std::make_unique<Recorder>(sim_->node());
    reached_ = sim_->spin_until(
      [] {return recorder_->reached(kToNs);}, kWindowTimeout);
  }

  static void TearDownTestSuite()
  {
    recorder_.reset();
    sim_.reset();
    console_.reset();
    // The cpu mode's messages, written for this run only.
    if (reference_dir_ && !reference_dir_->empty()) {
      std::error_code ignored;
      std::filesystem::remove_all(*reference_dir_, ignored);
    }
  }

  /// Runs this test, in the cpu mode, in a child process that writes the messages of the
  /// window into a new directory; the directory, or empty if the child failed.
  static std::string run_cpu_reference()
  {
    const auto dir = std::filesystem::temp_directory_path() /
      ("sensor_outputs_cpu_" + std::to_string(::getpid()));
    std::filesystem::create_directories(dir);
    const pid_t parent = ::getpid();
    const pid_t child = ::fork();
    if (child == 0) {
      // Killed with this process (ctest's timeout): no Gazebo server is left behind, in the
      // ROS domain of the tests that follow. The parent may already be gone.
      if (::prctl(PR_SET_PDEATHSIG, SIGKILL) != 0 || ::getppid() != parent) {
        ::_exit(126);
      }
      ::setenv("SENSORS_TEST_MODE", "cpu", 1);
      ::setenv("SENSORS_TEST_REFERENCE", dir.c_str(), 1);
      const std::string self = std::filesystem::read_symlink("/proc/self/exe");
      ::execl(self.c_str(), self.c_str(), "--gtest_also_run_disabled_tests",
        "--gtest_filter=SensorOutputs.DISABLED_WriteTheReference", static_cast<char *>(nullptr));
      ::_exit(127);
    }
    // Its own window, its server's start and stop: killed if it takes longer.
    int status = 0;
    const auto end = std::chrono::steady_clock::now() + kWindowTimeout + std::chrono::seconds(30);
    pid_t done = 0;
    while ((done = ::waitpid(child, &status, WNOHANG)) == 0 &&
      std::chrono::steady_clock::now() < end)
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (done == 0) {
      ::kill(child, SIGKILL);
      ::waitpid(child, &status, 0);
      return "";
    }
    if (done != child || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
      return "";
    }
    return dir.string();
  }

  static std::string file_name(const std::string & topic, int64_t stamp)
  {
    std::string name = topic.substr(1);
    for (auto & c : name) {
      if (c == '/') {
        c = '.';
      }
    }
    return name + "." + std::to_string(stamp);
  }

  static std::unique_ptr<ConsoleLog> console_;
  static std::unique_ptr<Simulation> sim_;
  static std::unique_ptr<Recorder> recorder_;
  static bool reached_;
  // Where the cpu mode's run wrote its messages (empty: none). A unique_ptr: a static
  // std::string is not allowed (cpplint runtime/string).
  static std::unique_ptr<std::string> reference_dir_;
};

std::unique_ptr<ConsoleLog> SensorOutputs::console_;
std::unique_ptr<Simulation> SensorOutputs::sim_;
std::unique_ptr<Recorder> SensorOutputs::recorder_;
bool SensorOutputs::reached_ = false;
std::unique_ptr<std::string> SensorOutputs::reference_dir_;

/// The pixel at (u, v) of an image, as bytes.
const uint8_t * pixel(const Image & image, int u, int v)
{
  return image.data.data() + static_cast<size_t>(v) * image.step +
         static_cast<size_t>(u) * (image.step / image.width);
}

/// The bytes of floats, as the first-frame check compares them.
std::vector<uint8_t> float_bytes(const std::vector<float> & values)
{
  std::vector<uint8_t> out(values.size() * 4);
  std::memcpy(out.data(), values.data(), out.size());
  return out;
}

float float_at(const uint8_t * p)
{
  float f;
  std::memcpy(&f, p, 4);
  return f;
}

}  // namespace

TEST_F(SensorOutputs, EveryOutputPublishesInTheModeAndStorageAsked)
{
  ASSERT_TRUE(reached_) << "not every output published up to the end of the window";
  // The plugin said which mode and storage it runs in, and no sensor stopped but the one
  // expected to.
  const auto said = console_->lines_with("RosidlBufferSensors: mode ");
  ASSERT_FALSE(said.empty());
  EXPECT_NE(std::string::npos, said.front().find("mode " + test_mode() + ", storage " +
    test_storage())) << said.front();
  const auto stopped = console_->lines_with("the sensor stops");
  EXPECT_TRUE(stopped.empty()) << stopped.front();
  // With qc storage, where its dma-buf is not imported into GL, the one-row lidar's points
  // are copied into the buffer (its messages are checked as the others').
  const auto copied = console_->lines_with("converted into a texture and copied");
  if (one_row_lidar_copied()) {
    for (const auto & line : copied) {
      EXPECT_NE(std::string::npos, line.find("laser kind 3")) << line;
    }
  } else {
    EXPECT_TRUE(copied.empty()) << copied.front();
  }
}

TEST_F(SensorOutputs, TheImagesHaveTheirLayoutFrameAndStamps)
{
  ASSERT_TRUE(reached_);
  for (const auto & [topic, encoding] : image_topics()) {
    SCOPED_TRACE(topic);
    const auto image = recorder_->latest<Image>(topic);
    ASSERT_TRUE(image);
    const bool wide = topic == "/wide/image", thermal = topic.rfind("/heat", 0) == 0;
    const uint32_t w = wide ? 128 : thermal ? 64 : kW, h = wide ? 128 : thermal ? 48 : kH;
    const uint32_t bytes = encoding == "rgb8" ? 3 : encoding == "32FC1" ? 4 :
      encoding == "mono16" ? 2 : 1;
    EXPECT_EQ(encoding, image->encoding);
    EXPECT_EQ(w, image->width);
    EXPECT_EQ(h, image->height);
    EXPECT_EQ(w * bytes, image->step);
    EXPECT_EQ(static_cast<size_t>(w) * h * bytes, image->data.size());
    EXPECT_EQ(topic.substr(1, topic.find('/', 1) - 1), image->header.frame_id);
    // At 30 Hz with 1 ms steps: the first step of each period of 1/30 s, so 33 or 34 ms
    // apart (the first frame comes when the sensor is made, in the middle of a period).
    const auto stamps = recorder_->stamps(topic);
    ASSERT_GE(stamps.size(), 4u);
    for (size_t i = 2; i < stamps.size(); ++i) {
      const int64_t period = stamps[i] - stamps[i - 1];
      EXPECT_TRUE(period == 33000000 || period == 34000000) << period << " ns";
    }
  }
}

TEST_F(SensorOutputs, TheCameraInfoIsThatOfTheCamera)
{
  ASSERT_TRUE(reached_);
  for (const auto & topic : info_topics()) {
    SCOPED_TRACE(topic);
    const auto info = recorder_->latest<CameraInfo>(topic);
    ASSERT_TRUE(info);
    const std::string name = topic.substr(1, topic.find('/', 1) - 1);
    EXPECT_EQ(name, info->header.frame_id);
    if (name == "wide") {
      continue;  // its K is its lens's (README); the others are pinhole
    }
    const double w = info->width, fx = w / 2.0 / std::tan(kHfov / 2.0);
    EXPECT_NEAR(fx, info->k[0], 1e-3 * fx);
    EXPECT_NEAR(fx, info->k[4], 1e-3 * fx);
    EXPECT_NEAR(w / 2.0, info->k[2], 0.5);
    EXPECT_NEAR(info->height / 2.0, info->k[5], 0.5);
    EXPECT_DOUBLE_EQ(1.0, info->k[8]);
    EXPECT_DOUBLE_EQ(info->k[0], info->p[0]);
    EXPECT_DOUBLE_EQ(info->k[2], info->p[2]);
    EXPECT_EQ("plumb_bob", info->distortion_model);
    for (const double d : info->d) {
      EXPECT_EQ(0.0, d);
    }
  }
}

TEST_F(SensorOutputs, TheImagesSeeTheBoxAheadAndTheSkyAround)
{
  ASSERT_TRUE(reached_);
  const int cu = kW / 2, cv = kH / 2;
  // The camera: the box at the center is not the sky at the top corner.
  const auto cam = recorder_->latest<Image>("/cam/image");
  ASSERT_TRUE(cam);
  EXPECT_NE(0, std::memcmp(pixel(*cam, cu, cv), pixel(*cam, 0, 0), 3));
  // The depth images: the box's face at 2.5 m, the sky +inf.
  for (const std::string topic : {"/depth/depth", "/rgbd/depth"}) {
    SCOPED_TRACE(topic);
    const auto depth = recorder_->latest<Image>(topic);
    ASSERT_TRUE(depth);
    EXPECT_NEAR(kBoxDistance, float_at(pixel(*depth, cu, cv)), 0.05);
    EXPECT_TRUE(std::isinf(float_at(pixel(*depth, 0, 0))));
  }
  // The thermal images: the box at 310 K (quantized by Gazebo's 8-bit rendering: within
  // 1/255 of the range), the sky at the ambient temperature, far below.
  const auto heat16 = recorder_->latest<Image>("/heat16/image");
  ASSERT_TRUE(heat16);
  uint16_t k100;
  std::memcpy(&k100, pixel(*heat16, 32, 24), 2);
  EXPECT_NEAR(310.0, k100 / 100.0, 3.0);
  const auto heat8 = recorder_->latest<Image>("/heat8/image");
  ASSERT_TRUE(heat8);
  EXPECT_NEAR(310.0 / 3.0, *pixel(*heat8, 32, 24), 2.0);  // 3 K a level by default
  // The labels maps: the box's label at the center, the background 0.
  const auto seg = recorder_->latest<Image>("/seg/labels_map");
  ASSERT_TRUE(seg);
  const uint8_t * s = pixel(*seg, cu, cv);
  EXPECT_EQ(10, s[0]);
  EXPECT_EQ(10, s[1]);
  EXPECT_EQ(10, s[2]);
  EXPECT_EQ(0, pixel(*seg, 0, 0)[0]);
  const auto pan = recorder_->latest<Image>("/pan/labels_map");
  ASSERT_TRUE(pan);
  EXPECT_EQ(10, pixel(*pan, cu, cv)[2]);  // the label in B
  EXPECT_EQ(0, pixel(*pan, 0, 0)[2]);
}

TEST_F(SensorOutputs, ThePointCloudsHaveTheirFieldsAndTheBox)
{
  ASSERT_TRUE(reached_);
  for (const auto & topic : cloud_topics()) {
    SCOPED_TRACE(topic);
    const auto cloud = recorder_->latest<PointCloud2>(topic);
    ASSERT_TRUE(cloud);
    const bool lidar = topic == "/lidar/points" || topic == "/laser/points";
    std::vector<std::string> names;
    for (const auto & f : cloud->fields) {
      names.push_back(f.name);
    }
    if (lidar) {
      EXPECT_EQ((std::vector<std::string>{"x", "y", "z", "intensity", "ring"}), names);
      EXPECT_EQ(24u, cloud->point_step);
      EXPECT_EQ(64u, cloud->width);
      EXPECT_EQ(topic == "/lidar/points" ? 4u : 1u, cloud->height);
    } else {
      EXPECT_EQ((std::vector<std::string>{"x", "y", "z", "rgb"}), names);
      EXPECT_EQ(16u, cloud->point_step);
      EXPECT_EQ(static_cast<uint32_t>(kW), cloud->width);
      EXPECT_EQ(static_cast<uint32_t>(kH), cloud->height);
    }
    EXPECT_EQ(cloud->width * cloud->point_step, cloud->row_step);
    EXPECT_EQ(static_cast<size_t>(cloud->row_step) * cloud->height, cloud->data.size());
    // A point on the box's face, 2.5 m ahead (in the sensor's frame, x forward).
    bool on_box = false;
    for (size_t i = 0; i + cloud->point_step <= cloud->data.size(); i += cloud->point_step) {
      const float x = float_at(&cloud->data[i]), y = float_at(&cloud->data[i + 4]);
      const float z = float_at(&cloud->data[i + 8]);
      const float range = std::sqrt(x * x + y * y + z * z);
      if (std::isfinite(range) && std::fabs(range - kBoxDistance) < 0.1) {
        on_box = true;
        break;
      }
    }
    EXPECT_TRUE(on_box);
  }
}

TEST_F(SensorOutputs, TheLaserScanIsTheMiddleRing)
{
  ASSERT_TRUE(reached_);
  const auto scan = recorder_->latest<LaserScan>("/laser/scan");
  ASSERT_TRUE(scan);
  EXPECT_EQ("laser", scan->header.frame_id);
  ASSERT_EQ(64u, scan->ranges.size());
  EXPECT_EQ(64u, scan->intensities.size());
  EXPECT_FLOAT_EQ(0.1f, scan->range_min);
  EXPECT_FLOAT_EQ(20.0f, scan->range_max);
  float nearest = std::numeric_limits<float>::infinity();
  for (const float r : scan->ranges) {
    EXPECT_TRUE(std::isinf(r) || (r >= scan->range_min && r <= scan->range_max)) << r;
    nearest = std::min(nearest, r);
  }
  // The box's face, at the two rays either side of straight ahead.
  EXPECT_NEAR(kBoxDistance, nearest, 0.05);
}

TEST_F(SensorOutputs, TheBoxesHaveTheLabelOfTheBoxAhead)
{
  ASSERT_TRUE(reached_);
  auto has = [](const auto & detections, const std::string & label) {
      for (const auto & d : detections) {
        if (!d.results.empty() && d.results[0].hypothesis.class_id == label) {
          return true;
        }
      }
      return false;
    };
  const auto b2 = recorder_->boxes2d();
  ASSERT_TRUE(b2);
  EXPECT_EQ("boxes", b2->header.frame_id);
  EXPECT_TRUE(has(b2->detections, "10"));
  const auto b3 = recorder_->boxes3d();
  ASSERT_TRUE(b3);
  EXPECT_TRUE(has(b3->detections, "10"));
}

TEST_F(SensorOutputs, TheCompressedTopicsDecodeToTheRawFrames)
{
  ASSERT_TRUE(reached_);
  // The camera's JPEG (compressed_image_transport's format) against its raw frame of the
  // same stamp: PSNR of at least 40 dB at the default quality, 95.
  size_t images = 0;
  for (const auto & [stamp, jpeg] : recorder_->jpegs()) {
    const auto raw_bytes = recorder_->at("/cam/image", stamp);
    if (raw_bytes.empty()) {
      continue;
    }
    SCOPED_TRACE("stamp " + std::to_string(stamp));
    EXPECT_EQ("rgb8; jpeg compressed bgr8", jpeg->format);
    const auto raw = Recorder::deserialize<Image>(raw_bytes);
    const cv::Mat encoded(1, static_cast<int>(jpeg->data.size()), CV_8U,
      const_cast<uint8_t *>(jpeg->data.data()));
    const cv::Mat bgr = cv::imdecode(encoded, cv::IMREAD_COLOR);
    ASSERT_EQ(static_cast<int>(raw->width), bgr.cols);
    ASSERT_EQ(static_cast<int>(raw->height), bgr.rows);
    double squared = 0;
    for (int v = 0; v < bgr.rows; ++v) {
      for (int u = 0; u < bgr.cols; ++u) {
        const auto & px = bgr.at<cv::Vec3b>(v, u);
        const uint8_t * rgb = pixel(*raw, u, v);
        for (int c = 0; c < 3; ++c) {
          const double d = static_cast<double>(px[2 - c]) - rgb[c];
          squared += d * d;
        }
      }
    }
    const double mse = squared / (3.0 * bgr.rows * bgr.cols);
    EXPECT_GE(mse > 0 ? 10 * std::log10(255.0 * 255.0 / mse) : 99.0, 40.0);
    ++images;
  }
  EXPECT_GE(images, 3u);
  // The lidar's cloudini (cloudini_ros' format, version 6) against its raw points: x, y,
  // z within half the default resolution (1 mm), the rays without return (+-inf) exact.
  size_t clouds = 0;
  for (const auto & [stamp, cloudini] : recorder_->cloudinis()) {
    const auto raw_bytes = recorder_->at("/lidar/points", stamp);
    if (raw_bytes.empty()) {
      continue;
    }
    SCOPED_TRACE("stamp " + std::to_string(stamp));
    EXPECT_EQ("cloudini", cloudini->format);
    const auto raw = Recorder::deserialize<PointCloud2>(raw_bytes);
    EXPECT_EQ(raw->width, cloudini->width);
    EXPECT_EQ(raw->height, cloudini->height);
    const auto & bytes = cloudini->compressed_data;
    Cloudini::ConstBufferView view(bytes.data(), bytes.size());
    const auto header = Cloudini::DecodeHeader(view);
    EXPECT_EQ(6u, header.version);
    std::vector<uint8_t> decoded;
    Cloudini::PointcloudDecoder().decode(header, view, decoded);
    ASSERT_EQ(raw->data.size(), decoded.size());
    size_t bad = 0;
    for (size_t i = 0; i + 24 <= decoded.size(); i += 24) {
      for (size_t f = 0; f < 12; f += 4) {
        const float a = float_at(&raw->data[i + f]), b = float_at(&decoded[i + f]);
        bad += std::isfinite(a) ? !(std::fabs(a - b) <= 0.0005f + 1e-6f) :
          std::memcmp(&raw->data[i + f], &decoded[i + f], 4) != 0;
      }
    }
    EXPECT_EQ(0u, bad);
    ++clouds;
  }
  EXPECT_GE(clouds, 3u);
}

TEST_F(SensorOutputs, EverySensorIsOnTfStaticFromItsLink)
{
  ASSERT_TRUE(reached_);
  const auto tf = recorder_->transforms();
  for (const std::string name : {"cam", "rgbd", "depth", "wide", "heat16", "heat8", "seg", "pan",
      "boxes", "cuboids", "lidar", "laser"})
  {
    SCOPED_TRACE(name);
    auto it = tf.find(name);
    ASSERT_NE(tf.end(), it);
    EXPECT_EQ("link", it->second.header.frame_id);
  }
}

TEST_F(SensorOutputs, TheGpuModeChecksEveryOutputsFirstMessageWithoutADifference)
{
  ASSERT_TRUE(reached_);
  if (!testing_gpu()) {
    // The cpu mode has nothing to check: its data is the CPU readback itself.
    EXPECT_TRUE(console_->lines_with(": first message (").empty());
    return;
  }
  // Every output of every sensor (kinds of GlPacker::Kind), the stopped one's apart.
  std::set<std::string> expected = {"cam 0", "rgbd 1", "rgbd 2", "rgbd 4", "depth 2", "depth 9",
    "wide 0", "heat16 5", "heat8 6", "seg 0", "seg 7", "pan 0", "pan 7", "boxes 8",
    "cuboids 8", "lidar 3", "laser 3"};
  // "<name> kind <k>: first message (<storage> storage): <n> of <m> ..." once an output.
  const std::regex line(R"((\w+) kind (\d+): first message \((\w+) storage\): (\d+) of)");
  std::set<std::string> checked;
  auto read_checks = [&]() {
      checked.clear();
      for (const auto & text : console_->lines_with(": first message (")) {
        std::smatch m;
        if (std::regex_search(text, m, line)) {
          checked.insert(m[1].str() + " " + m[2].str());
        }
      }
      return checked == expected;
    };
  // Each output is checked on its first frames, some after the others (a frame must tell
  // its row order): wait for all of them, the 300 frames the check takes at most.
  sim_->spin_until(read_checks, std::chrono::seconds(30));
  EXPECT_EQ(expected, checked);
  for (const auto & text : console_->lines_with(": first message (")) {
    std::smatch m;
    ASSERT_TRUE(std::regex_search(text, m, line)) << text;
    EXPECT_EQ(test_storage(), m[3].str()) << text;
    EXPECT_EQ("0", m[4].str()) << text;
  }
  for (const auto & text : console_->lines_with("LaserScan ring")) {
    EXPECT_NE(std::string::npos, text.find(": 0 of")) << text;
  }
}

TEST_F(SensorOutputs, TheGpuModePublishesTheDataOfTheCpuMode)
{
  ASSERT_TRUE(reached_);
  if (!testing_gpu()) {
    GTEST_SKIP() << "compares the gpu mode with the cpu mode: run with SENSORS_TEST_MODE=gpu";
  }
  ASSERT_TRUE(reference_dir_ && !reference_dir_->empty()) <<
    "the cpu mode's run (a child process) failed";
  for (const auto & topic : Recorder::all_topics()) {
    SCOPED_TRACE(topic);
    if (topic.find("camera_info") != std::string::npos) {
      continue;  // CameraInfo: from the CPU in both modes, checked above
    }
    size_t compared = 0, recorded = 0;
    for (const auto & [stamp, bytes] : recorder_->window(topic, kFromNs, kToNs)) {
      ++recorded;
      std::ifstream in(std::filesystem::path(*reference_dir_) / file_name(topic, stamp),
        std::ios::binary);
      if (!in) {
        continue;  // a frame the cpu mode's run did not record
      }
      const std::vector<uint8_t> ref((std::istreambuf_iterator<char>(in)), {});
      SCOPED_TRACE("stamp " + std::to_string(stamp));
      ++compared;
      if (topic == "/laser/scan") {
        const auto a = Recorder::deserialize<LaserScan>(bytes);
        const auto b = Recorder::deserialize<LaserScan>(ref);
        EXPECT_EQ(0u, gz_sensors_rosidl_buffer::mismatches(
            float_bytes(a->ranges), float_bytes(b->ranges), true, 1e-5f));
        EXPECT_EQ(0u, gz_sensors_rosidl_buffer::mismatches(
            float_bytes(a->intensities), float_bytes(b->intensities), true, 1e-5f));
      } else if (image_topics().count(topic)) {
        const auto a = Recorder::deserialize<Image>(bytes);
        const auto b = Recorder::deserialize<Image>(ref);
        EXPECT_EQ(b->encoding, a->encoding);
        ASSERT_EQ(b->data.size(), a->data.size());
        const std::vector<uint8_t> da(a->data.begin(), a->data.end());
        const std::vector<uint8_t> db(b->data.begin(), b->data.end());
        EXPECT_EQ(0u, gz_sensors_rosidl_buffer::mismatches(da, db)) << "bytes differ";
      } else {
        const auto a = Recorder::deserialize<PointCloud2>(bytes);
        const auto b = Recorder::deserialize<PointCloud2>(ref);
        EXPECT_EQ(b->fields.size(), a->fields.size());
        EXPECT_EQ(b->point_step, a->point_step);
        ASSERT_EQ(b->data.size(), a->data.size());
        const std::vector<uint8_t> da(a->data.begin(), a->data.end());
        const std::vector<uint8_t> db(b->data.begin(), b->data.end());
        const bool lidar = a->point_step == 24;
        // A lidar's points are computed (range * sin, cos): within the check's tolerance,
        // and any non-finite float the same as another (a ray without return).
        EXPECT_EQ(
          0u, lidar ? gz_sensors_rosidl_buffer::mismatches(
            da, db, true, 1e-5f, gz_sensors_rosidl_buffer::NotFinite::kAny,
            gz_sensors_rosidl_buffer::kLidarPointWords) :
          gz_sensors_rosidl_buffer::mismatches(da, db)) << "points differ";
      }
    }
    // Of how many: a drift shows here before the floor fails.
    RecordProperty("compared " + topic, std::to_string(compared) + " of " +
      std::to_string(recorded));
    EXPECT_GE(compared, 3u) << "too few frames of the same stamp in both modes";
  }
}

// The cpu mode's run for TheGpuModePublishesTheDataOfTheCpuMode, in a child process
// (SENSORS_TEST_REFERENCE): writes every message of the window to that directory. Disabled:
// run only by the gpu mode's test.
TEST_F(SensorOutputs, DISABLED_WriteTheReference)
{
  const std::string dir = env("SENSORS_TEST_REFERENCE", "");
  ASSERT_FALSE(dir.empty());
  ASSERT_TRUE(reached_);
  for (const auto & topic : Recorder::all_topics()) {
    for (const auto & [stamp, bytes] : recorder_->window(topic, kFromNs, kToNs)) {
      std::ofstream out(std::filesystem::path(dir) / file_name(topic, stamp),
        std::ios::binary);
      out.write(reinterpret_cast<const char *>(bytes.data()),
        static_cast<std::streamsize>(bytes.size()));
      ASSERT_TRUE(out.good());
    }
  }
}
