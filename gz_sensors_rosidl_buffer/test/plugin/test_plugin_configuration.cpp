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
// What the plugin does with a configuration it cannot take. An instance whose <mode>,
// <storage> or <qos> is wrong says so and does nothing, and the other instances go on; a
// sensor whose own elements are wrong is left out, and the instance's other sensors go
// on; a value that is only out of range is said and replaced. Always in the cpu mode but
// where the test asks for the gpu one.

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "gz/common/Console.hh"
#include "plugin/sensors_test_utils.hpp"
#include "plugin/spawn_test_utils.hpp"

using gz_sensors_rosidl_buffer_test::CapturedConsole;
using gz_sensors_rosidl_buffer_test::has;
using gz_sensors_rosidl_buffer_test::kSize;
using gz_sensors_rosidl_buffer_test::Messages;
using gz_sensors_rosidl_buffer_test::Simulation;
using gz_sensors_rosidl_buffer_test::spawn_world;
using sensor_msgs::msg::Image;

namespace
{

/// The plugin with `elements`, which have its mode.
std::string plugin(const std::string & elements)
{
  return "<plugin filename=\"gz_sensors_rosidl_buffer-system\" "
         "name=\"gz_sensors_rosidl_buffer::RosidlBufferSensors\">" + elements + "</plugin>";
}

std::string camera(const std::string & name, const std::string & inside = "")
{
  return "<camera name=\"" + name + "\">" + kSize + inside + "</camera>";
}

/// A model whose plugin has `elements` and a camera named as the model.
std::string instance(const std::string & name, const std::string & elements)
{
  return "<model name=\"" + name + "\"><static>true</static><link name=\"link\"/>" +
         plugin("<sdf_sensors>false</sdf_sensors>" + elements + camera(name)) + "</model>";
}

/// The world's plugin: sensors that are wrong among sensors that are not.
std::string sensors()
{
  return std::string("<mode>cpu</mode><rate>30</rate>") +
         // Out of range: said, and replaced.
         "<compression_threads>0</compression_threads>"
         "<compression><enabled>false</enabled><format>gif</format>"
         "<jpeg_quality>500</jpeg_quality><png_level>12</png_level>"
         "<cloudini_resolution>-1</cloudini_resolution></compression>"
         "<qos><depth>5</depth><history>keep_all</history></qos>" +
         camera("good") +
         camera("lifespan", "<qos><lifespan>1</lifespan></qos>") +
         camera("sometimes", "<qos><reliability>sometimes</reliability></qos>") +
         "<bounding_box_camera name=\"hyper\">" + kSize +
         "<box_type>4d</box_type></bounding_box_camera>"
         "<thermal_camera name=\"deep\">" + kSize + "<format>L32</format></thermal_camera>"
         "<segmentation_camera name=\"vague\">" + kSize +
         "<segmentation_type>roughly</segmentation_type></segmentation_camera>" +
         camera("hidden", "<visibility_mask>-1</visibility_mask>") +
         camera("last");
}

class PluginConfiguration : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    gz::common::Console::SetVerbosity(3);
    CapturedConsole console;
    sim_ = std::make_unique<Simulation>(
      spawn_world(plugin(sensors()) +
        instance("warp", "<mode>warp</mode>") +
        instance("nowhere", "<mode>gpu</mode><storage>nowhere</storage>") +
        instance("unsaid", "<mode>gpu</mode>") +
        instance("readback", "<mode>gpu</mode><storage>cpu</storage>") +
        instance("never", "<qos><reliability>never</reliability></qos>") +
        instance("zero", "<qos><depth>0</depth></qos>") +
        instance("fine", "<mode>cpu</mode><storage>nowhere</storage>")));
    // The last sensor of the world's plugin: every one before it was made or refused.
    Messages<Image> last(sim_->node(), "/last/image"), fine(sim_->node(), "/fine/image");
    sim_->spin_until([&]() {return last.count >= 3 && fine.count >= 3;});
    log_ = std::make_unique<const std::string>(console.text());
  }

  static void TearDownTestSuite()
  {
    sim_.reset();
    log_.reset();
  }

  static bool publishes(const std::string & topic)
  {
    Messages<Image> messages(sim_->node(), topic);
    return sim_->spin_until([&]() {return messages.count >= 3;});
  }

  static size_t publishers(const std::string & topic)
  {
    return sim_->node().count_publishers(topic);
  }

  static std::unique_ptr<Simulation> sim_;
  static std::unique_ptr<const std::string> log_;  // the console until the sensors were made
};

std::unique_ptr<Simulation> PluginConfiguration::sim_;
std::unique_ptr<const std::string> PluginConfiguration::log_;

}  // namespace

// An instance with a mode that is none, or a storage the gpu mode does not have, says
// which and why, and has no sensors.
TEST_F(PluginConfiguration, AnUnknownModeOrStorageStopsItsInstance)
{
  EXPECT_TRUE(has(*log_, "unknown mode [warp] (cpu or gpu)"));
  EXPECT_EQ(0u, publishers("/warp/image"));
  EXPECT_TRUE(has(*log_, "storage 'nowhere' is not available for the gpu mode: this build has ["));
  EXPECT_EQ(0u, publishers("/nowhere/image"));
}

// The gpu mode has no storage by default: an instance that does not say one says so, with
// those of the build, and has no sensors.
TEST_F(PluginConfiguration, TheGpuModeNeedsItsStorage)
{
  EXPECT_TRUE(has(*log_, "the gpu mode needs a <storage>: this build has ["));
  EXPECT_EQ(0u, publishers("/unsaid/image"));
}

// Every build has the gpu mode's cpu storage: the frames converted on the GPU and read
// back to CPU memory, on whatever OpenGL 4.5 the server renders with.
TEST_F(PluginConfiguration, TheGpuModeTakesTheCpuStorage)
{
  EXPECT_TRUE(publishes("/readback/image"));
}

// The cpu mode does not look at <storage>.
TEST_F(PluginConfiguration, TheCpuModeTakesAnyStorage)
{
  EXPECT_TRUE(publishes("/fine/image"));
}

// A <qos> of the plugin that is wrong stops its instance; a sensor's leaves the sensor out.
TEST_F(PluginConfiguration, AWrongQosIsRefused)
{
  EXPECT_TRUE(has(*log_,
    "the <reliability> of <qos> must be reliable or best_effort, not [never]"));
  EXPECT_EQ(0u, publishers("/never/image"));
  EXPECT_TRUE(has(*log_, "the <depth> of <qos> must be at least 1 (0)"));
  EXPECT_EQ(0u, publishers("/zero/image"));
  EXPECT_TRUE(has(*log_,
    "sometimes: the <reliability> of <qos> must be reliable or best_effort, not [sometimes]"));
  EXPECT_EQ(0u, publishers("/sometimes/image"));
}

// What <qos> does not have is said and ignored: the sensor publishes.
TEST_F(PluginConfiguration, AnUnknownQosElementIsIgnored)
{
  EXPECT_TRUE(has(*log_, "the plugin: <qos> has no <history>, it is ignored"));
  EXPECT_TRUE(has(*log_, "lifespan: <qos> has no <lifespan>, it is ignored"));
  EXPECT_TRUE(publishes("/lifespan/image"));
}

// A sensor with a type of boxes, a thermal format, a segmentation or a visibility mask that
// is none is left out, with what it can be; the sensors around it are made.
TEST_F(PluginConfiguration, ASensorWithAWrongElementIsLeftOut)
{
  EXPECT_TRUE(has(*log_, "hyper: unknown box_type [4d] (2d, visible_2d, full_2d or 3d)"));
  EXPECT_TRUE(has(*log_, "deep: unknown format [L32] (L16 or L8)"));
  EXPECT_TRUE(has(*log_,
    "vague: segmentation_type must be semantic, panoptic or instance, not [roughly]"));
  EXPECT_TRUE(has(*log_, "hidden: visibility_mask must be a number from 0 to 4294967295 "
    "(or 0x and hexadecimal), not [-1]"));
  for (const char * topic : {"/hyper/image", "/hyper/boxes", "/deep/image",
      "/vague/colored_map", "/vague/labels_map", "/hidden/image"})
  {
    EXPECT_EQ(0u, publishers(topic)) << topic;
  }
  EXPECT_TRUE(publishes("/good/image"));
  EXPECT_TRUE(publishes("/last/image"));
}

// The values of <compression> and <compression_threads> that are out of range are said,
// with the ones used.
TEST_F(PluginConfiguration, CompressionValuesOutOfRangeAreReplaced)
{
  EXPECT_TRUE(has(*log_, "plugin: <compression>: unknown format [gif], using jpeg"));
  EXPECT_TRUE(has(*log_, "plugin: <compression>: jpeg_quality 500 out of [1, 100], using "));
  EXPECT_TRUE(has(*log_, "plugin: <compression>: png_level 12 out of [0, 9], using "));
  EXPECT_TRUE(has(*log_, "plugin: <compression>: cloudini_resolution must be positive"));
  EXPECT_TRUE(has(*log_, "<compression_threads> 0 out of [1, "));
  EXPECT_EQ(0u, publishers("/good/image/compressed"));
}

// None of it stops the server.
TEST_F(PluginConfiguration, TheServerGoesOn)
{
  EXPECT_TRUE(sim_->server().Running());
  EXPECT_TRUE(publishes("/good/image"));
}
