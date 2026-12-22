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
// The topic names of SDF sensors without gz-sim 11's helpers (Jetty): what Jetty names
// them, and, where gz-sim has the helpers, what they name them without a namespace.

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include <sdf/Element.hh>

#include "plugin/topic_names.hpp"

namespace jetty = gz_sensors_rosidl_buffer::jetty;
using gz_sensors_rosidl_buffer::resolved_topic_name;
using gz_sensors_rosidl_buffer::TopicNameOptions;

namespace
{

const char kScoped[] = "/world/w/model/m/link/l/sensor/s";

/// A <sensor> with `element` set to `value`, or with no element when `value` is empty.
sdf::ElementPtr sensor(const std::string & element = "topic", const std::string & value = "")
{
  auto s = std::make_shared<sdf::Element>();
  s->SetName("sensor");
  if (!value.empty()) {
    auto e = std::make_shared<sdf::Element>();
    e->SetName(element);
    e->AddValue("string", "__default__", false);
    e->Set<std::string>(value);
    s->InsertElement(e, true);
  }
  return s;
}

/// The options of a sensor with a suffix (a camera's or a lidar's), or of an RGB-D camera
/// (none): then the scoped name is the default.
template<typename Options>
Options options(const std::string & suffix)
{
  Options o;
  o.sdfElementName = "topic";
  if (suffix.empty()) {
    o.defaultTopicSuffix = kScoped;
  } else {
    o.defaultTopicPrefix = kScoped;
    o.defaultTopicSuffix = suffix;
  }
  return o;
}

}  // namespace

TEST(TopicNames, TheTopicElementIsTheName)
{
  EXPECT_EQ(jetty::resolvedTopicName(sensor("topic", "lidar"), options<jetty::TopicNameOptions>(
      "scan")), "lidar");
  EXPECT_EQ(jetty::resolvedTopicName(sensor("topic", "/a/lidar"),
    options<jetty::TopicNameOptions>("scan")), "/a/lidar");
}

TEST(TopicNames, WithoutItTheScopedNameAndTheSuffix)
{
  EXPECT_EQ(jetty::resolvedTopicName(sensor(), options<jetty::TopicNameOptions>("scan")),
    std::string(kScoped) + "/scan");
}

TEST(TopicNames, AnRgbdCameraHasTheScopedName)
{
  EXPECT_EQ(jetty::resolvedTopicName(sensor(), options<jetty::TopicNameOptions>("")), kScoped);
}

TEST(TopicNames, APrefixEndingInASlashGetsNoOther)
{
  jetty::TopicNameOptions o;
  o.sdfElementName = "topic";
  o.defaultTopicPrefix = "/a/";
  o.defaultTopicSuffix = "image";
  EXPECT_EQ(jetty::resolvedTopicName(sensor(), o), "/a/image");
}

TEST(TopicNames, CameraInfoTopicWithoutDefault)
{
  jetty::TopicNameOptions o;
  o.sdfElementName = "camera_info_topic";
  EXPECT_EQ(jetty::resolvedTopicName(sensor("camera_info_topic", "depth/camera_info"), o),
    "depth/camera_info");
  EXPECT_EQ(jetty::resolvedTopicName(sensor(), o), "");
}

// SDF's default: no topic, with gz-sim's helpers or without.
TEST(TopicNames, DefaultIsNoTopic)
{
  EXPECT_EQ(resolved_topic_name(sensor("topic", "__default__"), options<TopicNameOptions>(
      "image")), std::string(kScoped) + "/image");
  EXPECT_EQ(resolved_topic_name(sensor("topic", "__default__"), options<TopicNameOptions>("")),
    kScoped);
}

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME
// Without a namespace, as gz-sim 11's helper.
TEST(TopicNames, AsGzSimWithoutANamespace)
{
  for (const std::string topic : {"", "lidar", "/a/lidar", "a b"}) {
    for (const std::string suffix : {"", "scan", "/abs"}) {
      for (const std::string prefix : {"", "/p", "/p/"}) {
        SCOPED_TRACE("<topic>" + topic + " prefix " + prefix + " suffix " + suffix);
        jetty::TopicNameOptions j;
        gz::sim::TopicNameOptions g;
        j.sdfElementName = g.sdfElementName = "topic";
        j.defaultTopicPrefix = g.defaultTopicPrefix = prefix;
        j.defaultTopicSuffix = g.defaultTopicSuffix = suffix;
        EXPECT_EQ(jetty::resolvedTopicName(sensor("topic", topic), j),
          gz::sim::resolvedTopicName(sensor("topic", topic), g));
      }
    }
  }
}
#endif
