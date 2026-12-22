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

// The topic names of Gazebo's sensors: gz-sim's own helpers where it has them (gz-sim 11),
// and otherwise jetty::, what they do without model namespaces, which gz-sim 10 (Jetty)
// does not have. jetty:: is compiled with either, so that its test runs with both.

#ifndef PLUGIN__TOPIC_NAMES_HPP_
#define PLUGIN__TOPIC_NAMES_HPP_

#include <memory>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <sdf/Element.hh>

namespace gz_sensors_rosidl_buffer
{

namespace jetty
{

/// gz::sim::TopicNameOptions.
struct TopicNameOptions
{
  std::string sdfElementName;
  std::string topicNamespace;  // always empty in Jetty
  std::string defaultTopicPrefix;
  std::string defaultTopicSuffix;
};

/// gz::sim::resolvedTopicName with an empty namespace: the sdfElementName element if it is
/// there, else the suffix, after the prefix and a '/' if the suffix is relative.
inline std::string resolvedTopicName(
  const std::shared_ptr<const sdf::Element> & sdf, const TopicNameOptions & options)
{
  std::string custom;
  if (sdf->HasElement(options.sdfElementName)) {
    custom = sdf->Get<std::string>(options.sdfElementName);
  }
  std::string by_default = options.defaultTopicSuffix;
  if (!by_default.empty() && by_default.front() != '/') {
    std::string prefix = options.defaultTopicPrefix;
    if (!prefix.empty() && prefix.back() != '/') {
      prefix += '/';
    }
    by_default = prefix + by_default;
  }
  return gz::sim::validTopic({custom, by_default});
}

}  // namespace jetty

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME
using gz::sim::TopicNameOptions;
using gz::sim::scopedNamespace;
#else
using jetty::TopicNameOptions;

inline std::string scopedNamespace(const gz::sim::EntityComponentManager &, gz::sim::Entity)
{
  return "";
}
#endif

/// gz-sim's resolvedTopicName, or jetty::'s, with an element of "__default__" (SDF's
/// default) taken as none: gz-sim 11 would take it for a topic name, and Jetty
/// (sdf::Sensor::Topic) for none, so that both distributions name the topic as SDF means.
inline std::string resolved_topic_name(
  std::shared_ptr<const sdf::Element> sdf, const TopicNameOptions & options)
{
  if (sdf->HasElement(options.sdfElementName) &&
    sdf->Get<std::string>(options.sdfElementName) == "__default__")
  {
    sdf = std::make_shared<const sdf::Element>();
  }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME
  return gz::sim::resolvedTopicName(sdf, options);
#else
  return jetty::resolvedTopicName(sdf, options);
#endif
}

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__TOPIC_NAMES_HPP_
