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
// and what they do without model namespaces, which gz-sim 10 (Jetty) does not have.

#ifndef PLUGIN__TOPIC_NAMES_HPP_
#define PLUGIN__TOPIC_NAMES_HPP_

#include <memory>
#include <string>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Util.hh>
#include <sdf/Element.hh>

namespace gz_sensors_rosidl_buffer
{

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_RESOLVED_TOPIC_NAME
using gz::sim::TopicNameOptions;
using gz::sim::resolvedTopicName;
using gz::sim::scopedNamespace;
#else
struct TopicNameOptions
{
  std::string sdfElementName;
  std::string topicNamespace;
  std::string defaultTopicPrefix;
  std::string defaultTopicSuffix;
};

inline std::string scopedNamespace(const gz::sim::EntityComponentManager &, gz::sim::Entity)
{
  return "";
}

inline std::string resolvedTopicName(
  const std::shared_ptr<const sdf::Element> & sdf, const TopicNameOptions & options)
{
  std::string custom;
  if (sdf->HasElement(options.sdfElementName)) {
    custom = sdf->Get<std::string>(options.sdfElementName);
  }
  if (custom == "__default__") {
    custom.clear();
  }
  std::string by_default = options.defaultTopicSuffix;
  if (!by_default.empty() && by_default.front() != '/' && !options.defaultTopicPrefix.empty()) {
    by_default = options.defaultTopicPrefix + "/" + by_default;
  }
  return gz::sim::validTopic({custom, by_default});
}
#endif

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__TOPIC_NAMES_HPP_
