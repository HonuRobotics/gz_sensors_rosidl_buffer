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

#ifndef PLUGIN__QOS_TEST_UTILS_HPP_
#define PLUGIN__QOS_TEST_UTILS_HPP_

#include <string>

#include "rclcpp/rclcpp.hpp"

namespace gz_sensors_rosidl_buffer_test
{

/// The reliability of the one publisher of a topic, as the graph gives it; SystemDefault
/// if the topic has no publisher, or more than one.
inline rclcpp::ReliabilityPolicy reliability_of(rclcpp::Node & node, const std::string & topic)
{
  const auto publishers = node.get_publishers_info_by_topic(topic);
  return publishers.size() == 1 ? publishers[0].qos_profile().reliability() :
         rclcpp::ReliabilityPolicy::SystemDefault;
}

}  // namespace gz_sensors_rosidl_buffer_test

#endif  // PLUGIN__QOS_TEST_UTILS_HPP_
