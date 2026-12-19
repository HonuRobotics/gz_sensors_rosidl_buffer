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
// What the tests that spawn and remove models in a running simulation share: the plugin
// in the mode under test, a model of one link, a world that takes them, and the requests.
// The mode is that of SENSORS_TEST_MODE (cpu; gpu with SENSORS_TEST_STORAGE on a machine
// with the accelerator).

#ifndef PLUGIN__SPAWN_TEST_UTILS_HPP_
#define PLUGIN__SPAWN_TEST_UTILS_HPP_

#include <cstdlib>
#include <string>

#include "gz/msgs/boolean.pb.h"
#include "gz/msgs/entity.pb.h"
#include "gz/msgs/entity_factory.pb.h"
#include "gz/transport/Node.hh"

namespace gz_sensors_rosidl_buffer_test
{

/// An environment variable's value, or `otherwise` without it.
inline std::string env(const char * name, const char * otherwise)
{
  const char * value = std::getenv(name);
  return value ? value : otherwise;
}

/// The plugin with `elements`, in the mode under test.
inline std::string plugin(const std::string & elements)
{
  return std::string("<plugin filename=\"gz_sensors_rosidl_buffer-system\" ") +
         "name=\"gz_sensors_rosidl_buffer::RosidlBufferSensors\"><mode>" +
         env("SENSORS_TEST_MODE", "cpu") + "</mode><storage>" +
         env("SENSORS_TEST_STORAGE", "cuda") + "</storage><rate>30</rate>" + elements +
         "</plugin>";
}

/// A model of one link, as a file to spawn; `inside` goes in the <model>.
inline std::string model(const std::string & name, double y, const std::string & inside = "")
{
  return "<?xml version=\"1.0\"?><sdf version=\"1.9\"><model name=\"" + name +
         "\"><static>true</static><pose>0 " + std::to_string(y) + " 0.5 0 0 0</pose>" +
         "<link name=\"link\"><visual name=\"v\"><geometry><box><size>0.2 0.2 0.2</size>" +
         "</box></geometry></visual></link>" + inside + "</model></sdf>";
}

/// A world named test with a lit box in front of the origin, the Sensors system, the
/// system that takes the requests below, and `inside` (plugins, models).
inline std::string spawn_world(const std::string & inside)
{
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
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    )")
         +
         inside +
         R"(
    <light type="directional" name="sun">
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="box">
      <static>true</static>
      <pose>3 0 0 0 0 0</pose>
      <link name="link">
        <visual name="v"><geometry><box><size>1 1 1</size></box></geometry></visual>
      </link>
    </model>
  </world>
</sdf>)";
}

/// Asks the world for a model (see model()); whether it took the request.
inline bool spawn_model(const std::string & sdf)
{
  gz::msgs::EntityFactory request;
  request.set_sdf(sdf);
  gz::msgs::Boolean reply;
  bool result = false;
  gz::transport::Node node;
  return node.Request("/world/test/create", request, 5000, reply, result) && result &&
         reply.data();
}

/// Asks the world to remove a model; whether it took the request.
inline bool remove_model(const std::string & name)
{
  gz::msgs::Entity request;
  request.set_name(name);
  request.set_type(gz::msgs::Entity::MODEL);
  gz::msgs::Boolean reply;
  bool result = false;
  gz::transport::Node node;
  return node.Request("/world/test/remove", request, 5000, reply, result) && result &&
         reply.data();
}

}  // namespace gz_sensors_rosidl_buffer_test

#endif  // PLUGIN__SPAWN_TEST_UTILS_HPP_
