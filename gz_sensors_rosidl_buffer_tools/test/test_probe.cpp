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
// The probe's clock_csv: a row per simulation step, sim time against wall time, which the
// measurements take the real time factor and the latency from.

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>

namespace
{

std::string world(const std::string & csv, const std::string & extra = "")
{
  return
    R"(<?xml version="1.0"?>
<sdf version="1.9">
  <world name="probe_test">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <plugin filename="gz_sensors_rosidl_buffer_tools-probe"
            name="gz_sensors_rosidl_buffer_tools::Probe">
      <clock_csv>)"
    +
    csv + "</clock_csv>" + extra + R"(
    </plugin>
  </world>
</sdf>)";
}

/// Runs a world for `steps` steps, blocking, and destroys the server (the probe closes
/// its file).
void run(const std::string & sdf, uint64_t steps)
{
  const char * path = std::getenv("GZ_SIM_SYSTEM_PLUGIN_PATH");
  const std::string paths = std::string(PROBE_DIR) + (path ? ":" + std::string(path) : "");
  setenv("GZ_SIM_SYSTEM_PLUGIN_PATH", paths.c_str(), 1);
  gz::sim::ServerConfig config;
  config.SetSdfString(sdf);
  auto server = std::make_unique<gz::sim::Server>(config);
  ASSERT_TRUE(server->Run(true, steps, false));
}

struct Row
{
  int64_t sim_ns, wall_ns;
};

std::vector<Row> read(const std::filesystem::path & csv, std::string & header)
{
  std::ifstream in(csv);
  std::getline(in, header);
  std::vector<Row> rows;
  for (std::string line; std::getline(in, line); ) {
    const auto comma = line.find(',');
    rows.push_back({std::stoll(line.substr(0, comma)), std::stoll(line.substr(comma + 1))});
  }
  return rows;
}

}  // namespace

TEST(Probe, WritesARowPerStepOfSimTimeAgainstWallTime)
{
  const auto csv = std::filesystem::temp_directory_path() /
    ("probe_clock_" + std::to_string(::getpid()) + ".csv");
  const auto before = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  run(world(csv.string()), 500);
  const auto after = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  std::string header;
  const auto rows = read(csv, header);
  EXPECT_EQ("sim_ns,wall_ns", header);
  ASSERT_EQ(500u, rows.size());
  // Sim time advances by the step, 1 ms, from the first step; wall time never goes back,
  // and is the wall clock (system_clock) of the run.
  EXPECT_EQ(1000000, rows.front().sim_ns);
  for (size_t i = 1; i < rows.size(); ++i) {
    EXPECT_EQ(1000000, rows[i].sim_ns - rows[i - 1].sim_ns) << i;
    EXPECT_GE(rows[i].wall_ns, rows[i - 1].wall_ns) << i;
  }
  EXPECT_GE(rows.front().wall_ns, before);
  EXPECT_LE(rows.back().wall_ns, after);
  std::filesystem::remove(csv);
}

TEST(Probe, AFileThatCannotBeOpenedIsNotFatal)
{
  // A directory that does not exist: the probe says so and the simulation runs.
  run(world("/nonexistent/dir/clock.csv"), 50);
  SUCCEED();
}
