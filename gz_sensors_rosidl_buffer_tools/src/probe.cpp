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

// A probe for measuring sensor plugins in Gazebo, gz_sensors_rosidl_buffer among them:
// what the measurements need and a sensor plugin should not have.
//
//   <plugin filename="gz_sensors_rosidl_buffer_tools-probe"
//           name="gz_sensors_rosidl_buffer_tools::Probe">
//     <clock_csv>/path/clock.csv</clock_csv>   <!-- sim time -> wall time, every step -->
//     <hook_render>true</hook_render>          <!-- subscribe to the render event, do nothing -->
//   </plugin>
//
// clock_csv lets the latency of a frame be taken from the moment the simulation reached
// its time. hook_render measures the cost of a render event subscriber alone (with it
// the Sensors system updates the scene at every step), as gz_sensors_rosidl_buffer
// subscribes to it.

#include <chrono>
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>

#include <gz/common/Console.hh>
#include <gz/common/Event.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/rendering/Events.hh>
#include <sdf/Element.hh>

namespace gz_sensors_rosidl_buffer_tools
{

/// The probe's system (see the top of the file for its elements).
class Probe
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPostUpdate
{
public:
  ~Probe() override
  {
    render_connection_.reset();
    if (clock_) {
      std::fclose(clock_);
    }
  }

  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager & events) override
  {
    const auto path = sdf->Get<std::string>("clock_csv", "").first;
    if (!path.empty()) {
      clock_ = std::fopen(path.c_str(), "w");
      if (!clock_) {
        gzerr << "[gz_sensors_rosidl_buffer_tools] cannot write " << path << "\n";
      } else {
        std::setvbuf(clock_, nullptr, _IOFBF, 1 << 20);
        std::fprintf(clock_, "sim_ns,wall_ns\n");
      }
    }
    if (sdf->Get<bool>("hook_render", false).first) {
      render_connection_ = events.Connect<gz::sim::events::Render>([]() {});
      // As gz_sensors_rosidl_buffer does: the Sensors system renders only once asked.
      events.Emit<gz::sim::events::ForceRender>();
    }
  }

  void PostUpdate(const gz::sim::UpdateInfo & info, const gz::sim::EntityComponentManager &)
  override
  {
    if (!clock_ || info.paused) {
      return;
    }
    const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    std::fprintf(clock_, "%" PRId64 ",%" PRId64 "\n",
      static_cast<int64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        info.simTime).count()), static_cast<int64_t>(wall));
    if (++rows_ % 1000 == 0) {
      std::fflush(clock_);
    }
  }

private:
  std::FILE * clock_ = nullptr;
  uint64_t rows_ = 0;
  gz::common::ConnectionPtr render_connection_;
};

}  // namespace gz_sensors_rosidl_buffer_tools

GZ_ADD_PLUGIN(
  gz_sensors_rosidl_buffer_tools::Probe, gz::sim::System,
  gz_sensors_rosidl_buffer_tools::Probe::ISystemConfigure,
  gz_sensors_rosidl_buffer_tools::Probe::ISystemPostUpdate)
