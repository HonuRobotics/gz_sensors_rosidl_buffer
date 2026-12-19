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
// When the system asks Gazebo for a frame, where Gazebo renders on demand: at the first
// simulation step of a period of any sensor that exists or is waiting to be created. Apart
// from the system so that it is tested on its own (test/plugin/test_render_schedule.cpp).

#ifndef PLUGIN__RENDER_SCHEDULE_HPP_
#define PLUGIN__RENDER_SCHEDULE_HPP_

#include <cstdint>
#include <limits>
#include <mutex>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

/// The frames the sensors need, for the simulation thread to ask for them (PreUpdate).
///
/// It knows the periods (nanoseconds; 0: every step) of the sensors there are: add() when
/// one is queued (the thread that queues it: Configure's or PostUpdate's), set() with
/// those that exist or still wait to be created, from the render thread, which alone
/// knows the ones that went (their model was removed) or could not be created. So a
/// sensor that is gone asks for no more frames.
///
/// The two threads must agree on which sensors a set() counts: the caller holds one lock of
/// its own around add() with the queueing of the sensor, and around set() with the reading
/// of its queue, so that a sensor queued meanwhile is not lost.
///
/// Thread safe.
class RenderSchedule
{
public:
  /// A sensor with this period was queued: it gets a frame at the next step (in which the
  /// render thread creates it), then one at the start of each of its periods.
  void add(int64_t period);

  /// The periods of the sensors that exist or wait to be created, all of them. If they are
  /// not the ones known, the next due() works out again when a frame is needed.
  void set(std::vector<int64_t> periods);

  /// A frame at the next step, whatever the periods (a reset: every sensor renders at the
  /// first step after it).
  void request();

  /// For good: no sensors and no frames from now on, whatever is added, set or requested
  /// later (the system failed and publishes nothing any more).
  void stop();

  /// Whether a frame is needed at the step of sim time `now`, with the sensors' periods
  /// counted from `origin` (0, or the time of the latest reset): at the first step at or
  /// after the start of a period of any sensor (as slot_of: one frame per sensor and
  /// period), and after add() or request(). Never without sensors. Called once per step,
  /// with the times of the steps in order: a true answer is taken as rendered.
  bool due(int64_t now, int64_t origin);

  /// The periods known (sorted), for the tests.
  std::vector<int64_t> periods() const;

private:
  mutable std::mutex mutex_;
  std::vector<int64_t> periods_;  // sorted
  bool requested_ = false;  // a frame at the next step
  bool stopped_ = false;  // stop(): nothing is due any more
  bool changed_ = false;  // periods_ since next_ was worked out
  /// The first time a sensor is due after the last frame asked for.
  int64_t next_ = std::numeric_limits<int64_t>::max();
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__RENDER_SCHEDULE_HPP_
