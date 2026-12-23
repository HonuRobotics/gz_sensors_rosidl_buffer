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
// simulation step of a period of any sensor that exists or is waiting to be created, and
// that someone listens to. Apart from the system so that it is tested on its own
// (test/plugin/test_render_schedule.cpp).

#ifndef PLUGIN__RENDER_SCHEDULE_HPP_
#define PLUGIN__RENDER_SCHEDULE_HPP_

#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <utility>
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
/// A sensor that renders only while someone listens comes with what tells (Wanted),
/// asked at the start of each of its periods: nobody, and that period asks for no frame.
/// The check is the simulation thread's, so a subscriber that comes gets the frame of
/// the sensor's next period even if no other sensor makes the scene render.
///
/// The two threads must agree on which sensors a set() counts: the caller holds one lock of
/// its own around add() with the queueing of the sensor, and around set() with the reading
/// of its queue, so that a sensor queued meanwhile is not lost.
///
/// Thread safe.
class RenderSchedule
{
public:
  /// Whether a sensor has someone to render for. Called from due(), under the schedule's
  /// lock (so it must not call the schedule). Empty: always.
  using Wanted = std::function<bool()>;

  /// A sensor in set(): its period, what tells whether it is wanted, and what tells it
  /// apart from the others, across set()s (0 for any: those are told apart by period).
  struct Sensor
  {
    Sensor(int64_t period_ns, Wanted wanted_fn = {}, uint64_t key_id = 0)  // NOLINT
    : period(period_ns), wanted(std::move(wanted_fn)), key(key_id) {}

    int64_t period;
    Wanted wanted;
    uint64_t key;
  };

  /// A sensor with this period was queued: it gets a frame at the next step (in which the
  /// render thread creates it), then one at the start of each of its periods.
  void add(int64_t period);

  /// The sensors that exist or wait to be created, all of them. A sensor already known
  /// (the same key and period) keeps the start of its next period; the others go, and a
  /// new one's next period is worked out from the next due().
  void set(std::vector<Sensor> sensors);

  /// A frame at the next step, whatever the periods (a reset: every sensor renders at the
  /// first step after it).
  void request();

  /// For good: no sensors and no frames from now on, whatever is added, set or requested
  /// later (the system failed and publishes nothing any more).
  void stop();

  /// Whether a frame is needed at the step of sim time `now`, with the sensors' periods
  /// counted from `origin` (0, or the time of the latest reset): at the first step at or
  /// after the start of a period of any sensor that is wanted then (as slot_of: one frame
  /// per sensor and period), and after add() or request(). Never without sensors. Called
  /// once per step, with the times of the steps in order: a true answer is taken as
  /// rendered.
  bool due(int64_t now, int64_t origin);

  /// The periods known (sorted), for the tests.
  std::vector<int64_t> periods() const;

private:
  static constexpr int64_t kNever = std::numeric_limits<int64_t>::max();
  /// A sensor known, and the start of its next period (kUnknown: worked out at the next
  /// due()).
  struct Known
  {
    Sensor sensor;
    int64_t next;
  };
  static constexpr int64_t kUnknown = std::numeric_limits<int64_t>::min();
  static constexpr int64_t kNone = kUnknown + 1;  // take_set(): not known before

  /// Takes the set given since the last due(), if any.
  void take_set();

  mutable std::mutex mutex_;
  std::vector<Known> known_;
  std::vector<Sensor> given_;  // set()'s, for the next due()
  bool given_new_ = false;  // given_ not taken yet
  bool requested_ = false;  // a frame at the next step
  bool stopped_ = false;  // stop(): nothing is due any more
  /// The first time a sensor is due (the earliest next of known_).
  int64_t next_ = kNever;
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__RENDER_SCHEDULE_HPP_
