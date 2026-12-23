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

#include "plugin/render_schedule.hpp"

#include <algorithm>
#include <utility>
#include <vector>

#include "plugin/sensor_config.hpp"

namespace gz_sensors_rosidl_buffer
{

void RenderSchedule::add(int64_t period)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopped_) {
    return;
  }
  // Its next period is worked out at the frame asked for. A set() not taken yet was told
  // before it was queued (the caller's lock): it is in that one too.
  known_.push_back({Sensor(period), kUnknown});
  if (given_new_) {
    given_.emplace_back(period);
  }
  requested_ = true;
}

void RenderSchedule::set(std::vector<Sensor> sensors)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!stopped_) {
    given_ = std::move(sensors);
    given_new_ = true;
  }
}

void RenderSchedule::request()
{
  std::lock_guard<std::mutex> lock(mutex_);
  requested_ = !stopped_;
}

void RenderSchedule::stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  stopped_ = true;
  known_.clear();
  given_.clear();
  given_new_ = false;
  requested_ = false;
}

void RenderSchedule::take_set()
{
  if (!given_new_) {
    return;
  }
  given_new_ = false;
  // Those known keep the start of their next period: one that went just before it (and
  // the frame nobody needs now) is not asked for, and none of those left misses one. A
  // sensor just made (its own key now) is the one queued with its period (key 0).
  std::vector<bool> taken(known_.size(), false);
  const auto find = [&](uint64_t key, int64_t period) -> int64_t {
      for (size_t i = 0; i < known_.size(); ++i) {
        if (!taken[i] && known_[i].sensor.key == key && known_[i].sensor.period == period) {
          taken[i] = true;
          return known_[i].next;
        }
      }
      return kNone;
    };
  std::vector<Known> known;
  known.reserve(given_.size());
  for (auto & sensor : given_) {
    int64_t next = find(sensor.key, sensor.period);
    if (next == kNone && sensor.key != 0) {
      next = find(0, sensor.period);
    }
    known.push_back({std::move(sensor), next == kNone ? kUnknown : next});
  }
  given_.clear();
  known_ = std::move(known);
}

bool RenderSchedule::due(int64_t now, int64_t origin)
{
  std::lock_guard<std::mutex> lock(mutex_);
  take_set();
  // Without sensors nothing is due, and a request waits for the first one. With them: a
  // request, or the start of a period of a sensor someone wants, reached since that
  // sensor's last frame (or its last period nobody wanted).
  if (known_.empty()) {
    next_ = kNever;
    return false;
  }
  bool due = requested_;
  bool reached = now >= next_;
  for (const auto & k : known_) {
    reached = reached || k.next == kUnknown;
  }
  if (!due && reached) {
    for (const auto & k : known_) {
      if (k.next != kUnknown && k.next <= now && (!k.sensor.wanted || k.sensor.wanted())) {
        due = true;
        break;
      }
    }
  }
  if (due || reached) {
    // A frame: every sensor's next period from here (the render thread renders those
    // whose period started, if wanted). No frame: the periods nobody wanted are passed.
    next_ = kNever;
    for (auto & k : known_) {
      if (due || k.next == kUnknown || k.next <= now) {
        k.next = next_due(now, origin, k.sensor.period);
      }
      next_ = std::min(next_, k.next);
    }
  }
  if (due) {
    requested_ = false;
  }
  return due;
}

std::vector<int64_t> RenderSchedule::periods() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<int64_t> periods;
  if (given_new_) {
    for (const auto & sensor : given_) {
      periods.push_back(sensor.period);
    }
  } else {
    for (const auto & k : known_) {
      periods.push_back(k.sensor.period);
    }
  }
  std::sort(periods.begin(), periods.end());
  return periods;
}

}  // namespace gz_sensors_rosidl_buffer
