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
  periods_.insert(std::upper_bound(periods_.begin(), periods_.end(), period), period);
  requested_ = true;
}

void RenderSchedule::set(std::vector<int64_t> periods)
{
  std::sort(periods.begin(), periods.end());
  std::lock_guard<std::mutex> lock(mutex_);
  if (!stopped_ && periods != periods_) {
    periods_ = std::move(periods);
    changed_ = true;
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
  periods_.clear();
  requested_ = false;
}

bool RenderSchedule::due(int64_t now, int64_t origin)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Without sensors nothing is due, and a request waits for the first one. With them:
  // a request, or the start of a period reached since the last frame. If only the set
  // changed (sensors went), no start of a period of those left was missed (they were in
  // the set next_ came from): this step needs no frame, but next_ is theirs from now on.
  const bool due = !periods_.empty() && (requested_ || now >= next_);
  if (due || changed_) {
    next_ = std::numeric_limits<int64_t>::max();
    for (const int64_t period : periods_) {
      next_ = std::min(next_, next_due(now, origin, period));
    }
    changed_ = false;
  }
  if (due) {
    requested_ = false;
  }
  return due;
}

std::vector<int64_t> RenderSchedule::periods() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return periods_;
}

}  // namespace gz_sensors_rosidl_buffer
