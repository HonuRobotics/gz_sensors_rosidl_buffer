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

#include "plugin/publish_queue.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <string>
#include <utility>

#include <gz/common/Console.hh>

namespace gz_sensors_rosidl_buffer
{

PublishQueue::PublishQueue(unsigned int threads)
{
  threads = std::max(1u, threads);
  threads_.reserve(threads);
  for (unsigned int i = 0; i < threads; ++i) {
    threads_.emplace_back([this] {work();});
  }
}

PublishQueue::~PublishQueue()
{
  {
    std::unique_lock<std::mutex> lock(mutex_);
    // Everything posted is published.
    changed_.wait(lock, [this] {
        return std::all_of(slots_.begin(), slots_.end(), [](const auto & s) {
                 return !s.second.waiting && !s.second.running;
        });
      });
    stop_ = true;
  }
  changed_.notify_all();
  for (auto & t : threads_) {
    t.join();
  }
}

void PublishQueue::post(const void * key, std::function<void()> job, const char * name)
{
  std::unique_lock<std::mutex> lock(mutex_);
  Slot & slot = slots_[key];
  if (slot.name.empty()) {
    slot.name = name;
  }
  if (slot.waiting) {
    const auto start = std::chrono::steady_clock::now();
    changed_.wait(lock, [&slot] {return !slot.waiting;});
    wait_ns_ += static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now() - start).count());
    ++waits_;
  }
  slot.waiting = std::move(job);
  // While one runs, its worker queues this one when it ends: one at a time, in order.
  if (!slot.running) {
    ready_.push_back(key);
  }
  lock.unlock();
  changed_.notify_all();
}

void PublishQueue::drain(const void * key)
{
  std::unique_lock<std::mutex> lock(mutex_);
  changed_.wait(lock, [this, key] {
      const auto it = slots_.find(key);
      return it == slots_.end() || (!it->second.waiting && !it->second.running);
    });
  slots_.erase(key);
}

void PublishQueue::work()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    changed_.wait(lock, [this] {return stop_ || !ready_.empty();});
    if (ready_.empty()) {
      return;  // stopping, and nothing left
    }
    const void * key = ready_.front();
    ready_.pop_front();
    Slot & slot = slots_[key];
    std::function<void()> job = std::move(slot.waiting);
    slot.waiting = nullptr;
    slot.running = true;
    lock.unlock();
    changed_.notify_all();  // a poster waiting for this slot can go on
    // Before, a publish that threw stopped the sensor or the plugin (on_render). Here the
    // others go on; the output's next frames are tried, and their errors not logged.
    bool threw = true;
    std::string error;
    try {
      job();
      threw = false;
    } catch (const std::exception & e) {
      error = e.what();
    } catch (...) {
      error = "unknown error";
    }
    job = nullptr;  // the message goes here, not under the lock
    lock.lock();
    // Slots are erased only while nothing of theirs runs (drain), so this one is still
    // there.
    Slot & done = slots_[key];
    const bool first_failure = threw && !done.failed;
    done.failed = done.failed || threw;
    const std::string name = first_failure ? done.name : std::string();
    done.running = false;
    if (done.waiting) {
      ready_.push_back(key);
    }
    changed_.notify_all();
    if (first_failure) {
      lock.unlock();
      gzerr << "[gz_sensors_rosidl_buffer] publishing a frame" <<
        (name.empty() ? std::string() : " of " + name) << " failed: " << error <<
        "; its next failures are not logged\n";
      lock.lock();
    }
  }
}

}  // namespace gz_sensors_rosidl_buffer
