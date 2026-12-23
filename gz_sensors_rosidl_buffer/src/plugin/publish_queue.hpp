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

#ifndef PLUGIN__PUBLISH_QUEUE_HPP_
#define PLUGIN__PUBLISH_QUEUE_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

/// Publishes the raw messages off the render thread. Publishing a frame to a subscriber
/// on the CPU is a copy from the GPU (in the gpu mode), a serialization and a write to
/// the middleware: milliseconds per frame, that the render thread, and through it the
/// simulation, would otherwise wait for.
///
/// Each output (its key) has at most one publish running and one waiting. A frame posted
/// while one waits makes the poster (the render thread) wait for it to start: no frame
/// is dropped, and each output's frames are published in order, one at a time. The
/// render thread runs at most a frame ahead of an output's publisher.
class PublishQueue
{
public:
  /// Starts max(1, threads) threads; throws std::system_error if the system cannot.
  explicit PublishQueue(unsigned int threads);
  /// Publishes what was posted, then stops the threads.
  ~PublishQueue();

  PublishQueue(const PublishQueue &) = delete;
  PublishQueue & operator=(const PublishQueue &) = delete;

  /// Queues an output's publish (render thread). Waits while that output already has
  /// one waiting. `name` (its topic) is what an error of its publishes is logged with:
  /// the first only, as a publisher that fails keeps failing.
  void post(const void * key, std::function<void()> job, const char * name = "");
  /// Waits until nothing of an output is waiting or running (before its publisher goes).
  /// Not from a publish.
  void drain(const void * key);

  /// The threads it has.
  unsigned int threads() const {return static_cast<unsigned int>(threads_.size());}
  /// How long post() waited for a key's previous frame, in total (ns), and how often.
  uint64_t wait_ns() const {return wait_ns_;}
  uint64_t waits() const {return waits_;}

private:
  struct Slot
  {
    std::function<void()> waiting;
    bool running = false;
    std::string name;  // what post() was given first
    bool failed = false;  // a publish threw: logged, the others are not
  };

  void work();

  std::mutex mutex_;
  std::condition_variable changed_;  // a slot or the ready queue changed
  std::unordered_map<const void *, Slot> slots_;
  std::deque<const void *> ready_;   // keys with a publish waiting and none running
  bool stop_ = false;
  std::atomic<uint64_t> wait_ns_{0}, waits_{0};
  std::vector<std::thread> threads_;
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__PUBLISH_QUEUE_HPP_
