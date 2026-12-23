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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "plugin/publish_queue.hpp"

using gz_sensors_rosidl_buffer::PublishQueue;
using namespace std::chrono_literals;

// Every frame of an output is published, in order, one at a time, whatever the threads.
TEST(PublishQueue, EachOutputInOrderAndNoneDropped)
{
  constexpr int kOutputs = 4, kFrames = 200;
  std::mutex mutex;
  std::vector<std::vector<int>> got(kOutputs);
  std::vector<std::atomic<int>> running(kOutputs);
  std::atomic<bool> overlapped{false};
  {
    PublishQueue queue(3);
    for (int f = 0; f < kFrames; ++f) {
      for (int o = 0; o < kOutputs; ++o) {
        queue.post(&got[o], [&, o, f] {
            if (running[o]++ != 0) {
              overlapped = true;
            }
            std::this_thread::sleep_for(std::chrono::microseconds(f % 7 * 20));
            {
              std::lock_guard<std::mutex> lock(mutex);
              got[o].push_back(f);
            }
            --running[o];
          });
      }
    }
  }  // the destructor publishes what was posted
  EXPECT_FALSE(overlapped) << "two frames of an output published at once";
  for (int o = 0; o < kOutputs; ++o) {
    ASSERT_EQ(static_cast<size_t>(kFrames), got[o].size()) << "output " << o;
    for (int f = 0; f < kFrames; ++f) {
      ASSERT_EQ(f, got[o][f]) << "output " << o;
    }
  }
}

// The poster runs at most a frame ahead of an output's publishes: with one running and
// one waiting, the next post waits.
TEST(PublishQueue, PostWaitsForTheWaitingFrame)
{
  PublishQueue queue(1);
  std::atomic<bool> release{false};
  int key = 0;
  queue.post(&key, [&] {while (!release) {std::this_thread::sleep_for(1ms);}});
  // Let the worker take the first one, then one waits.
  std::this_thread::sleep_for(50ms);
  queue.post(&key, [] {});
  std::atomic<bool> third_posted{false};
  std::thread poster([&] {queue.post(&key, [] {}); third_posted = true;});
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(third_posted) << "a third frame went in with two not published";
  release = true;
  poster.join();
  EXPECT_TRUE(third_posted);
  EXPECT_GE(queue.waits(), 1u);
}

// drain() returns with the output's publishes done, so its publisher can go.
TEST(PublishQueue, DrainWaitsForTheOutput)
{
  PublishQueue queue(2);
  std::atomic<int> done{0};
  int key = 0;
  for (int i = 0; i < 5; ++i) {
    queue.post(&key, [&] {std::this_thread::sleep_for(5ms); ++done;});
  }
  queue.drain(&key);
  EXPECT_EQ(5, done.load());
  // The output can come back.
  queue.post(&key, [&] {++done;});
  queue.drain(&key);
  EXPECT_EQ(6, done.load());
}

// Outputs are published in parallel: one slow output does not hold the others.
TEST(PublishQueue, OutputsDoNotWaitForEachOther)
{
  PublishQueue queue(2);
  std::atomic<bool> release{false};
  std::atomic<int> fast{0};
  int slow_key = 0, fast_key = 0;
  queue.post(&slow_key, [&] {while (!release) {std::this_thread::sleep_for(1ms);}});
  for (int i = 0; i < 10; ++i) {
    queue.post(&fast_key, [&] {++fast;});
  }
  queue.drain(&fast_key);
  EXPECT_EQ(10, fast.load());
  release = true;
}

// A publish that throws is logged (the first of its output) and does not stop the queue.
TEST(PublishQueue, AThrowingPublishIsSurvived)
{
  PublishQueue queue(1);
  std::atomic<int> done{0};
  int key = 0;
  queue.post(&key, [] {throw std::runtime_error("no");}, "/topic");
  queue.post(&key, [] {throw std::runtime_error("again");}, "/topic");
  queue.post(&key, [&] {++done;}, "/topic");
  queue.drain(&key);
  EXPECT_EQ(1, done.load());
}
