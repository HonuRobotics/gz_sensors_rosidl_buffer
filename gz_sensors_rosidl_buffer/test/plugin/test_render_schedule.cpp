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
// The frames the system asks for where Gazebo renders on demand: one at the first step of
// each period of each sensor there is that someone wants, and none for the sensors that
// are gone.

#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <thread>
#include <vector>

#include "plugin/render_schedule.hpp"

using gz_sensors_rosidl_buffer::RenderSchedule;

namespace
{

const int64_t kMs = 1000000;  // the step: 1 ms
const int64_t kSecond = 1000000000;
using Times = std::vector<int64_t>;

/// The sim times of the frames asked for at the steps in [from, to).
Times frames(RenderSchedule & schedule, int64_t from, int64_t to, int64_t origin = 0)
{
  Times at;
  for (int64_t t = from; t < to; t += kMs) {
    if (schedule.due(t, origin)) {
      at.push_back(t);
    }
  }
  return at;
}

/// What the render thread does at a frame, when every sensor queued is still there.
void rendered(RenderSchedule & schedule)
{
  const Times periods = schedule.periods();
  schedule.set({periods.begin(), periods.end()});
}

}  // namespace

TEST(RenderSchedule, NoFramesWithoutSensors)
{
  RenderSchedule schedule;
  EXPECT_TRUE(frames(schedule, 0, kSecond).empty());
  // Nor for a request (a reset): there is nothing to render.
  schedule.request();
  EXPECT_TRUE(frames(schedule, kSecond, 2 * kSecond).empty());
}

TEST(RenderSchedule, OneSensorAFramePerPeriod)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);  // 10 Hz
  // The step after it is queued (the render thread creates it), then each period's first.
  EXPECT_EQ((Times{0, 100 * kMs, 200 * kMs, 300 * kMs}), frames(schedule, 0, 400 * kMs));
}

TEST(RenderSchedule, ASensorQueuedInTheMiddleOfAPeriod)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  // Queued at 1.234 s: a frame then, the next ones at the starts of its periods.
  EXPECT_EQ((Times{1234 * kMs, 1300 * kMs, 1400 * kMs}),
    frames(schedule, 1234 * kMs, 1500 * kMs));
}

TEST(RenderSchedule, SeveralRatesShareTheFrames)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);  // 10 Hz
  schedule.add(250 * kMs);  // 4 Hz
  EXPECT_EQ((Times{0, 100 * kMs, 200 * kMs, 250 * kMs, 300 * kMs, 400 * kMs, 500 * kMs,
      600 * kMs, 700 * kMs, 750 * kMs, 800 * kMs, 900 * kMs}), frames(schedule, 0, kSecond));
  // A camera at 30 Hz and a lidar at 10 Hz: 30 frames per sim second (the lidar's are the
  // camera's: the truncated period, 33333333 ns, drifts by nanoseconds only).
  RenderSchedule both;
  both.add(33333333);
  both.add(100000000);
  EXPECT_EQ(30u, frames(both, 0, kSecond).size());
}

TEST(RenderSchedule, RateZeroIsEveryStep)
{
  RenderSchedule schedule;
  schedule.add(0);
  EXPECT_EQ(100u, frames(schedule, 0, 100 * kMs).size());
  // With a slower sensor too.
  schedule.add(100 * kMs);
  EXPECT_EQ(100u, frames(schedule, 100 * kMs, 200 * kMs).size());
}

TEST(RenderSchedule, ARateThatDoesNotDivideTheStepKeepsItsMeanRate)
{
  RenderSchedule schedule;
  schedule.add(142857142);  // 7 Hz
  const Times at = frames(schedule, 0, 10 * kSecond);
  ASSERT_EQ(70u, at.size());
  for (size_t i = 1; i < at.size(); ++i) {
    EXPECT_GE(at[i] - at[i - 1], 142 * kMs);
    EXPECT_LE(at[i] - at[i - 1], 143 * kMs);
  }
}

TEST(RenderSchedule, ASensorThatIsGoneAsksForNoMoreFrames)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);  // a lidar that stays
  schedule.add(10 * kMs);   // a camera of a model that is removed
  EXPECT_EQ(10u, frames(schedule, 0, 100 * kMs).size());
  schedule.set({100 * kMs});  // the render thread: only the lidar is left
  EXPECT_EQ((Times{100 * kMs, 200 * kMs}), frames(schedule, 100 * kMs, 300 * kMs));
  // The last one goes: no frames at all.
  schedule.set({});
  EXPECT_TRUE(frames(schedule, 300 * kMs, kSecond).empty());
  EXPECT_TRUE(schedule.periods().empty());
}

TEST(RenderSchedule, ARemovalBetweenStepsKeepsTheOthersFrames)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  schedule.add(30 * kMs);
  // Frames at 0, 30, 60 and 90 ms: the next would be the 10 Hz sensor's, at 100.
  EXPECT_EQ(4u, frames(schedule, 0, 95 * kMs).size());
  schedule.set({100 * kMs});
  EXPECT_EQ((Times{100 * kMs}), frames(schedule, 95 * kMs, 150 * kMs));
  // And the other way: the slow one goes just before its frame, which nobody needs now.
  RenderSchedule other;
  other.add(100 * kMs);
  other.add(30 * kMs);
  EXPECT_EQ(4u, frames(other, 0, 95 * kMs).size());
  other.set({30 * kMs});
  EXPECT_EQ((Times{120 * kMs, 150 * kMs}), frames(other, 95 * kMs, 180 * kMs));
}

TEST(RenderSchedule, ASensorQueuedLaterGetsItsFrames)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  EXPECT_EQ(1u, frames(schedule, 0, 50 * kMs).size());
  rendered(schedule);
  // A model is spawned at 50 ms with a 100 Hz camera: a frame at the next step, in which
  // it is created, then its own (the first sensor's are among them).
  schedule.add(10 * kMs);
  EXPECT_EQ((Times{50 * kMs, 60 * kMs, 70 * kMs}), frames(schedule, 50 * kMs, 80 * kMs));
  rendered(schedule);
  EXPECT_EQ((Times{80 * kMs, 90 * kMs, 100 * kMs}), frames(schedule, 80 * kMs, 110 * kMs));
}

TEST(RenderSchedule, ASensorQueuedWhileTheRenderThreadLooksIsNotLost)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  EXPECT_TRUE(schedule.due(0, 0));
  // The render thread reports its sensors and its queue, which (under the caller's lock)
  // has every sensor added so far: the new one too.
  schedule.add(10 * kMs);
  schedule.set({100 * kMs, 10 * kMs});
  EXPECT_EQ((Times{1 * kMs, 10 * kMs, 20 * kMs}), frames(schedule, kMs, 30 * kMs));
}

TEST(RenderSchedule, ASensorWaitingForItsLinkKeepsAskingForFrames)
{
  // It stays in the queue, so in the set: the scene is rendered at its rate, and one of
  // those frames finds its link.
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  for (int64_t t = 0; t < kSecond; t += kMs) {
    if (schedule.due(t, 0)) {
      rendered(schedule);
    }
  }
  EXPECT_EQ(5u, frames(schedule, kSecond, 1500 * kMs).size());
}

TEST(RenderSchedule, TheSameSetChangesNothing)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  schedule.add(250 * kMs);
  size_t count = 0;
  for (int64_t t = 0; t < kSecond; t += kMs) {
    // The render thread reports at every frame, in any order.
    schedule.set({250 * kMs, 100 * kMs});
    count += schedule.due(t, 0);
  }
  EXPECT_EQ(12u, count);
  EXPECT_EQ((Times{100 * kMs, 250 * kMs}), schedule.periods());
}

TEST(RenderSchedule, AResetStartsThePeriodsAtItsTime)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  EXPECT_EQ(3u, frames(schedule, 0, 250 * kMs).size());
  // A reset at 250 ms, and the simulation goes on from there: a frame at once, and the
  // periods count from 250 ms.
  schedule.request();
  EXPECT_EQ((Times{250 * kMs, 350 * kMs, 450 * kMs}),
    frames(schedule, 250 * kMs, 500 * kMs, 250 * kMs));
  // A reset that takes the time back to 0: not held up by the later time it waited for.
  schedule.request();
  EXPECT_EQ((Times{0, 100 * kMs, 200 * kMs}), frames(schedule, 0, 300 * kMs));
}

TEST(RenderSchedule, StoppedItAsksForNoFrameAgain)
{
  RenderSchedule schedule;
  schedule.add(100000000);
  EXPECT_TRUE(schedule.due(0, 0));
  schedule.stop();
  EXPECT_TRUE(schedule.periods().empty());
  // The sensors of a model spawned later are still queued, resets still happen and the
  // render thread may still tell its set: none of them brings the frames back.
  schedule.add(33333333);
  schedule.request();
  schedule.set({200000000});
  EXPECT_TRUE(schedule.periods().empty());
  for (int64_t t = 1000000; t < 2000000000; t += 1000000) {
    ASSERT_FALSE(schedule.due(t, 0)) << t;
  }
}

TEST(RenderSchedule, ASensorNobodyWantsAsksForNoFrames)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  // Its first frame, whoever listens; then the render thread made it (its own key now),
  // and it renders only while someone listens.
  EXPECT_TRUE(schedule.due(0, 0));
  bool heard = false;
  int asked = 0;
  schedule.set({RenderSchedule::Sensor(100 * kMs, [&]() {++asked; return heard;}, 1)});
  EXPECT_TRUE(frames(schedule, kMs, 1050 * kMs).empty());
  // Asked once a period, not at every step.
  EXPECT_EQ(10, asked);
  // A subscriber comes in the middle of a period: the frame of the next one.
  heard = true;
  EXPECT_EQ((Times{1100 * kMs, 1200 * kMs}), frames(schedule, 1050 * kMs, 1300 * kMs));
  // And goes.
  heard = false;
  EXPECT_TRUE(frames(schedule, 1300 * kMs, 2 * kSecond).empty());
}

TEST(RenderSchedule, TheOthersAreNotHeldUpByOneNobodyWants)
{
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  schedule.add(30 * kMs);
  EXPECT_TRUE(schedule.due(0, 0));
  schedule.set({RenderSchedule::Sensor(100 * kMs, []() {return false;}, 1),
      RenderSchedule::Sensor(30 * kMs, {}, 2)});
  // The 30 ms camera's frames only, the 10 Hz one's not.
  EXPECT_EQ((Times{30 * kMs, 60 * kMs, 90 * kMs, 120 * kMs, 150 * kMs, 180 * kMs, 210 * kMs}),
    frames(schedule, kMs, 220 * kMs));
}

TEST(RenderSchedule, ARequestIsDueWhoeverListens)
{
  // A reset, or a sensor queued: their frames are asked for anyway.
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  EXPECT_TRUE(schedule.due(0, 0));
  schedule.set({RenderSchedule::Sensor(100 * kMs, []() {return false;}, 1)});
  EXPECT_TRUE(frames(schedule, kMs, 500 * kMs).empty());
  schedule.request();
  EXPECT_EQ((Times{500 * kMs}), frames(schedule, 500 * kMs, kSecond, 500 * kMs));
}

TEST(RenderSchedule, AQueuedSensorKeepsItsPeriodOnceMade)
{
  // The render thread makes it between two of its periods: as a sensor of its own key it
  // keeps the next one the queued sensor had.
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  EXPECT_EQ(1u, frames(schedule, 0, 99 * kMs).size());
  schedule.set({RenderSchedule::Sensor(100 * kMs, {}, 7)});
  // The simulation thread's next step is past the start of that period: its frame then.
  EXPECT_EQ((Times{120 * kMs, 200 * kMs}), frames(schedule, 120 * kMs, 250 * kMs));
}

TEST(RenderSchedule, ASensorQueuedJustAfterTheRenderThreadLookedIsNotLost)
{
  // The render thread told its set, then a sensor was queued, before the simulation
  // thread's next step.
  RenderSchedule schedule;
  schedule.add(100 * kMs);
  EXPECT_TRUE(schedule.due(0, 0));
  schedule.set({100 * kMs});
  schedule.add(10 * kMs);
  EXPECT_EQ((Times{1 * kMs, 10 * kMs, 20 * kMs}), frames(schedule, kMs, 30 * kMs));
}

TEST(RenderSchedule, ItsThreads)
{
  // The simulation thread asks, a worker of it queues and the render thread reports.
  RenderSchedule schedule;
  std::thread sim([&schedule]() {
      for (int64_t t = 0; t < 20000 * kMs; t += kMs) {
        schedule.due(t, 0);
      }
    });
  std::thread worker([&schedule]() {
      for (int i = 0; i < 2000; ++i) {
        schedule.add(10 * kMs);
      }
    });
  std::thread render([&schedule]() {
      for (int i = 0; i < 2000; ++i) {
        schedule.set({100 * kMs, 10 * kMs});
      }
    });
  sim.join();
  worker.join();
  render.join();
  schedule.set({100 * kMs});
  EXPECT_EQ((Times{100 * kMs}), schedule.periods());
  EXPECT_EQ((Times{20000 * kMs, 20100 * kMs}),
    frames(schedule, 20000 * kMs, 20200 * kMs));
}
