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
// The compression worker pool on its own, with encoders and sinks of the test that stop
// where the test wants: which thread ends a channel, what happens to the frames that are
// not encoded, and that nothing an encoder throws leaves a worker.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <sdf/Element.hh>
#include <sdf/parser.hh>

#include "compression/compression.hpp"

namespace c = gz_sensors_rosidl_buffer::compression;
using Image = sensor_msgs::msg::Image;
using std::chrono::milliseconds;
using std::chrono::seconds;

namespace
{

/// Something a test waits for, or holds another thread at.
class Gate
{
public:
  void open()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      open_ = true;
    }
    cv_.notify_all();
  }
  /// Whether it opened in time.
  bool wait(std::chrono::milliseconds timeout = seconds(30))
  {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [this]() {return open_;});
  }

private:
  std::mutex mutex_;
  std::condition_variable cv_;
  bool open_ = false;
};

/// What the test sees of a channel's encoder and sink, which the channel owns.
struct Probe
{
  Gate entered;   // an encode started
  Gate proceed;   // encodes wait for it, if `hold`
  bool hold = false;
  std::function<void(int)> on_encode;  // with the frame's stamp, before the payload
  std::function<void()> on_destroy;    // in the sink's destructor
  std::atomic<int> inside{0}, max_inside{0};
  std::atomic<std::thread::id> encoder_died_in{}, sink_died_in{};
  std::mutex mutex;
  std::vector<int32_t> stamps;  // published
  std::vector<size_t> rooms;    // the payload's capacity at each encode
};

class ProbeEncoder : public c::Encoder
{
public:
  explicit ProbeEncoder(std::shared_ptr<Probe> probe)
  : probe_(std::move(probe)) {}
  ~ProbeEncoder() override {probe_->encoder_died_in = std::this_thread::get_id();}
  std::string describe() const override {return "probe";}
  void encode(const c::Input & in, std::vector<uint8_t> & out, std::string & format) override
  {
    const int now = ++probe_->inside;
    int most = probe_->max_inside;
    while (now > most && !probe_->max_inside.compare_exchange_weak(most, now)) {
    }
    {
      std::lock_guard<std::mutex> lock(probe_->mutex);
      probe_->rooms.push_back(out.capacity());
    }
    probe_->entered.open();
    if (probe_->hold) {
      probe_->proceed.wait();
    }
    --probe_->inside;
    if (probe_->on_encode) {
      probe_->on_encode(in.header().stamp.sec);
    }
    EXPECT_TRUE(out.empty());
    const auto bytes = in.host_bytes();
    out.assign(bytes.begin(), bytes.end());
    format = "probe";
  }

private:
  std::shared_ptr<Probe> probe_;
};

class ProbeSink : public c::Sink
{
public:
  explicit ProbeSink(std::shared_ptr<Probe> probe)
  : probe_(std::move(probe)) {}
  ~ProbeSink() override
  {
    probe_->sink_died_in = std::this_thread::get_id();
    if (probe_->on_destroy) {
      probe_->on_destroy();
    }
  }
  std::string topic() const override {return "/probe";}
  size_t subscribers() const override {return 1;}
  void publish(const c::Input & in, std::vector<uint8_t> &&, const std::string &) override
  {
    std::lock_guard<std::mutex> lock(probe_->mutex);
    probe_->stamps.push_back(in.header().stamp.sec);
  }

private:
  std::shared_ptr<Probe> probe_;
};

std::shared_ptr<c::Channel> channel_of(const std::shared_ptr<Probe> & probe)
{
  return std::make_shared<c::Channel>("test", std::make_unique<ProbeEncoder>(probe),
           std::make_unique<ProbeSink>(probe));
}

/// A frame of `bytes` bytes with its number as stamp.
std::shared_ptr<const Image> frame(int stamp, size_t bytes = 16)
{
  auto image = std::make_shared<Image>();
  image->header.stamp.sec = stamp;
  image->width = static_cast<uint32_t>(bytes);
  image->height = 1;
  image->encoding = "mono8";
  image->step = image->width;
  image->data = rosidl::Buffer<uint8_t>(std::vector<uint8_t>(bytes, 7));
  return image;
}

/// Waits (10 s at most) for something another thread does.
bool eventually(const std::function<bool()> & done)
{
  const auto until = std::chrono::steady_clock::now() + seconds(10);
  while (!done()) {
    if (std::chrono::steady_clock::now() > until) {
      return false;
    }
    std::this_thread::sleep_for(milliseconds(1));
  }
  return true;
}

uint64_t finished(const c::Channel & channel)
{
  return channel.stats().published + channel.stats().failed;
}

}  // namespace

TEST(CompressionPool, AClosedChannelDiesInItsOwnersThread)
{
  auto probe = std::make_shared<Probe>();
  probe->hold = true;
  auto channel = channel_of(probe);
  c::Pool pool(2);
  pool.post(channel, c::Input(frame(0)));
  ASSERT_TRUE(probe->entered.wait());
  // The owner (here a thread of its own, the render thread in the plugin) closes the
  // channel and drops it while its frame is being encoded.
  std::thread::id owner;
  auto closed = std::async(std::launch::async, [&]() {
        owner = std::this_thread::get_id();
        pool.close(*channel);
        channel.reset();
      });
  // close() waits for the frame in flight.
  EXPECT_EQ(std::future_status::timeout, closed.wait_for(milliseconds(100)));
  EXPECT_EQ(std::thread::id(), probe->sink_died_in.load());
  probe->proceed.open();
  ASSERT_EQ(std::future_status::ready, closed.wait_for(seconds(30)));
  // The frame in flight was published, and the pool kept nothing of the channel: it died
  // with the owner's reference, in the owner's thread.
  EXPECT_EQ(1u, probe->stamps.size());
  EXPECT_EQ(owner, probe->encoder_died_in.load());
  EXPECT_EQ(owner, probe->sink_died_in.load());
}

TEST(CompressionPool, AnIdleChannelClosesAtOnce)
{
  auto probe = std::make_shared<Probe>();
  auto channel = channel_of(probe);
  c::Pool pool(1);
  pool.close(*channel);  // never used
  pool.post(channel, c::Input(frame(0)));
  EXPECT_EQ(0u, channel->stats().posted.load());
  auto other = std::make_shared<Probe>();
  auto used = channel_of(other);
  pool.post(used, c::Input(frame(0)));
  ASSERT_TRUE(eventually([&]() {return finished(*used) == 1;}));
  pool.close(*used);  // its frame is done
  pool.close(*used);  // and again
  used.reset();
  EXPECT_EQ(std::this_thread::get_id(), other->sink_died_in.load());
  pool.stop();
  pool.close(*channel);  // after the pool stopped
}

TEST(CompressionPool, AChannelDroppedWithoutClosingDiesOutsideThePoolsLock)
{
  auto probe = std::make_shared<Probe>();
  probe->hold = true;
  Gate dying, buried;
  probe->on_destroy = [&]() {
      dying.open();
      buried.wait(seconds(5));
    };
  auto other_probe = std::make_shared<Probe>();
  auto other = channel_of(other_probe);
  c::Pool pool(2);
  auto channel = channel_of(probe);
  pool.post(channel, c::Input(frame(0)));
  ASSERT_TRUE(probe->entered.wait());
  channel.reset();  // the worker's reference is now the only one
  probe->proceed.open();
  ASSERT_TRUE(dying.wait());
  EXPECT_NE(std::this_thread::get_id(), probe->sink_died_in.load());
  // While the sink's destructor runs in that worker, the pool serves the other channels:
  // its lock is not held.
  auto posted = std::async(std::launch::async, [&]() {
        pool.post(other, c::Input(frame(1)));
      });
  EXPECT_EQ(std::future_status::ready, posted.wait_for(seconds(2)));
  EXPECT_TRUE(eventually([&]() {return finished(*other) == 1;}));
  EXPECT_EQ(1u, other->stats().published.load());
  buried.open();
  posted.wait();
}

TEST(CompressionPool, AnEncoderThatThrowsLosesItsFrameOnly)
{
  auto probe = std::make_shared<Probe>();
  probe->on_encode = [](int stamp) {
      if (stamp == 0) {
        throw std::runtime_error("no");
      }
      if (stamp == 1) {
        throw 42;  // not a std::exception
      }
    };
  auto channel = channel_of(probe);
  c::Pool pool(1);
  for (int i = 0; i < 3; ++i) {
    pool.post(channel, c::Input(frame(i)));
    ASSERT_TRUE(eventually([&]() {return finished(*channel) == static_cast<uint64_t>(i + 1);}));
  }
  EXPECT_EQ(2u, channel->stats().failed.load());
  EXPECT_EQ(1u, channel->stats().published.load());
  EXPECT_EQ(0u, channel->stats().dropped.load());
  EXPECT_EQ((std::vector<int32_t>{2}), probe->stamps);
  // The report says so, and only once.
  const std::string report = channel->report();
  EXPECT_NE(std::string::npos, report.find("1 published, 0 dropped, 2 failed")) << report;
  EXPECT_EQ("", channel->report());
  pool.close(*channel);
}

TEST(CompressionPool, AChannelWhoseEveryFrameFailsReportsIt)
{
  auto probe = std::make_shared<Probe>();
  probe->on_encode = [](int) {throw std::runtime_error("no");};
  auto channel = channel_of(probe);
  c::Pool pool(1);
  pool.post(channel, c::Input(frame(0)));
  ASSERT_TRUE(eventually([&]() {return finished(*channel) == 1;}));
  const std::string report = channel->report();
  EXPECT_NE(std::string::npos, report.find("0 published, 0 dropped, 1 failed")) << report;
  pool.close(*channel);
}

TEST(CompressionPool, CloseDropsThePendingFrame)
{
  auto probe = std::make_shared<Probe>();
  probe->hold = true;
  auto channel = channel_of(probe);
  c::Pool pool(2);
  pool.post(channel, c::Input(frame(0)));
  ASSERT_TRUE(probe->entered.wait());
  auto second = frame(1), third = frame(2);
  std::weak_ptr<const Image> second_alive = second, third_alive = third;
  pool.post(channel, c::Input(std::move(second)));  // waits for the first
  EXPECT_FALSE(second_alive.expired());
  pool.post(channel, c::Input(std::move(third)));   // replaces the second
  EXPECT_TRUE(second_alive.expired());
  EXPECT_EQ(1u, channel->stats().dropped.load());
  // One frame in flight at a time, however many threads.
  std::this_thread::sleep_for(milliseconds(20));
  EXPECT_EQ(1, probe->max_inside.load());
  auto closed = std::async(std::launch::async, [&]() {pool.close(*channel);});
  // The pending frame goes at once, and is counted; the one in flight finishes.
  EXPECT_TRUE(eventually([&]() {return third_alive.expired();}));
  EXPECT_EQ(2u, channel->stats().dropped.load());
  probe->proceed.open();
  closed.wait();
  pool.post(channel, c::Input(frame(3)));  // closed: not taken
  EXPECT_EQ(3u, channel->stats().posted.load());
  EXPECT_EQ(1u, channel->stats().published.load());
  EXPECT_EQ((std::vector<int32_t>{0}), probe->stamps);
}

TEST(CompressionPool, StopDropsThePendingFramesAndFinishesThoseInFlight)
{
  auto busy_probe = std::make_shared<Probe>(), queued_probe = std::make_shared<Probe>();
  busy_probe->hold = true;
  auto busy = channel_of(busy_probe), queued = channel_of(queued_probe);
  c::Pool pool(1);
  pool.post(busy, c::Input(frame(0)));
  ASSERT_TRUE(busy_probe->entered.wait());
  // The only worker is in `busy`'s frame: one more frame of it waits in its mailbox, and
  // one of `queued` in the queue.
  auto next = frame(1), waiting = frame(2);
  std::weak_ptr<const Image> next_alive = next, waiting_alive = waiting;
  pool.post(busy, c::Input(std::move(next)));
  pool.post(queued, c::Input(std::move(waiting)));
  auto stopped = std::async(std::launch::async, [&]() {pool.stop();});
  EXPECT_TRUE(eventually([&]() {return waiting_alive.expired();}));
  EXPECT_EQ(std::future_status::timeout, stopped.wait_for(milliseconds(50)));
  busy_probe->proceed.open();
  stopped.wait();
  EXPECT_EQ((std::vector<int32_t>{0}), busy_probe->stamps);
  EXPECT_TRUE(queued_probe->stamps.empty());
  EXPECT_TRUE(next_alive.expired());
  for (const auto & channel : {busy, queued}) {
    const auto & s = channel->stats();
    EXPECT_EQ(s.posted.load(), s.published.load() + s.dropped.load());
  }
  EXPECT_EQ(1u, busy->stats().dropped.load());
  EXPECT_EQ(1u, queued->stats().dropped.load());
  // Stopped: nothing is taken, and nothing waits.
  pool.post(queued, c::Input(frame(3)));
  EXPECT_EQ(1u, queued->stats().posted.load());
  pool.close(*busy);
  pool.close(*queued);
  pool.stop();
}

TEST(CompressionPool, ManyChannelsOnFewThreads)
{
  const int channels = 16, frames = 50;
  const unsigned int threads = 3;
  std::atomic<int> inside{0}, max_inside{0};
  std::vector<std::shared_ptr<Probe>> probes;
  std::vector<std::shared_ptr<c::Channel>> outputs;
  for (int i = 0; i < channels; ++i) {
    probes.push_back(std::make_shared<Probe>());
    probes.back()->on_encode = [&](int) {
        const int now = ++inside;
        int most = max_inside;
        while (now > most && !max_inside.compare_exchange_weak(most, now)) {
        }
        std::this_thread::yield();
        --inside;
      };
    outputs.push_back(channel_of(probes.back()));
  }
  c::Pool pool(threads);
  EXPECT_EQ(threads, pool.threads());
  for (int f = 0; f < frames; ++f) {
    for (auto & output : outputs) {
      pool.post(output, c::Input(frame(f)));
    }
    if (f % 8 == 0) {
      std::this_thread::sleep_for(milliseconds(1));
    }
  }
  for (int i = 0; i < channels; ++i) {
    // Every frame posted is published or was replaced by a newer one: the last one of
    // each channel is published, whatever the others did.
    ASSERT_TRUE(eventually([&]() {
        std::lock_guard<std::mutex> lock(probes[i]->mutex);
        return !probes[i]->stamps.empty() && probes[i]->stamps.back() == frames - 1;
      })) << i;
    pool.close(*outputs[i]);
    const auto & s = outputs[i]->stats();
    EXPECT_EQ(static_cast<uint64_t>(frames), s.posted.load());
    EXPECT_EQ(s.posted.load(), s.published.load() + s.dropped.load());
    EXPECT_EQ(probes[i]->stamps.size(), s.published.load());
    EXPECT_TRUE(std::is_sorted(probes[i]->stamps.begin(), probes[i]->stamps.end()));
    EXPECT_EQ(1, probes[i]->max_inside.load());
  }
  EXPECT_LE(max_inside.load(), static_cast<int>(threads));
  outputs.clear();
  for (const auto & probe : probes) {
    EXPECT_EQ(std::this_thread::get_id(), probe->sink_died_in.load());
  }
}

TEST(CompressionPool, ThreadsWithinWhatTheMachineHas)
{
  EXPECT_EQ(1u, c::clamp_threads(0, 8));
  EXPECT_EQ(1u, c::clamp_threads(-3, 8));
  EXPECT_EQ(1u, c::clamp_threads(std::numeric_limits<int>::min(), 8));
  EXPECT_EQ(1u, c::clamp_threads(1, 8));
  EXPECT_EQ(6u, c::clamp_threads(6, 8));
  EXPECT_EQ(8u, c::clamp_threads(8, 8));
  EXPECT_EQ(8u, c::clamp_threads(9, 8));
  EXPECT_EQ(8u, c::clamp_threads(100000, 8));
  EXPECT_EQ(64u, c::clamp_threads(std::numeric_limits<int>::max(), 64));
  // Few cores, or their number unknown (0): up to 4, for encoders that wait for a GPU.
  EXPECT_EQ(4u, c::clamp_threads(4, 2));
  EXPECT_EQ(4u, c::clamp_threads(16, 1));
  EXPECT_EQ(4u, c::clamp_threads(16, 0));
  EXPECT_EQ(1u, c::clamp_threads(0, 0));

  EXPECT_EQ(1u, c::default_threads(0));
  EXPECT_EQ(1u, c::default_threads(1));
  EXPECT_EQ(1u, c::default_threads(2));
  EXPECT_EQ(2u, c::default_threads(4));
  EXPECT_EQ(4u, c::default_threads(8));
  EXPECT_EQ(4u, c::default_threads(64));
  for (unsigned int hardware : {0u, 1u, 2u, 6u, 24u, 256u}) {
    const unsigned int threads = c::default_threads(hardware);
    EXPECT_EQ(threads, c::clamp_threads(static_cast<int>(threads), hardware)) << hardware;
  }
}

TEST(CompressionPool, ThreadsOfThePluginElement)
{
  auto threads_of = [](const std::string & element) {
      sdf::SDFPtr doc(new sdf::SDF());
      sdf::init(doc);
      EXPECT_TRUE(sdf::readString(
          "<sdf version='1.9'><world name='w'><plugin filename='f' name='n'>" + element +
          "</plugin></world></sdf>", doc));
      return c::read_threads(doc->Root()->GetElement("world")->GetElement("plugin"));
    };
  const unsigned int hardware = std::thread::hardware_concurrency();
  const unsigned int most = std::max(4u, hardware);
  EXPECT_EQ(c::default_threads(hardware), threads_of(""));
  EXPECT_EQ(c::default_threads(hardware), c::read_threads(nullptr));
  EXPECT_EQ(2u, threads_of("<compression_threads>2</compression_threads>"));
  EXPECT_EQ(1u, threads_of("<compression_threads>0</compression_threads>"));
  EXPECT_EQ(1u, threads_of("<compression_threads>-4</compression_threads>"));
  EXPECT_EQ(most, threads_of("<compression_threads>1000000</compression_threads>"));
  // A pool is never without a thread.
  c::Pool pool(0);
  EXPECT_EQ(1u, pool.threads());
}
