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

#include "compression/compression.hpp"

#include <time.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_runtime.h>
#include "cuda_buffer/cuda_buffer_api.hpp"
#endif

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

namespace
{

using Clock = std::chrono::steady_clock;

uint64_t micros(Clock::duration d)
{
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(d).count());
}

// The calling thread's CPU time: what a job costs the CPU, without its waits (a GPU
// encoder's blocking waits on its stream).
uint64_t thread_cpu_us()
{
  timespec t{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
  return static_cast<uint64_t>(t.tv_sec) * 1000000u + static_cast<uint64_t>(t.tv_nsec) / 1000u;
}

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
void cuda_check(cudaError_t err, const char * what)
{
  if (err != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(err));
  }
}

/// A worker thread's way to copy cuda buffers to the CPU: its own stream, a pinned buffer
/// (a DMA copy, which does not hold up the render thread's CUDA calls as a copy to pageable
/// memory does) and an event to wait on without spinning a core.
class CudaStaging
{
public:
  ~CudaStaging()
  {
    if (done_) {
      cudaEventDestroy(done_);
    }
    if (stream_) {
      cudaStreamDestroy(stream_);
    }
  }

  const uint8_t * copy(const rosidl::Buffer<uint8_t> & data)
  {
    if (!stream_) {
      cuda_check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "stream");
      cuda_check(cudaEventCreateWithFlags(&done_, cudaEventBlockingSync |
        cudaEventDisableTiming), "event");
    }
    if (data.size() > capacity_) {
      // Nothing of the old buffer is kept: it goes first, and with it its capacity, so a
      // failed allocation leaves no size without memory behind for the next frame.
      host_.reset();
      capacity_ = 0;
      void * host = nullptr;
      cuda_check(cudaMallocHost(&host, data.size()), "cudaMallocHost");
      host_.reset(host);
      capacity_ = data.size();
    }
    {
      // Waits (on the GPU) for the producer's writes; the read ends with the copy.
      auto rh = cuda_buffer_backend::from_input_buffer(data, stream_);
      cuda_check(cudaMemcpyAsync(host_.get(), rh.get_ptr(), data.size(), cudaMemcpyDeviceToHost,
        stream_), "copy to the CPU");
    }
    cuda_check(cudaEventRecord(done_, stream_), "record");
    cuda_check(cudaEventSynchronize(done_), "wait");
    return static_cast<const uint8_t *>(host_.get());
  }

private:
  struct FreeHost
  {
    void operator()(void * host) const {cudaFreeHost(host);}
  };

  cudaStream_t stream_ = nullptr;
  cudaEvent_t done_ = nullptr;
  std::unique_ptr<void, FreeHost> host_;  // pinned
  size_t capacity_ = 0;  // of host_
};
#endif

}  // namespace

Settings read_settings(
  const sdf::ElementConstPtr & parent, const Settings & defaults, const std::string & who)
{
  Settings s = defaults;
  if (!parent || !parent->HasElement("compression")) {
    return s;
  }
  const auto el = parent->FindElement("compression");
  auto warn = [&who](const std::string & what) {
      gzwarn << "[gz_sensors_rosidl_buffer] " << who << ": <compression>: " << what << "\n";
    };
  s.enabled = el->Get<bool>("enabled", true).first;
  auto one_of = [&](const char * key, std::string & value,
    std::initializer_list<const char *> allowed) {
      if (!el->HasElement(key)) {
        return;
      }
      const auto v = el->Get<std::string>(key);
      for (const char * a : allowed) {
        if (v == a) {
          value = v;
          return;
        }
      }
      warn(std::string("unknown ") + key + " [" + v + "], using " + value);
    };
  one_of("encoder", s.encoder, {"auto", "cpu", "gpu"});
  one_of("format", s.format, {"jpeg", "png"});
  one_of("cloudini_compression", s.cloudini_compression, {"zstd", "lz4"});
  one_of("nonfinite", s.nonfinite, {"keep", "nan"});
  auto in_range = [&](const char * key, int & value, int lo, int hi) {
      if (!el->HasElement(key)) {
        return;
      }
      const int v = el->Get<int>(key);
      if (v < lo || v > hi) {
        warn(std::string(key) + " " + std::to_string(v) + " out of [" + std::to_string(lo) +
          ", " + std::to_string(hi) + "], using " + std::to_string(value));
        return;
      }
      value = v;
    };
  in_range("jpeg_quality", s.jpeg_quality, 1, 100);
  in_range("png_level", s.png_level, 0, 9);
  if (el->HasElement("cloudini_resolution")) {
    const double r = el->Get<double>("cloudini_resolution");
    if (r > 0) {
      s.cloudini_resolution = r;
    } else {
      warn("cloudini_resolution must be positive, using " +
        std::to_string(s.cloudini_resolution));
    }
  }
  return s;
}

unsigned int clamp_threads(int requested, unsigned int hardware)
{
  const unsigned int most = std::max(4u, hardware);
  return requested < 1 ? 1u : std::min(static_cast<unsigned int>(requested), most);
}

unsigned int default_threads(unsigned int hardware)
{
  return std::min(4u, std::max(1u, hardware / 2));
}

unsigned int read_threads(const sdf::ElementConstPtr & plugin)
{
  const unsigned int hw = std::thread::hardware_concurrency();
  const int def = static_cast<int>(default_threads(hw));
  const int asked = plugin ? plugin->Get<int>("compression_threads", def).first : def;
  const unsigned int threads = clamp_threads(asked, hw);
  if (static_cast<int64_t>(threads) != asked) {
    gzwarn << "[gz_sensors_rosidl_buffer] <compression_threads> " << asked << " out of [1, "
           << clamp_threads(std::numeric_limits<int>::max(), hw) << "] (" << hw
           << " hardware threads), using " << threads << "\n";
  }
  return threads;
}

// --- Input ------------------------------------------------------------------

Input::Input(std::shared_ptr<const sensor_msgs::msg::Image> img)
: image(std::move(img)) {}

Input::Input(std::shared_ptr<const sensor_msgs::msg::PointCloud2> pc)
: cloud(std::move(pc)) {}

const std_msgs::msg::Header & Input::header() const
{
  return image ? image->header : cloud->header;
}

const rosidl::Buffer<uint8_t> & Input::data() const
{
  return image ? image->data : cloud->data;
}

std::string Input::backend() const
{
  return data().get_backend_type();
}

const uint8_t * Input::host_bytes() const
{
  const auto & d = data();
  if (d.get_backend_type() == "cpu") {
    return d.data();
  }
  if (!copied_) {
    const auto t0 = Clock::now();
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    if (d.get_backend_type() == "cuda") {
      thread_local CudaStaging staging;
      host_ = staging.copy(d);
      copy_ms_ = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
      copied_ = true;
      return host_;
    }
#endif
    // Through the backend (qc: from the mapped dma-buf).
    copy_ = d.to_vector();
    host_ = copy_.data();
    copy_ms_ = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    copied_ = true;
  }
  return host_;
}

// --- CompressedImageSink -------------------------------------------------------

CompressedImageSink::CompressedImageSink(
  rclcpp::Node & node, const std::string & raw_topic, const rclcpp::QoS & qos)
: pub_(node.create_publisher<sensor_msgs::msg::CompressedImage>(
      raw_topic + (raw_topic.empty() || raw_topic.back() != '/' ? "/" : "") + "compressed",
      qos))
{
}

void CompressedImageSink::publish(
  const Input & in, std::vector<uint8_t> && payload, const std::string & format)
{
  auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
  msg->header = in.header();
  msg->format = format;
  msg->data = rosidl::Buffer<uint8_t>(std::move(payload));
  pub_->publish(std::move(msg));
}

// --- Channel ----------------------------------------------------------------

Channel::Channel(std::string name, std::unique_ptr<Encoder> encoder, std::unique_ptr<Sink> sink)
: name_(std::move(name)), encoder_(std::move(encoder)), sink_(std::move(sink))
{
}

bool Channel::run(const Input & in)
{
  const auto t0 = Clock::now();
  const uint64_t cpu0 = thread_cpu_us();
  std::string error;
  try {
    // The message takes the payload's memory, so each frame's is new.
    std::vector<uint8_t> payload;
    std::string format;
    encoder_->encode(in, payload, format);
    const auto t1 = Clock::now();
    const size_t out_bytes = payload.size();
    sink_->publish(in, std::move(payload), format);
    const double copy_ms = in.copy_ms();
    stats_.published++;
    stats_.bytes_in += in.size();
    stats_.bytes_out += out_bytes;
    stats_.cpu_us += thread_cpu_us() - cpu0;
    stats_.to_host += encoder_->device_input() ? encoder_->copied_to_host() :
      (in.backend() == "cpu" ? 0 : in.size());
    stats_.copy_us += static_cast<uint64_t>(copy_ms * 1000.0);
    stats_.encode_us += micros(t1 - t0) - static_cast<uint64_t>(copy_ms * 1000.0);
    if (!logged_first_) {
      logged_first_ = true;
      std::ostringstream m;
      m.precision(3);
      m << "[gz_sensors_rosidl_buffer] " << name_ << ": " << sink_->topic() << " ("
        << encoder_->describe() << ", format \"" << format << "\"): first message "
        << out_bytes << " bytes of " << in.size() << " ("
        << std::chrono::duration<double, std::milli>(t1 - t0).count() << " ms";
      if (copy_ms > 0) {
        m << ", of which " << copy_ms << " ms copying the " << in.backend()
          << " buffer to the CPU";
      }
      m << ")\n";
      gzmsg << m.str();
    }
    return true;
  } catch (const std::exception & e) {
    error = e.what();
  } catch (...) {
    // Nothing may leave a worker thread: it would end the simulation (std::terminate).
    error = "an exception that is not a std::exception";
  }
  if (stats_.failed++ == 0) {
    gzerr << "[gz_sensors_rosidl_buffer] " << name_ << ": compression failed: " << error
          << " (logged once)\n";
  }
  return false;
}

std::string Channel::report()
{
  const uint64_t now[7] = {stats_.published, stats_.dropped, stats_.encode_us, stats_.copy_us,
    stats_.latency_us, stats_.post_ns, stats_.cpu_us};
  const uint64_t posted = stats_.posted;
  const uint64_t bytes[3] = {stats_.bytes_in, stats_.bytes_out, stats_.to_host};
  const uint64_t n = now[0] - reported_[0];
  const uint64_t failed = stats_.failed;
  if (n == 0 && now[1] == reported_[1] && failed == reported_failed_) {
    return "";
  }
  std::ostringstream m;
  m.precision(3);
  m << name_ << " " << sink_->topic() << ": " << n << " published, " << now[1] - reported_[1]
    << " dropped";
  if (failed != reported_failed_) {
    // Every frame posted is published, dropped or failed.
    m << ", " << failed - reported_failed_ << " failed";
  }
  reported_failed_ = failed;
  if (n > 0) {
    m << ", encode " << (now[2] - reported_[2]) / 1000.0 / n << " ms";
    if (now[3] != reported_[3]) {
      m << " + copy to CPU " << (now[3] - reported_[3]) / 1000.0 / n << " ms";
    }
    m << " (CPU " << (now[6] - reported_[6]) / 1000.0 / n << " ms";
    if (bytes[2] != reported_bytes_[2]) {
      m << ", " << (bytes[2] - reported_bytes_[2]) / 1024.0 / n << " KB from the device";
    }
    m << "), post to publish " << (now[4] - reported_[4]) / 1000.0 / n << " ms, ratio 1:"
      << static_cast<double>(bytes[0] - reported_bytes_[0]) /
      std::max<uint64_t>(1, bytes[1] - reported_bytes_[1]);
  }
  if (posted != reported_posted_) {
    m << "; render thread " << (now[5] - reported_[5]) / 1000.0 / (posted - reported_posted_) <<
      " us a frame posting";
  }
  reported_posted_ = posted;
  std::copy(now, now + 7, reported_);
  std::copy(bytes, bytes + 3, reported_bytes_);
  return m.str();
}

// --- Pool -------------------------------------------------------------------

Pool::Pool(unsigned int threads)
: held_(std::max(1u, threads), nullptr)
{
  threads_.reserve(held_.size());
  try {
    for (size_t i = 0; i < held_.size(); ++i) {
      threads_.emplace_back([this, i]() {work(i);});
    }
  } catch (...) {
    // The system gave no more threads: those made are joined (a joinable std::thread
    // that is destroyed ends the program) and the caller is told.
    stop();
    throw;
  }
}

Pool::~Pool()
{
  stop();
}

void Pool::stop()
{
  // The frames dropped and the queue's references go outside the lock, and now: not when
  // the frames in flight are done.
  std::vector<Input> dropped;
  std::deque<std::shared_ptr<Channel>> ready;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_) {
      return;
    }
    stop_ = true;
    for (auto & c : ready_) {
      // A channel in the queue has a frame pending. That of a channel with a frame in
      // flight is dropped by its worker (work()).
      c->has_pending_ = false;
      c->stats_.dropped++;
      dropped.push_back(std::move(c->pending_));
      c->pending_ = Input();
    }
    ready.swap(ready_);
  }
  dropped.clear();
  ready.clear();
  cv_.notify_all();
  for (auto & t : threads_) {
    t.join();
  }
}

void Pool::post(const std::shared_ptr<Channel> & channel, Input in)
{
  const auto t0 = Clock::now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_ || channel->closed_) {
      return;
    }
    channel->stats_.posted++;
    if (channel->has_pending_) {
      // Its previous frame was not taken yet: this one replaces it.
      channel->stats_.dropped++;
    } else if (!channel->busy_) {
      ready_.push_back(channel);
    }
    // A busy channel is queued again by its worker when the job ends.
    // The frame replaced, if any, is now in `in`: it goes at the end, outside the lock.
    std::swap(channel->pending_, in);
    channel->pending_at_ = Clock::now();
    channel->has_pending_ = true;
  }
  cv_.notify_one();
  channel->stats_.post_ns += static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t0).count());
}

void Pool::close(Channel & channel)
{
  {
    // The frame dropped and the queue's reference go outside the lock, and now: not when
    // the frame in flight is done. (The caller has a reference of its own: the channel
    // does not die here.)
    Input dropped;
    std::shared_ptr<Channel> queued;
    std::lock_guard<std::mutex> lock(mutex_);
    channel.closed_ = true;
    if (channel.has_pending_) {
      channel.has_pending_ = false;
      channel.stats_.dropped++;
      dropped = std::move(channel.pending_);
      channel.pending_ = Input();
    }
    const auto in_queue = std::find_if(ready_.begin(), ready_.end(),
        [&channel](const std::shared_ptr<Channel> & c) {return c.get() == &channel;});
    if (in_queue != ready_.end()) {
      queued = std::move(*in_queue);
      ready_.erase(in_queue);
    }
  }
  // Closed, it is not queued again: what is left of it is the frame in flight, if any.
  std::unique_lock<std::mutex> lock(mutex_);
  idle_.wait(lock, [this, &channel]() {
      return std::find(held_.begin(), held_.end(), &channel) == held_.end();
    });
}

void Pool::work(size_t worker)
{
  std::unique_lock<std::mutex> lock(mutex_);
  for (;; ) {
    cv_.wait(lock, [this]() {return stop_ || !ready_.empty();});
    if (stop_) {
      return;
    }
    // A channel in the queue has a frame pending, and none in flight.
    std::shared_ptr<Channel> c = std::move(ready_.front());
    ready_.pop_front();
    held_[worker] = c.get();
    {
      Input in = std::move(c->pending_);
      c->pending_ = Input();
      c->has_pending_ = false;
      c->busy_ = true;
      const auto posted_at = c->pending_at_;
      lock.unlock();
      if (c->run(in)) {
        c->stats_.latency_us += micros(Clock::now() - posted_at);
      }
      // The message (and its buffer) goes at the end of this block, outside the lock.
    }
    Input dropped;
    lock.lock();
    c->busy_ = false;
    if (c->has_pending_ && stop_) {
      c->has_pending_ = false;
      c->stats_.dropped++;
      dropped = std::move(c->pending_);
      c->pending_ = Input();
    } else if (c->has_pending_) {
      ready_.push_back(c);
      cv_.notify_one();
    }
    // This thread's reference goes outside the lock, as the frame dropped: if the owner
    // dropped the channel without closing it, the channel dies here. Only then is the
    // worker done with it for close(), whose caller's reference is so the last one.
    lock.unlock();
    c.reset();
    dropped = Input();
    lock.lock();
    held_[worker] = nullptr;
    idle_.notify_all();
  }
}

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer
