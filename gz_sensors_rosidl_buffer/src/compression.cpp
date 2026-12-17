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

#include "compression.hpp"

#include <time.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>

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

unsigned int read_threads(const sdf::ElementConstPtr & plugin)
{
  const unsigned int hw = std::max(1u, std::thread::hardware_concurrency());
  const int def = static_cast<int>(std::min(4u, std::max(1u, hw / 2)));
  const int n = plugin ? plugin->Get<int>("compression_threads", def).first : def;
  return static_cast<unsigned int>(std::max(1, n));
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
    // Through the backend (cuda: a read handle that waits for the producer, then a copy
    // on its stream; qc: the mapped dma-buf).
    const auto t0 = Clock::now();
    copy_ = d.to_vector();
    copy_ms_ = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    copied_ = true;
  }
  return copy_.data();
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

void Channel::run(Input && in)
{
  const auto t0 = Clock::now();
  const uint64_t cpu0 = thread_cpu_us();
  try {
    payload_.clear();
    std::string format;
    encoder_->encode(in, payload_, format);
    const auto t1 = Clock::now();
    const size_t out_bytes = payload_.size();
    sink_->publish(in, std::move(payload_), format);
    payload_ = std::vector<uint8_t>();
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
  } catch (const std::exception & e) {
    if (stats_.failed++ == 0) {
      gzerr << "[gz_sensors_rosidl_buffer] " << name_ << ": compression failed: " << e.what()
            << " (logged once)\n";
    }
  }
}

std::string Channel::report()
{
  const uint64_t now[6] = {stats_.published, stats_.dropped, stats_.encode_us, stats_.copy_us,
    stats_.latency_us, stats_.cpu_us};
  const uint64_t bytes[3] = {stats_.bytes_in, stats_.bytes_out, stats_.to_host};
  const uint64_t n = now[0] - reported_[0];
  std::ostringstream m;
  m.precision(3);
  m << name_ << " " << sink_->topic() << ": " << n << " published, " << now[1] - reported_[1]
    << " dropped";
  if (n > 0) {
    m << ", encode " << (now[2] - reported_[2]) / 1000.0 / n << " ms";
    if (now[3] != reported_[3]) {
      m << " + copy to CPU " << (now[3] - reported_[3]) / 1000.0 / n << " ms";
    }
    m << " (CPU " << (now[5] - reported_[5]) / 1000.0 / n << " ms";
    if (bytes[2] != reported_bytes_[2]) {
      m << ", " << (bytes[2] - reported_bytes_[2]) / 1024.0 / n << " KB from the device";
    }
    m << "), post to publish " << (now[4] - reported_[4]) / 1000.0 / n << " ms, ratio 1:"
      << static_cast<double>(bytes[0] - reported_bytes_[0]) /
      std::max<uint64_t>(1, bytes[1] - reported_bytes_[1]);
  }
  std::copy(now, now + 6, reported_);
  std::copy(bytes, bytes + 3, reported_bytes_);
  return m.str();
}

void Channel::close()
{
  closed_ = true;
  has_pending_ = false;
  pending_ = Input();
}

// --- Pool -------------------------------------------------------------------

Pool::Pool(unsigned int threads)
{
  for (unsigned int i = 0; i < std::max(1u, threads); ++i) {
    threads_.emplace_back([this]() {work();});
  }
}

Pool::~Pool()
{
  stop();
}

void Pool::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stop_) {
      return;
    }
    stop_ = true;
    for (auto & c : ready_) {
      c->has_pending_ = false;
      c->pending_ = Input();
    }
    ready_.clear();
  }
  cv_.notify_all();
  for (auto & t : threads_) {
    t.join();
  }
}

void Pool::post(const std::shared_ptr<Channel> & channel, Input in)
{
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
    channel->pending_ = std::move(in);
    channel->pending_at_ = Clock::now();
    channel->has_pending_ = true;
  }
  cv_.notify_one();
}

void Pool::close(Channel & channel)
{
  std::lock_guard<std::mutex> lock(mutex_);
  channel.close();
}

void Pool::work()
{
  std::unique_lock<std::mutex> lock(mutex_);
  for (;; ) {
    cv_.wait(lock, [this]() {return stop_ || !ready_.empty();});
    if (stop_) {
      return;
    }
    std::shared_ptr<Channel> c = std::move(ready_.front());
    ready_.pop_front();
    if (!c->has_pending_) {
      continue;  // closed meanwhile
    }
    {
      Input in = std::move(c->pending_);
      c->pending_ = Input();
      c->has_pending_ = false;
      c->busy_ = true;
      const auto posted_at = c->pending_at_;
      lock.unlock();
      c->run(std::move(in));
      c->stats_.latency_us += micros(Clock::now() - posted_at);
      // The message (and its buffer) goes at the end of this block, outside the lock.
    }
    lock.lock();
    c->busy_ = false;
    if (c->has_pending_ && !stop_) {
      ready_.push_back(c);
      cv_.notify_one();
    }
  }
}

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer
