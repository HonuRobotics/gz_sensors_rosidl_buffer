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
// Compressed publishing: the infrastructure shared by every encoder.
//
// Each image or point cloud output of a sensor can have a compressed twin, published on
// its own topic next to the raw one (`<raw topic>/compressed`, sensor_msgs/CompressedImage,
// or `<raw topic>/cloudini`, point_cloud_interfaces/CompressedPointCloud2) in exactly the
// format the standard image_transport / point_cloud_transport plugins write, so their
// subscribers decode it unchanged. The plugin does not use those transports' publishers:
// they encode in the caller's thread (here, the render thread), take their settings from
// ROS parameters and throw on accelerator (cuda, qc) buffers.
//
//   render thread                         worker pool (<compression_threads>)
//   -------------                         -----------------------------------
//   raw message (shared_ptr, published)
//   Channel::wanted()? --no--> nothing    (lazy: one get_subscription_count() a frame)
//        | yes
//   Pool::post(channel, Input) ---------> Encoder::encode(input, payload, format)
//                                          Sink::publish(input, payload, format)
//
// API contract
//   Input     The raw message as it was published: an Image or a PointCloud2 (exactly one
//             of `image`, `cloud`), shared, never modified. Its `data` is a
//             rosidl::Buffer<uint8_t> in any backend: "cpu" (cpu mode), "cuda" or "qc" (gpu
//             mode). The job keeps the message (and so its buffer) alive until the encode
//             is done; nothing else writes it.
//   Encoder   One per output, so it may keep state between frames (a JPEG compressor, a
//             cloudini encoder cache, an nvJPEG state and CUDA stream). encode() runs in a
//             worker thread, never concurrently with itself (a channel has at most one job
//             in flight, which also keeps the messages of a topic in stamp order). It writes
//             the payload (the bytes of CompressedImage::data or
//             CompressedPointCloud2::compressed_data) and the `format` string, and throws
//             std::exception on error (logged, the frame is dropped).
//               - A CPU encoder (device_input() false) reads the bytes with
//                 Input::host_bytes(): the message's own memory in the cpu mode; in the gpu
//                 mode a copy to the CPU, made in the worker thread (timed in the stats).
//               - A GPU encoder (device_input() true; nvjpeg_encoder.cpp, cloudini_gpu.cpp) reads
//                 Input::data() in place through its backend, e.g. a cuda_buffer ReadHandle
//                 on its own stream (cuda_buffer_backend::from_input_buffer(input.data(),
//                 stream)), which waits on the producer's event on the GPU, and copies only
//                 the result to the CPU. It waits for its stream without spinning (a
//                 blocking-sync event): the worker's CPU time is in the statistics.
//   Sink      Makes the compressed message from the raw one's metadata (header; for clouds
//             width, height, fields, point_step, ...) and the payload, and publishes it.
//             It owns the publisher; subscribers() is what makes an output lazy.
//             CompressedImageSink is here; a cloud sink lives with its encoder.
//   Channel   Encoder + Sink + the output's 1-slot mailbox and statistics.
//   Pool      N threads. post() puts a job in its channel's mailbox: a newer frame
//             replaces a pending one (the older is dropped and counted), so a slow encoder
//             falls behind by whole frames instead of queueing them. post() never blocks
//             on an encode (a mutex and a notify).
//   Settings  The <compression> element of a sensor (or the plugin's defaults), see
//             read_settings().
//
// Threads and lifetimes
//   The pool's mutex guards the mailboxes and the queue of channels with a frame, nothing
//   else: no encoder, sink, message or destructor of theirs runs under it (a message's
//   buffer may be accelerator memory, a sink owns a publisher).
//   A channel is shared by its owner (the sensor's output) and, while it has a frame
//   pending or in flight, by the pool. Its owner ends it with Pool::close(), which drops the
//   pending frame and waits for the one in flight: after it the pool has nothing of the
//   channel, so the channel, its encoder and its sink die where the owner drops them (the
//   render thread, as they were made). A channel dropped without close() dies, if a frame
//   of it is in flight, in that worker's thread when the frame is done.

#ifndef COMPRESSION__COMPRESSION_HPP_
#define COMPRESSION__COMPRESSION_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <span>  // NOLINT(build/include_order): C++20, unknown to cpplint
#include <string>
#include <thread>
#include <vector>

#include <sdf/Element.hh>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "storage.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

/// A sensor's <compression> element. The defaults are the standard transports'.
///
///   <compression>
///     <enabled>true</enabled>      <!-- advertise the compressed topic(s) -->
///     <encoder>auto</encoder>      <!-- auto | cpu | gpu: auto takes the GPU encoder when
///                                       the gpu mode's storage has one (cuda) -->
///     <format>jpeg</format>        <!-- images: jpeg | png (mono16: png) -->
///     <jpeg_quality>95</jpeg_quality>   <!-- 1 to 100 -->
///     <png_level>3</png_level>          <!-- 0 to 9 -->
///     <cloudini_resolution>0.001</cloudini_resolution>  <!-- m, float fields -->
///     <cloudini_compression>zstd</cloudini_compression> <!-- zstd | lz4 -->
///     <nonfinite>keep</nonfinite>  <!-- clouds: keep (exact) | nan (+-inf as NaN) -->
///   </compression>
struct Settings
{
  bool enabled = false;
  std::string encoder = "auto";
  std::string format = "jpeg";
  int jpeg_quality = 95;
  int png_level = 3;
  double cloudini_resolution = 0.001;
  std::string cloudini_compression = "zstd";
  std::string nonfinite = "keep";
};

/// The <compression> child of `parent` over `defaults`: each element present replaces the
/// default (a <compression/> alone enables it). Without <compression>, `defaults`.
/// Invalid values are logged and keep the default.
Settings read_settings(
  const sdf::ElementConstPtr & parent, const Settings & defaults,
  const std::string & who);

/// The size of the worker pool for `requested` threads on a machine with `hardware`
/// threads (std::thread::hardware_concurrency(), 0 if unknown): at least 1 and at most
/// max(4, hardware). More threads than cores encode nothing sooner, and a number that the
/// system cannot give ends the creation of the pool; the 4 are for encoders that wait for
/// a GPU, which need no core each.
unsigned int clamp_threads(int requested, unsigned int hardware);

/// The size of the worker pool when <compression_threads> is not given:
/// min(4, max(1, hardware / 2)).
unsigned int default_threads(unsigned int hardware);

/// <compression_threads> of the plugin: the size of the worker pool; by default
/// default_threads(). A value out of clamp_threads()'s range is logged and clamped.
unsigned int read_threads(const sdf::ElementConstPtr & plugin);

/// What a job encodes: the raw message as published. See the contract above.
class Input
{
public:
  Input() = default;
  /// Of an image, or of a cloud: the message published, shared with its subscribers.
  explicit Input(std::shared_ptr<const sensor_msgs::msg::Image> image);
  explicit Input(std::shared_ptr<const sensor_msgs::msg::PointCloud2> cloud);

  // The one it was made of; the other is null (both, if default constructed).
  std::shared_ptr<const sensor_msgs::msg::Image> image;
  std::shared_ptr<const sensor_msgs::msg::PointCloud2> cloud;

  /// The header and the data of the message there is (not of a default constructed one).
  const std_msgs::msg::Header & header() const;
  const rosidl::Buffer<uint8_t> & data() const;
  /// The type of data()'s backend, for the logs: the name of a storage ("cpu", "cuda",
  /// "qc").
  std::string backend() const;
  /// Whether data() is in `storage`.
  bool stored_in(Storage storage) const;
  /// The bytes of data() in CPU memory: data().data() for a cpu buffer, else a copy made
  /// once, on the first call, in the calling thread (the worker's): for cuda, in that
  /// thread's pinned staging buffer, valid until the thread copies its next frame (that is,
  /// during the encode). Its size is size().
  std::span<const uint8_t> host_bytes() const;
  /// The size of data(), in bytes.
  size_t size() const {return data().size();}
  /// Milliseconds the copy of host_bytes() took (0 for a cpu buffer).
  double copy_ms() const {return copy_ms_;}

private:
  mutable std::vector<uint8_t> copy_;
  mutable const uint8_t * host_ = nullptr;
  mutable bool copied_ = false;
  mutable double copy_ms_ = 0;
};

/// Compresses one output's frames. See the contract above.
class Encoder
{
public:
  virtual ~Encoder() = default;
  /// For the logs, e.g. "jpeg q95 (turbojpeg, cpu)".
  virtual std::string describe() const = 0;
  /// Whether it reads Input::data() in accelerator memory itself (a GPU encoder).
  virtual bool device_input() const {return false;}
  /// A GPU encoder: the bytes its last encode() copied from the device (a CPU encoder's
  /// copy is Input::host_bytes(), counted by the channel).
  virtual size_t copied_to_host() const {return 0;}
  /// Writes the payload into `out` and the message's `format`. `out` is empty, with room
  /// for the previous frame's payload: its memory is new each frame, because the message
  /// published takes it. Worker thread.
  virtual void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) = 0;
};

/// Makes and publishes the compressed message of a frame. See the contract above.
class Sink
{
public:
  virtual ~Sink() = default;
  /// The compressed topic, as resolved by the node.
  virtual std::string topic() const = 0;
  /// Its subscribers now: frames are only encoded while there are some.
  virtual size_t subscribers() const = 0;
  /// Worker thread; rclcpp publishers are thread-safe.
  virtual void publish(
    const Input & in, std::vector<uint8_t> && payload,
    const std::string & format) = 0;
};

/// sensor_msgs/CompressedImage on `<raw topic>/compressed`, as compressed_image_transport:
/// the raw header, `format` from the encoder, the payload as data.
class CompressedImageSink : public Sink
{
public:
  /// Publishes on <raw_topic>/compressed with `qos`.
  CompressedImageSink(rclcpp::Node & node, const std::string & raw_topic, const rclcpp::QoS & qos);
  /// See Sink.
  std::string topic() const override {return pub_->get_topic_name();}
  /// See Sink.
  size_t subscribers() const override {return pub_->get_subscription_count();}
  void publish(const Input & in, std::vector<uint8_t> && payload, const std::string & format)
  override;

private:
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_;
};

/// Per-output statistics, read by the logs (any thread).
struct Stats
{
  std::atomic<uint64_t> posted{0}, published{0}, dropped{0}, failed{0};
  std::atomic<uint64_t> bytes_in{0}, bytes_out{0};
  std::atomic<uint64_t> encode_us{0}, copy_us{0}, latency_us{0};  // sums
  std::atomic<uint64_t> cpu_us{0};     // the worker's CPU time in the jobs (not waits)
  std::atomic<uint64_t> to_host{0};    // bytes copied from accelerator memory
  std::atomic<uint64_t> post_ns{0};  // the render thread's time in Pool::post, sum
};

/// One compressed output: its encoder, sink, mailbox and statistics.
class Channel
{
public:
  /// `name` is for the logs: the output's.
  Channel(std::string name, std::unique_ptr<Encoder> encoder, std::unique_ptr<Sink> sink);
  /// Whether this frame should be encoded: someone subscribes to the compressed topic.
  bool wanted() const {return sink_->subscribers() > 0;}
  /// What it was made with, and its counters.
  const std::string & name() const {return name_;}
  Encoder & encoder() {return *encoder_;}
  Sink & sink() {return *sink_;}
  const Stats & stats() const {return stats_;}
  /// One line of statistics since the last call (or the start), for <log_timing>; empty
  /// if it had no frames.
  std::string report();

private:
  friend class Pool;
  /// Encodes and publishes a frame (worker thread); false if it failed: counted, logged
  /// the first time, and nothing is thrown.
  bool run(const Input & in);

  std::string name_;
  std::unique_ptr<Encoder> encoder_;
  std::unique_ptr<Sink> sink_;
  Stats stats_;
  // Mailbox, under the pool's mutex.
  bool has_pending_ = false, busy_ = false, closed_ = false;
  Input pending_;
  std::chrono::steady_clock::time_point pending_at_;
  bool logged_first_ = false;
  // published, dropped, encode, copy, latency, post (ns), cpu; and posted
  uint64_t reported_[7] = {0, 0, 0, 0, 0, 0, 0};
  uint64_t reported_bytes_[3] = {0, 0, 0};  // in, out, to host
  uint64_t reported_posted_ = 0;
  uint64_t reported_failed_ = 0;
};

/// The worker threads. See "Threads and lifetimes" above.
class Pool
{
public:
  /// Starts max(1, threads) threads; throws std::system_error if the system cannot.
  explicit Pool(unsigned int threads);
  /// Stops (see stop()).
  ~Pool();
  /// Queues a frame for a channel (render thread). Replaces a pending one, which is
  /// dropped and counted. Nothing happens after stop(), or for a closed channel.
  void post(const std::shared_ptr<Channel> & channel, Input in);
  /// Ends a channel: it takes no more frames, its pending one is dropped (and counted),
  /// and this waits for the one in flight to end (an encode at most). On return the pool
  /// has no reference to the channel and runs nothing of it. Not to be called from a
  /// worker thread (an encoder or a sink).
  void close(Channel & channel);
  /// Stops the threads: pending frames are dropped (and counted), those in flight finish.
  void stop();
  /// The worker threads it has.
  unsigned int threads() const {return static_cast<unsigned int>(threads_.size());}

private:
  /// A worker thread's loop: takes the channels that have a frame, one at a time each.
  void work(size_t worker);

  std::mutex mutex_;
  std::condition_variable cv_;    // a channel is ready, or stop
  std::condition_variable idle_;  // a worker let go of its channel
  std::deque<std::shared_ptr<Channel>> ready_;
  // The channel each worker has a reference to (its job in flight), for close() to wait.
  std::vector<const Channel *> held_;
  // Joined by stop(), or by their destructors: no way out of the pool leaves one joinable.
  // They take no std::stop_token: stop() (the destructor's, or the constructor's catch)
  // is what ends them, with stop_; a jthread destroyed without it would wait for ever.
  std::vector<std::jthread> threads_;
  bool stop_ = false;
};

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__COMPRESSION_HPP_
