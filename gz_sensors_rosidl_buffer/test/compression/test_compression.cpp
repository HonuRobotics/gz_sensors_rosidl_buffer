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

// The compressed outputs without Gazebo: the worker pool's mailbox, the <compression>
// element, and the image encoders, whose messages are decoded by compressed_image_transport's
// own subscriber (image_transport, transport "compressed") and compared with the original.

#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sdf/Element.hh>
#include <sdf/parser.hh>

#ifdef HAVE_IMAGE_TRANSPORT
#include "image_transport/image_transport.hpp"
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_runtime.h>
#include "cuda_buffer/cuda_buffer_api.hpp"
#endif

#include "compression/cloudini/cloudini_output.hpp"
#include "compression/compression.hpp"
#include "compression/image/image_encoders.hpp"
#include "compression/image/nvjpeg_encoder.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace c = gz_sensors_rosidl_buffer::compression;
using gz_sensors_rosidl_buffer::Storage;
using Image = sensor_msgs::msg::Image;

namespace
{

/// Whether `text` has `what`.
bool has(const std::string & text, const std::string & what)
{
  return text.find(what) != std::string::npos;
}

/// A test picture: smooth gradients and a few shapes with edges, as a simulated scene.
std::shared_ptr<Image> picture(const std::string & encoding, int w = 640, int h = 480)
{
  auto img = std::make_shared<Image>();
  img->width = w;
  img->height = h;
  img->encoding = encoding;
  const int channels = encoding == "rgb8" ? 3 : 1;
  const int bytes = encoding == "mono16" ? 2 : 1;
  img->step = w * channels * bytes;
  std::vector<uint8_t> data(static_cast<size_t>(img->step) * h);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const double dx = x - w * 0.6, dy = y - h * 0.4;
      const bool disc = dx * dx + dy * dy < 80 * 80;
      const bool box = x > 60 && x < 200 && y > 260 && y < 400;
      double v[3] = {x * 255.0 / w, y * 255.0 / h, 128 + 100 * std::sin(x * 0.02 + y * 0.01)};
      if (disc) {
        v[0] = 200;
        v[1] = 40;
        v[2] = 30;
      } else if (box) {
        v[0] = 30;
        v[1] = 160;
        v[2] = 60;
      }
      uint8_t * p = data.data() + static_cast<size_t>(y) * img->step + x * channels * bytes;
      if (encoding == "rgb8") {
        for (int k = 0; k < 3; ++k) {
          p[k] = static_cast<uint8_t>(v[k]);
        }
      } else if (encoding == "mono8") {
        p[0] = static_cast<uint8_t>((v[0] + v[1] + v[2]) / 3);
      } else {
        // A thermal image: Kelvin * 100 around 288 K, objects warmer.
        const uint16_t k = static_cast<uint16_t>(28815 + x + y + (disc ? 2000 : 0));
        std::memcpy(p, &k, 2);
      }
    }
  }
  img->data = rosidl::Buffer<uint8_t>(std::move(data));
  return img;
}

double psnr(const std::vector<uint8_t> & a, const std::vector<uint8_t> & b, bool sixteen)
{
  EXPECT_EQ(a.size(), b.size());
  double se = 0;
  size_t n = 0;
  if (sixteen) {
    for (size_t i = 0; i + 1 < a.size(); i += 2, ++n) {
      uint16_t x, y;
      std::memcpy(&x, &a[i], 2);
      std::memcpy(&y, &b[i], 2);
      const double d = static_cast<double>(x) - y;
      se += d * d;
    }
  } else {
    for (; n < a.size(); ++n) {
      const double d = static_cast<double>(a[n]) - b[n];
      se += d * d;
    }
  }
  const double peak = sixteen ? 65535.0 : 255.0;
  return se == 0 ? INFINITY : 10 * std::log10(peak * peak / (se / n));
}

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
bool cuda_device()
{
  int devices = 0;
  return cudaGetDeviceCount(&devices) == cudaSuccess && devices > 0;
}

/// The image with its data in a cuda_buffer, as the gpu mode publishes it. The copy is
/// asynchronous (from pinned memory, on a stream of its own) and not waited for here: a
/// consumer must wait on the buffer's write event, as the encoders do.
std::shared_ptr<Image> on_gpu(const Image & img)
{
  const std::vector<uint8_t> bytes = img.data.to_vector();
  auto gpu = std::make_shared<Image>(img);
  gpu->data = cuda_buffer_backend::allocate_buffer(bytes.size());
  static cudaStream_t stream = nullptr;
  static void * pinned = nullptr;
  static size_t capacity = 0;
  if (!stream) {
    cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking);
  }
  cudaStreamSynchronize(stream);  // the previous copy is done with the pinned buffer
  if (bytes.size() > capacity) {
    cudaFreeHost(pinned);
    cudaMallocHost(&pinned, bytes.size());
    capacity = bytes.size();
  }
  std::memcpy(pinned, bytes.data(), bytes.size());
  {
    auto wh = cuda_buffer_backend::from_output_buffer(gpu->data, stream);
    cudaMemcpyAsync(wh.get_ptr(), pinned, bytes.size(), cudaMemcpyHostToDevice, stream);
  }
  return gpu;
}
#endif

/// An encoder that takes its time and records what it saw.
class SlowEncoder : public c::Encoder
{
public:
  std::string describe() const override {return "slow";}
  void encode(const c::Input & in, std::vector<uint8_t> & out, std::string & format) override
  {
    const int now = ++inside;
    max_inside = std::max(max_inside.load(), now);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const auto bytes = in.host_bytes();
    out.assign(bytes.begin(), bytes.end());
    format = "slow";
    --inside;
  }
  std::atomic<int> inside{0}, max_inside{0};
};

class ListSink : public c::Sink
{
public:
  std::string topic() const override {return "/list";}
  size_t subscribers() const override {return 1;}
  void publish(const c::Input & in, std::vector<uint8_t> &&, const std::string &) override
  {
    std::lock_guard<std::mutex> lock(mutex);
    stamps.push_back(in.header().stamp.sec);
  }
  std::mutex mutex;
  std::vector<int32_t> stamps;
};

}  // namespace

TEST(Compression, MailboxKeepsTheNewestFrameInOrder)
{
  auto encoder = std::make_unique<SlowEncoder>();
  auto sink = std::make_unique<ListSink>();
  SlowEncoder * e = encoder.get();
  ListSink * s = sink.get();
  auto channel = std::make_shared<c::Channel>("test", std::move(encoder), std::move(sink));
  {
    c::Pool pool(4);
    for (int i = 0; i < 10; ++i) {
      auto img = picture("mono8", 64, 8);
      img->header.stamp.sec = i;
      pool.post(channel, c::Input(std::shared_ptr<const Image>(img)));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  // One job in flight at a time per channel, however many threads.
  EXPECT_EQ(1, e->max_inside.load());
  // The first frame and the last one are published; those posted meanwhile replace each
  // other (dropped), and the stamps stay in order.
  ASSERT_GE(s->stamps.size(), 2u);
  EXPECT_EQ(0, s->stamps.front());
  EXPECT_EQ(9, s->stamps.back());
  for (size_t i = 1; i < s->stamps.size(); ++i) {
    EXPECT_LT(s->stamps[i - 1], s->stamps[i]);
  }
  EXPECT_EQ(10u, channel->stats().posted.load());
  EXPECT_EQ(10u, s->stamps.size() + channel->stats().dropped.load());
}

TEST(Compression, ClosedChannelTakesNoJobs)
{
  auto sink = std::make_unique<ListSink>();
  ListSink * s = sink.get();
  auto channel = std::make_shared<c::Channel>("test", std::make_unique<SlowEncoder>(),
      std::move(sink));
  c::Pool pool(1);
  pool.close(*channel);
  pool.post(channel, c::Input(std::shared_ptr<const Image>(picture("mono8", 8, 8))));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_TRUE(s->stamps.empty());
}

TEST(Compression, Settings)
{
  auto plugin = std::make_shared<sdf::Element>();
  std::string xml =
    "<sdf version='1.9'><world name='w'><plugin filename='f' name='n'>"
    "<compression_threads>3</compression_threads>"
    "<compression><format>png</format><png_level>6</png_level></compression>"
    "<camera name='a'><compression><jpeg_quality>80</jpeg_quality>"
    "<format>jpeg</format><cloudini_compression>lz4</cloudini_compression>"
    "<nonfinite>nan</nonfinite></compression></camera>"
    "<camera name='b'><compression><enabled>false</enabled><png_level>12</png_level>"
    "<format>webp</format></compression></camera>"
    "<camera name='d'/>"
    "</plugin></world></sdf>";
  sdf::SDFPtr doc(new sdf::SDF());
  sdf::init(doc);
  ASSERT_TRUE(sdf::readString(xml, doc));
  auto el = doc->Root()->GetElement("world")->GetElement("plugin");
  EXPECT_EQ(3u, c::read_threads(el));
  const c::Settings defaults = c::read_settings(el, c::Settings(), "plugin");
  EXPECT_TRUE(defaults.enabled);
  EXPECT_EQ("png", defaults.format);
  EXPECT_EQ(6, defaults.png_level);
  EXPECT_EQ(95, defaults.jpeg_quality);
  auto cam = el->GetElement("camera");
  const c::Settings a = c::read_settings(cam, defaults, "a");
  EXPECT_TRUE(a.enabled);
  EXPECT_EQ("jpeg", a.format);
  EXPECT_EQ(80, a.jpeg_quality);
  EXPECT_EQ(6, a.png_level);  // the plugin's
  EXPECT_EQ("lz4", a.cloudini_compression);
  EXPECT_EQ("nan", a.nonfinite);
  EXPECT_DOUBLE_EQ(0.001, a.cloudini_resolution);
  cam = cam->GetNextElement("camera");
  const c::Settings b = c::read_settings(cam, defaults, "b");
  EXPECT_FALSE(b.enabled);
  EXPECT_EQ(6, b.png_level);  // 12 is out of range: the default stays
  EXPECT_EQ("png", b.format);  // webp is unknown
  cam = cam->GetNextElement("camera");
  const c::Settings d = c::read_settings(cam, defaults, "d");
  EXPECT_TRUE(d.enabled);
  EXPECT_EQ("png", d.format);
  // Without any <compression>: off.
  EXPECT_FALSE(c::read_settings(cam, c::Settings(), "d").enabled);
}

TEST(Compression, EncoderChoice)
{
  c::Settings s;
  std::string why, note;
  bool warn = false;
  EXPECT_EQ(nullptr, c::make_image_encoder(s, "32FC1", false, Storage::kCpu, why, note, warn));
  EXPECT_NE(std::string::npos, why.find("compressedDepth"));
  auto e = c::make_image_encoder(s, "mono16", false, Storage::kCpu, why, note, warn);
  ASSERT_NE(nullptr, e);
  EXPECT_NE(std::string::npos, e->describe().find("png level 3"));
  note.clear();
  e = c::make_image_encoder(s, "rgb8", true, Storage::kCpu, why, note, warn);
  EXPECT_NE(std::string::npos, e->describe().find("png"));
  EXPECT_FALSE(note.empty());
  e = c::make_image_encoder(s, "rgb8", false, Storage::kCpu, why, note, warn);
  EXPECT_NE(std::string::npos, e->describe().find("jpeg q95"));
  EXPECT_FALSE(e->device_input());
  // auto: the CPU unless the frames are cuda buffers and nvJPEG works.
  note.clear();
  e = c::make_image_encoder(s, "rgb8", false, Storage::kCuda, why, note, warn);
  EXPECT_FALSE(warn);
  std::string nv_why;
  const bool nvjpeg = c::make_nvjpeg_encoder(95, "rgb8", nv_why) != nullptr;
  EXPECT_EQ(nvjpeg, e->device_input()) << e->describe() << " " << note;
  if (!nvjpeg) {
    EXPECT_NE(std::string::npos, note.find("the CPU encoder")) << note;
  }
  // gpu without nvJPEG (qc frames): the CPU, with a warning.
  s.encoder = "gpu";
  note.clear();
  e = c::make_image_encoder(s, "rgb8", false, Storage::kQc, why, note, warn);
  EXPECT_TRUE(warn);
  EXPECT_FALSE(e->device_input());
  // gpu with PNG: the CPU, a note but no warning (there is no GPU PNG encoder).
  note.clear();
  e = c::make_image_encoder(s, "mono16", false, Storage::kCuda, why, note, warn);
  EXPECT_FALSE(warn);
  EXPECT_FALSE(e->device_input());
  EXPECT_NE(std::string::npos, note.find("PNG has no GPU encoder"));
  // cpu: always the CPU.
  s.encoder = "cpu";
  e = c::make_image_encoder(s, "rgb8", false, Storage::kCuda, why, note, warn);
  EXPECT_FALSE(e->device_input());
  // nvJPEG does not do 16 bits.
  EXPECT_EQ(nullptr, c::make_nvjpeg_encoder(95, "mono16", nv_why));
  if (!c::have_nvjpeg()) {
    EXPECT_NE(std::string::npos, nv_why.find("no nvJPEG")) << nv_why;
  }
}

/// Encodes and checks the payload with a plain decoder (cv::imdecode, any JPEG/PNG reader):
/// true colors, the format string of compressed_image_transport.
TEST(Compression, PlainDecoders)
{
  struct Case
  {
    std::string encoding;
    std::unique_ptr<c::Encoder> encoder;
    std::string format;
    double min_psnr;
  };
  std::vector<Case> cases;
  cases.push_back({"rgb8", c::make_jpeg_encoder(95, true), "rgb8; jpeg compressed bgr8", 40});
  cases.push_back({"rgb8", c::make_jpeg_encoder(95, false), "rgb8; jpeg compressed bgr8", 40});
  cases.push_back({"mono8", c::make_jpeg_encoder(95, true), "mono8; jpeg compressed mono8",
      40});
  cases.push_back({"mono8", c::make_jpeg_encoder(95, false), "mono8; jpeg compressed mono8",
      40});
  cases.push_back({"rgb8", c::make_png_encoder(3), "rgb8; png compressed bgr8", INFINITY});
  cases.push_back({"mono8", c::make_png_encoder(3), "mono8; png compressed ", INFINITY});
  cases.push_back({"mono16", c::make_png_encoder(3), "mono16; png compressed ", INFINITY});
  for (auto & k : cases) {
    SCOPED_TRACE(k.encoder->describe() + " " + k.encoding);
    const auto img = picture(k.encoding);
    const c::Input in{std::shared_ptr<const Image>(img)};
    std::vector<uint8_t> out;
    std::string format;
    k.encoder->encode(in, out, format);
    EXPECT_EQ(k.format, format);
    cv::Mat decoded = cv::imdecode(out, cv::IMREAD_UNCHANGED);
    ASSERT_FALSE(decoded.empty());
    if (decoded.channels() == 3) {
      cv::cvtColor(decoded, decoded, cv::COLOR_BGR2RGB);  // imdecode gives BGR
    }
    std::vector<uint8_t> got(decoded.datastart, decoded.dataend);
    const double p = psnr(img->data.to_vector(), got, k.encoding == "mono16");
    EXPECT_GE(p, k.min_psnr);
  }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_TURBOJPEG
  // libturbojpeg from RGB and OpenCV from BGR: the same JPEG coding, about the same file.
  const auto img = picture("rgb8");
  const c::Input in{std::shared_ptr<const Image>(img)};
  std::vector<uint8_t> a, b;
  std::string f;
  c::make_jpeg_encoder(95, true)->encode(in, a, f);
  c::make_jpeg_encoder(95, false)->encode(in, b, f);
  EXPECT_NEAR(static_cast<double>(a.size()), static_cast<double>(b.size()), 0.02 * b.size());
#endif
}

// Where an input's data is, by the type of its buffer's backend: the names of the storages.
TEST(Compression, AnInputOfACpuBufferIsStoredInTheCpu)
{
  const c::Input in{std::shared_ptr<const Image>(picture("rgb8"))};
  EXPECT_EQ("cpu", in.backend());
  EXPECT_TRUE(in.stored_in(Storage::kCpu));
  EXPECT_FALSE(in.stored_in(Storage::kCuda));
  EXPECT_FALSE(in.stored_in(Storage::kQc));
}

/// What `encode` throws for `in`, or "" if it throws nothing.
std::string refusal(c::Encoder & encoder, const c::Input & in)
{
  std::vector<uint8_t> out;
  std::string format;
  try {
    encoder.encode(in, out, format);
  } catch (const std::exception & e) {
    return e.what();
  }
  return "";
}

// An encoder refuses what it cannot encode, with the reason: an encoding that is not its
// own, an image with less data than its size says, a message of the other kind.
TEST(Compression, EncodersRefuseWhatTheyCannotEncode)
{
  EXPECT_EQ(c::have_turbojpeg(), has(c::make_jpeg_encoder(95, true)->describe(), "turbo"));
  const c::Input rgb{std::shared_ptr<const Image>(picture("rgb8", 64, 8))};
  const c::Input deep{std::shared_ptr<const Image>(picture("mono16", 64, 8))};
  auto floats = picture("mono8", 64, 8);
  floats->encoding = "32FC1";
  const c::Input depth{std::shared_ptr<const Image>(floats)};
  auto cut = picture("rgb8", 64, 8);
  cut->height = 9;  // a row more than its data
  const c::Input shortened{std::shared_ptr<const Image>(cut)};
  auto points = std::make_shared<sensor_msgs::msg::PointCloud2>();
  points->width = 4;
  points->height = 1;
  points->point_step = 16;
  const c::Input cloud{std::shared_ptr<const sensor_msgs::msg::PointCloud2>(points)};
  for (const bool turbo : {true, false}) {
    SCOPED_TRACE(turbo ? "libturbojpeg" : "OpenCV");
    auto jpeg = c::make_jpeg_encoder(95, turbo);
    EXPECT_EQ("", refusal(*jpeg, rgb));
    EXPECT_EQ("jpeg: unsupported encoding mono16", refusal(*jpeg, deep));
    EXPECT_EQ("image data smaller than step * height", refusal(*jpeg, shortened));
    EXPECT_EQ("an image encoder got a point cloud", refusal(*jpeg, cloud));
  }
  auto png = c::make_png_encoder(3);
  EXPECT_EQ("", refusal(*png, deep));
  EXPECT_EQ("png: unsupported encoding 32FC1", refusal(*png, depth));
  EXPECT_EQ("image data smaller than step * height", refusal(*png, shortened));
  EXPECT_EQ("an image encoder got a point cloud", refusal(*png, cloud));
  // cloudini, the clouds' encoder: no images, and no cloud with less data than its size.
  c::CloudiniCpuEncoder cloudini{c::cloudini_settings(c::Settings())};
  EXPECT_TRUE(has(cloudini.describe(), "(cpu)"));
  EXPECT_EQ("cloudini encodes point clouds only", refusal(cloudini, rgb));
  EXPECT_EQ("point cloud data smaller than its size", refusal(cloudini, cloud));
}

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
/// The gpu mode: a CPU encoder gets the bytes of a cuda buffer, copied in its thread.
TEST(Compression, CudaInputToTheCpu)
{
  if (!cuda_device()) {
    GTEST_SKIP() << "no CUDA device";
  }
  const auto img = picture("rgb8");
  const std::vector<uint8_t> bytes = img->data.to_vector();
  auto gpu = std::make_shared<Image>(*img);
  gpu->data = cuda_buffer_backend::allocate_buffer(bytes.size());
  cudaStream_t stream;
  ASSERT_EQ(cudaSuccess, cudaStreamCreate(&stream));
  {
    auto wh = cuda_buffer_backend::from_output_buffer(gpu->data, stream);
    ASSERT_EQ(cudaSuccess, cudaMemcpyAsync(wh.get_ptr(), bytes.data(), bytes.size(),
      cudaMemcpyHostToDevice, stream));
  }
  const c::Input in{std::shared_ptr<const Image>(gpu)};
  EXPECT_EQ("cuda", in.backend());
  EXPECT_TRUE(in.stored_in(Storage::kCuda));
  EXPECT_FALSE(in.stored_in(Storage::kCpu));
  EXPECT_FALSE(in.stored_in(Storage::kQc));
  // In a thread of its own, as a worker: the copy is valid in that thread.
  const bool same = std::async(std::launch::async, [&in, &bytes]() {
        return std::memcmp(in.host_bytes().data(), bytes.data(), bytes.size()) == 0;
      }).get();
  EXPECT_TRUE(same);
  EXPECT_GT(in.copy_ms(), 0.0);
  cudaStreamDestroy(stream);
}
#endif

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_NVJPEG
/// nvJPEG from cuda buffers (and from a CPU one, uploaded): the format strings of the CPU
/// encoder, a plain JPEG reader sees the true colors, PSNR as the CPU encoder's, about the
/// same size. Each frame is a different picture, copied asynchronously just before the
/// encode: a frame encoded before its copy ended (no wait on the write event) would fail.
TEST(Compression, NvJpeg)
{
  if (!cuda_device()) {
    GTEST_SKIP() << "no CUDA device";
  }
  struct Case
  {
    std::string encoding;
    int w, h;
  };
  for (const Case & k : {Case{"rgb8", 1280, 720}, Case{"rgb8", 640, 480},
      Case{"rgb8", 333, 201}, Case{"mono8", 1280, 720}, Case{"mono8", 333, 201}})
  {
    SCOPED_TRACE(k.encoding + " " + std::to_string(k.w) + "x" + std::to_string(k.h));
    std::string why;
    auto nv = c::make_nvjpeg_encoder(95, k.encoding, why);
    ASSERT_NE(nullptr, nv) << why;
    EXPECT_TRUE(nv->device_input());
    auto cpu = c::make_jpeg_encoder(95, true);
    for (int frame = 0; frame < 4; ++frame) {
      auto img = picture(k.encoding, k.w, k.h);
      // A different picture each frame: its rows rolled down.
      auto bytes = img->data.to_vector();
      std::rotate(bytes.begin(), bytes.begin() + frame * 37 * img->step, bytes.end());
      img->data = rosidl::Buffer<uint8_t>(bytes);
      const bool upload = frame == 3;  // the last one from a CPU buffer
      const c::Input in{std::shared_ptr<const Image>(upload ? img : on_gpu(*img))};
      EXPECT_EQ(upload ? "cpu" : "cuda", in.backend());
      std::vector<uint8_t> out, ref;
      std::string format, ref_format;
      nv->encode(in, out, format);
      cpu->encode(c::Input{std::shared_ptr<const Image>(img)}, ref, ref_format);
      EXPECT_EQ(ref_format, format);
      // A JPEG ends with its end of image marker (nvJPEG's hardware backend on Thor once
      // left it out of the bytes retrieved to host memory: see nvjpeg_encoder.cpp).
      ASSERT_GE(out.size(), 4u);
      EXPECT_EQ(0xff, out[out.size() - 2]);
      EXPECT_EQ(0xd9, out[out.size() - 1]);
      cv::Mat decoded = cv::imdecode(out, cv::IMREAD_UNCHANGED);
      ASSERT_FALSE(decoded.empty());
      ASSERT_EQ(k.encoding == "rgb8" ? 3 : 1, decoded.channels());
      if (decoded.channels() == 3) {
        cv::cvtColor(decoded, decoded, cv::COLOR_BGR2RGB);
      }
      std::vector<uint8_t> got(decoded.datastart, decoded.dataend);
      cv::Mat cpu_dec = cv::imdecode(ref, cv::IMREAD_UNCHANGED);
      if (cpu_dec.channels() == 3) {
        cv::cvtColor(cpu_dec, cpu_dec, cv::COLOR_BGR2RGB);
      }
      std::vector<uint8_t> cpu_got(cpu_dec.datastart, cpu_dec.dataend);
      const double p = psnr(bytes, got, false), p_cpu = psnr(bytes, cpu_got, false);
      if (frame == 0) {
        std::printf("%s %s %dx%d: %.2f dB, %zu bytes (CPU %.2f dB, %zu bytes)\n",
          nv->describe().c_str(), k.encoding.c_str(), k.w, k.h, p, out.size(), p_cpu,
          ref.size());
      }
      // As the CPU encoder (q95: >= 40 dB but on the small picture, all edges, where the
      // CPU gets 38 dB too); a frame read before its copy ended would be far below.
      EXPECT_GE(p, p_cpu - 1.5);
      if (k.w >= 640 && frame == 0) {
        EXPECT_GE(p, 40.0);
      }
      // nvJPEG's grayscale files come out about 10 % smaller, at a higher PSNR.
      EXPECT_LE(static_cast<double>(out.size()), 1.1 * ref.size());
      EXPECT_GE(static_cast<double>(out.size()), 0.8 * ref.size());
    }
  }
}
#endif

#ifdef HAVE_IMAGE_TRANSPORT
/// The messages of the sink, decoded by compressed_image_transport's subscriber.
TEST(Compression, DecodedByTheCompressedTransport)
{
  rclcpp::init(0, nullptr);
  auto node = rclcpp::Node::make_shared("test_compression");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  struct Case
  {
    std::string encoding;
    std::unique_ptr<c::Encoder> encoder;
    double min_psnr;
  };
  std::vector<Case> cases;
  cases.push_back({"rgb8", c::make_jpeg_encoder(95, true), 40});
  cases.push_back({"rgb8", c::make_jpeg_encoder(95, false), 40});
  cases.push_back({"mono8", c::make_jpeg_encoder(95, true), 40});
  cases.push_back({"rgb8", c::make_png_encoder(3), INFINITY});
  cases.push_back({"mono8", c::make_png_encoder(3), INFINITY});
  cases.push_back({"mono16", c::make_png_encoder(3), INFINITY});
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_NVJPEG
  // nvJPEG from cuda buffers, if there is a GPU.
  std::string why;
  for (const char * enc : {"rgb8", "mono8"}) {
    if (cuda_device()) {
      cases.push_back({enc, c::make_nvjpeg_encoder(95, enc, why), 40});
    }
  }
#endif
  int i = 0;
  for (auto & k : cases) {
    ASSERT_NE(nullptr, k.encoder);
    SCOPED_TRACE(k.encoder->describe() + " " + k.encoding);
    const bool device_input = k.encoder->device_input();
    const std::string topic = "/test_compression_" + std::to_string(i++) + "/image";
    Image::ConstSharedPtr got;
    image_transport::Subscriber sub;
    try {
      sub = image_transport::create_subscription(*node, topic,
          [&got](const Image::ConstSharedPtr & m) {got = m;}, "compressed", rclcpp::QoS(3));
    } catch (const std::exception & e) {
      rclcpp::shutdown();
      GTEST_SKIP() << "no compressed image_transport plugin: " << e.what();
    }
    auto channel = std::make_shared<c::Channel>("test", std::move(k.encoder),
        std::make_unique<c::CompressedImageSink>(*node, topic, rclcpp::QoS(3)));
    ASSERT_EQ(topic + "/compressed", channel->sink().topic());
    auto img = picture(k.encoding);
    img->header.frame_id = "cam";
    img->header.stamp.sec = 7;
    std::shared_ptr<const Image> frame = img;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    if (device_input) {
      frame = on_gpu(*img);
    }
#else
    (void)device_input;
#endif
    c::Pool pool(1);
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (!got && std::chrono::steady_clock::now() < end) {
      if (channel->wanted()) {
        pool.post(channel, c::Input(frame));
      }
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    ASSERT_TRUE(got);
    EXPECT_EQ(k.encoding, got->encoding);
    EXPECT_EQ("cam", got->header.frame_id);
    EXPECT_EQ(7, got->header.stamp.sec);
    ASSERT_EQ(img->width, got->width);
    ASSERT_EQ(img->height, got->height);
    const double p = psnr(img->data.to_vector(), got->data.to_vector(), k.encoding == "mono16");
    std::printf("%s %s: %.2f dB\n", channel->encoder().describe().c_str(),
      k.encoding.c_str(), p);
    EXPECT_GE(p, k.min_psnr);
  }
  rclcpp::shutdown();
}
#endif
