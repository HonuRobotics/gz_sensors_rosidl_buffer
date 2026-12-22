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

// The GPU cloudini encoder (skipped without a CUDA device):
//   - stage 1, chunk by chunk, is byte for byte the one of the reference writer below
//     (v6_mini: Previous predictor, NaN mask, raw geometry for +-inf, DeltaVarint),
//     with the resolutions refined to the data exactly as the CPU encoder's;
//   - the payload is decoded by cloudini_lib and by point_cloud_transport's cloudini plugin
//     into exactly the values the CPU encoder's payload decodes to, within half a
//     resolution of the cloud, +-inf / NaN as <nonfinite> says.
// With GZ_SENSORS_ROSIDL_BUFFER_CLOUD_DATA=<dir>[:<dir>...] it also checks and times real
// frames saved from the plugin (see cloudini_test_utils.hpp): lidar, rgbd_points,
// depth_points.

#include <cuda_runtime.h>
#include <gtest/gtest.h>
#include <time.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "cuda_buffer/cuda_buffer_api.hpp"

#include "compression/cloudini/cloudini_encoder.hpp"
#include "compression/cloudini/cloudini_output.hpp"
#include "compression/cloudini/gpu/cloudini_gpu.hpp"
#include "compression/cloudini/cloudini_test_utils.hpp"
#include "compression/compression.hpp"

using gz_sensors_rosidl_buffer::CloudiniEncoder;
using gz_sensors_rosidl_buffer::CloudiniGpuEncoder;
using gz_sensors_rosidl_buffer::CloudiniSettings;
using point_cloud_interfaces::msg::CompressedPointCloud2;
using namespace cloudini_test;  // NOLINT(build/namespaces)

namespace
{

bool have_gpu()
{
  int n = 0;
  return cudaGetDeviceCount(&n) == cudaSuccess && n > 0;
}

#define SKIP_WITHOUT_GPU() \
  if (!have_gpu()) {GTEST_SKIP() << "no CUDA device";}

// The cloud in device memory.
class DeviceCloud
{
public:
  explicit DeviceCloud(const std::vector<uint8_t> & bytes)
  {
    EXPECT_EQ(cudaMalloc(&ptr_, std::max<size_t>(1, bytes.size())), cudaSuccess);
    EXPECT_EQ(cudaMemcpy(ptr_, bytes.data(), bytes.size(), cudaMemcpyHostToDevice), cudaSuccess);
  }
  ~DeviceCloud() {cudaFree(ptr_);}
  DeviceCloud(const DeviceCloud &) = delete;
  DeviceCloud & operator=(const DeviceCloud &) = delete;
  const void * get() const {return ptr_;}

private:
  void * ptr_ = nullptr;
};

// ---- The reference writer: v6_mini, cloudini version 6's stage 1 on the CPU -------------

using Cloudini::FieldType;

void uvarint(std::vector<uint8_t> & o, uint64_t v)
{
  while (v > 0x7F) {
    o.push_back(uint8_t((v & 0x7F) | 0x80));
    v >>= 7;
  }
  o.push_back(uint8_t(v));
}

// encodeVarint64: zigzag, +1 (0 is the NaN marker), LEB128
void svarint(std::vector<uint8_t> & o, int64_t v)
{
  uvarint(o, ((uint64_t(v) << 1) ^ uint64_t(v >> 63)) + 1);
}

float f32(const uint8_t * p)
{
  float f;
  std::memcpy(&f, p, 4);
  return f;
}

// q = round-half-even(v * (1/res)) in float precision (|q| < 2^22), else in double precision
bool quantize(float v, float res, int64_t & q)
{
  const float inv_f = 1.0f / res;
  const float s = std::nearbyint(v * inv_f);
  if (std::fabs(s) < 4194304.0f) {
    q = int64_t(s);
    return true;
  }
  const double d = std::nearbyint(static_cast<double>(v) * (1.0 / static_cast<double>(res)));
  if (!(std::fabs(d) < 1125899906842624.0)) {
    return false;  // inf / too large -> raw
  }
  q = int64_t(d);
  return true;
}

// one residual stream, Previous predictor; valid == nullptr: every point; NaN -> marker 0
bool stream(
  const uint8_t * pts, size_t step, uint32_t off, float res, size_t n,
  const std::vector<uint8_t> * valid, std::vector<uint8_t> & out)
{
  int64_t prev = 0;
  for (size_t i = 0; i < n; ++i) {
    if (valid && !(*valid)[i]) {
      continue;  // history repeats the previous value
    }
    const float v = f32(pts + i * step + off);
    if (std::isnan(v)) {
      out.push_back(0);
      continue;
    }
    int64_t q;
    if (!quantize(v, res, q)) {
      return false;
    }
    svarint(out, q - prev);
    prev = q;
  }
  return true;
}

bool is_int(FieldType t)
{
  return t == FieldType::INT16 || t == FieldType::UINT16 || t == FieldType::INT32 ||
         t == FieldType::UINT32 || t == FieldType::INT64 || t == FieldType::UINT64;
}

std::vector<uint8_t> reference_chunk(
  const Cloudini::EncodingInfo & info, const uint8_t * pts, size_t n)
{
  std::vector<uint8_t> o;
  const size_t step = info.point_step;
  std::vector<uint8_t> valid(n, 1);
  size_t invalid = 0;
  for (size_t i = 0; i < n; ++i) {
    bool all_nan = true;
    for (int a = 0; a < 3; ++a) {
      all_nan &= std::isnan(f32(pts + i * step + info.fields[a].offset));
    }
    if (all_nan) {
      valid[i] = 0;
      ++invalid;
    }
  }
  std::vector<uint8_t> s[3];
  bool raw = false;
  for (int a = 0; a < 3 && !raw; ++a) {
    raw = !stream(
      pts, step, info.fields[a].offset, *info.fields[a].resolution, n,
      invalid ? &valid : nullptr, s[a]);
  }
  if (raw) {
    o.push_back(0);
    for (int a = 0; a < 3; ++a) {
      for (size_t i = 0; i < n; ++i) {
        const uint8_t * p = pts + i * step + info.fields[a].offset;
        o.insert(o.end(), p, p + 4);
      }
    }
  } else {
    o.push_back(1);  // Predicted
    o.push_back(0);  // predictor Previous
    uvarint(o, 0);  // lag
    o.push_back(invalid ? 1 : 0);  // mask kind NaN / None
    if (invalid) {
      std::vector<uint8_t> bits((n + 7) / 8, 0);
      for (size_t i = 0; i < n; ++i) {
        bits[i / 8] |= uint8_t(valid[i] << (i % 8));
      }
      o.insert(o.end(), bits.begin(), bits.end());
    }
    uvarint(o, s[0].size());
    uvarint(o, s[1].size());
    for (auto & v : s) {
      o.insert(o.end(), v.begin(), v.end());
    }
  }
  for (size_t k = 3; k < info.fields.size(); ++k) {
    const auto & f = info.fields[k];
    if (is_int(f.type)) {
      continue;
    }
    if (f.type == FieldType::FLOAT32 && f.resolution) {
      std::vector<uint8_t> col;
      if (stream(pts, step, f.offset, *f.resolution, n, nullptr, col)) {
        o.push_back(1);
        o.insert(o.end(), col.begin(), col.end());
      } else {
        o.push_back(0);
        for (size_t i = 0; i < n; ++i) {
          const uint8_t * p = pts + i * step + f.offset;
          o.insert(o.end(), p, p + 4);
        }
      }
    } else {
      const int sz = Cloudini::SizeOf(f.type);
      for (size_t i = 0; i < n; ++i) {
        const uint8_t * p = pts + i * step + f.offset;
        o.insert(o.end(), p, p + sz);
      }
    }
  }
  for (size_t k = 3; k < info.fields.size(); ++k) {
    const auto & f = info.fields[k];
    if (!is_int(f.type)) {
      continue;
    }
    o.push_back(0);  // DeltaVarint
    int64_t prev = 0;
    for (size_t i = 0; i < n; ++i) {
      const uint8_t * p = pts + i * step + f.offset;
      int64_t v = 0;
      switch (f.type) {
        case FieldType::UINT16: {uint16_t x; std::memcpy(&x, p, 2); v = x; break;}
        case FieldType::INT16: {int16_t x; std::memcpy(&x, p, 2); v = x; break;}
        case FieldType::UINT32: {uint32_t x; std::memcpy(&x, p, 4); v = x; break;}
        case FieldType::INT32: {int32_t x; std::memcpy(&x, p, 4); v = x; break;}
        default: std::memcpy(&v, p, 8);
      }
      svarint(o, int64_t(uint64_t(v) - uint64_t(prev)));
      prev = v;
    }
  }
  return o;
}

// The cloud as the encoders see it: +-inf as NaN in the lossy float fields with "nan".
std::vector<uint8_t> as_encoded(const Cloud & c, const Cloudini::EncodingInfo & info, bool nan)
{
  std::vector<uint8_t> d = c.data;
  if (!nan) {
    return d;
  }
  for (const auto & f : info.fields) {
    if (f.type != FieldType::FLOAT32 || !f.resolution) {
      continue;
    }
    for (size_t p = f.offset; p + 4 <= d.size(); p += c.meta.point_step) {
      if (std::isinf(f32(d.data() + p))) {
        const float q = kNaN;
        std::memcpy(d.data() + p, &q, 4);
      }
    }
  }
  return d;
}

std::string name(const CloudiniSettings & s)
{
  return std::string(s.lz4 ? "lz4" : "zstd") + (s.nonfinite_nan ? " nan" : " keep");
}

// Every field but FLOAT64: all_types without "time" (its bytes left as padding).
Cloud int_types()
{
  Cloud c = all_types();
  c.meta.fields.erase(
    std::remove_if(
      c.meta.fields.begin(), c.meta.fields.end(),
      [](const PointField & f) {return f.name == "time";}), c.meta.fields.end());
  return c;
}

// Values of the fields (not the padding) of two decoded clouds, bit for bit.
std::string same_values(
  const Cloud & c, const std::vector<uint8_t> & a,
  const std::vector<uint8_t> & b)
{
  if (a.size() != b.size()) {
    return "sizes differ";
  }
  const size_t n = c.data.size() / c.meta.point_step;
  for (size_t i = 0; i < n; ++i) {
    for (const auto & f : c.meta.fields) {
      const size_t p = i * c.meta.point_step + f.offset;
      if (std::memcmp(a.data() + p, b.data() + p, size_of(f.datatype)) != 0) {
        return f.name + " of point " + std::to_string(i);
      }
    }
  }
  return "";
}

// Everything checked for one cloud and settings; returns the GPU payload's size.
size_t check_cloud(
  const Cloud & c, const CloudiniSettings & s, CloudiniGpuEncoder * reuse = nullptr,
  CloudiniGpuEncoder::Output output = CloudiniGpuEncoder::Output::kAuto)
{
  SCOPED_TRACE(name(s));
  DeviceCloud dev(c.data);
  CloudiniGpuEncoder own(s, output);
  CloudiniGpuEncoder & gpu = reuse ? *reuse : own;
  CloudiniEncoder cpu(s);

  // Resolutions refined as the CPU encoder does.
  CompressedPointCloud2 cpu_msg;
  cpu.encode(c.meta, c.data, cpu_msg);
  std::vector<std::vector<uint8_t>> chunks;
  gpu.stage1(c.meta, dev.get(), chunks);
  const auto & info = gpu.last_info();
  EXPECT_EQ(info.fields.size(), cpu.last_info().fields.size());
  for (size_t k = 0; k < info.fields.size(); ++k) {
    EXPECT_EQ(info.fields[k].resolution,
        cpu.last_info().fields[k].resolution) << info.fields[k].name;
  }

  // Stage 1 byte for byte as the reference writer.
  const std::vector<uint8_t> data = as_encoded(c, info, s.nonfinite_nan);
  const size_t points = size_t(c.meta.width) * c.meta.height;
  EXPECT_EQ(chunks.size(), (points + 32767) / 32768);
  for (size_t ch = 0; ch < chunks.size(); ++ch) {
    const size_t first = ch * 32768;
    const auto ref = reference_chunk(info, data.data() + first * c.meta.point_step,
        std::min<size_t>(32768, points - first));
    EXPECT_EQ(chunks[ch].size(), ref.size()) << "chunk " << ch;
    if (chunks[ch] != ref) {
      size_t at = 0;
      while (at < std::min(ref.size(), chunks[ch].size()) && ref[at] == chunks[ch][at]) {
        ++at;
      }
      ADD_FAILURE() << "chunk " << ch << " differs from the reference at byte " << at;
    }
  }

  // The payload: decoded by both decoders into the CPU encoder's values.
  CompressedPointCloud2 msg;
  CloudiniEncoder::fill(c.meta, msg);
  std::vector<uint8_t> payload;
  gpu.encode(c.meta, dev.get(), payload);
  msg.compressed_data = payload;
  const Decoded d = decode(msg);
  const Decoded ref = decode(cpu_msg);
  EXPECT_EQ(d.header.version, 6u);
  EXPECT_EQ(d.header.compression_opt, s.lz4 ? Cloudini::CompressionOption::LZ4 :
    Cloudini::CompressionOption::ZSTD);
  EXPECT_EQ(compare(c, info, d.lib.data(), d.lib.size(), s.nonfinite_nan), "");
  EXPECT_EQ(same_values(c, d.lib, ref.lib), "");
  const std::vector<uint8_t> ros = d.ros.data.to_vector();
  EXPECT_EQ(compare(c, info, ros.data(), ros.size(), s.nonfinite_nan), "");
  EXPECT_EQ(same_values(c, ros, ref.lib), "");
  // Copied back: stage 1, the sizes and the statistics only.
  size_t stage1 = 0;
  for (const auto & ch : chunks) {
    stage1 += ch.size();
  }
  EXPECT_LT(gpu.last_copied(), stage1 + 4096);
  return payload.size();
}

// Checks `c` with every setting and prints the times (median of 15, wall and this thread's
// CPU): the GPU encoder from device memory; the CPU one from host memory, after the copy of
// the cloud to the CPU it needs in the gpu mode.
void time_cloud(const Cloud & c)
{
  for (const auto & s : all_settings()) {
    const size_t bytes = check_cloud(c, s);
    DeviceCloud dev(c.data);
    CloudiniGpuEncoder gpu(s);
    CloudiniEncoder cpu(s);
    std::vector<uint8_t> out, host(c.data.size());
    std::vector<double> t[6];  // gpu wall, cpu; copy wall, cpu; cpu encoder wall, cpu
    for (int k = 0; k < 16; ++k) {
      double w[4], u[4];
      auto stamp = [&](int i) {
          w[i] = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
          timespec ts{};
          clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
          u[i] = ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
        };
      stamp(0);
      gpu.encode(c.meta, dev.get(), out);
      stamp(1);
      EXPECT_EQ(cudaMemcpy(host.data(), dev.get(), host.size(), cudaMemcpyDeviceToHost),
        cudaSuccess);
      stamp(2);
      cpu.encode(c.meta, host, out);
      stamp(3);
      for (int i = 0; k > 0 && i < 3; ++i) {
        t[2 * i].push_back(w[i + 1] - w[i]);
        t[2 * i + 1].push_back(u[i + 1] - u[i]);
      }
    }
    for (auto & v : t) {
      std::sort(v.begin(), v.end());
    }
    std::printf(
      "  %-9s: gpu %7.1f KB, %.2f ms (CPU %.2f), %6.1f KB copied | cpu %7.1f KB, "
      "%.2f ms (CPU %.2f) + copy %.2f ms (CPU %.2f) of %zu KB\n", name(s).c_str(),
      bytes / 1024.0, t[0][7], t[1][7], gpu.last_copied() / 1024.0, out.size() / 1024.0,
      t[4][7], t[5][7], t[2][7], t[3][7], c.data.size() / 1024);
  }
}

}  // namespace

TEST(CloudiniGpuEncoder, Supports)
{
  std::string why;
  EXPECT_TRUE(CloudiniGpuEncoder::supports(lidar(10, 2).meta));
  EXPECT_TRUE(CloudiniGpuEncoder::supports(rgbd(10, 2).meta));
  EXPECT_TRUE(CloudiniGpuEncoder::supports(int_types().meta));
  EXPECT_FALSE(CloudiniGpuEncoder::supports(all_types(10).meta, &why));
  EXPECT_NE(why.find("time"), std::string::npos) << why;
  Cloud c = rgbd(10, 2);
  std::swap(c.meta.fields[0], c.meta.fields[3]);  // rgb first
  EXPECT_FALSE(CloudiniGpuEncoder::supports(c.meta, &why));
}

TEST(CloudiniGpuEncoder, Lidar)
{
  SKIP_WITHOUT_GPU();
  const Cloud c = lidar();
  for (const auto & s : all_settings()) {
    EXPECT_LT(check_cloud(c, s), c.data.size() / 3);
  }
}

TEST(CloudiniGpuEncoder, RgbdAndDepthCamera)
{
  SKIP_WITHOUT_GPU();
  for (const Cloud & c : {rgbd(), rgbd(1280, 720), rgbd(33, 7)}) {
    for (const auto & s : all_settings()) {
      check_cloud(c, s);
    }
  }
}

// Every type but FLOAT64 (left to the CPU encoder); the reflectance's resolution is refined
// to 0.01 (the gcd path of RefineResolutionsToData).
// Stage 1 written in mapped host memory (as on an integrated GPU) or copied back from the device
// (as on a discrete GPU): the same.
TEST(CloudiniGpuEncoder, MappedOrCopied)
{
  SKIP_WITHOUT_GPU();
  for (auto output : {CloudiniGpuEncoder::Output::kMapped, CloudiniGpuEncoder::Output::kCopied}) {
    for (const Cloud & c : {rgbd(), lidar()}) {
      for (const auto & s : all_settings()) {
        check_cloud(c, s, nullptr, output);
      }
    }
  }
}

TEST(CloudiniGpuEncoder, EveryFieldType)
{
  SKIP_WITHOUT_GPU();
  const Cloud c = int_types();
  for (const auto & s : all_settings()) {
    check_cloud(c, s);
  }
}

// Values too large for the integer streams make the chunk raw (the geometry, or a float
// column), and a coarse resolution with integer-valued coordinates gets refined.
TEST(CloudiniGpuEncoder, RawChunksAndRefinement)
{
  SKIP_WITHOUT_GPU();
  Cloud c = lidar(1000, 40);  // 2 chunks
  put<float>(c, 100, 0, 3e12f);      // |q| >= 2^50 in chunk 0: raw geometry
  put<float>(c, 35000, 12, 2e15f);   // in chunk 1: raw intensity column
  CloudiniSettings s;
  s.nonfinite_nan = true;
  check_cloud(c, s);
  {
    DeviceCloud dev(c.data);
    CloudiniGpuEncoder gpu(s);
    std::vector<std::vector<uint8_t>> chunks;
    gpu.stage1(c.meta, dev.get(), chunks);
    ASSERT_EQ(chunks.size(), 2u);
    EXPECT_EQ(chunks[0][0], 0) << "chunk 0's geometry raw";
    EXPECT_EQ(chunks[1][0], 1) << "chunk 1's geometry predicted";
    EXPECT_FLOAT_EQ(*gpu.last_info().fields[3].resolution, 1.f);
  }
  Cloud grid = rgbd(64, 48);
  for (size_t i = 0; i < 64 * 48; ++i) {
    for (uint32_t a = 0; a < 3; ++a) {
      const int k = static_cast<int>(i % 97) - 40 + static_cast<int>(a);
      put<float>(grid, i, 4 * a, 0.25f * static_cast<float>(k));
    }
  }
  check_cloud(grid, CloudiniSettings());
  DeviceCloud dev(grid.data);
  CloudiniGpuEncoder gpu;
  std::vector<uint8_t> out;
  gpu.encode(grid.meta, dev.get(), out);
  EXPECT_FLOAT_EQ(*gpu.last_info().fields[0].resolution, 0.25f);
}

// One encoder per stream, clouds of other sizes in turn.
TEST(CloudiniGpuEncoder, AStreamOfClouds)
{
  SKIP_WITHOUT_GPU();
  CloudiniGpuEncoder gpu;
  for (int frame = 0; frame < 6; ++frame) {
    const Cloud c = frame % 3 == 0 ? lidar(900, 16) : frame % 3 == 1 ? rgbd(320, 240) : lidar();
    check_cloud(c, gpu.settings(), &gpu);
  }
}

// The room of the chunks follows the clouds: larger, smaller, larger again.
TEST(CloudiniGpuEncoder, GrowsAndShrinks)
{
  SKIP_WITHOUT_GPU();
  for (auto output : {CloudiniGpuEncoder::Output::kMapped, CloudiniGpuEncoder::Output::kCopied}) {
    CloudiniGpuEncoder gpu(CloudiniSettings(), output);
    for (const Cloud & c : {rgbd(640, 480), lidar(100, 4), rgbd(1280, 720), lidar(100, 4),
        lidar(1800, 64), rgbd(64, 2), rgbd(1280, 720)})
    {
      check_cloud(c, gpu.settings(), &gpu, output);
    }
  }
}

// A cloud there is no memory for is refused, each time it comes, and the encoder goes on
// with the clouds that fit: no size is left behind without its memory.
TEST(CloudiniGpuEncoder, ACloudWithoutRoomIsRefusedAndTheNextEncoded)
{
  SKIP_WITHOUT_GPU();
  size_t free_bytes = 0, total_bytes = 0;
  ASSERT_EQ(cudaMemGetInfo(&free_bytes, &total_bytes), cudaSuccess);
  // 4e9 points need more than 48 GB twice (the scratch and the chunks). The encoder asks
  // for them before it reads a point, so the cloud itself need not be there.
  if (total_bytes > (size_t(40) << 30)) {
    GTEST_SKIP() << "a device with room for 4e9 points";
  }
  const Cloud small = lidar(100, 4);
  Cloud huge = small;
  huge.meta.width = 4000000000u;
  huge.meta.height = 1;
  DeviceCloud dev(small.data);
  CloudiniGpuEncoder gpu(CloudiniSettings(), CloudiniGpuEncoder::Output::kCopied);
  check_cloud(small, gpu.settings(), &gpu, CloudiniGpuEncoder::Output::kCopied);
  for (int attempt = 0; attempt < 3; ++attempt) {
    std::vector<uint8_t> out;
    try {
      gpu.encode(huge.meta, dev.get(), out);
      ADD_FAILURE() << "encoded a cloud of 4e9 points";
      return;  // what the device is left with is not known
    } catch (const std::runtime_error & e) {
      // The allocation, not a kernel that ran without its memory.
      EXPECT_NE(std::string(e.what()).find("cudaMalloc"), std::string::npos) << e.what();
    }
  }
  check_cloud(small, gpu.settings(), &gpu, CloudiniGpuEncoder::Output::kCopied);
  check_cloud(rgbd(), gpu.settings(), &gpu, CloudiniGpuEncoder::Output::kCopied);
}

// ---- The encoder as the plugin's compression gives it its clouds (cloudini_output.hpp) --

// The gpu mode with the cuda storage: the cloud is a cuda_buffer, read where it is (stage 1
// on the GPU, no copy of the cloud to the CPU). In a cpu buffer, the same encoder encodes it
// on the CPU. Both payloads decode to the CPU encoder's values.
TEST(CloudiniGpuOutputEncoder, ACudaCloudIsEncodedWhereItIsAndACpuOneOnTheCpu)
{
  SKIP_WITHOUT_GPU();
  namespace compression = gz_sensors_rosidl_buffer::compression;
  using gz_sensors_rosidl_buffer::Storage;
  const Cloud c = lidar(300, 4);  // rings over the horizon have no return: not finite
  const CloudiniSettings s;
  CloudiniEncoder cpu(s);
  CompressedPointCloud2 cpu_msg;
  cpu.encode(c.meta, c.data, cpu_msg);
  const Decoded ref = decode(cpu_msg);

  // As the plugin publishes it: the message's data in a cuda_buffer, written on a stream
  // and not waited for (the encoder waits on the buffer's write event).
  auto on_gpu = std::make_shared<PointCloud2>(c.meta);
  on_gpu->data = cuda_buffer_backend::allocate_buffer(c.data.size());
  cudaStream_t stream;
  ASSERT_EQ(cudaSuccess, cudaStreamCreate(&stream));
  {
    auto wh = cuda_buffer_backend::from_output_buffer(on_gpu->data, stream);
    ASSERT_EQ(cudaSuccess, cudaMemcpyAsync(wh.get_ptr(), c.data.data(), c.data.size(),
      cudaMemcpyHostToDevice, stream));
  }
  auto on_cpu = std::make_shared<PointCloud2>(c.meta);
  on_cpu->data = rosidl::Buffer<uint8_t>(std::vector<uint8_t>(c.data));

  compression::CloudiniGpuOutputEncoder encoder(s);
  EXPECT_TRUE(encoder.device_input());
  auto check = [&](const compression::Input & in) {
      std::vector<uint8_t> payload;
      std::string format;
      encoder.encode(in, payload, format);
      EXPECT_EQ("cloudini", format);
      CompressedPointCloud2 msg;
      CloudiniEncoder::fill(c.meta, msg);
      msg.compressed_data = payload;
      const Decoded d = decode(msg);
      EXPECT_EQ("", compare(c, cpu.last_info(), d.lib.data(), d.lib.size(), s.nonfinite_nan));
      EXPECT_EQ("", same_values(c, d.lib, ref.lib));
    };
  {
    SCOPED_TRACE("a cuda buffer");
    const compression::Input in{std::shared_ptr<const PointCloud2>(on_gpu)};
    ASSERT_TRUE(in.stored_in(Storage::kCuda));
    EXPECT_FALSE(in.stored_in(Storage::kCpu));
    check(in);
    // Stage 1 ran on the GPU: its output was copied, not the cloud (Input::host_bytes(),
    // which the CPU encoder would have called, was not).
    EXPECT_EQ(0.0, in.copy_ms());
    EXPECT_GT(encoder.copied_to_host(), 0u);
    EXPECT_LT(encoder.copied_to_host(), in.size());
  }
  {
    SCOPED_TRACE("a cpu buffer");
    const compression::Input in{std::shared_ptr<const PointCloud2>(on_cpu)};
    ASSERT_TRUE(in.stored_in(Storage::kCpu));
    EXPECT_FALSE(in.stored_in(Storage::kCuda));
    check(in);
    EXPECT_EQ(0u, encoder.copied_to_host());  // nothing to copy: it was in the CPU
  }
  {
    // And a cuda one again, after the fallback.
    SCOPED_TRACE("a cuda buffer again");
    const compression::Input in{std::shared_ptr<const PointCloud2>(on_gpu)};
    check(in);
    EXPECT_EQ(0.0, in.copy_ms());
    EXPECT_GT(encoder.copied_to_host(), 0u);
  }
  cudaStreamSynchronize(stream);
  cudaStreamDestroy(stream);
}

// ---- The owners of CUDA's objects (compression/cuda_utils.hpp) -------------------------

namespace cuda = gz_sensors_rosidl_buffer::cuda;

namespace
{

size_t device_free()
{
  size_t free_bytes = 0, total_bytes = 0;
  EXPECT_EQ(cudaMemGetInfo(&free_bytes, &total_bytes), cudaSuccess);
  return free_bytes;
}

}  // namespace

TEST(CudaOwners, CheckThrowsWithTheErrorAndWhat)
{
  EXPECT_NO_THROW(gz_sensors_rosidl_buffer::cuda_check(cudaSuccess, "nothing"));
  try {
    gz_sensors_rosidl_buffer::cuda_check(cudaErrorInvalidValue, "the step");
    FAIL() << "no exception";
  } catch (const std::runtime_error & e) {
    EXPECT_EQ(std::string("the step: ") + cudaGetErrorString(cudaErrorInvalidValue), e.what());
  }
}

// Device and page-locked memory hold what the CUDA copies move as bytes, and need no
// constructor or destructor: a type that has them does not compile there.
static_assert(gz_sensors_rosidl_buffer::cuda::CudaMemoryType<uint8_t>);
static_assert(gz_sensors_rosidl_buffer::cuda::CudaMemoryType<float>);
static_assert(!gz_sensors_rosidl_buffer::cuda::CudaMemoryType<std::string>);
static_assert(!gz_sensors_rosidl_buffer::cuda::CudaMemoryType<std::vector<uint8_t>>);

TEST(CudaOwners, DeviceMemoryGoesBackWithItsOwner)
{
  SKIP_WITHOUT_GPU();
  // Large against what other processes on the device may take or give back meanwhile.
  const size_t bytes = size_t(512) << 20;
  const size_t before = device_free();
  if (before < 2 * bytes) {
    GTEST_SKIP() << "less than 1 GiB of device memory free";
  }
  {
    cuda::DeviceMemory<> memory = cuda::device_memory<>(bytes);
    ASSERT_NE(nullptr, memory.get());
    EXPECT_EQ(cudaMemset(memory.get(), 7, bytes), cudaSuccess);
    EXPECT_LE(device_free(), before - bytes / 2);
    // Moved: one owner, the same memory, nothing freed.
    uint8_t * const address = memory.get();
    cuda::DeviceMemory<> other = std::move(memory);
    EXPECT_EQ(nullptr, memory.get());
    EXPECT_EQ(address, other.get());
    EXPECT_LE(device_free(), before - bytes / 2);
    // Replaced by another: the first is freed.
    other = cuda::device_memory<>(1024);
    EXPECT_GE(device_free(), before - bytes / 2);
    other = cuda::device_memory<>(bytes);
    EXPECT_LE(device_free(), before - bytes / 2);
  }
  EXPECT_GE(device_free(), before - bytes / 2);
  // What cannot be had is an exception, with nothing to free.
  EXPECT_THROW(cuda::device_memory<>(size_t(1) << 46, "too much"), std::runtime_error);
  EXPECT_GE(device_free(), before - bytes / 2);
}

TEST(CudaOwners, AHostBufferHasTheCapacityOfItsMemory)
{
  SKIP_WITHOUT_GPU();
  cuda::HostBuffer buffer;
  EXPECT_EQ(nullptr, buffer.get());
  EXPECT_EQ(0u, buffer.capacity());
  buffer.reallocate(1 << 20);
  ASSERT_NE(nullptr, buffer.get());
  EXPECT_EQ(size_t(1) << 20, buffer.capacity());
  std::memset(buffer.get(), 1, buffer.capacity());
  // An allocation that fails leaves no capacity without memory (and not the old memory).
  EXPECT_THROW(buffer.reallocate(size_t(1) << 46), std::runtime_error);
  EXPECT_EQ(nullptr, buffer.get());
  EXPECT_EQ(0u, buffer.capacity());
  buffer.reallocate(4096);
  ASSERT_NE(nullptr, buffer.get());
  EXPECT_EQ(4096u, buffer.capacity());
  std::memset(buffer.get(), 2, buffer.capacity());
  // Moved: the source has nothing.
  cuda::HostBuffer other = std::move(buffer);
  EXPECT_EQ(4096u, other.capacity());
  EXPECT_EQ(2, other.get()[4095]);
}

TEST(CudaOwners, StreamsAndEvents)
{
  SKIP_WITHOUT_GPU();
  cuda::Stream stream = cuda::make_stream();
  cuda::Event event = cuda::make_event();
  ASSERT_NE(nullptr, stream.get());
  ASSERT_NE(nullptr, event.get());
  // They work: a copy on the stream, waited for with the event.
  cuda::DeviceMemory<> device = cuda::device_memory<>(256);
  cuda::HostMemory<> host = cuda::host_memory<>(256);
  std::vector<uint8_t> values(256);
  for (size_t i = 0; i < values.size(); ++i) {
    values[i] = static_cast<uint8_t>(i);
  }
  ASSERT_EQ(cudaMemcpyAsync(device.get(), values.data(), 256, cudaMemcpyHostToDevice,
    stream.get()), cudaSuccess);
  ASSERT_EQ(cudaMemcpyAsync(host.get(), device.get(), 256, cudaMemcpyDeviceToHost,
    stream.get()), cudaSuccess);
  ASSERT_EQ(cudaEventRecord(event.get(), stream.get()), cudaSuccess);
  ASSERT_EQ(cudaEventSynchronize(event.get()), cudaSuccess);
  EXPECT_EQ(0, std::memcmp(host.get(), values.data(), 256));
  // Moved: one owner (a second destroy of a stream is an error CUDA does not forgive).
  cudaStream_t raw = stream.get();
  cuda::Stream other = std::move(stream);
  EXPECT_EQ(nullptr, stream.get());
  EXPECT_EQ(raw, other.get());
  EXPECT_EQ(cudaStreamQuery(other.get()), cudaSuccess);
  other.reset();
  EXPECT_EQ(nullptr, other.get());
  // Mapped host memory has an address on the device.
  cuda::HostMemory<> mapped = cuda::host_memory<>(4096, "mapped", cudaHostAllocMapped);
  cudaDeviceProp prop{};
  int device_id = 0;
  ASSERT_EQ(cudaGetDevice(&device_id), cudaSuccess);
  ASSERT_EQ(cudaGetDeviceProperties(&prop, device_id), cudaSuccess);
  if (prop.canMapHostMemory) {
    void * on_device = nullptr;
    EXPECT_EQ(cudaHostGetDevicePointer(&on_device, mapped.get(), 0), cudaSuccess);
    EXPECT_NE(nullptr, on_device);
  }
}

TEST(CloudiniGpuEncoder, RealFrames)
{
  SKIP_WITHOUT_GPU();
  const char * dirs = std::getenv("GZ_SENSORS_ROSIDL_BUFFER_CLOUD_DATA");
  if (!dirs) {
    GTEST_SKIP() << "set GZ_SENSORS_ROSIDL_BUFFER_CLOUD_DATA to directories of saved clouds";
  }
  std::stringstream list(dirs);
  std::string dir;
  while (std::getline(list, dir, ':')) {
    for (const std::string cloud : {"lidar", "rgbd_points", "depth_points"}) {
      Cloud c;
      if (!load(dir + "/" + cloud, c)) {
        continue;  // not every directory has every cloud
      }
      std::printf("%s/%s: %ux%u, %zu KB\n", dir.c_str(), cloud.c_str(), c.meta.width,
        c.meta.height, c.data.size() / 1024);
      time_cloud(c);
    }
  }
}

// The RGB-D camera's cloud at 1280x720 (synthetic: a third of sky, a few NaN points).
TEST(CloudiniGpuEncoder, Times1280x720)
{
  SKIP_WITHOUT_GPU();
  std::printf("synthetic rgbd 1280x720\n");
  time_cloud(rgbd(1280, 720));
}
