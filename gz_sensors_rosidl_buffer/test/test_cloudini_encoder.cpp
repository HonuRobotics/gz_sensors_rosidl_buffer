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

// The cloudini encoder: what it writes is decoded by cloudini_lib and by
// point_cloud_transport's "cloudini" plugin (cloudini_ros), the subscribers' decoder, with
// every lossy float within half its resolution, everything else exact, and +-inf / NaN as
// <nonfinite> says. Clouds laid out as the plugin's lidar (x y z intensity ring, 24 bytes)
// and RGB-D / depth camera (x y z rgb, 16 bytes), with the sky and no-return points of
// Gazebo's, and one with every integer type.
//
// With GZ_SENSORS_ROSIDL_BUFFER_CLOUD_DATA=<dir> it also checks and times real frames saved
// from the plugin (<name>.txt: "cloud <width> <height> <point_step> - <fields>" then
// "<name> <offset> <datatype>" lines; <name>.bin: the bytes): lidar, rgbd_points,
// depth_points.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "cloudini_encoder.hpp"
#include "point_cloud_transport/point_cloud_codec.hpp"
#include "rclcpp/serialization.hpp"

using gz_sensors_rosidl_buffer::CloudiniEncoder;
using gz_sensors_rosidl_buffer::CloudiniSettings;
using point_cloud_interfaces::msg::CompressedPointCloud2;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

namespace
{

constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

struct Cloud
{
  PointCloud2 meta;  // everything but the data
  std::vector<uint8_t> data;
};

void add_field(PointCloud2 & m, const std::string & name, uint32_t offset, uint8_t type)
{
  PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = type;
  f.count = 1;
  m.fields.push_back(f);
}

Cloud make_meta(uint32_t width, uint32_t height, uint32_t step)
{
  Cloud c;
  c.meta.header.frame_id = "sensor";
  c.meta.header.stamp.sec = 12;
  c.meta.header.stamp.nanosec = 345;
  c.meta.width = width;
  c.meta.height = height;
  c.meta.point_step = step;
  c.meta.row_step = step * width;
  c.meta.is_dense = false;
  c.data.assign(size_t(step) * width * height, 0);
  return c;
}

template<typename T>
void put(Cloud & c, size_t point, uint32_t offset, T v)
{
  std::memcpy(c.data.data() + point * c.meta.point_step + offset, &v, sizeof v);
}

// A 3D lidar as the plugin's: rings of rays; no return (beyond far) is range +inf, so x, y,
// z are +-inf (NaN where the direction's component is 0), as Gazebo's; intensity integers.
Cloud lidar(uint32_t samples = 1800, uint32_t rings = 16)
{
  Cloud c = make_meta(samples, rings, 24);
  add_field(c.meta, "x", 0, PointField::FLOAT32);
  add_field(c.meta, "y", 4, PointField::FLOAT32);
  add_field(c.meta, "z", 8, PointField::FLOAT32);
  add_field(c.meta, "intensity", 12, PointField::FLOAT32);
  add_field(c.meta, "ring", 16, PointField::UINT16);
  std::mt19937 rng(1);
  std::uniform_real_distribution<float> noise(-0.02f, 0.02f);
  for (uint32_t r = 0; r < rings; ++r) {
    const float pitch = -0.26f + 0.52f * r / std::max(1u, rings - 1);
    for (uint32_t s = 0; s < samples; ++s) {
      const size_t i = size_t(r) * samples + s;
      const float yaw = -3.14159f + 6.28318f * s / samples;
      // the sky above the horizon, walls at 5-8 m below it
      float range = pitch > 0.05f ? kInf : 5.f + 3.f * std::fabs(std::sin(yaw * 2)) + noise(rng);
      if (s == samples / 2) {
        range = kInf;
      }
      const float dx = std::cos(pitch) * std::cos(yaw), dy = std::cos(pitch) * std::sin(yaw),
        dz = std::sin(pitch);
      // inf * 0 is NaN, as on the GPU
      put<float>(c, i, 0, range * dx);
      put<float>(c, i, 4, range * dy);
      put<float>(c, i, 8, s == 0 ? range * 0.f : range * dz);
      put<float>(c, i, 12, std::isinf(range) ? 0.f : std::fmod(std::floor(range * 10), 256.f));
      put<uint16_t>(c, i, 16, uint16_t(r));
    }
  }
  return c;
}

// An RGB-D / depth camera cloud: organized, x y z rgb; the sky is +inf depth, so
// (+inf, +-inf, +-inf); a few NaN points; rgb any 32 bits, NaN patterns included.
Cloud rgbd(uint32_t width = 640, uint32_t height = 480)
{
  Cloud c = make_meta(width, height, 16);
  add_field(c.meta, "x", 0, PointField::FLOAT32);
  add_field(c.meta, "y", 4, PointField::FLOAT32);
  add_field(c.meta, "z", 8, PointField::FLOAT32);
  add_field(c.meta, "rgb", 12, PointField::FLOAT32);
  std::mt19937 rng(2);
  for (uint32_t v = 0; v < height; ++v) {
    for (uint32_t u = 0; u < width; ++u) {
      const size_t i = size_t(v) * width + u;
      const float px = (static_cast<float>(u) - width / 2.f) / width,
        py = (static_cast<float>(v) - height / 2.f) / width;
      const float depth = v < height / 3 ? kInf : 2.f + 0.003f * v + 0.2f * std::sin(u * 0.05f);
      float x = depth, y = -px * depth, z = -py * depth;
      if (i % 9973 == 0) {
        x = y = z = kNaN;
      }
      put<float>(c, i, 0, x);
      put<float>(c, i, 4, y);
      put<float>(c, i, 8, z);
      uint32_t rgb = rng();
      if (i % 101 == 0) {
        rgb = 0x7fc00000u | (rgb & 0xffff);  // a NaN as a float: must stay these bits
      }
      put<uint32_t>(c, i, 12, rgb);
    }
  }
  return c;
}

// Every type: lossless (integers, FLOAT64, INT8/UINT8 copied), floats lossy.
Cloud all_types(uint32_t n = 40000)
{
  Cloud c = make_meta(n, 1, 40);
  add_field(c.meta, "x", 0, PointField::FLOAT32);
  add_field(c.meta, "y", 4, PointField::FLOAT32);
  add_field(c.meta, "z", 8, PointField::FLOAT32);
  add_field(c.meta, "i8", 12, PointField::INT8);
  add_field(c.meta, "u8", 13, PointField::UINT8);
  add_field(c.meta, "i16", 14, PointField::INT16);
  add_field(c.meta, "u16", 16, PointField::UINT16);
  add_field(c.meta, "i32", 20, PointField::INT32);
  add_field(c.meta, "u32", 24, PointField::UINT32);
  add_field(c.meta, "time", 28, PointField::FLOAT64);
  add_field(c.meta, "reflectance", 36, PointField::FLOAT32);
  std::mt19937 rng(3);
  std::uniform_real_distribution<float> pos(-50.f, 50.f);
  for (uint32_t i = 0; i < n; ++i) {
    put<float>(c, i, 0, pos(rng));
    put<float>(c, i, 4, pos(rng));
    put<float>(c, i, 8, pos(rng) / 10);
    put<int8_t>(c, i, 12, int8_t(rng()));
    put<uint8_t>(c, i, 13, uint8_t(rng()));
    put<int16_t>(c, i, 14, int16_t(rng()));
    put<uint16_t>(c, i, 16, uint16_t(i));
    put<int32_t>(c, i, 20, int32_t(rng()));
    put<uint32_t>(c, i, 24, rng());
    put<double>(c, i, 28, 1.7e9 + i * 1e-6);
    put<float>(c, i, 36, (rng() % 1000) * 0.01f);
  }
  return c;
}

uint8_t size_of(uint8_t type)
{
  switch (type) {
    case PointField::INT8: case PointField::UINT8: return 1;
    case PointField::INT16: case PointField::UINT16: return 2;
    case PointField::FLOAT64: return 8;
    default: return 4;
  }
}

// Compares a decoded cloud with the original, field by field: lossy floats within half
// their resolution (and, at most, the float rounding of the value), +-inf / NaN as
// `nonfinite_nan` says, everything else bit-exact. Returns a description of the first
// difference ("" if none) and the worst error in resolutions.
std::string compare(
  const Cloud & c, const Cloudini::EncodingInfo & info, const uint8_t * dec, size_t dec_size,
  bool nonfinite_nan, double * worst = nullptr)
{
  if (dec_size != c.data.size()) {
    return "decoded size " + std::to_string(dec_size) + " != " + std::to_string(c.data.size());
  }
  double w = 0;
  const size_t n = c.data.size() / c.meta.point_step;
  for (size_t f = 0; f < c.meta.fields.size(); ++f) {
    const auto & field = c.meta.fields[f];
    const auto & res = info.fields[f].resolution;
    for (size_t i = 0; i < n; ++i) {
      const size_t p = i * c.meta.point_step + field.offset;
      const std::string where = field.name + " of point " + std::to_string(i);
      if (field.datatype == PointField::FLOAT32 && res) {
        float a, b;
        std::memcpy(&a, c.data.data() + p, 4);
        std::memcpy(&b, dec + p, 4);
        if (std::isnan(a) || (std::isinf(a) && nonfinite_nan)) {
          if (!std::isnan(b)) {
            return where + ": " + std::to_string(a) + " decoded as " + std::to_string(b);
          }
        } else if (std::isinf(a)) {
          if (a != b) {
            return where + ": " + std::to_string(a) + " decoded as " + std::to_string(b);
          }
        } else {
          const double err = std::fabs(static_cast<double>(a) - b);
          const double ulp = std::nextafter(std::fabs(a), kInf) - std::fabs(a);
          if (!(err <= *res / 2.0 + ulp)) {
            return where + ": " + std::to_string(a) + " decoded as " + std::to_string(b) +
                   ", resolution " + std::to_string(*res);
          }
          w = std::max(w, err / *res);
        }
      } else if (std::memcmp(c.data.data() + p, dec + p, size_of(field.datatype)) != 0) {
        return where + ": not exact";
      }
    }
  }
  if (worst) {
    *worst = w;
  }
  return "";
}

struct Decoded
{
  Cloudini::EncodingInfo header;
  std::vector<uint8_t> lib;  // cloudini_lib's PointcloudDecoder
  PointCloud2 ros;           // point_cloud_transport's cloudini plugin
};

Decoded decode(const CompressedPointCloud2 & msg)
{
  Decoded d;
  const std::vector<uint8_t> & bytes = msg.compressed_data;
  Cloudini::ConstBufferView view(bytes.data(), bytes.size());
  d.header = Cloudini::DecodeHeader(view);
  Cloudini::PointcloudDecoder().decode(d.header, view, d.lib);
  // As a subscriber gets it: serialized (PointCloudCodec::decodeTyped is not exported).
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<CompressedPointCloud2>().serialize_message(&msg, &serialized);
  point_cloud_transport::PointCloudCodec codec;
  if (!codec.decode("cloudini", serialized, d.ros)) {
    ADD_FAILURE() << "point_cloud_transport's cloudini plugin did not decode it";
  }
  return d;
}

// Encodes with `settings`, decodes with both decoders and checks everything.
size_t roundtrip(const Cloud & c, const CloudiniSettings & settings)
{
  CloudiniEncoder encoder(settings);
  CompressedPointCloud2 msg;
  encoder.encode(c.meta, c.data.data(), msg);
  EXPECT_EQ(msg.format, "cloudini");
  EXPECT_EQ(msg.header, c.meta.header);
  EXPECT_EQ(msg.width, c.meta.width);
  EXPECT_EQ(msg.height, c.meta.height);
  EXPECT_EQ(msg.point_step, c.meta.point_step);
  EXPECT_EQ(msg.row_step, c.meta.row_step);
  EXPECT_EQ(msg.fields, c.meta.fields);
  EXPECT_FALSE(msg.is_bigendian);
  const Decoded d = decode(msg);
  EXPECT_EQ(d.header.version, 6u);
  EXPECT_EQ(
    d.header.compression_opt,
    settings.lz4 ? Cloudini::CompressionOption::LZ4 : Cloudini::CompressionOption::ZSTD);
  EXPECT_EQ(d.header.encoding_opt, Cloudini::EncodingOptions::LOSSY);
  EXPECT_EQ(
    compare(c, encoder.last_info(), d.lib.data(), d.lib.size(), settings.nonfinite_nan), "");
  const std::vector<uint8_t> ros = d.ros.data.to_vector();
  EXPECT_EQ(compare(c, encoder.last_info(), ros.data(), ros.size(), settings.nonfinite_nan), "");
  EXPECT_EQ(d.ros.header, c.meta.header);
  EXPECT_EQ(d.ros.fields, c.meta.fields);
  EXPECT_EQ(d.ros.width, c.meta.width);
  EXPECT_EQ(d.ros.height, c.meta.height);
  return msg.compressed_data.size();
}

std::vector<CloudiniSettings> all_settings()
{
  std::vector<CloudiniSettings> v;
  for (bool lz4 : {false, true}) {
    for (bool nan : {false, true}) {
      CloudiniSettings s;
      s.lz4 = lz4;
      s.nonfinite_nan = nan;
      v.push_back(s);
    }
  }
  return v;
}

}  // namespace

TEST(CloudiniEncoder, ParsesItsOptions)
{
  CloudiniSettings s;
  EXPECT_FALSE(s.lz4);
  EXPECT_FALSE(s.nonfinite_nan);
  EXPECT_FLOAT_EQ(s.resolution, 0.001f);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::parse_cloudini_compression("lz4", s));
  EXPECT_TRUE(s.lz4);
  EXPECT_FALSE(gz_sensors_rosidl_buffer::parse_cloudini_compression("gzip", s));
  EXPECT_TRUE(s.lz4);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::parse_cloudini_compression("zstd", s));
  EXPECT_FALSE(s.lz4);
  EXPECT_TRUE(gz_sensors_rosidl_buffer::parse_cloudini_nonfinite("nan", s));
  EXPECT_TRUE(s.nonfinite_nan);
  EXPECT_FALSE(gz_sensors_rosidl_buffer::parse_cloudini_nonfinite("drop", s));
  EXPECT_TRUE(gz_sensors_rosidl_buffer::parse_cloudini_nonfinite("keep", s));
  EXPECT_FALSE(s.nonfinite_nan);
}

TEST(CloudiniEncoder, Lidar)
{
  const Cloud c = lidar();
  for (const auto & s : all_settings()) {
    SCOPED_TRACE(std::string(s.lz4 ? "lz4" : "zstd") + (s.nonfinite_nan ? " nan" : " keep"));
    EXPECT_LT(roundtrip(c, s), c.data.size() / 3);
  }
  // As the official plugin: Gazebo's integer intensities are stored exactly (resolution 1).
  CloudiniEncoder encoder;
  CompressedPointCloud2 msg;
  encoder.encode(c.meta, c.data.data(), msg);
  ASSERT_EQ(encoder.last_info().fields.size(), 5u);
  EXPECT_FLOAT_EQ(*encoder.last_info().fields[0].resolution, 0.001f);
  EXPECT_FLOAT_EQ(*encoder.last_info().fields[3].resolution, 1.f);
  EXPECT_FALSE(encoder.last_info().fields[4].resolution);
}

TEST(CloudiniEncoder, RgbdAndDepthCamera)
{
  const Cloud c = rgbd();
  for (const auto & s : all_settings()) {
    SCOPED_TRACE(std::string(s.lz4 ? "lz4" : "zstd") + (s.nonfinite_nan ? " nan" : " keep"));
    roundtrip(c, s);
  }
}

TEST(CloudiniEncoder, EveryFieldType)
{
  const Cloud c = all_types();
  CloudiniSettings s;
  roundtrip(c, s);
  s.lz4 = true;
  roundtrip(c, s);
}

TEST(CloudiniEncoder, NanIsSmallerThanKeepWithTheSky)
{
  const Cloud c = lidar();
  CloudiniSettings keep, nan;
  nan.nonfinite_nan = true;
  EXPECT_LT(roundtrip(c, nan) * 2, roundtrip(c, keep));
}

TEST(CloudiniEncoder, CoarserResolution)
{
  const Cloud c = rgbd(160, 120);
  CloudiniSettings fine, coarse;
  coarse.resolution = 0.01f;
  EXPECT_LT(roundtrip(c, coarse), roundtrip(c, fine));
}

// One encoder per stream: its V6 state carries over to the next clouds, of other contents
// and sizes, and each one still decodes (as the plugin does, frame after frame).
TEST(CloudiniEncoder, AStreamOfClouds)
{
  CloudiniEncoder encoder;
  for (int frame = 0; frame < 20; ++frame) {
    Cloud c = frame % 5 == 4 ? lidar(900, 16) : lidar();
    // move the walls
    for (size_t i = 0; i < c.data.size() / 24; ++i) {
      float x;
      std::memcpy(&x, c.data.data() + i * 24, 4);
      x += 0.01f * frame;
      std::memcpy(c.data.data() + i * 24, &x, 4);
    }
    CompressedPointCloud2 msg;
    encoder.encode(c.meta, c.data.data(), msg);
    const Decoded d = decode(msg);
    EXPECT_EQ(compare(c, encoder.last_info(), d.lib.data(), d.lib.size(), false), "") << frame;
  }
}

// The source bytes are only read: the raw message may be published with them.
TEST(CloudiniEncoder, LeavesTheInputAlone)
{
  const Cloud c = lidar(200, 4);
  std::vector<uint8_t> copy = c.data;
  CloudiniSettings s;
  s.nonfinite_nan = true;
  CloudiniEncoder encoder(s);
  CompressedPointCloud2 msg;
  encoder.encode(c.meta, copy.data(), msg);
  EXPECT_EQ(copy, c.data);
}

namespace
{

bool load(const std::string & base, Cloud & c)
{
  std::ifstream m(base + ".txt");
  std::ifstream d(base + ".bin", std::ios::binary);
  if (!m || !d) {
    return false;
  }
  std::string kind, encoding;
  uint32_t w, h, step;
  size_t nf;
  m >> kind >> w >> h >> step >> encoding >> nf;
  c = make_meta(w, h, step);
  for (size_t i = 0; i < nf; ++i) {
    std::string name;
    uint32_t offset;
    int type;
    m >> name >> offset >> type;
    add_field(c.meta, name, offset, uint8_t(type));
  }
  c.data.assign(std::istreambuf_iterator<char>(d), {});
  return c.data.size() == size_t(w) * h * step;
}

}  // namespace

TEST(CloudiniEncoder, RealFrames)
{
  const char * dir = std::getenv("GZ_SENSORS_ROSIDL_BUFFER_CLOUD_DATA");
  if (!dir) {
    GTEST_SKIP() << "set GZ_SENSORS_ROSIDL_BUFFER_CLOUD_DATA to a directory of saved clouds";
  }
  for (const std::string name : {"lidar", "rgbd_points", "depth_points"}) {
    Cloud c;
    if (!load(std::string(dir) + "/" + name, c)) {
      ADD_FAILURE() << "cannot load " << name;
      continue;
    }
    size_t inf = 0;
    for (size_t i = 0; i < c.data.size() / c.meta.point_step; ++i) {
      float x;
      std::memcpy(&x, c.data.data() + i * c.meta.point_step, 4);
      inf += std::isinf(x);
    }
    std::printf(
      "%s: %ux%u, %zu KB raw, %zu points with x +-inf\n", name.c_str(), c.meta.width,
      c.meta.height, c.data.size() / 1024, inf);
    for (const auto & s : all_settings()) {
      CloudiniEncoder encoder(s);
      CompressedPointCloud2 msg;
      encoder.encode(c.meta, c.data.data(), msg);  // the first one probes (V6)
      std::vector<double> ms;
      for (int k = 0; k < 15; ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        encoder.encode(c.meta, c.data.data(), msg);
        ms.push_back(
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      }
      std::sort(ms.begin(), ms.end());
      const Decoded d = decode(msg);
      double worst = 0;
      EXPECT_EQ(
        compare(c, encoder.last_info(), d.lib.data(), d.lib.size(), s.nonfinite_nan, &worst), "");
      const std::vector<uint8_t> ros = d.ros.data.to_vector();
      EXPECT_EQ(compare(c, encoder.last_info(), ros.data(), ros.size(), s.nonfinite_nan), "");
      std::printf(
        "  %-4s %-4s: %8.1f KB (1:%5.1f), encode %.2f ms (median of 15), max error %.3f "
        "resolution\n", s.lz4 ? "lz4" : "zstd", s.nonfinite_nan ? "nan" : "keep",
        msg.compressed_data.size() / 1024.0,
        static_cast<double>(c.data.size()) / msg.compressed_data.size(),
        ms[ms.size() / 2], worst);
    }
  }
}
