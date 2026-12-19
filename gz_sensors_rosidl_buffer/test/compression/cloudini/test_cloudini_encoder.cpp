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
#include <stdexcept>
#include <string>
#include <vector>

#include "compression/cloudini/cloudini_encoder.hpp"
#include "compression/cloudini/cloudini_test_utils.hpp"

using gz_sensors_rosidl_buffer::CloudiniEncoder;
using gz_sensors_rosidl_buffer::CloudiniSettings;
using point_cloud_interfaces::msg::CompressedPointCloud2;
using namespace cloudini_test;  // NOLINT(build/namespaces)

namespace
{

// Encodes with `settings`, decodes with both decoders and checks everything.
size_t roundtrip(const Cloud & c, const CloudiniSettings & settings)
{
  CloudiniEncoder encoder(settings);
  CompressedPointCloud2 msg;
  encoder.encode(c.meta, c.data, msg);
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
  encoder.encode(c.meta, c.data, msg);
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
    encoder.encode(c.meta, c.data, msg);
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
  encoder.encode(c.meta, copy, msg);
  EXPECT_EQ(copy, c.data);
}

TEST(CloudiniEncoder, DataSmallerThanTheCloudIsRefused)
{
  // The cloud says 200 x 4 points of 24 bytes; one byte less is not read past its end.
  const Cloud c = lidar(200, 4);
  const std::vector<uint8_t> short_data(c.data.begin(), c.data.end() - 1);
  CloudiniEncoder encoder;
  CompressedPointCloud2 msg;
  EXPECT_THROW(encoder.encode(c.meta, short_data, msg), std::invalid_argument);
  // The encoder is still good for the next cloud, the whole one.
  EXPECT_NO_THROW(encoder.encode(c.meta, c.data, msg));
  EXPECT_FALSE(msg.compressed_data.empty());
}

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
      encoder.encode(c.meta, c.data, msg);  // the first one probes (V6)
      std::vector<double> ms;
      for (int k = 0; k < 15; ++k) {
        const auto t0 = std::chrono::steady_clock::now();
        encoder.encode(c.meta, c.data, msg);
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
