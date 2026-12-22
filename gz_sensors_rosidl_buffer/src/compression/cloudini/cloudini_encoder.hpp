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
// The CPU cloudini encoder of the point clouds: PointCloud2 bytes into the
// point_cloud_interfaces/CompressedPointCloud2 that point_cloud_transport's "cloudini" plugin
// (cloudini_ros) publishes on <cloud>/cloudini, so its subscribers decode it unchanged.
// As that plugin: cloudini_lib, lossy floats (the resolution on every FLOAT32 field but packed
// colors, then RefineResolutionsToData: Gazebo's integer intensities get 1), packed colors and
// integers lossless, ZSTD, a PointcloudEncoderCache per stream. Unlike it:
//   - always version 6: versions 4 and 5 decode every +-inf (sky, no return) as +-2147483.75;
//     version 6 keeps them exact by writing the chunks that have them raw;
//   - nonfinite "nan" turns +-inf into NaN before encoding (much smaller: no raw chunks, but
//     REP 117's +inf / -inf / NaN distinction is lost); "keep" (default) is exact;
//   - LZ4 as an option (one LZ4 block per cloudini chunk, what the decoder reads);
//   - stage 2 in the calling thread (use_threads false): it already is a worker thread;
//   - format = "cloudini" (cloudini_ros's ReadEncodingInfo and topic converter require it).

#ifndef COMPRESSION__CLOUDINI__CLOUDINI_ENCODER_HPP_
#define COMPRESSION__CLOUDINI__CLOUDINI_ENCODER_HPP_

#include <cstdint>
#include <span>  // NOLINT(build/include_order): C++20, unknown to cpplint
#include <string>
#include <vector>

#include "cloudini_lib/cloudini.hpp"
#include "point_cloud_interfaces/msg/compressed_point_cloud2.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace gz_sensors_rosidl_buffer
{

/// What <compression> sets of the cloudini encoders (CPU and GPU).
struct CloudiniSettings
{
  float resolution = 0.001f;   // m, of x, y, z and the other FLOAT32 fields (but colors)
  bool lz4 = false;            // stage 2: ZSTD (default) or LZ4
  bool nonfinite_nan = false;  // +-inf: kept exact (default) or turned into NaN
};

/// "zstd" | "lz4" into settings.lz4; "keep" | "nan" into settings.nonfinite_nan. False (and
/// the setting unchanged) for anything else.
bool parse_cloudini_compression(const std::string & value, CloudiniSettings & settings);
bool parse_cloudini_nonfinite(const std::string & value, CloudiniSettings & settings);

/// The CPU cloudini encoder: cloudini_lib's, with the transport plugin's settings.
class CloudiniEncoder
{
public:
  /// An encoder with these settings.
  explicit CloudiniEncoder(const CloudiniSettings & settings = {});

  /// Encodes `data`, raw.width * raw.height points of raw.point_step bytes laid out as
  /// raw.fields, into `out` (CompressedPointCloud2::compressed_data); throws
  /// std::invalid_argument if `data` is smaller than that. raw.data is not read: it may be
  /// in GPU memory, or moved out. Not thread safe: one encoder per output (it keeps the V6
  /// state of the stream).
  void encode(
    const sensor_msgs::msg::PointCloud2 & raw, std::span<const uint8_t> data,
    std::vector<uint8_t> & out);
  /// The same, into a whole message (see fill()).
  void encode(
    const sensor_msgs::msg::PointCloud2 & raw, std::span<const uint8_t> data,
    point_cloud_interfaces::msg::CompressedPointCloud2 & out);
  /// Everything of `out` but compressed_data, from `raw` (header, size, fields, steps,
  /// is_dense; raw.data not read), as cloudini_ros, and format "cloudini".
  static void fill(
    const sensor_msgs::msg::PointCloud2 & raw,
    point_cloud_interfaces::msg::CompressedPointCloud2 & out);
  /// What cloudini_ros's ConvertToEncodingInfo makes of `raw`, with `settings`: version 6,
  /// LOSSY, the resolution on the FLOAT32 fields but packed colors (not refined yet).
  static Cloudini::EncodingInfo encoding_info(
    const sensor_msgs::msg::PointCloud2 & raw,
    const CloudiniSettings & settings);
  /// E.g. "cloudini v6 zstd 0.001 m, nonfinite keep".
  std::string describe() const;

  /// The settings it was made with.
  const CloudiniSettings & settings() const {return settings_;}
  /// The EncodingInfo of the last encode() (resolutions after RefineResolutionsToData).
  const Cloudini::EncodingInfo & last_info() const {return info_;}

private:
  CloudiniSettings settings_;
  Cloudini::PointcloudEncoderCache cache_;
  Cloudini::EncodingInfo info_;
  std::vector<uint8_t> nan_copy_;  // nonfinite "nan": the cloud with +-inf as NaN
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__CLOUDINI__CLOUDINI_ENCODER_HPP_
