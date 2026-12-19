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

#include "compression/cloudini/cloudini_encoder.hpp"

#include <cmath>
#include <cstddef>
#include <cstring>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

bool parse_cloudini_compression(const std::string & value, CloudiniSettings & settings)
{
  if (value == "zstd" || value == "lz4") {
    settings.lz4 = value == "lz4";
    return true;
  }
  return false;
}

bool parse_cloudini_nonfinite(const std::string & value, CloudiniSettings & settings)
{
  if (value == "keep" || value == "nan") {
    settings.nonfinite_nan = value == "nan";
    return true;
  }
  return false;
}

CloudiniEncoder::CloudiniEncoder(const CloudiniSettings & settings)
: settings_(settings)
{
}

std::string CloudiniEncoder::describe() const
{
  std::ostringstream s;
  s << "cloudini v6 " << (settings_.lz4 ? "lz4 " : "zstd ") << settings_.resolution
    << " m, nonfinite " << (settings_.nonfinite_nan ? "nan" : "keep");
  return s.str();
}

void CloudiniEncoder::fill(
  const sensor_msgs::msg::PointCloud2 & raw,
  point_cloud_interfaces::msg::CompressedPointCloud2 & out)
{
  out.header = raw.header;
  out.height = raw.height;
  out.width = raw.width;
  out.fields = raw.fields;
  out.is_bigendian = false;
  out.point_step = raw.point_step;
  out.row_step = raw.row_step;
  out.is_dense = raw.is_dense;
  out.format = "cloudini";
}

Cloudini::EncodingInfo CloudiniEncoder::encoding_info(
  const sensor_msgs::msg::PointCloud2 & raw, const CloudiniSettings & settings)
{
  Cloudini::EncodingInfo info;
  info.width = raw.width;
  info.height = raw.height;
  info.point_step = raw.point_step;
  info.encoding_opt = Cloudini::EncodingOptions::LOSSY;
  info.compression_opt = settings.lz4 ? Cloudini::CompressionOption::LZ4 :
    Cloudini::CompressionOption::ZSTD;
  info.use_threads = false;
  info.version = 6;
  for (const auto & f : raw.fields) {
    Cloudini::PointField field;
    field.name = f.name;
    field.offset = f.offset;
    field.type = static_cast<Cloudini::FieldType>(f.datatype);
    field.resolution = Cloudini::defaultFieldResolution(field, settings.resolution);
    info.fields.push_back(field);
  }
  return info;
}

void CloudiniEncoder::encode(
  const sensor_msgs::msg::PointCloud2 & raw, std::span<const uint8_t> data,
  point_cloud_interfaces::msg::CompressedPointCloud2 & out)
{
  fill(raw, out);
  // encode() sizes the vector to what it writes.
  std::vector<uint8_t> & bytes = out.compressed_data;
  encode(raw, data, bytes);
}

void CloudiniEncoder::encode(
  const sensor_msgs::msg::PointCloud2 & raw, std::span<const uint8_t> data,
  std::vector<uint8_t> & out)
{
  const size_t size = size_t(raw.point_step) * raw.width * raw.height;
  if (data.size() < size) {
    throw std::invalid_argument("cloudini: " + std::to_string(data.size()) +
            " bytes of data for a cloud of " + std::to_string(size));
  }
  Cloudini::EncodingInfo info = encoding_info(raw, settings_);
  if (settings_.nonfinite_nan) {
    // +-inf -> NaN in the lossy float fields, on a copy (the raw message may be published
    // with these same bytes). Packed colors are bits, not numbers: left alone.
    nan_copy_.assign(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(size));
    for (const auto & field : info.fields) {
      if (field.type != Cloudini::FieldType::FLOAT32 || !field.resolution) {
        continue;
      }
      for (size_t p = field.offset; p + sizeof(float) <= size; p += raw.point_step) {
        float v;
        std::memcpy(&v, nan_copy_.data() + p, sizeof v);
        if (std::isinf(v)) {
          v = std::numeric_limits<float>::quiet_NaN();
          std::memcpy(nan_copy_.data() + p, &v, sizeof v);
        }
      }
    }
    data = nan_copy_;
  }

  const Cloudini::ConstBufferView view(data.data(), size);
  Cloudini::RefineResolutionsToData(info, view);
  info_ = info;
  // Sizes `out` to what it writes.
  cache_.get(info).encode(view, out);
}

}  // namespace gz_sensors_rosidl_buffer
