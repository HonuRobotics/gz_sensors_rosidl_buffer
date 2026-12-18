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
// The GPU JPEG encoder (nvJPEG): the same JPEGs as the CPU encoder of image_encoders.hpp,
// with the same format strings, from the frame in GPU memory. nvjpeg_encoder.cpp builds with
// cuda_buffer and CUDA::nvjpeg; without them image_encoders.cpp defines these as "none".

#ifndef COMPRESSION__IMAGE__NVJPEG_ENCODER_HPP_
#define COMPRESSION__IMAGE__NVJPEG_ENCODER_HPP_

#include <memory>
#include <string>

#include "compression/compression.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

/// The nvJPEG encoder of rgb8 or mono8 frames (any backend: a frame in CPU memory is
/// uploaded first); null, with the reason in `why_not`, if this build has no nvJPEG, there
/// is no CUDA device or the encoding is not one of those.
std::unique_ptr<Encoder> make_nvjpeg_encoder(
  int quality, const std::string & encoding,
  std::string & why_not);
/// Whether this build has nvJPEG (cuda_buffer and CUDA::nvjpeg).
bool have_nvjpeg();

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__IMAGE__NVJPEG_ENCODER_HPP_
