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
// The CPU encoders of the `compressed` image transport (compressed_image_transport 7):
// the same JPEG and PNG files, with the same `format` strings, so its subscriber decodes
// them as it decodes its own publisher's:
//
//   encoding  format  CompressedImage.format          payload
//   rgb8      jpeg    "rgb8; jpeg compressed bgr8"     a standard color JPEG (4:2:0)
//   mono8     jpeg    "mono8; jpeg compressed mono8"   a grayscale JPEG
//   rgb8      png     "rgb8; png compressed bgr8"      an 8-bit color PNG
//   mono8     png     "mono8; png compressed "         an 8-bit gray PNG (trailing space:
//   mono16    png     "mono16; png compressed "        the transport's empty target), 16-bit
//
// "bgr8" in a color format says how the transport's decoder gets the bytes in memory
// (OpenCV's BGR order): the file itself has the true colors, so any JPEG/PNG reader shows
// it right. A mono16 image is always PNG (the transport's JPEG would scale it to 8 bits).
// The JPEG encoder takes the RGB rows directly with libturbojpeg when the build has it
// (TJPF_RGB: no RGB -> BGR pass), otherwise cv::imencode after cvtColor, the transport's way.

#ifndef IMAGE_ENCODERS_HPP_
#define IMAGE_ENCODERS_HPP_

#include <memory>
#include <string>

#include "compression.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

/// The encoder for images of `encoding` (rgb8, mono8, mono16) with these settings; null,
/// with the reason in `why_not`, if there is none (32FC1 needs compressedDepth). `lossless`
/// forces PNG (data images, e.g. a segmentation camera's labels map, whose values JPEG
/// would change); `note` says when the settings were not taken as they are.
std::unique_ptr<Encoder> make_image_encoder(
  const Settings & settings, const std::string & encoding, bool lossless,
  std::string & why_not, std::string & note);

/// The CPU encoders themselves (for the tests; make_image_encoder picks one).
std::unique_ptr<Encoder> make_jpeg_encoder(int quality, bool turbojpeg);
std::unique_ptr<Encoder> make_png_encoder(int level);
/// Whether this build has libturbojpeg.
bool have_turbojpeg();

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer

#endif  // IMAGE_ENCODERS_HPP_
