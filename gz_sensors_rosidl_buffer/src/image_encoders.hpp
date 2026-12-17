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
//
// The GPU encoder (nvjpeg_encoder.cpp, builds with cuda_buffer and CUDA::nvjpeg) writes the
// same JPEGs with the same format strings from the frame in GPU memory: rgb8 and mono8 JPEG
// only (PNG and mono16 are always the CPU's). Which encoder an output gets (<encoder>):
//
//   <encoder>  frames in (mode, storage)   JPEG rgb8 / mono8            PNG, mono16, labels
//   auto       cuda (gpu, cuda)            nvJPEG (CPU if unavailable)  CPU
//   auto       cpu, qc                     CPU                          CPU
//   gpu        cuda, or cpu (uploaded)     nvJPEG; without it: CPU,     CPU, with a note
//                                          with a warning
//   gpu        qc                          CPU, with a warning          CPU
//   cpu        any                         CPU                          CPU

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
/// would change). `frames` is where the raw frames are ("cpu", "cuda", "qc": the backend of
/// the messages' buffers), which with settings.encoder picks the CPU or the GPU encoder (see
/// the table above). `note` says when the settings were not taken as they are; `warn`
/// that settings.encoder asked for the GPU and did not get it.
std::unique_ptr<Encoder> make_image_encoder(
  const Settings & settings, const std::string & encoding, bool lossless,
  const std::string & frames, std::string & why_not, std::string & note, bool & warn);

/// The CPU encoders themselves (for the tests; make_image_encoder picks one).
std::unique_ptr<Encoder> make_jpeg_encoder(int quality, bool turbojpeg);
std::unique_ptr<Encoder> make_png_encoder(int level);
/// Whether this build has libturbojpeg.
bool have_turbojpeg();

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

#endif  // IMAGE_ENCODERS_HPP_
