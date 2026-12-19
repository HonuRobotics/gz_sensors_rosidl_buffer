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

#include "compression/image/image_encoders.hpp"

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_TURBOJPEG
#include <turbojpeg.h>
#endif

#include "compression/image/nvjpeg_encoder.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

namespace
{

/// The image of an input as an OpenCV header over its CPU bytes (no copy).
cv::Mat mat_of(const Input & in, int type)
{
  const auto & img = *in.image;
  const size_t need = static_cast<size_t>(img.step) * img.height;
  if (in.size() < need) {
    throw std::runtime_error("image data smaller than step * height");
  }
  return cv::Mat(static_cast<int>(img.height), static_cast<int>(img.width), type,
           const_cast<uint8_t *>(in.host_bytes().data()), img.step);
}

// Throws if the input is not an image.
void check_image(const Input & in)
{
  if (!in.image) {
    throw std::runtime_error("an image encoder got a point cloud");
  }
}

/// cv::imencode, the transport's encoder.
class JpegCvEncoder : public Encoder
{
public:
  explicit JpegCvEncoder(int quality)
  : quality_(quality) {}

  std::string describe() const override
  {
    return "jpeg q" + std::to_string(quality_) + ", OpenCV, cpu";
  }

  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override
  {
    check_image(in);
    const std::string & enc = in.image->encoding;
    const std::vector<int> params = {cv::IMWRITE_JPEG_QUALITY, quality_};
    if (enc == "rgb8") {
      cv::cvtColor(mat_of(in, CV_8UC3), bgr_, cv::COLOR_RGB2BGR);
      cv::imencode(".jpg", bgr_, out, params);
      format = "rgb8; jpeg compressed bgr8";
    } else if (enc == "mono8") {
      cv::imencode(".jpg", mat_of(in, CV_8UC1), out, params);
      format = "mono8; jpeg compressed mono8";
    } else {
      throw std::runtime_error("jpeg: unsupported encoding " + enc);
    }
  }

private:
  int quality_;
  cv::Mat bgr_;
};

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_TURBOJPEG
/// libturbojpeg straight from the RGB (or gray) rows: the same JPEG as cv::imencode
/// (libjpeg-turbo too: baseline, 4:2:0, standard tables) without the RGB -> BGR pass.
class JpegTurboEncoder : public Encoder
{
public:
  explicit JpegTurboEncoder(int quality)
  : quality_(quality), handle_(tjInitCompress())
  {
    if (!handle_) {
      throw std::runtime_error(std::string("tjInitCompress: ") + tjGetErrorStr());
    }
  }

  ~JpegTurboEncoder() override
  {
    if (buf_) {
      tjFree(buf_);
    }
    tjDestroy(handle_);
  }

  std::string describe() const override
  {
    return "jpeg q" + std::to_string(quality_) + ", libturbojpeg, cpu";
  }

  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override
  {
    check_image(in);
    const auto & img = *in.image;
    int pf, samp;
    if (img.encoding == "rgb8") {
      pf = TJPF_RGB;
      samp = TJSAMP_420;
      format = "rgb8; jpeg compressed bgr8";
    } else if (img.encoding == "mono8") {
      pf = TJPF_GRAY;
      samp = TJSAMP_GRAY;
      format = "mono8; jpeg compressed mono8";
    } else {
      throw std::runtime_error("jpeg: unsupported encoding " + img.encoding);
    }
    if (img.step * img.height > in.size()) {
      throw std::runtime_error("image data smaller than step * height");
    }
    const int w = static_cast<int>(img.width), h = static_cast<int>(img.height);
    // A buffer of the worst-case size, kept: no allocation per frame.
    const unsigned long worst = tjBufSize(w, h, samp);  // NOLINT(runtime/int)
    if (!buf_ || worst > capacity_) {
      if (buf_) {
        tjFree(buf_);
      }
      buf_ = tjAlloc(static_cast<int>(worst));
      capacity_ = worst;
    }
    unsigned long size = capacity_;  // NOLINT(runtime/int)
    const uint8_t * pixels = in.host_bytes().data();
    if (tjCompress2(handle_, pixels, w, static_cast<int>(img.step), h, pf, &buf_, &size,
      samp, quality_, TJFLAG_NOREALLOC) != 0)
    {
      throw std::runtime_error(std::string("tjCompress2: ") + tjGetErrorStr2(handle_));
    }
    out.assign(buf_, buf_ + size);
  }

private:
  int quality_;
  tjhandle handle_;
  unsigned char * buf_ = nullptr;
  unsigned long capacity_ = 0;  // NOLINT(runtime/int)
};
#endif

/// cv::imencode PNG, as the transport: color as BGR, gray (8 or 16 bits) as it is.
class PngEncoder : public Encoder
{
public:
  explicit PngEncoder(int level)
  : level_(level) {}

  std::string describe() const override
  {
    return "png level " + std::to_string(level_) + ", OpenCV, cpu";
  }

  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override
  {
    check_image(in);
    const std::string & enc = in.image->encoding;
    const std::vector<int> params = {cv::IMWRITE_PNG_COMPRESSION, level_};
    if (enc == "rgb8") {
      cv::cvtColor(mat_of(in, CV_8UC3), bgr_, cv::COLOR_RGB2BGR);
      cv::imencode(".png", bgr_, out, params);
      format = "rgb8; png compressed bgr8";
    } else if (enc == "mono8" || enc == "mono16") {
      cv::imencode(".png", mat_of(in, enc == "mono8" ? CV_8UC1 : CV_16UC1), out, params);
      format = enc + "; png compressed ";
    } else {
      throw std::runtime_error("png: unsupported encoding " + enc);
    }
  }

private:
  int level_;
  cv::Mat bgr_;
};

}  // namespace

bool have_turbojpeg()
{
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_TURBOJPEG
  return true;
#else
  return false;
#endif
}

std::unique_ptr<Encoder> make_jpeg_encoder(int quality, bool turbojpeg)
{
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_TURBOJPEG
  if (turbojpeg) {
    return std::make_unique<JpegTurboEncoder>(quality);
  }
#else
  (void)turbojpeg;
#endif
  return std::make_unique<JpegCvEncoder>(quality);
}

std::unique_ptr<Encoder> make_png_encoder(int level)
{
  return std::make_unique<PngEncoder>(level);
}

#ifndef GZ_SENSORS_ROSIDL_BUFFER_HAVE_NVJPEG
bool have_nvjpeg()
{
  return false;
}

std::unique_ptr<Encoder> make_nvjpeg_encoder(int, const std::string &, std::string & why_not)
{
  why_not = "this build has no nvJPEG (it needs cuda_buffer and CUDA::nvjpeg)";
  return nullptr;
}
#endif

std::unique_ptr<Encoder> make_image_encoder(
  const Settings & settings, const std::string & encoding, bool lossless,
  Storage frames, std::string & why_not, std::string & note, bool & warn)
{
  warn = false;
  auto add_note = [&note](const std::string & n) {
      note += (note.empty() ? "" : "; ") + n;
    };
  if (encoding != "rgb8" && encoding != "mono8" && encoding != "mono16") {
    why_not = "the compressed transport has no lossless format for " + encoding +
      " (compressedDepth is not supported)";
    return nullptr;
  }
  if (settings.format == "png" || lossless || encoding == "mono16") {
    if (settings.format == "jpeg") {
      add_note(std::string("png: ") +
        (encoding == "mono16" ? "mono16 is PNG only" : "a data image (JPEG would change it)"));
    }
    if (settings.encoder == "gpu") {
      add_note("PNG has no GPU encoder: the CPU one");
    }
    return make_png_encoder(settings.png_level);
  }
  // JPEG of rgb8 or mono8: nvJPEG when asked (gpu) or when the frames are on an NVIDIA GPU
  // already (auto), so only the JPEG comes back to the CPU.
  const bool gpu_wanted = settings.encoder == "gpu" ||
    (settings.encoder == "auto" && frames == Storage::kCuda);
  if (gpu_wanted) {
    std::string why;
    if (frames == Storage::kQc) {
      why = "nvJPEG does not read qc buffers";
    } else if (auto e = make_nvjpeg_encoder(settings.jpeg_quality, encoding, why)) {
      if (frames == Storage::kCpu) {
        add_note("each frame is uploaded to the GPU first");
      }
      return e;
    }
    warn = settings.encoder == "gpu";
    add_note(why + ": the CPU encoder");
  }
  return make_jpeg_encoder(settings.jpeg_quality, true);
}

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer
