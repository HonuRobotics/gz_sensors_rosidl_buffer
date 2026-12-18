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
// The GPU JPEG encoder (nvJPEG, part of the CUDA toolkit): built only with cuda_buffer and
// CUDA::nvjpeg (GZ_SENSORS_ROSIDL_BUFFER_HAVE_NVJPEG). It reads the frame where it is, in
// the cuda_buffer of the raw message, and brings back only the JPEG (tens of kB):
//
//   worker thread                                   its CUDA stream
//   -------------                                   ---------------
//   from_input_buffer(frame, stream) ReadHandle --> waits on the frame's producer event
//   event, blocking wait (the frame is ready)
//   nvjpegEncodeImage (rgb8, RGBI) /           -->  colour conversion, DCT, Huffman
//     nvjpegEncodeYUV (mono8, GRAY)                 (or the NVJPG engine: hardware backend)
//   ~ReadHandle                                -->  records the read event (the frame's
//                                                   memory is not reused before it)
//   event, blocking wait (no spinning core)
//   bitstream length (data = NULL), then the bytes into a pinned buffer, wait, copy out
//
// rgb8 goes in as it is (NVJPEG_INPUT_RGBI, rows of `step` bytes) and comes out as a
// standard 4:2:0 JPEG with the true colours, labelled "rgb8; jpeg compressed bgr8" exactly
// as compressed_image_transport labels its own (see image_encoders.hpp). mono8 is a
// grayscale JPEG (NVJPEG_CSS_GRAY, its only plane is the image). mono16 and PNG stay on the
// CPU (nvJPEG only writes 8-bit JPEG).
//
// Backends: rgb8 uses the hardware JPEG engine (NVJPEG_ENC_BACKEND_HARDWARE: NVJPG on an
// integrated GPU, which leaves the GPU's SMs to rendering) where nvJPEG has it, else the
// CUDA backend (desktop GPUs); grayscale is CUDA only. The environment variable
// GZ_SENSORS_ROSIDL_BUFFER_NVJPEG_BACKEND=gpu|hardware forces one (for measurements). If the
// hardware engine refuses a frame, the encoder switches to the CUDA backend once, logged.
//
// Each encoder (one per output) has its own nvJPEG handle, encoder state and parameters,
// CUDA stream, event and pinned buffer: the pool never runs an output's encode()
// concurrently with itself, and different outputs share nothing, so no locking is needed.

#include <cuda_runtime.h>
#include <nvjpeg.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/common/Console.hh>

#include "cuda_buffer/cuda_buffer_api.hpp"
#include "compression/image/image_encoders.hpp"
#include "compression/image/nvjpeg_encoder.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

namespace
{

void cuda_check(cudaError_t err, const char * what)
{
  if (err != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(err));
  }
}

void nvjpeg_check(nvjpegStatus_t st, const char * what)
{
  if (st != NVJPEG_STATUS_SUCCESS) {
    throw std::runtime_error(std::string(what) + ": nvJPEG status " +
            std::to_string(static_cast<int>(st)));
  }
}

const char * backend_name(nvjpegEncBackend_t b)
{
  return b == NVJPEG_ENC_BACKEND_HARDWARE ? "hardware" : "gpu";
}

class NvJpegEncoder : public Encoder
{
public:
  NvJpegEncoder(int quality, const std::string & encoding)
  : quality_(quality), encoding_(encoding)
  {
    try {
      int devices = 0;
      if (cudaGetDeviceCount(&devices) != cudaSuccess || devices == 0) {
        throw std::runtime_error("no CUDA device");
      }
      nvjpeg_check(nvjpegCreateSimple(&handle_), "nvjpegCreateSimple");
      cuda_check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "stream");
      cuda_check(cudaEventCreateWithFlags(&done_, cudaEventBlockingSync |
        cudaEventDisableTiming), "event");
      nvjpeg_check(nvjpegEncoderParamsCreate(handle_, &params_, stream_), "params");
      nvjpeg_check(nvjpegEncoderParamsSetQuality(params_, quality_, stream_), "quality");
      // As OpenCV / libjpeg-turbo write it (the transport's encoder): baseline, standard
      // Huffman tables, 4:2:0 colour.
      nvjpeg_check(nvjpegEncoderParamsSetEncoding(params_, NVJPEG_ENCODING_BASELINE_DCT,
        stream_), "encoding");
      nvjpeg_check(nvjpegEncoderParamsSetOptimizedHuffman(params_, 0, stream_), "huffman");
      nvjpeg_check(nvjpegEncoderParamsSetSamplingFactors(params_,
        gray() ? NVJPEG_CSS_GRAY : NVJPEG_CSS_420, stream_), "sampling");
      // The hardware engine first (colour only: it has no grayscale), then CUDA.
      const char * env = std::getenv("GZ_SENSORS_ROSIDL_BUFFER_NVJPEG_BACKEND");
      const std::string want = env ? env : "";
      if (!gray() && want != "gpu" && make_state(NVJPEG_ENC_BACKEND_HARDWARE)) {
        return;
      }
      if (want == "hardware" && !gray()) {
        gzwarn << "[gz_sensors_rosidl_buffer] GZ_SENSORS_ROSIDL_BUFFER_NVJPEG_BACKEND=hardware"
               << ": nvJPEG has no hardware encoder here, using the CUDA backend\n";
      }
      if (!make_state(NVJPEG_ENC_BACKEND_GPU)) {
        throw std::runtime_error("nvjpegEncoderStateCreateWithBackend failed");
      }
    } catch (...) {
      release();
      throw;
    }
  }

  ~NvJpegEncoder() override
  {
    release();
  }

  std::string describe() const override
  {
    return "jpeg q" + std::to_string(quality_) + ", nvJPEG " + backend_name(backend_) +
           " backend, gpu";
  }

  bool device_input() const override {return true;}

  size_t copied_to_host() const override {return copied_;}

  void encode(const Input & in, std::vector<uint8_t> & out, std::string & format) override
  {
    if (!in.image) {
      throw std::runtime_error("an image encoder got a point cloud");
    }
    const auto & img = *in.image;
    if (img.encoding != encoding_) {
      throw std::runtime_error("nvJPEG encoder for " + encoding_ + " got " + img.encoding);
    }
    const size_t min_step = static_cast<size_t>(img.width) * (gray() ? 1 : 3);
    if (img.step < min_step || static_cast<size_t>(img.step) * img.height > in.size()) {
      throw std::runtime_error("image data smaller than step * height");
    }
    nvjpegStatus_t st = enqueue(in);
    if (st != NVJPEG_STATUS_SUCCESS && backend_ == NVJPEG_ENC_BACKEND_HARDWARE) {
      // The engine has limits of its own (sizes, pitch): the CUDA backend takes any image.
      gzwarn << "[gz_sensors_rosidl_buffer] nvJPEG hardware encoder failed on a " << img.width
             << "x" << img.height << " image (status " << static_cast<int>(st)
             << "): using the CUDA backend for this output\n";
      cuda_check(cudaStreamSynchronize(stream_), "sync");
      nvjpegEncoderStateDestroy(state_);
      state_ = nullptr;
      if (!make_state(NVJPEG_ENC_BACKEND_GPU)) {
        throw std::runtime_error("nvjpegEncoderStateCreateWithBackend(GPU) failed");
      }
      st = enqueue(in);
    }
    nvjpeg_check(st, gray() ? "nvjpegEncodeYUV" : "nvjpegEncodeImage");
    // Wait without spinning (a blocking-sync event), then the length: the hardware backend
    // only knows it once the encode is done, and does not set it when asked with a buffer.
    cuda_check(cudaEventRecord(done_, stream_), "record");
    cuda_check(cudaEventSynchronize(done_), "wait");
    size_t length = 0;
    nvjpeg_check(nvjpegEncodeRetrieveBitstream(handle_, state_, nullptr, &length, stream_),
      "bitstream length");
    if (length > capacity_) {
      if (host_) {
        cudaFreeHost(host_);
        host_ = nullptr;
        capacity_ = 0;
      }
      size_t worst = 0;
      nvjpeg_check(nvjpegEncodeGetBufferSize(handle_, params_, static_cast<int>(img.width),
        static_cast<int>(img.height), &worst), "nvjpegEncodeGetBufferSize");
      const size_t want = std::max(worst, length);
      cuda_check(cudaMallocHost(&host_, want), "cudaMallocHost");
      capacity_ = want;
    }
    nvjpeg_check(nvjpegEncodeRetrieveBitstream(handle_, state_, host_, &length, stream_),
      "bitstream");
    cuda_check(cudaEventRecord(done_, stream_), "record");
    cuda_check(cudaEventSynchronize(done_), "wait");
    out.assign(host_, host_ + length);
    copied_ = length;
    format = gray() ? "mono8; jpeg compressed mono8" : "rgb8; jpeg compressed bgr8";
  }

private:
  bool gray() const {return encoding_ == "mono8";}

  bool make_state(nvjpegEncBackend_t backend)
  {
    if (nvjpegEncoderStateCreateWithBackend(handle_, &state_, backend, stream_) !=
      NVJPEG_STATUS_SUCCESS)
    {
      state_ = nullptr;
      return false;
    }
    backend_ = backend;
    return true;
  }

  /// Puts the encode on the stream, after the frame's producer: the read handle makes the
  /// stream wait on the frame's write event, and records the read event once the encode is
  /// queued, so the frame's memory is not recycled under the encoder.
  nvjpegStatus_t enqueue(const Input & in)
  {
    const auto & img = *in.image;
    auto rh = cuda_buffer_backend::from_input_buffer(in.data(), stream_);
    // Wait for the frame here, sleeping: nvJPEG synchronizes inside the encode call, and with
    // the default schedule that wait spins a core for as long as the GPU takes to get to the
    // frame (behind the render's work: 0.4 ms a 720p frame on an RTX 3080). Then only the
    // encode's own work is left to wait for.
    cuda_check(cudaEventRecord(done_, stream_), "record");
    cuda_check(cudaEventSynchronize(done_), "wait for the frame");
    nvjpegImage_t src{};
    src.channel[0] = const_cast<unsigned char *>(rh.get_ptr());
    src.pitch[0] = img.step;
    if (gray()) {
      return nvjpegEncodeYUV(handle_, state_, params_, &src, NVJPEG_CSS_GRAY,
               static_cast<int>(img.width), static_cast<int>(img.height), stream_);
    }
    return nvjpegEncodeImage(handle_, state_, params_, &src, NVJPEG_INPUT_RGBI,
             static_cast<int>(img.width), static_cast<int>(img.height), stream_);
  }

  void release()
  {
    if (stream_) {
      cudaStreamSynchronize(stream_);
    }
    if (host_) {
      cudaFreeHost(host_);
      host_ = nullptr;
    }
    if (state_) {
      nvjpegEncoderStateDestroy(state_);
      state_ = nullptr;
    }
    if (params_) {
      nvjpegEncoderParamsDestroy(params_);
      params_ = nullptr;
    }
    if (handle_) {
      nvjpegDestroy(handle_);
      handle_ = nullptr;
    }
    if (done_) {
      cudaEventDestroy(done_);
      done_ = nullptr;
    }
    if (stream_) {
      cudaStreamDestroy(stream_);
      stream_ = nullptr;
    }
  }

  int quality_;
  std::string encoding_;
  nvjpegHandle_t handle_ = nullptr;
  nvjpegEncoderState_t state_ = nullptr;
  nvjpegEncoderParams_t params_ = nullptr;
  nvjpegEncBackend_t backend_ = NVJPEG_ENC_BACKEND_GPU;
  cudaStream_t stream_ = nullptr;
  cudaEvent_t done_ = nullptr;
  unsigned char * host_ = nullptr;
  size_t capacity_ = 0;
  size_t copied_ = 0;  // the last bitstream's bytes
};

}  // namespace

bool have_nvjpeg()
{
  return true;
}

std::unique_ptr<Encoder> make_nvjpeg_encoder(
  int quality, const std::string & encoding,
  std::string & why_not)
{
  if (encoding != "rgb8" && encoding != "mono8") {
    why_not = "nvJPEG encodes rgb8 and mono8, not " + encoding;
    return nullptr;
  }
  try {
    return std::make_unique<NvJpegEncoder>(quality, encoding);
  } catch (const std::exception & e) {
    why_not = std::string("nvJPEG: ") + e.what();
    return nullptr;
  }
}

}  // namespace compression
}  // namespace gz_sensors_rosidl_buffer
