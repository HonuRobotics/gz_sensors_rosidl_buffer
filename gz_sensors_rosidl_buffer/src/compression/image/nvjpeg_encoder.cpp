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
//   bitstream length (data = NULL), then the bytes
//     into device memory (RetrieveBitstreamDevice) -->  the bitstream
//   cudaMemcpyAsync to a pinned buffer          -->  the copy
//   event, blocking wait, copy out
//
// The bitstream goes through device memory because, on NVIDIA Thor (CUDA 13.1, nvJPEG
// 13.0.3), nvjpegEncodeRetrieveBitstream into host memory sometimes leaves the hardware
// backend's last two bytes, the JPEG's end of image marker (FF D9), unwritten: the length
// counts them, the buffer keeps what it had there (a JPEG that decoders read wrong: 19 to
// 25 dB instead of 38). Seen in up to a third of the frames after the engine sat idle for
// 5 ms; the device copy of the same bitstream always has the marker.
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
#include <type_traits>
#include <vector>

#include <gz/common/Console.hh>

#include "cuda_buffer/cuda_buffer_api.hpp"
#include "compression/cuda_utils.hpp"
#include "compression/image/image_encoders.hpp"
#include "compression/image/nvjpeg_encoder.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace compression
{

namespace
{

// Throws, naming `what`, unless an nvJPEG call succeeded.
void nvjpeg_check(nvjpegStatus_t st, const char * what)
{
  if (st != NVJPEG_STATUS_SUCCESS) {
    throw std::runtime_error(std::string(what) + ": nvJPEG status " +
            std::to_string(static_cast<int>(st)));
  }
}

// An encoder backend's name, for the logs.
const char * backend_name(nvjpegEncBackend_t b)
{
  return b == NVJPEG_ENC_BACKEND_HARDWARE ? "hardware" : "gpu";
}

/// What gives nvJPEG's objects back to it (see cuda::Release).
struct NvJpegRelease
{
  void operator()(nvjpegHandle_t handle) const {nvjpegDestroy(handle);}
  void operator()(nvjpegEncoderParams_t params) const {nvjpegEncoderParamsDestroy(params);}
  void operator()(nvjpegEncoderState_t state) const {nvjpegEncoderStateDestroy(state);}
};
// The owners of nvJPEG's handle, encoder parameters and encoder state.
using NvJpegHandle = std::unique_ptr<std::remove_pointer_t<nvjpegHandle_t>, NvJpegRelease>;
using NvJpegParams =
  std::unique_ptr<std::remove_pointer_t<nvjpegEncoderParams_t>, NvJpegRelease>;
using NvJpegState = std::unique_ptr<std::remove_pointer_t<nvjpegEncoderState_t>, NvJpegRelease>;

/// JPEG with nvJPEG, from the image's cuda buffer: only the JPEG comes to the CPU.
class NvJpegEncoder : public Encoder
{
public:
  /// Throws if there is no CUDA device or nvJPEG cannot be set up; what was made until
  /// then goes with the members.
  NvJpegEncoder(int quality, const std::string & encoding)
  : quality_(quality), encoding_(encoding)
  {
    int devices = 0;
    if (cudaGetDeviceCount(&devices) != cudaSuccess || devices == 0) {
      throw std::runtime_error("no CUDA device");
    }
    nvjpegHandle_t handle = nullptr;
    nvjpeg_check(nvjpegCreateSimple(&handle), "nvjpegCreateSimple");
    handle_.reset(handle);
    stream_ = cuda::make_stream("stream");
    done_ = cuda::make_event("event");
    nvjpegEncoderParams_t params = nullptr;
    nvjpeg_check(nvjpegEncoderParamsCreate(handle_.get(), &params, stream()), "params");
    params_.reset(params);
    nvjpeg_check(nvjpegEncoderParamsSetQuality(params, quality_, stream()), "quality");
    // As OpenCV / libjpeg-turbo write it (the transport's encoder): baseline, standard
    // Huffman tables, 4:2:0 colour.
    nvjpeg_check(nvjpegEncoderParamsSetEncoding(params, NVJPEG_ENCODING_BASELINE_DCT,
      stream()), "encoding");
    nvjpeg_check(nvjpegEncoderParamsSetOptimizedHuffman(params, 0, stream()), "huffman");
    nvjpeg_check(nvjpegEncoderParamsSetSamplingFactors(params,
      gray() ? NVJPEG_CSS_GRAY : NVJPEG_CSS_420, stream()), "sampling");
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
  }

  ~NvJpegEncoder() override
  {
    // An encode whose wait failed may still be queued: the members go after it.
    cudaStreamSynchronize(stream());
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
      cuda_check(cudaStreamSynchronize(stream()), "sync");
      state_.reset();
      if (!make_state(NVJPEG_ENC_BACKEND_GPU)) {
        throw std::runtime_error("nvjpegEncoderStateCreateWithBackend(GPU) failed");
      }
      st = enqueue(in);
    }
    nvjpeg_check(st, gray() ? "nvjpegEncodeYUV" : "nvjpegEncodeImage");
    // Wait without spinning (a blocking-sync event), then the length: the hardware backend
    // only knows it once the encode is done, and does not set it when asked with a buffer.
    wait("wait");
    size_t length = 0;
    nvjpeg_check(nvjpegEncodeRetrieveBitstream(handle_.get(), state_.get(), nullptr, &length,
      stream()), "bitstream length");
    if (length > host_.capacity() || length > device_capacity_) {
      size_t worst = 0;
      nvjpeg_check(nvjpegEncodeGetBufferSize(handle_.get(), params_.get(),
        static_cast<int>(img.width), static_cast<int>(img.height), &worst),
        "nvjpegEncodeGetBufferSize");
      const size_t size = std::max(worst, length);
      if (length > host_.capacity()) {
        host_.reallocate(size);
      }
      if (length > device_capacity_) {
        device_capacity_ = 0;
        device_.reset();
        device_ = cuda::device_memory<uint8_t>(size, "cudaMalloc (bitstream)");
        device_capacity_ = size;
      }
    }
    // Into device memory, then to the CPU (see the top of this file).
    nvjpeg_check(nvjpegEncodeRetrieveBitstreamDevice(handle_.get(), state_.get(), device_.get(),
      &length, stream()), "bitstream");
    cuda_check(cudaMemcpyAsync(host_.get(), device_.get(), length, cudaMemcpyDeviceToHost,
      stream()), "bitstream copy");
    wait("wait");
    out.assign(host_.get(), host_.get() + length);
    copied_ = length;
    format = gray() ? "mono8; jpeg compressed mono8" : "rgb8; jpeg compressed bgr8";
  }

private:
  bool gray() const {return encoding_ == "mono8";}

  // The encoder state of a backend; false if nvJPEG does not have it here.
  bool make_state(nvjpegEncBackend_t backend)
  {
    nvjpegEncoderState_t state = nullptr;
    if (nvjpegEncoderStateCreateWithBackend(handle_.get(), &state, backend, stream()) !=
      NVJPEG_STATUS_SUCCESS)
    {
      return false;
    }
    state_.reset(state);
    backend_ = backend;
    return true;
  }

  /// Puts the encode on the stream, after the frame's producer: the read handle makes the
  /// stream wait on the frame's write event, and records the read event once the encode is
  /// queued, so the frame's memory is not recycled under the encoder.
  nvjpegStatus_t enqueue(const Input & in)
  {
    const auto & img = *in.image;
    auto rh = cuda_buffer_backend::from_input_buffer(in.data(), stream());
    // Wait for the frame here, sleeping: nvJPEG synchronizes inside the encode call, and with
    // the default schedule that wait spins a core for as long as the GPU takes to get to the
    // frame (behind the render's work: 0.4 ms a 720p frame on an RTX 3080). Then only the
    // encode's own work is left to wait for.
    wait("wait for the frame");
    nvjpegImage_t src{};
    src.channel[0] = const_cast<unsigned char *>(rh.get_ptr());
    src.pitch[0] = img.step;
    if (gray()) {
      return nvjpegEncodeYUV(handle_.get(), state_.get(), params_.get(), &src, NVJPEG_CSS_GRAY,
               static_cast<int>(img.width), static_cast<int>(img.height), stream());
    }
    return nvjpegEncodeImage(handle_.get(), state_.get(), params_.get(), &src, NVJPEG_INPUT_RGBI,
             static_cast<int>(img.width), static_cast<int>(img.height), stream());
  }

  cudaStream_t stream() const {return stream_.get();}

  /// Waits for what is queued on the stream, sleeping (a blocking event).
  void wait(const char * what)
  {
    cuda_check(cudaEventRecord(done_.get(), stream()), "record");
    cuda_check(cudaEventSynchronize(done_.get()), what);
  }

  int quality_;
  std::string encoding_;
  nvjpegEncBackend_t backend_ = NVJPEG_ENC_BACKEND_GPU;
  // In the order they are made in, so that each goes before what it was made with: the
  // pinned buffer and the encoder's state first, the stream and the handle last.
  NvJpegHandle handle_;
  cuda::Stream stream_;
  cuda::Event done_;
  NvJpegParams params_;
  NvJpegState state_;
  cuda::HostBuffer host_;  // the bitstream
  cuda::DeviceMemory<uint8_t> device_;  // the bitstream, first
  size_t device_capacity_ = 0;  // of device_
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
