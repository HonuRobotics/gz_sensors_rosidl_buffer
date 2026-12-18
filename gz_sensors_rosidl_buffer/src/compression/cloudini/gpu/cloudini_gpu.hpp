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
// The GPU cloudini encoder: the same CompressedPointCloud2 payload as the CPU one
// (cloudini_encoder.hpp: version 6, the same resolutions, <nonfinite>, ZSTD or LZ4), from a
// cloud in CUDA device memory. Only stage 1's output (typically 2 to 6 times smaller than
// the cloud) comes back to the CPU.
//
//   GPU (the encoder's stream)                   CPU (the calling worker thread)
//   ------------------------------------------   -----------------------------------------
//   refine: stats kernel (per float field: inf,
//     any value, fraction, max, gcd), then
//     RefineResolutionsToData's decision (and,
//     rarely, its check of every value)
//   stage 1: one block per chunk of 32768
//     points and stream: quantize, NaN mask
//     (bitmap), raw if +-inf (nonfinite keep),
//     Previous predictor (scan), zigzag varint
//     lengths, prefix sum, scatter; then one
//     block per chunk lays it out: headers,
//     streams, raw / copied columns, integer
//     DeltaVarint sections                    -> the resolutions and the chunks' sizes
//                                                 (one wait); the chunks' bytes: written in
//                                                 mapped host memory by an integrated GPU,
//                                                 else copied back (overlapping)
//                                                 ZSTD level 1 / LZ4 per chunk, cloudini's
//                                                 YAML header (EncodeHeader)
//
// Stage 1 makes the choices of the reference writer its test compares it with, byte for
// byte (v6_mini, on the CPU, in test/compression/cloudini/test_cloudini_gpu.cpp): Previous
// predictor,
// NaN mask when a point has x, y, z NaN, raw geometry when a value cannot be quantized
// (+-inf, |q| >= 2^50), DeltaVarint integer sections, copied columns. cloudini_lib's own
// encoder probes other predictors and integer modes, so its bytes differ, but the decoder
// reads the choices from the stream: both decode to the same values, float(double(q) * res)
// of the same q (exact for raw chunks). Stage 2 stays on the CPU: nvCOMP was 5 to 20 times
// slower than libzstd for clouds of 1 to 30 chunks when it was tried.
//
// Supported layouts: x, y, z the first three fields, FLOAT32, 4-byte aligned (cloudini's V6
// geometry); other fields FLOAT32, INT8 to UINT64, at most kMaxFields. Anything else
// (FLOAT64, a cloud without x, y, z first) is left to the CPU encoder: see supports().

#ifndef COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_HPP_
#define COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_HPP_

#include <cuda_runtime.h>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "compression/cloudini/cloudini_encoder.hpp"
#include "compression/cloudini/gpu/cloudini_gpu_kernels.hpp"

namespace gz_sensors_rosidl_buffer
{

class CloudiniGpuEncoder
{
public:
  /// Where stage 1 is written: kAuto, mapped host memory on an integrated GPU (the
  /// same memory, no copy) and device memory copied back on a discrete one.
  enum class Output {kAuto, kMapped, kCopied};

  /// Creates its CUDA stream (non-blocking) on the current device.
  explicit CloudiniGpuEncoder(
    const CloudiniSettings & settings = {},
    Output output = Output::kAuto);
  ~CloudiniGpuEncoder();
  CloudiniGpuEncoder(const CloudiniGpuEncoder &) = delete;
  CloudiniGpuEncoder & operator=(const CloudiniGpuEncoder &) = delete;

  /// Whether the GPU encodes clouds laid out as `raw` (else why, in `why`).
  static bool supports(const sensor_msgs::msg::PointCloud2 & raw, std::string * why = nullptr);

  /// The stream its work runs on. The caller makes the cloud's memory valid on it (e.g. a
  /// cuda_buffer ReadHandle taken on this stream waits on the producer's event) and keeps
  /// it valid until encode() returns.
  cudaStream_t stream() const {return stream_;}

  /// Encodes the cloud at `device` (raw.point_step * raw.width * raw.height bytes of device
  /// memory laid out as raw.fields; raw.data not read) into `out`, the payload of
  /// CompressedPointCloud2::compressed_data. Blocks the calling thread until done (waiting,
  /// not spinning). Not thread safe: one encoder per output. Throws std::runtime_error.
  void encode(
    const sensor_msgs::msg::PointCloud2 & raw, const void * device, std::vector<uint8_t> & out);
  /// Stage 1 only, per chunk (tests: compared with the reference writer's).
  void stage1(
    const sensor_msgs::msg::PointCloud2 & raw, const void * device,
    std::vector<std::vector<uint8_t>> & chunks);

  /// E.g. "cloudini v6 zstd 0.001 m, nonfinite keep".
  std::string describe() const;
  const CloudiniSettings & settings() const {return settings_;}
  /// The EncodingInfo of the last encode() (resolutions refined to the data).
  const Cloudini::EncodingInfo & last_info() const {return info_;}
  /// Bytes of the last encode() that came from the GPU: stage 1, the sizes and resolutions.
  size_t last_copied() const {return copied_;}

private:
  // Kernels up to stage 1, waits for the resolutions and the chunks' sizes (into info_ and
  // sizes_), queues the copies of the chunks to the host (wait_chunk, chunk); returns sizes_.
  const std::vector<uint32_t> & run(const sensor_msgs::msg::PointCloud2 & raw, const void * dev);
  void wait();
  void wait_chunk(size_t c);
  const uint8_t * chunk(size_t c) const;
  void reserve(uint32_t chunks);

  CloudiniSettings settings_;
  Cloudini::EncodingInfo info_;
  size_t copied_ = 0;
  bool mapped_ = false;          // integrated GPU: stage 1 written in mapped host memory
  cudaStream_t stream_ = nullptr;
  cudaEvent_t done_ = nullptr;
  std::vector<cudaEvent_t> chunk_done_;  // each chunk's copy to host_
  size_t capacity_ = 0;          // bytes per chunk
  uint32_t chunks_ = 0;          // room for this many chunks
  // Device memory: the statistics; the resolutions then the chunks' sizes; the scratch; the
  // chunks (in mapped host memory with mapped_: out_host_).
  cloudini_gpu::FieldStats * dev_stats_ = nullptr;
  uint8_t * dev_meta_ = nullptr;
  uint8_t * dev_scratch_ = nullptr;
  uint8_t * dev_out_ = nullptr;
  // Pinned host memory: dev_meta_'s copy; the chunks, packed (copied) or not (mapped).
  uint8_t * host_meta_ = nullptr;
  uint8_t * out_host_ = nullptr;
  uint8_t * host_ = nullptr;
  size_t host_size_ = 0;
  std::vector<uint32_t> sizes_;
  std::vector<size_t> offsets_;  // of each chunk in host_
  void * zstd_ = nullptr;        // ZSTD_CCtx
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_HPP_
