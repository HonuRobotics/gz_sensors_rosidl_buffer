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
#include "compression/cuda_utils.hpp"

namespace gz_sensors_rosidl_buffer
{

/// The GPU cloudini encoder: stage 1 in CUDA kernels that read the cloud in device memory,
/// stage 2 (ZSTD or LZ4) on the CPU; the format and the decoded values of CloudiniEncoder.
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
  /// Waits for its stream; its memory, events and stream go with the members.
  ~CloudiniGpuEncoder();
  CloudiniGpuEncoder(const CloudiniGpuEncoder &) = delete;
  CloudiniGpuEncoder & operator=(const CloudiniGpuEncoder &) = delete;

  /// Whether the GPU encodes clouds laid out as `raw` (else why, in `why`).
  static bool supports(const sensor_msgs::msg::PointCloud2 & raw, std::string * why = nullptr);

  /// The stream its work runs on. The caller makes the cloud's memory valid on it (e.g. a
  /// cuda_buffer ReadHandle taken on this stream waits on the producer's event) and keeps
  /// it valid until encode() returns.
  cudaStream_t stream() const {return stream_.get();}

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
  /// The settings it was made with.
  const CloudiniSettings & settings() const {return settings_;}
  /// The EncodingInfo of the last encode() (resolutions refined to the data).
  const Cloudini::EncodingInfo & last_info() const {return info_;}
  /// Bytes of the last encode() that came from the GPU: stage 1, the sizes and resolutions.
  size_t last_copied() const {return copied_;}

private:
  // Kernels up to stage 1, waits for the resolutions and the chunks' sizes (into info_ and
  // sizes_), queues the copies of the chunks to the host (wait_chunk, chunk); returns sizes_.
  const std::vector<uint32_t> & run(const sensor_msgs::msg::PointCloud2 & raw, const void * dev);
  // Waits for the kernels (done_); throws if the wait fails.
  void wait();
  // Waits for chunk `c` to be in host memory (nothing to wait for with mapped_).
  void wait_chunk(size_t c);
  // Stage 1's bytes of chunk `c`, in host memory, after wait_chunk(c).
  const uint8_t * chunk(size_t c) const;
  /// (Re)allocates room_ for `chunks` chunks of `capacity` bytes. If it cannot (thrown),
  /// room_ is left empty: of no chunks.
  void reserve(size_t capacity, uint32_t chunks);

  /// The memory of a cloud's chunks: all of it or none.
  struct Room
  {
    size_t capacity = 0;  ///< Bytes per chunk.
    uint32_t chunks = 0;  ///< Room for this many chunks.
    /// Device memory: the resolutions, then the chunks' sizes.
    cuda::DeviceMemory<> meta;
    /// Pinned host memory: the copy of `meta`.
    cuda::HostMemory<> host_meta;
    /// Device memory: stage 1's scratch.
    cuda::DeviceMemory<> scratch;
    /// The chunks, capacity bytes each: device memory or, with mapped_, host memory that
    /// the device addresses too. `out` is the device's address of the one there is.
    cuda::DeviceMemory<> out_device;
    cuda::HostMemory<> out_mapped;
    uint8_t * out = nullptr;
  };

  CloudiniSettings settings_;
  Cloudini::EncodingInfo info_;
  size_t copied_ = 0;
  bool mapped_ = false;          // integrated GPU: stage 1 written in mapped host memory
  // The stream first: it goes last, after what it works on.
  cuda::Stream stream_;
  cuda::Event done_;
  std::vector<cuda::Event> chunk_done_;  // each chunk's copy to host_
  cuda::DeviceMemory<cloudini_gpu::FieldStats> dev_stats_;  // the fields' statistics
  Room room_;
  cuda::HostBuffer host_;        // pinned: the chunks, packed (not with mapped_)
  std::vector<uint32_t> sizes_;
  std::vector<size_t> offsets_;  // of each chunk in host_
  /// Frees the ZSTD_CCtx (declared void here to keep zstd.h out of the header).
  struct FreeZstd
  {
    void operator()(void * context) const;
  };
  std::unique_ptr<void, FreeZstd> zstd_;  // ZSTD_CCtx
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_HPP_
