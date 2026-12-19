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
// The CUDA kernels of the GPU cloudini encoder (cloudini_gpu.hpp), behind a plain C++
// interface so that only cloudini_gpu_kernels.cu is compiled by nvcc.

#ifndef COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_KERNELS_HPP_
#define COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_KERNELS_HPP_

#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>

namespace gz_sensors_rosidl_buffer
{
namespace cloudini_gpu
{

/// cloudini's points per chunk (Cloudini::detail::kPointsPerChunk).
constexpr uint32_t kChunkPoints = 32768;
constexpr int kMaxFields = 16;

/// How a field is written in a V6 chunk.
enum class Kind : uint8_t
{
  kGeometry,     // x, y, z (fields 0 to 2): the geometry section
  kFloatColumn,  // another FLOAT32 field with a resolution: a float column
  kCopy,         // FLOAT32 without resolution (packed colors), INT8, UINT8: the bytes
  kInteger,      // INT16 to UINT64: a V5 DeltaVarint section
};

/// A field of the points as the kernels encode it.
struct Field
{
  uint32_t offset = 0;      // bytes, in the point
  Kind kind = Kind::kCopy;
  uint8_t size = 4;         // bytes
  bool is_signed = false;   // integers
  float resolution = 0;     // kGeometry, kFloatColumn
  float inv_f = 0;          // 1.0f / resolution (float quantization)
  double inv_d = 0;         // 1.0 / double(resolution) (double quantization)
};

/// The cloud as the kernels read it. Float fields must be 4-byte aligned in the points.
struct Layout
{
  const uint8_t * points = nullptr;  // device memory
  uint32_t point_step = 0;
  uint32_t count = 0;                // points
  uint32_t fields = 0;
  bool nonfinite_nan = false;        // +-inf of the kGeometry / kFloatColumn fields as NaN
  Field field[kMaxFields];
};

/// What RefineResolutionsToData needs to know of a float field, reduced on the GPU.
struct FieldStats
{
  uint32_t any_inf;       // a non-NaN, non-finite value
  uint32_t any_value;     // a non-NaN value
  uint32_t any_fraction;  // a finite value that is not an integer
  uint32_t any_huge;      // |round(v / res)| >= 9e15
  uint32_t max_abs_bits;  // the largest |v| (finite, not huge), as float bits
  uint32_t pad;
  uint64_t max_quantized;  // the largest |round(v / res)| (finite, not huge)
  uint64_t gcd;            // their greatest common divisor
};

/// Bytes of device memory a chunk of `n` points may take in stage 1 (its output, and as
/// much again of scratch).
size_t chunk_capacity(const Layout & layout, uint32_t n);

/// The resolutions of the fields, refined to the data on the GPU (see launch_refine); stage
/// 1 quantizes with them. In device memory: the host reads `res` with the chunks' sizes.
struct Resolutions
{
  float res[kMaxFields];
  float inv_f[kMaxFields];      // 1.0f / res
  double inv_d[kMaxFields];     // 1.0 / double(res)
  // A refined grid whose worst error is checked on every value (rare):
  float candidate[kMaxFields];
  double limit[kMaxFields];
  uint32_t check[kMaxFields];
  uint32_t over[kMaxFields];    // a value decodes further than `limit` with `candidate`
};

/// RefineResolutionsToData (cloudini_lib), on the GPU, without a round trip to the host:
/// reduces every kGeometry / kFloatColumn field into `stats` (kMaxFields slots of device
/// memory: whether it has +-inf, any value, a fraction, values beyond 9e15 steps; the
/// largest value and step; the gcd of the steps), then decides each field's resolution as
/// cloudini_lib's refinedResolution does (with its check of every value when the cheap
/// bound does not hold) into `out`. The other fields keep layout's resolution (none).
void launch_refine(
  const Layout & layout, FieldStats * stats, Resolutions * out, cudaStream_t stream);

/// Stage 1 of every chunk of the cloud, cloudini version 6 with the choices of the
/// reference writer (see cloudini_gpu.hpp): chunk c into out + c * capacity (scratch + c *
/// capacity its work area), its size into sizes[c].
/// `res`: the resolutions to quantize with (launch_refine's).
void launch_stage1(
  const Layout & layout, const Resolutions * res, uint8_t * out, uint8_t * scratch,
  size_t capacity, uint32_t * sizes, cudaStream_t stream);

}  // namespace cloudini_gpu
}  // namespace gz_sensors_rosidl_buffer

#endif  // COMPRESSION__CLOUDINI__GPU__CLOUDINI_GPU_KERNELS_HPP_
