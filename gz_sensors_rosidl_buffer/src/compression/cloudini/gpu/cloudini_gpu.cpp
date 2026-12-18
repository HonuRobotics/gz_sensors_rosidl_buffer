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

#include "compression/cloudini/gpu/cloudini_gpu.hpp"

#include <lz4.h>
#include <zstd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

namespace
{

using cloudini_gpu::Kind;

void check(cudaError_t e, const char * what)
{
  if (e != cudaSuccess) {
    throw std::runtime_error(std::string("cloudini gpu: ") + what + ": " + cudaGetErrorString(e));
  }
}

template<typename T>
void grow_host(T * & ptr, size_t & capacity, size_t count)
{
  if (count <= capacity) {
    return;
  }
  if (ptr) {
    cudaFreeHost(ptr);
    ptr = nullptr;
  }
  capacity = count + count / 4;
  check(cudaMallocHost(reinterpret_cast<void **>(&ptr), capacity * sizeof(T)), "cudaMallocHost");
}

bool is_integer(uint8_t type)
{
  using sensor_msgs::msg::PointField;
  return type == PointField::INT16 || type == PointField::UINT16 ||
         type == PointField::INT32 || type == PointField::UINT32 ||
         type == 9 || type == 10;  // INT64, UINT64 (newer PointField constants)
}

uint8_t size_of(uint8_t type)
{
  using sensor_msgs::msg::PointField;
  switch (type) {
    case PointField::INT8: case PointField::UINT8: return 1;
    case PointField::INT16: case PointField::UINT16: return 2;
    case PointField::INT32: case PointField::UINT32: case PointField::FLOAT32: return 4;
    default: return 8;
  }
}

// cloudini's V6 resolutions: 0 < res < 1e18.
bool v6_resolution(const std::optional<float> & r)
{
  return r && *r > 0.0f && *r < 1e18f;
}

void set_resolution(cloudini_gpu::Field & f, float res)
{
  f.resolution = res;
  f.inv_f = 1.0f / res;
  f.inv_d = 1.0 / static_cast<double>(res);
}

}  // namespace

CloudiniGpuEncoder::CloudiniGpuEncoder(const CloudiniSettings & settings, Output output)
: settings_(settings)
{
  int device = 0;
  cudaDeviceProp prop{};
  check(cudaGetDevice(&device), "cudaGetDevice");
  check(cudaGetDeviceProperties(&prop, device), "cudaGetDeviceProperties");
  // An integrated GPU shares the memory: it writes stage 1 where the CPU reads it.
  mapped_ = prop.canMapHostMemory &&
    (output == Output::kMapped || (output == Output::kAuto && prop.integrated));
  check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "cudaStreamCreate");
  // Waited on by the worker thread: blocking, so that the wait is not CPU time.
  check(cudaEventCreateWithFlags(&done_, cudaEventBlockingSync | cudaEventDisableTiming),
    "cudaEventCreate");
  check(cudaMalloc(&dev_stats_, sizeof(cloudini_gpu::FieldStats) * cloudini_gpu::kMaxFields),
    "cudaMalloc");
  zstd_ = ZSTD_createCCtx();
}

CloudiniGpuEncoder::~CloudiniGpuEncoder()
{
  if (stream_) {
    cudaStreamSynchronize(stream_);
  }
  cudaFree(dev_stats_);
  cudaFree(dev_meta_);
  cudaFree(dev_scratch_);
  if (!mapped_) {
    cudaFree(dev_out_);  // else out_host_'s device address
  }
  cudaFreeHost(host_meta_);
  cudaFreeHost(out_host_);
  cudaFreeHost(host_);
  if (done_) {
    cudaEventDestroy(done_);
  }
  for (cudaEvent_t e : chunk_done_) {
    cudaEventDestroy(e);
  }
  if (stream_) {
    cudaStreamDestroy(stream_);
  }
  ZSTD_freeCCtx(static_cast<ZSTD_CCtx *>(zstd_));
}

std::string CloudiniGpuEncoder::describe() const
{
  return CloudiniEncoder(settings_).describe();
}

bool CloudiniGpuEncoder::supports(const sensor_msgs::msg::PointCloud2 & raw, std::string * why)
{
  auto no = [why](const std::string & reason) {
      if (why) {
        *why = reason;
      }
      return false;
    };
  using sensor_msgs::msg::PointField;
  if (raw.fields.size() < 3 || raw.fields.size() > size_t(cloudini_gpu::kMaxFields)) {
    return no("from 3 to " + std::to_string(cloudini_gpu::kMaxFields) + " fields");
  }
  if (raw.point_step % 4 != 0) {
    return no("point_step not a multiple of 4");
  }
  if (uint64_t(raw.width) * raw.height > std::numeric_limits<uint32_t>::max()) {
    return no("too many points");
  }
  const auto info = CloudiniEncoder::encoding_info(raw, CloudiniSettings());
  for (size_t k = 0; k < raw.fields.size(); ++k) {
    const auto & f = raw.fields[k];
    if (f.count > 1) {
      return no("field " + f.name + " has count > 1");
    }
    if (f.datatype < PointField::INT8 || f.datatype > 10 || f.datatype == PointField::FLOAT64) {
      return no("field " + f.name + " of type " + std::to_string(f.datatype));
    }
    if (f.offset + size_of(f.datatype) > raw.point_step) {
      return no("field " + f.name + " beyond point_step");
    }
    if (f.datatype == PointField::FLOAT32 && f.offset % 4 != 0) {
      return no("field " + f.name + " not 4-byte aligned");
    }
    if (k < 3 && (f.datatype != PointField::FLOAT32 || !info.fields[k].resolution)) {
      return no("the first three fields are not x, y, z FLOAT32 (cloudini's V6 geometry)");
    }
  }
  return true;
}

void CloudiniGpuEncoder::wait()
{
  check(cudaEventRecord(done_, stream_), "cudaEventRecord");
  check(cudaEventSynchronize(done_), "cudaEventSynchronize");
}

void CloudiniGpuEncoder::wait_chunk(size_t c)
{
  if (!mapped_) {
    check(cudaEventSynchronize(chunk_done_[c]), "cudaEventSynchronize");
  }
}

const uint8_t * CloudiniGpuEncoder::chunk(size_t c) const
{
  return mapped_ ? out_host_ + c * capacity_ : host_ + offsets_[c];
}

// (Re)allocates the room of `chunks` chunks of capacity_ bytes: on the first cloud and when
// the clouds' size or layout change (an output's do not).
void CloudiniGpuEncoder::reserve(uint32_t chunks)
{
  check(cudaStreamSynchronize(stream_), "cudaStreamSynchronize");
  cudaFree(dev_meta_);
  cudaFree(dev_scratch_);
  if (!mapped_) {
    cudaFree(dev_out_);  // else out_host_'s device address
  }
  cudaFreeHost(host_meta_);
  cudaFreeHost(out_host_);
  dev_meta_ = dev_scratch_ = dev_out_ = host_meta_ = out_host_ = nullptr;
  chunks_ = chunks;
  const size_t meta = sizeof(cloudini_gpu::Resolutions) + sizeof(uint32_t) * chunks_;
  check(cudaMalloc(&dev_meta_, meta), "cudaMalloc");
  check(cudaMallocHost(&host_meta_, meta), "cudaMallocHost");
  check(cudaMalloc(&dev_scratch_, capacity_ * chunks_), "cudaMalloc");
  if (mapped_) {
    check(cudaHostAlloc(&out_host_, capacity_ * chunks_, cudaHostAllocMapped), "cudaHostAlloc");
    check(cudaHostGetDevicePointer(reinterpret_cast<void **>(&dev_out_), out_host_, 0),
      "cudaHostGetDevicePointer");
  } else {
    check(cudaMalloc(&dev_out_, capacity_ * chunks_), "cudaMalloc");
  }
}

const std::vector<uint32_t> & CloudiniGpuEncoder::run(
  const sensor_msgs::msg::PointCloud2 & raw, const void * device)
{
  std::string why;
  if (!supports(raw, &why)) {
    throw std::runtime_error("cloudini gpu: unsupported cloud: " + why);
  }
  copied_ = 0;
  // An error another user of this thread left behind would be taken for a launch's.
  cudaGetLastError();
  info_ = CloudiniEncoder::encoding_info(raw, settings_);
  cloudini_gpu::Layout l;
  l.points = static_cast<const uint8_t *>(device);
  l.point_step = raw.point_step;
  l.count = raw.width * raw.height;
  l.fields = static_cast<uint32_t>(raw.fields.size());
  l.nonfinite_nan = settings_.nonfinite_nan;
  for (uint32_t k = 0; k < l.fields; ++k) {
    const auto & rf = raw.fields[k];
    cloudini_gpu::Field & f = l.field[k];
    f.offset = rf.offset;
    f.size = size_of(rf.datatype);
    f.is_signed = rf.datatype == sensor_msgs::msg::PointField::INT8 ||
      rf.datatype == sensor_msgs::msg::PointField::INT16 ||
      rf.datatype == sensor_msgs::msg::PointField::INT32 || rf.datatype == 9;
    const auto & res = info_.fields[k].resolution;
    if (k < 3) {
      f.kind = Kind::kGeometry;
    } else if (is_integer(rf.datatype)) {
      f.kind = Kind::kInteger;
    } else if (rf.datatype == sensor_msgs::msg::PointField::FLOAT32 && v6_resolution(res)) {
      f.kind = Kind::kFloatColumn;
    } else {
      f.kind = Kind::kCopy;
    }
    if (f.kind == Kind::kGeometry || f.kind == Kind::kFloatColumn) {
      set_resolution(f, *res);
    }
  }
  const uint32_t chunks = (l.count + cloudini_gpu::kChunkPoints - 1) / cloudini_gpu::kChunkPoints;
  sizes_.assign(chunks, 0);
  if (chunks == 0) {
    return sizes_;
  }
  const size_t capacity =
    cloudini_gpu::chunk_capacity(l, std::min(l.count, cloudini_gpu::kChunkPoints));
  if (capacity != capacity_ || chunks > chunks_) {
    capacity_ = capacity;
    reserve(chunks);
  }

  // Everything queued at once: the resolutions, stage 1, the copy of the resolutions and
  // sizes; one wait.
  auto * res = reinterpret_cast<cloudini_gpu::Resolutions *>(dev_meta_);
  auto * sizes = reinterpret_cast<uint32_t *>(dev_meta_ + sizeof(cloudini_gpu::Resolutions));
  cloudini_gpu::launch_refine(l, dev_stats_, res, stream_);
  cloudini_gpu::launch_stage1(l, res, dev_out_, dev_scratch_, capacity_, sizes, stream_);
  const size_t meta = sizeof(cloudini_gpu::Resolutions) + sizeof(uint32_t) * chunks;
  check(cudaMemcpyAsync(host_meta_, dev_meta_, meta, cudaMemcpyDeviceToHost, stream_), "meta");
  wait();
  copied_ += meta;

  const auto * host_res = reinterpret_cast<const cloudini_gpu::Resolutions *>(host_meta_);
  for (uint32_t k = 0; k < l.fields; ++k) {
    if (l.field[k].kind == Kind::kGeometry || l.field[k].kind == Kind::kFloatColumn) {
      info_.fields[k].resolution = host_res->res[k];
      if (!v6_resolution(info_.fields[k].resolution)) {
        throw std::runtime_error(
                "field " + info_.fields[k].name + ": resolution out of V6's range");
      }
    }
  }
  const auto * host_sizes =
    reinterpret_cast<const uint32_t *>(host_meta_ + sizeof(cloudini_gpu::Resolutions));
  offsets_.assign(chunks, 0);
  size_t total = 0;
  for (uint32_t c = 0; c < chunks; ++c) {
    sizes_[c] = host_sizes[c];
    if (sizes_[c] > capacity_) {
      throw std::runtime_error("cloudini gpu: stage 1 overflowed its chunk");
    }
    offsets_[c] = total;
    total += sizes_[c];
  }
  copied_ += total;
  if (mapped_) {
    return sizes_;  // already in host memory
  }
  // Only what stage 1 wrote comes back; one event per chunk: stage 2 starts on the first
  // chunks while the others copy.
  grow_host(host_, host_size_, total);
  while (chunk_done_.size() < chunks) {
    cudaEvent_t e;
    check(cudaEventCreateWithFlags(&e, cudaEventBlockingSync | cudaEventDisableTiming),
      "cudaEventCreate");
    chunk_done_.push_back(e);
  }
  for (uint32_t c = 0; c < chunks; ++c) {
    check(cudaMemcpyAsync(host_ + offsets_[c], dev_out_ + c * capacity_, sizes_[c],
      cudaMemcpyDeviceToHost, stream_), "chunks");
    check(cudaEventRecord(chunk_done_[c], stream_), "cudaEventRecord");
  }
  return sizes_;
}

void CloudiniGpuEncoder::stage1(
  const sensor_msgs::msg::PointCloud2 & raw, const void * device,
  std::vector<std::vector<uint8_t>> & chunks)
{
  const auto & sizes = run(raw, device);
  chunks.resize(sizes.size());
  for (size_t c = 0; c < sizes.size(); ++c) {
    wait_chunk(c);
    chunks[c].assign(chunk(c), chunk(c) + sizes[c]);
  }
}

void CloudiniGpuEncoder::encode(
  const sensor_msgs::msg::PointCloud2 & raw, const void * device, std::vector<uint8_t> & out)
{
  const auto & sizes = run(raw, device);
  // Stage 2 on the CPU, one ZSTD frame (level 1, as cloudini) or one LZ4 block per chunk,
  // each after its u32 size; cloudini's header first.
  Cloudini::EncodeHeader(info_, out);
  size_t bound = out.size();
  for (uint32_t s : sizes) {
    bound += 4 + (settings_.lz4 ? static_cast<size_t>(LZ4_compressBound(static_cast<int>(s))) :
      ZSTD_compressBound(s));
  }
  size_t pos = out.size();
  out.resize(bound);
  for (size_t c = 0; c < sizes.size(); ++c) {
    wait_chunk(c);
    const uint8_t * src = chunk(c);
    uint8_t * dst = out.data() + pos + 4;
    size_t n;
    if (settings_.lz4) {
      const int r = LZ4_compress_default(reinterpret_cast<const char *>(src),
          reinterpret_cast<char *>(dst), static_cast<int>(sizes[c]),
          LZ4_compressBound(static_cast<int>(sizes[c])));
      if (r <= 0) {
        throw std::runtime_error("cloudini gpu: LZ4_compress_default failed");
      }
      n = static_cast<size_t>(r);
    } else {
      n = ZSTD_compressCCtx(static_cast<ZSTD_CCtx *>(zstd_), dst, ZSTD_compressBound(sizes[c]),
          src, sizes[c], 1);
      if (ZSTD_isError(n)) {
        throw std::runtime_error(std::string("cloudini gpu: ZSTD: ") + ZSTD_getErrorName(n));
      }
    }
    const uint32_t size32 = static_cast<uint32_t>(n);
    std::memcpy(out.data() + pos, &size32, 4);  // little endian, as cloudini (x86, arm64)
    pos += 4 + n;
  }
  out.resize(pos);
}

}  // namespace gz_sensors_rosidl_buffer
