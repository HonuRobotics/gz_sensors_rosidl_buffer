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
#include <utility>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

namespace
{

using cloudini_gpu::Kind;

// Whether a PointField datatype is an integer of 2 bytes or more (a DeltaVarint section).
bool is_integer(uint8_t type)
{
  using sensor_msgs::msg::PointField;
  return type == PointField::INT16 || type == PointField::UINT16 ||
         type == PointField::INT32 || type == PointField::UINT32 ||
         type == 9 || type == 10;  // INT64, UINT64 (newer PointField constants)
}

// The bytes of a PointField datatype.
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

// A field's resolution, with the inverses the kernels multiply by.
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
  cuda_check(cudaGetDevice(&device), "cloudini gpu: cudaGetDevice");
  cuda_check(cudaGetDeviceProperties(&prop, device), "cloudini gpu: cudaGetDeviceProperties");
  // An integrated GPU shares the memory: it writes stage 1 where the CPU reads it.
  mapped_ = prop.canMapHostMemory &&
    (output == Output::kMapped || (output == Output::kAuto && prop.integrated));
  stream_ = cuda::make_stream("cloudini gpu: cudaStreamCreate");
  // Waited on by the worker thread: blocking, so that the wait is not CPU time.
  done_ = cuda::make_event("cloudini gpu: cudaEventCreate");
  dev_stats_ = cuda::device_memory<cloudini_gpu::FieldStats>(
    sizeof(cloudini_gpu::FieldStats) * cloudini_gpu::kMaxFields, "cloudini gpu: cudaMalloc");
  zstd_.reset(ZSTD_createCCtx());
  if (!zstd_) {
    throw std::runtime_error("cloudini gpu: ZSTD_createCCtx failed (out of memory)");
  }
}

CloudiniGpuEncoder::~CloudiniGpuEncoder()
{
  // Work that an encode which threw left queued does not outlive its memory.
  cudaStreamSynchronize(stream_.get());
}

void CloudiniGpuEncoder::FreeZstd::operator()(void * context) const
{
  ZSTD_freeCCtx(static_cast<ZSTD_CCtx *>(context));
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
  cuda_check(cudaEventRecord(done_.get(), stream_.get()), "cloudini gpu: cudaEventRecord");
  cuda_check(cudaEventSynchronize(done_.get()), "cloudini gpu: cudaEventSynchronize");
}

void CloudiniGpuEncoder::wait_chunk(size_t c)
{
  if (!mapped_) {
    cuda_check(cudaEventSynchronize(chunk_done_[c].get()), "cloudini gpu: cudaEventSynchronize");
  }
}

const uint8_t * CloudiniGpuEncoder::chunk(size_t c) const
{
  return mapped_ ? room_.out_mapped.get() + c * room_.capacity : host_.get() + offsets_[c];
}

// On the first cloud and when the clouds' size or layout change (an output's do not). The
// old room goes first, so that both are never held at once; the new one is room_ only when
// all of it is there.
void CloudiniGpuEncoder::reserve(size_t capacity, uint32_t chunks)
{
  cuda_check(cudaStreamSynchronize(stream_.get()), "cloudini gpu: cudaStreamSynchronize");
  room_ = Room();
  Room room;
  const size_t meta = sizeof(cloudini_gpu::Resolutions) + sizeof(uint32_t) * chunks;
  room.meta = cuda::device_memory<>(meta, "cloudini gpu: cudaMalloc");
  room.host_meta = cuda::host_memory<>(meta, "cloudini gpu: cudaMallocHost");
  room.scratch = cuda::device_memory<>(capacity * chunks, "cloudini gpu: cudaMalloc");
  if (mapped_) {
    room.out_mapped = cuda::host_memory<>(capacity * chunks, "cloudini gpu: cudaHostAlloc",
        cudaHostAllocMapped);
    void * out = nullptr;
    cuda_check(cudaHostGetDevicePointer(&out, room.out_mapped.get(), 0),
      "cloudini gpu: cudaHostGetDevicePointer");
    room.out = static_cast<uint8_t *>(out);
  } else {
    room.out_device = cuda::device_memory<>(capacity * chunks, "cloudini gpu: cudaMalloc");
    room.out = room.out_device.get();
  }
  room.capacity = capacity;
  room.chunks = chunks;
  room_ = std::move(room);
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
  if (capacity != room_.capacity || chunks > room_.chunks) {
    reserve(capacity, chunks);
  }

  // Everything queued at once: the resolutions, stage 1, the copy of the resolutions and
  // sizes; one wait.
  uint8_t * const dev_meta = room_.meta.get();
  const uint8_t * const host_meta = room_.host_meta.get();
  const size_t chunk_bytes = room_.capacity;
  cudaStream_t stream = stream_.get();
  auto * res = reinterpret_cast<cloudini_gpu::Resolutions *>(dev_meta);
  auto * sizes = reinterpret_cast<uint32_t *>(dev_meta + sizeof(cloudini_gpu::Resolutions));
  cloudini_gpu::launch_refine(l, dev_stats_.get(), res, stream);
  cloudini_gpu::launch_stage1(l, res, room_.out, room_.scratch.get(), chunk_bytes, sizes, stream);
  const size_t meta = sizeof(cloudini_gpu::Resolutions) + sizeof(uint32_t) * chunks;
  cuda_check(cudaMemcpyAsync(room_.host_meta.get(), dev_meta, meta, cudaMemcpyDeviceToHost,
    stream), "cloudini gpu: meta");
  wait();
  copied_ += meta;

  const auto * host_res = reinterpret_cast<const cloudini_gpu::Resolutions *>(host_meta);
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
    reinterpret_cast<const uint32_t *>(host_meta + sizeof(cloudini_gpu::Resolutions));
  offsets_.assign(chunks, 0);
  size_t total = 0;
  for (uint32_t c = 0; c < chunks; ++c) {
    sizes_[c] = host_sizes[c];
    if (sizes_[c] > chunk_bytes) {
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
  if (total > host_.capacity()) {
    host_.reallocate(total + total / 4, "cloudini gpu: cudaMallocHost");
  }
  while (chunk_done_.size() < chunks) {
    chunk_done_.push_back(cuda::make_event("cloudini gpu: cudaEventCreate"));
  }
  for (uint32_t c = 0; c < chunks; ++c) {
    cuda_check(cudaMemcpyAsync(host_.get() + offsets_[c], room_.out + c * chunk_bytes, sizes_[c],
      cudaMemcpyDeviceToHost, stream), "cloudini gpu: chunks");
    cuda_check(cudaEventRecord(chunk_done_[c].get(), stream), "cloudini gpu: cudaEventRecord");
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
      n = ZSTD_compressCCtx(static_cast<ZSTD_CCtx *>(zstd_.get()), dst,
          ZSTD_compressBound(sizes[c]),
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
