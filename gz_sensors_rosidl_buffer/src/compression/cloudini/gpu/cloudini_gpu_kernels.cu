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
// Stage 1 of cloudini version 6 on the GPU, queued on one stream with no wait in between.
//
// The resolutions first (launch_refine), as cloudini_lib's RefineResolutionsToData:
//   stats_kernel     per float field: +-inf, any value, a fraction, steps beyond 9e15, the
//                    largest value and step, the gcd of the steps (atomics per warp);
//   refine_kernel    one thread per field: refinedResolution's decision;
//   check_kernel     only for the fields whose refined grid needs it: every value's error;
//   finalize_kernel  the checked fields' resolutions.
//
// Then stage 1 (launch_stage1). One block of kThreads threads per chunk of 32768 points;
// each thread takes a run of consecutive points (a multiple of 8, so that it owns whole
// bytes of the validity bitmap). A residual stream (Previous predictor) is sequential; it
// is cut at the runs' boundaries. Two kernels:
//   stream_kernel    one block per chunk and residual stream (geometry axis, float column,
//                    integer field): whether the field must be raw (and for the geometry
//                    the validity bits); else the bytes of each run but its first value's
//                    residual and its first and last values entering the history, a block
//                    exclusive scan "last one set" for the prediction of each run's first
//                    value, a block exclusive sum for where its bytes go, then the bytes,
//                    into the field's room of a scratch area;
//   assemble_kernel  one block per chunk: thread 0 writes the section headers (modes, mask,
//                    uvarint stream sizes); then the bitmap and the streams are copied, and
//                    the raw and copied columns gathered from the cloud, into place.
// Quantization is the encoder's: q = nearbyint(v * (1.0f / res)) in float precision while
// |q| < 2^22, else nearbyint(double(v) * (1.0 / res)); a value beyond 2^50 or infinite makes
// the chunk's geometry (or the float column) raw.

#include <cub/block/block_scan.cuh>

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "compression/cloudini/gpu/cloudini_gpu_kernels.hpp"

namespace gz_sensors_rosidl_buffer
{
namespace cloudini_gpu
{

namespace
{

constexpr int kThreads = 1024;
constexpr float kFloatQuantized = 4194304.0f;            // 2^22
constexpr double kMaxQuantized = 1125899906842624.0;     // 2^50

void check(cudaError_t e, const char * what)
{
  if (e != cudaSuccess) {
    throw std::runtime_error(std::string("cloudini gpu: ") + what + ": " + cudaGetErrorString(e));
  }
}

__device__ __forceinline__ float load_f32(const uint8_t * p)
{
  return __ldg(reinterpret_cast<const float *>(p));
}

// A float field's value as the encoder sees it: +-inf as NaN with nonfinite "nan".
__device__ __forceinline__ float value(const Layout & l, const Field & f, const uint8_t * point)
{
  const float v = load_f32(point + f.offset);
  return l.nonfinite_nan && isinf(v) ? __int_as_float(0x7fc00000) : v;
}

__device__ __forceinline__ int64_t load_int(const uint8_t * p, const Field & f)
{
  uint64_t u = 0;
  for (int b = 0; b < f.size; ++b) {
    u |= uint64_t(p[b]) << (8 * b);
  }
  if (f.is_signed && f.size < 8) {
    const int shift = 64 - 8 * f.size;
    return int64_t(u << shift) >> shift;
  }
  return int64_t(u);
}

enum Quantized {kValue = 0, kNaN = 1, kRaw = 2};

__device__ __forceinline__ int quantize(float v, const Field & f, int64_t & q)
{
  if (isnan(v)) {
    return kNaN;
  }
  const float s = rintf(__fmul_rn(v, f.inv_f));
  if (fabsf(s) < kFloatQuantized) {
    q = int64_t(s);
    return kValue;
  }
  const double d = rint(__dmul_rn(double(v), f.inv_d));
  if (!(fabs(d) < kMaxQuantized)) {
    return kRaw;
  }
  q = int64_t(d);
  return kValue;
}

// encodeVarint64's value: zigzag, + 1 (0 is the NaN marker).
__device__ __forceinline__ uint64_t zigzag1(int64_t q, int64_t prev)
{
  const int64_t r = int64_t(uint64_t(q) - uint64_t(prev));  // wrapping, as the decoder
  return ((uint64_t(r) << 1) ^ uint64_t(r >> 63)) + 1;
}

__device__ __forceinline__ uint32_t varint_size(uint64_t v)
{
  uint32_t n = 1;
  while (v > 0x7f) {
    v >>= 7;
    ++n;
  }
  return n;
}

__device__ __forceinline__ uint8_t * put_varint(uint8_t * o, uint64_t v)
{
  while (v > 0x7f) {
    *o++ = uint8_t((v & 0x7f) | 0x80);
    v >>= 7;
  }
  *o++ = uint8_t(v);
  return o;
}

__device__ __forceinline__ bool all_nan(const Layout & l, const uint8_t * point)
{
  return isnan(value(l, l.field[0], point)) && isnan(value(l, l.field[1], point)) &&
         isnan(value(l, l.field[2], point));
}

struct Carry
{
  long long q;
  int has;
};

struct LastSet
{
  __device__ __forceinline__ Carry operator()(const Carry & a, const Carry & b) const
  {
    return b.has ? b : a;
  }
};

// Bytes written one after the other by one thread, stored 8 at a time when they fill an
// aligned word that is all its own (a thread's bytes are far from its neighbours': single
// byte stores would each be a memory transaction).
class Out
{
public:
  __device__ __forceinline__ explicit Out(uint8_t * p)
  : a_(reinterpret_cast<uint64_t *>(reinterpret_cast<uintptr_t>(p) & ~uintptr_t(7))),
    i_(uint32_t(reinterpret_cast<uintptr_t>(p) & 7)), lo_(i_) {}
  __device__ __forceinline__ void put(uint8_t b)
  {
    word_ |= uint64_t(b) << (8 * i_);
    if (++i_ == 8) {
      flush();
      ++a_;
      i_ = lo_ = 0;
      word_ = 0;
    }
  }
  __device__ __forceinline__ void varint(uint64_t v)
  {
    while (v > 0x7f) {
      put(uint8_t((v & 0x7f) | 0x80));
      v >>= 7;
    }
    put(uint8_t(v));
  }
  __device__ __forceinline__ void finish()
  {
    if (i_ > lo_) {
      flush();
    }
  }

private:
  __device__ __forceinline__ void flush()
  {
    if (lo_ == 0 && i_ == 8) {
      *a_ = word_;
    } else {
      uint8_t * bytes = reinterpret_cast<uint8_t *>(a_);
      for (uint32_t j = lo_; j < i_; ++j) {
        bytes[j] = uint8_t(word_ >> (8 * j));
      }
    }
  }

  uint64_t * a_;
  uint32_t i_, lo_;
  uint64_t word_ = 0;
};

// The whole block copies n bytes: consecutive threads, consecutive destination words.
__device__ void block_copy(uint8_t * dst, const uint8_t * src, uint32_t n)
{
  const uint32_t head = min(uint32_t((4 - (reinterpret_cast<uintptr_t>(dst) & 3)) & 3), n);
  for (uint32_t j = threadIdx.x; j < head; j += blockDim.x) {
    dst[j] = src[j];
  }
  const uint32_t words = (n - head) / 4;
  uint32_t * d = reinterpret_cast<uint32_t *>(dst + head);
  const uint8_t * s = src + head;
  for (uint32_t w = threadIdx.x; w < words; w += blockDim.x) {
    d[w] = uint32_t(s[4 * w]) | uint32_t(s[4 * w + 1]) << 8 | uint32_t(s[4 * w + 2]) << 16 |
      uint32_t(s[4 * w + 3]) << 24;
  }
  for (uint32_t j = head + 4 * words + threadIdx.x; j < n; j += blockDim.x) {
    dst[j] = src[j];
  }
}

// Room for field k's stream (or column) of n points in a chunk's scratch.
__host__ __device__ __forceinline__ size_t field_room(const Field & f, uint32_t n)
{
  return ((f.kind == Kind::kCopy ? size_t(f.size) : 10) * n + 15) & ~size_t(15);
}

struct Indexes
{
  uint8_t k[kMaxFields];
};

// The rooms of all the fields of a chunk of n points: the start of its scratch.
__host__ __device__ __forceinline__ size_t rooms_size(const Layout & l, uint32_t n)
{
  size_t bytes = 0;
  for (uint32_t k = 0; k < l.fields; ++k) {
    bytes += field_room(l.field[k], n);
  }
  return bytes;
}

// A chunk's scratch: the rooms of its fields, then the validity bitmap (padded to 16
// bytes), kMaxFields u32 sizes, kMaxFields u32 "raw" flags and one u32 "has an invalid
// point".
struct ChunkScratch
{
  uint8_t * rooms;
  uint8_t * bitmap;
  uint32_t * total;
  uint32_t * raw;
  uint32_t * invalid;
};

__device__ __forceinline__ ChunkScratch chunk_scratch(
  const Layout & l, uint8_t * scratch, size_t capacity, uint32_t n)
{
  ChunkScratch c;
  c.rooms = scratch + size_t(blockIdx.x) * capacity;
  c.bitmap = c.rooms + rooms_size(l, n);
  c.total = reinterpret_cast<uint32_t *>(c.bitmap + ((n + 7) / 8 + 15) / 16 * 16);
  c.raw = c.total + kMaxFields;
  c.invalid = c.raw + kMaxFields;
  return c;
}

// One residual stream (geometry axis, float column, integer field) of one chunk per block:
// blockIdx.x the chunk, blockIdx.y the stream (its field index in `streams`).
__global__ void __launch_bounds__(kThreads) stream_kernel(
  Layout l, Indexes streams, const Resolutions * res, uint8_t * scratch, size_t capacity)
{
  using ScanCarry = cub::BlockScan<Carry, kThreads>;
  using ScanSize = cub::BlockScan<uint32_t, kThreads>;
  __shared__ union {
    typename ScanCarry::TempStorage carry;
    typename ScanSize::TempStorage size;
  } temp;
  __shared__ uint8_t valid[kChunkPoints / 8];  // bit i: point i has an x, y or z not NaN

  const uint32_t k = streams.k[blockIdx.y];
  Field f = l.field[k];
  if (f.kind != Kind::kInteger) {
    f.resolution = res->res[k];
    f.inv_f = res->inv_f[k];
    f.inv_d = res->inv_d[k];
  }
  const uint32_t first = blockIdx.x * kChunkPoints;
  const uint32_t n = min(kChunkPoints, l.count - first);
  const uint8_t * points = l.points + size_t(first) * l.point_step;
  const ChunkScratch c = chunk_scratch(l, scratch, capacity, n);
  uint8_t * dst = c.rooms;
  for (uint32_t j = 0; j < k; ++j) {
    dst += field_room(l.field[j], n);
  }
  const uint32_t run = ((n + kThreads - 1) / kThreads + 7) & ~7u;
  const uint32_t begin = min(threadIdx.x * run, n);
  const uint32_t end = min(begin + run, n);

  // The validity bits (geometry) and whether the field must be stored raw.
  bool invalid = false, raw = false;
  if (f.kind == Kind::kGeometry) {
    for (uint32_t i = begin; i < end; i += 8) {
      uint8_t bits = 0;
      for (uint32_t j = i; j < min(i + 8, end); ++j) {
        const uint8_t * p = points + size_t(j) * l.point_step;
        const bool ok = !all_nan(l, p);
        bits |= uint8_t(ok) << (j - i);
        invalid |= !ok;
        int64_t q;
        raw |= ok && quantize(value(l, f, p), f, q) == kRaw;
      }
      valid[i / 8] = bits;
      if (k == 0) {
        c.bitmap[i / 8] = bits;
      }
    }
  } else if (f.kind == Kind::kFloatColumn) {
    for (uint32_t i = begin; i < end; ++i) {
      int64_t q;
      raw |= quantize(value(l, f, points + size_t(i) * l.point_step), f, q) == kRaw;
    }
  }
  invalid = __syncthreads_or(invalid);
  raw = __syncthreads_or(raw);
  if (threadIdx.x == 0) {
    c.raw[k] = raw;
    if (k == 0) {
      *c.invalid = invalid;
    }
  }
  if (raw) {
    return;  // the values are gathered by the assembly
  }

  // One entry per point (none for an invalid point of the geometry): the NaN marker or the
  // varint of the residual against the last value of the history.
  auto entry = [&](uint32_t i, int64_t & q) {
      const uint8_t * p = points + size_t(i) * l.point_step;
      if (f.kind == Kind::kInteger) {
        q = load_int(p + f.offset, f);
        return int(kValue);
      }
      if (f.kind == Kind::kGeometry && !((valid[i / 8] >> (i % 8)) & 1u)) {
        return -1;
      }
      return quantize(value(l, f, p), f, q);  // kValue or kNaN here
    };
  // The run's bytes but its first value's residual, its first and last values.
  long long run_first = 0, run_last = 0;
  bool has = false;
  uint32_t bytes = 0;
  for (uint32_t i = begin; i < end; ++i) {
    int64_t q;
    const int e = entry(i, q);
    if (e == kNaN) {
      bytes += 1;
    } else if (e == kValue) {
      if (has) {
        bytes += varint_size(zigzag1(q, run_last));
      } else {
        run_first = q;
        has = true;
      }
      run_last = q;
    }
  }
  // The prediction of the run's first value: the last value of the runs before.
  Carry in;
  ScanCarry(temp.carry).ExclusiveScan(Carry{run_last, has}, in, Carry{0, 0}, LastSet());
  __syncthreads();
  bytes += has ? varint_size(zigzag1(run_first, in.q)) : 0;
  uint32_t at, sum;
  ScanSize(temp.size).ExclusiveSum(bytes, at, sum);
  if (threadIdx.x == 0) {
    c.total[k] = sum;
  }
  Out w(dst + at);
  int64_t prev = in.q;
  for (uint32_t i = begin; i < end; ++i) {
    int64_t q;
    const int e = entry(i, q);
    if (e == kNaN) {
      w.put(0);  // the history keeps the prediction
    } else if (e == kValue) {
      w.varint(zigzag1(q, prev));
      prev = q;
    }
  }
  w.finish();
}

// One chunk per block: its section headers, then the streams from the scratch and the raw or
// copied columns from the cloud, consecutive threads writing consecutive bytes.
__global__ void __launch_bounds__(kThreads) assemble_kernel(
  Layout l, uint8_t * out, uint8_t * scratch, size_t capacity, uint32_t * sizes)
{
  __shared__ uint32_t base[kMaxFields];
  __shared__ uint32_t bitmap_base, chunk_size;
  __shared__ bool geometry_raw, invalid;

  const uint32_t first = blockIdx.x * kChunkPoints;
  const uint32_t n = min(kChunkPoints, l.count - first);
  const uint8_t * points = l.points + size_t(first) * l.point_step;
  uint8_t * o = out + size_t(blockIdx.x) * capacity;
  const ChunkScratch c = chunk_scratch(l, scratch, capacity, n);

  if (threadIdx.x == 0) {
    geometry_raw = c.raw[0] || c.raw[1] || c.raw[2];
    invalid = *c.invalid;
    auto size = [&](uint32_t k) {
        const Field & f = l.field[k];
        if (f.kind == Kind::kCopy) {
          return f.size * n;
        }
        const bool raw = f.kind == Kind::kGeometry ? geometry_raw : bool(c.raw[k]);
        return raw ? 4 * n : c.total[k];
      };
    uint32_t pos = 0;
    auto uvarint = [&](uint32_t v) {pos = uint32_t(put_varint(o + pos, v) - o);};
    if (geometry_raw) {
      o[pos++] = 0;  // Raw: the x, y, z FLOAT32 columns
    } else {
      o[pos++] = 1;  // Predicted
      o[pos++] = 0;  // predictor Previous
      uvarint(0);    // lag, unused by Previous
      o[pos++] = invalid ? 1 : 0;  // mask kind NaN | None
      if (invalid) {
        bitmap_base = pos;
        pos += (n + 7) / 8;
      }
      uvarint(size(0));
      uvarint(size(1));
    }
    for (int a = 0; a < 3; ++a) {
      base[a] = pos;
      pos += size(a);
    }
    // The other non-integer fields in field order, then the integer ones.
    for (uint32_t k = 3; k < l.fields; ++k) {
      const Kind kind = l.field[k].kind;
      if (kind == Kind::kFloatColumn) {
        o[pos++] = c.raw[k] ? 0 : 1;
      }
      if (kind != Kind::kInteger) {
        base[k] = pos;
        pos += size(k);
      }
    }
    for (uint32_t k = 3; k < l.fields; ++k) {
      if (l.field[k].kind == Kind::kInteger) {
        o[pos++] = 0;  // DeltaVarint
        base[k] = pos;
        pos += size(k);
      }
    }
    chunk_size = pos;
  }
  __syncthreads();

  if (!geometry_raw && invalid) {
    block_copy(o + bitmap_base, c.bitmap, (n + 7) / 8);
  }
  uint8_t * room = c.rooms;
  for (uint32_t k = 0; k < l.fields; ++k) {
    const Field & f = l.field[k];
    uint8_t * dst = o + base[k];
    const bool raw = f.kind == Kind::kGeometry ? geometry_raw :
      f.kind == Kind::kFloatColumn && c.raw[k];
    if (f.kind == Kind::kCopy) {
      for (uint32_t i = threadIdx.x; i < n; i += kThreads) {
        const uint8_t * p = points + size_t(i) * l.point_step + f.offset;
        for (int b = 0; b < f.size; ++b) {
          dst[size_t(f.size) * i + b] = p[b];
        }
      }
    } else if (raw) {
      // The values as the encoder sees them (+-inf as NaN with nonfinite "nan").
      for (uint32_t i = threadIdx.x; i < n; i += kThreads) {
        const uint32_t bits = __float_as_uint(value(l, f, points + size_t(i) * l.point_step));
        for (int b = 0; b < 4; ++b) {
          dst[4 * size_t(i) + b] = uint8_t(bits >> (8 * b));
        }
      }
    } else {
      block_copy(dst, room, c.total[k]);
    }
    room += field_room(f, n);
  }
  if (threadIdx.x == 0) {
    sizes[blockIdx.x] = chunk_size;
  }
}

__device__ uint64_t gcd64(uint64_t a, uint64_t b)
{
  if ((a | b) <= 0xffffffffu) {  // 32-bit divisions: much cheaper (the usual case, |q| < 2^22)
    uint32_t x = uint32_t(a), y = uint32_t(b);
    while (y != 0) {
      const uint32_t t = x % y;
      x = y;
      y = t;
    }
    return x;
  }
  while (b != 0) {
    const uint64_t t = a % b;
    a = b;
    b = t;
  }
  return a;
}

__device__ void atomic_gcd(unsigned long long * slot, uint64_t v)
{
  unsigned long long old = *slot;
  for (;; ) {
    const unsigned long long g = gcd64(old, v);
    if (g == old) {
      return;
    }
    const unsigned long long seen = atomicCAS(slot, old, g);
    if (seen == old) {
      return;
    }
    old = seen;
  }
}

// One float field per blockIdx.y (its index in `fields`), points over the grid.
__global__ void stats_kernel(Layout l, Indexes fields, FieldStats * stats)
{
  const uint32_t k = fields.k[blockIdx.y];
  const Field & f = l.field[k];
  const double inv = 1.0 / double(f.resolution);
  bool inf = false, any = false, fraction = false, huge = false;
  float max_abs = 0;
  double max_q = 0;
  uint64_t g = 0;
  for (uint32_t i = blockIdx.x * blockDim.x + threadIdx.x; i < l.count;
    i += gridDim.x * blockDim.x)
  {
    const float v = value(l, f, l.points + size_t(i) * l.point_step);
    if (isnan(v)) {
      continue;
    }
    if (isinf(v)) {
      inf = true;  // the resolution stays as it is: nothing else matters
      break;
    }
    any = true;
    fraction |= v != rintf(v);
    const double q = fabs(rint(__dmul_rn(double(v), inv)));
    if (q >= 9.0e15) {
      huge = true;
      continue;
    }
    max_abs = fmaxf(max_abs, fabsf(v));
    max_q = fmax(max_q, q);
    if (g != 1) {
      g = gcd64(g, uint64_t(q));
    }
  }
  // Warp, then one atomic per warp.
  for (int d = 16; d > 0; d >>= 1) {
    g = gcd64(g, __shfl_down_sync(0xffffffffu, g, d));
    max_abs = fmaxf(max_abs, __shfl_down_sync(0xffffffffu, max_abs, d));
    max_q = fmax(max_q, __shfl_down_sync(0xffffffffu, max_q, d));
  }
  const unsigned mask_inf = __ballot_sync(0xffffffffu, inf);
  const unsigned mask_any = __ballot_sync(0xffffffffu, any);
  const unsigned mask_fraction = __ballot_sync(0xffffffffu, fraction);
  const unsigned mask_huge = __ballot_sync(0xffffffffu, huge);
  if ((threadIdx.x & 31) == 0) {
    FieldStats & s = stats[k];
    if (mask_inf) {atomicOr(&s.any_inf, 1u);}
    if (mask_any) {atomicOr(&s.any_value, 1u);}
    if (mask_fraction) {atomicOr(&s.any_fraction, 1u);}
    if (mask_huge) {atomicOr(&s.any_huge, 1u);}
    atomicMax(&s.max_abs_bits, __float_as_uint(max_abs));  // non-negative: bits order
    // (uint64_t is unsigned long here: the 64-bit atomics take unsigned long long.)
    atomicMax(reinterpret_cast<unsigned long long *>(&s.max_quantized),  // NOLINT
      static_cast<unsigned long long>(max_q));  // NOLINT
    if (g != 0) {
      atomic_gcd(reinterpret_cast<unsigned long long *>(&s.gcd), g);  // NOLINT
    }
  }
}

__device__ __forceinline__ void set_resolution(Resolutions * r, uint32_t k, float res)
{
  r->res[k] = res;
  r->inv_f[k] = 1.0f / res;
  r->inv_d[k] = 1.0 / double(res);
}

// One thread per field: cloudini_lib's refinedResolution from the field's statistics.
// (The double arithmetic with explicit roundings, as the host computes it without FMA.)
__global__ void refine_kernel(Layout l, const FieldStats * stats, Resolutions * r)
{
  const uint32_t k = threadIdx.x;
  if (k >= l.fields) {
    return;
  }
  const Field & f = l.field[k];
  r->check[k] = 0;
  r->over[k] = 0;
  if (f.kind != Kind::kGeometry && f.kind != Kind::kFloatColumn) {
    return;
  }
  const FieldStats & s = stats[k];
  const float res = f.resolution;
  float refined = res;
  if (s.any_inf || !s.any_value) {
    refined = res;
  } else if (!s.any_fraction) {
    refined = fmaxf(res, 1.0f);  // integers: exact with 1
  } else if (!s.any_huge && s.gcd > 1) {
    // round(v / r) = k * g for every v: g * r keeps the error bound, if the float R stored
    // in the header (not exactly g * r) moves no value further than r / 2 + 1e-3 r: a
    // cheap bound first, else every value checked (check_kernel).
    const double exact = __dmul_rn(double(res), double(s.gcd));
    const float candidate = __double2float_rn(exact);
    const double tolerance = __dmul_rn(1e-3, double(res));
    const double max_steps = __ddiv_rn(double(s.max_quantized), double(s.gcd));
    const double drift = __dmul_rn(max_steps, fabs(__dsub_rn(double(candidate), exact)));
    const float max_abs = __uint_as_float(s.max_abs_bits);
    const double product_rounding = double(__fsub_rn(nextafterf(max_abs, INFINITY), max_abs));
    if (max_steps < 0x1p20 && __dadd_rn(drift, product_rounding) <= tolerance) {
      refined = candidate;
    } else {
      r->check[k] = 1;
      r->candidate[k] = candidate;
      r->limit[k] = __dadd_rn(__dmul_rn(0.5, double(res)), tolerance);
    }
  }
  set_resolution(r, k, refined);
}

// The worst decoding error of every value of the fields to check (blockIdx.y), as
// refinedResolution computes it: multipliers 1.0f / R and float(1.0 / R), rounding half to
// even and away from zero.
__global__ void check_kernel(Layout l, Indexes fields, Resolutions * r)
{
  const uint32_t k = fields.k[blockIdx.y];
  if (!r->check[k]) {
    return;
  }
  const Field & f = l.field[k];
  const float refined = r->candidate[k];
  const double limit = r->limit[k];
  const float multipliers[2] = {1.0f / refined, __double2float_rn(1.0 / double(refined))};
  bool over = false;
  for (uint32_t i = blockIdx.x * blockDim.x + threadIdx.x; i < l.count;
    i += gridDim.x * blockDim.x)
  {
    const float v = value(l, f, l.points + size_t(i) * l.point_step);
    if (isnan(v)) {
      continue;
    }
    for (const float m : multipliers) {
      const float scaled = __fmul_rn(v, m);
      const float steps[2] = {rintf(scaled), roundf(scaled)};
      for (const float st : steps) {
        over |= fabs(__dsub_rn(double(__fmul_rn(st, refined)), double(v))) > limit;
      }
    }
  }
  if (__any_sync(0xffffffffu, over) && (threadIdx.x & 31) == 0) {
    atomicOr(&r->over[k], 1u);
  }
}

__global__ void finalize_kernel(Layout l, Resolutions * r)
{
  const uint32_t k = threadIdx.x;
  if (k < l.fields && r->check[k] && !r->over[k]) {
    set_resolution(r, k, r->candidate[k]);
  }
}

uint32_t chunks(const Layout & l)
{
  return (l.count + kChunkPoints - 1) / kChunkPoints;
}

}  // namespace

size_t chunk_capacity(const Layout & l, uint32_t n)
{
  // The fields' rooms (at most 10 bytes a varint, 8 in practice: |q| < 2^50), the bitmap,
  // the section headers (output) or the sizes and flags (scratch).
  const size_t bytes = rooms_size(l, n) + ((n + 7) / 8 + 15) / 16 * 16 +
    (2 * kMaxFields + 1) * sizeof(uint32_t) + 64;
  return (bytes + 255) & ~size_t(255);
}

void launch_refine(const Layout & l, FieldStats * stats, Resolutions * r, cudaStream_t stream)
{
  check(cudaMemsetAsync(stats, 0, sizeof(FieldStats) * l.fields, stream), "memset");
  Indexes idx{};  // the float fields
  uint32_t m = 0;
  for (uint32_t k = 0; k < l.fields; ++k) {
    if (l.field[k].kind == Kind::kGeometry || l.field[k].kind == Kind::kFloatColumn) {
      idx.k[m++] = uint8_t(k);
    }
  }
  const uint32_t threads = 256;
  const uint32_t blocks = std::max<uint32_t>(1,
      std::min<uint32_t>((l.count + threads - 1) / threads, 128));
  if (m > 0 && l.count > 0) {
    stats_kernel<<<dim3(blocks, m), threads, 0, stream>>>(l, idx, stats);
    check(cudaGetLastError(), "stats kernel");
  }
  refine_kernel<<<1, kMaxFields, 0, stream>>>(l, stats, r);
  check(cudaGetLastError(), "refine kernel");
  if (m > 0 && l.count > 0) {
    check_kernel<<<dim3(blocks, m), threads, 0, stream>>>(l, idx, r);
    check(cudaGetLastError(), "check kernel");
  }
  finalize_kernel<<<1, kMaxFields, 0, stream>>>(l, r);
  check(cudaGetLastError(), "finalize kernel");
}

void launch_stage1(
  const Layout & l, const Resolutions * res, uint8_t * out, uint8_t * scratch,
  size_t capacity, uint32_t * sizes, cudaStream_t stream)
{
  if (l.count == 0) {
    return;
  }
  Indexes streams{};
  uint32_t m = 0;
  for (uint32_t k = 0; k < l.fields; ++k) {
    if (l.field[k].kind != Kind::kCopy) {
      streams.k[m++] = uint8_t(k);
    }
  }
  stream_kernel<<<dim3(chunks(l), m), kThreads, 0, stream>>>(l, streams, res, scratch,
    capacity);
  check(cudaGetLastError(), "stream kernel");
  assemble_kernel<<<chunks(l), kThreads, 0, stream>>>(l, out, scratch, capacity, sizes);
  check(cudaGetLastError(), "assemble kernel");
}

}  // namespace cloudini_gpu
}  // namespace gz_sensors_rosidl_buffer
