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
// What every user of CUDA here needs: errors as exceptions, and owners of the runtime's
// objects (memory, streams, events) that give them back, so that a constructor or an
// allocation that fails halfway leaks nothing and leaves no size without its memory.
//
// Only with cuda_buffer (GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER): empty otherwise, so
// that it can be included without conditions.

#ifndef COMPRESSION__CUDA_UTILS_HPP_
#define COMPRESSION__CUDA_UTILS_HPP_

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER

#include <cuda_runtime.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace gz_sensors_rosidl_buffer
{

/// Throws std::runtime_error("<what>: <CUDA's error string>") unless `err` is cudaSuccess.
inline void cuda_check(cudaError_t err, const char * what)
{
  if (err != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(err));
  }
}

namespace cuda
{

/// What gives each object back to the runtime (the deleters of the owners below). None of
/// them waits for the work queued with the object: its user does, before it lets go.
struct Release
{
  void operator()(cudaStream_t stream) const {cudaStreamDestroy(stream);}
  void operator()(cudaEvent_t event) const {cudaEventDestroy(event);}
};
/// Frees device memory (cudaMalloc's).
struct FreeDevice
{
  void operator()(void * memory) const {cudaFree(memory);}
};
/// Frees page-locked host memory (cudaHostAlloc's).
struct FreeHost
{
  void operator()(void * memory) const {cudaFreeHost(memory);}
};

/// A stream, destroyed with its owner (move only, as the other owners).
using Stream = std::unique_ptr<std::remove_pointer_t<cudaStream_t>, Release>;
/// An event.
using Event = std::unique_ptr<std::remove_pointer_t<cudaEvent_t>, Release>;
/// What device or page-locked memory can hold: types the CUDA copies move as bytes (which
/// also have a trivial destructor: cudaFree runs none).
template<typename T>
concept CudaMemoryType = std::is_trivially_copyable_v<T>;

/// Device memory (cudaMalloc).
template<CudaMemoryType T = uint8_t>
using DeviceMemory = std::unique_ptr<T, FreeDevice>;
/// Page-locked host memory (cudaMallocHost, cudaHostAlloc).
template<CudaMemoryType T = uint8_t>
using HostMemory = std::unique_ptr<T, FreeHost>;

/// A stream that does not synchronize with the default stream. `what` is cuda_check's.
inline Stream make_stream(const char * what = "cudaStreamCreate")
{
  cudaStream_t stream = nullptr;
  cuda_check(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking), what);
  return Stream(stream);
}

/// An event to wait on without spinning a core (blocking, no timing).
inline Event make_event(const char * what = "cudaEventCreate")
{
  cudaEvent_t event = nullptr;
  cuda_check(cudaEventCreateWithFlags(&event, cudaEventBlockingSync | cudaEventDisableTiming),
    what);
  return Event(event);
}

/// `bytes` of device memory (not `bytes` elements).
template<CudaMemoryType T = uint8_t>
DeviceMemory<T> device_memory(size_t bytes, const char * what = "cudaMalloc")
{
  void * memory = nullptr;
  cuda_check(cudaMalloc(&memory, bytes), what);
  return DeviceMemory<T>(static_cast<T *>(memory));
}

/// `bytes` of page-locked host memory; with cudaHostAllocMapped in `flags`, memory the
/// device can address too (cudaHostGetDevicePointer).
template<CudaMemoryType T = uint8_t>
HostMemory<T> host_memory(
  size_t bytes, const char * what = "cudaMallocHost", unsigned int flags = cudaHostAllocDefault)
{
  void * memory = nullptr;
  cuda_check(cudaHostAlloc(&memory, bytes, flags), what);
  return HostMemory<T>(static_cast<T *>(memory));
}

/// A page-locked buffer that is replaced by a larger one when needed (nothing of the old
/// one is kept). Its capacity is that of the memory it has: after an allocation that
/// failed (thrown by reallocate) it has none, and a capacity of 0.
class HostBuffer
{
public:
  /// Frees the buffer, then allocates `bytes`. Throws (cuda_check, `what`) if it cannot.
  void reallocate(size_t bytes, const char * what = "cudaMallocHost")
  {
    capacity_ = 0;
    memory_.reset();
    memory_ = host_memory<uint8_t>(bytes, what);
    capacity_ = bytes;
  }

  /// The memory (null if it has none) and its size in bytes.
  uint8_t * get() const {return memory_.get();}
  size_t capacity() const {return capacity_;}

private:
  HostMemory<uint8_t> memory_;
  size_t capacity_ = 0;  // of memory_
};

}  // namespace cuda
}  // namespace gz_sensors_rosidl_buffer

#endif  // GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER

#endif  // COMPRESSION__CUDA_UTILS_HPP_
