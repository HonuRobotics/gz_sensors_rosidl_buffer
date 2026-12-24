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
// RosidlBufferSensors (rosidl_buffer_sensors.hpp; described in rosidl_buffer_sensors.cpp):
// the gpu mode, the render textures converted on the GPU into the storage's buffers and
// checked against the CPU readback.

#include "plugin/rosidl_buffer_sensors.hpp"

// Before any OpenGL header, the one cuda_gl_interop.h includes among them.
#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include <OgreRenderSystem.h>
#include <OgreResourceTransition.h>
#include <OgreRoot.h>
#include <OgreTextureGpu.h>
#include <OgreTextureGpuManager.h>

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/WideAngleCamera.hh>

#include "plugin/sensor_config.hpp"
#include "rendering/first_frame_check.hpp"
#include "rendering/gl_packer.hpp"
#include "rosidl_buffer/buffer.hpp"

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_gl_interop.h>
#include <cuda_runtime.h>
#include "compression/cuda_utils.hpp"
#include "cuda_buffer/cuda_buffer_api.hpp"
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <cerrno>
#include <cstring>
#include "qc_buffer/qc_buffer_api.hpp"
#endif

namespace gz_sensors_rosidl_buffer
{

namespace
{

/// GL name of an Ogre texture, made ready for sampling outside Ogre.
unsigned int ogre_texture(const std::string & name, std::string & error)
{
  // Ogre's own singleton: linking gz-rendering-ogre2 here would load it as a
  // dependency, and then gz-rendering could not load it as its render engine plugin.
  Ogre::Root * root = Ogre::Root::getSingletonPtr();
  if (!root) {
    error = "Ogre is not initialized";
    return 0;
  }
  Ogre::RenderSystem * rs = root->getRenderSystem();
  Ogre::TextureGpu * tex = rs->getTextureGpuManager()->findTextureNoThrow(name);
  if (!tex) {
    error = "no Ogre texture named " + name;
    return 0;
  }
  Ogre::ResourceTransitionArray transitions;
  rs->getBarrierSolver().resolveTransition(
    transitions, tex, Ogre::ResourceLayout::Texture, Ogre::ResourceAccess::Read,
    1u << Ogre::PixelShader);
  rs->executeResourceTransition(transitions);
  rs->flushCommands();
  unsigned int id = 0;
  tex->getCustomAttribute("msFinalTextureBuffer", &id);
  return id;
}

/// " of <n> floats" or " of <n> bytes": what a check counts the differences of, in a
/// message of `bytes`.
std::string of_elements(size_t bytes, bool floats)
{
  return " of " + std::to_string(bytes / (floats ? 4 : 1)) + (floats ? " floats" : " bytes");
}

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
/// The largest output whose qc buffer, when GL does not import it, is copied into instead
/// (a read back and a memcpy every frame): one row of a lidar is a few kB (issue 14). A
/// larger one stops its sensor, as any failure to convert an output: its import failed
/// for a reason the copy should not hide (out of memory, a driver), at a cost per frame
/// that matters.
constexpr size_t kMaxCopiedBytes = 256 * 1024;

/// A failed DMA_BUF_IOCTL_SYNC, logged the first time and every 100th (`failures` counts
/// them): `consequence` says what a reader may see.
void warn_sync_failure(
  uint64_t & failures, const std::string & sensor, const std::string & error,
  const std::string & consequence)
{
  if (failures++ % 100 == 0) {
    gzwarn << "[gz_sensors_rosidl_buffer] " << sensor << ": DMA_BUF_IOCTL_SYNC failed (" <<
      error << "): " << consequence << " (" << failures << " so far)\n";
  }
}

/// The CPU's view of a dma-buf made coherent with the memory, for as long as this lives:
/// DMA_BUF_IOCTL_SYNC, begin and end of a CPU read (`access` DMA_BUF_SYNC_READ, the default)
/// or of a CPU write (DMA_BUF_SYNC_WRITE: its lines reach memory at the end, for a reader
/// on another device). The qc pool's blocks are mapped cached on the CPU: what the GPU
/// wrote is in memory, but the CPU's caches can still hold older lines of the block, which
/// a read without this returns. On the IQ-9075 the first message of a 320 x 240 thermal
/// camera (150 KB, which the caches can hold whole) differed from the CPU readback in 40 to
/// 65 % of its bytes, and less the larger the output; never on the GPU's side (its order
/// check read 0 differences).
/// The kernel does the cache maintenance for the devices attached to the dma-buf (and, for
/// a device that maps it later, at its map): with none attached, a begin or end may do
/// nothing. A buffer imported into GL has the GPU attached; for one that is not (the copy
/// of fill_gpu), the write's flush depends on the reader's device attaching to it.
class CpuAccess
{
public:
  explicit CpuAccess(int fd, uint64_t access = DMA_BUF_SYNC_READ)
  : fd_(fd), access_(access)
  {
    ok_ = sync(DMA_BUF_SYNC_START | access_);
  }
  ~CpuAccess()
  {
    if (ok_) {
      sync(DMA_BUF_SYNC_END | access_);
    }
  }
  CpuAccess(const CpuAccess &) = delete;
  CpuAccess & operator=(const CpuAccess &) = delete;

  /// Whether the begin succeeded; if not, why (errno's text).
  bool ok() const {return ok_;}
  const std::string & error() const {return error_;}

private:
  bool sync(uint64_t flags)
  {
    dma_buf_sync request{};
    request.flags = flags;
    int result = 0;
    do {
      result = ::ioctl(fd_, DMA_BUF_IOCTL_SYNC, &request);
    } while (result == -1 && (errno == EINTR || errno == EAGAIN));
    if (result == -1) {
      error_ = std::strerror(errno);
    }
    return result == 0;
  }

  int fd_;
  uint64_t access_;
  bool ok_ = false;
  std::string error_;
};
#endif

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
/// A CUDA graphics resource mapped on a stream for as long as this lives: what throws
/// while it is mapped leaves it unmapped, so that it can be unregistered. unmap() is the
/// way out that says how the unmapping went.
class MappedResource
{
public:
  /// Maps `resource` (which outlives this) on `stream`; throws as cuda_check.
  MappedResource(cudaGraphicsResource_t & resource, cudaStream_t stream)
  : resource_(&resource), stream_(stream)
  {
    cuda_check(cudaGraphicsMapResources(1, resource_, stream_), "map");
  }

  ~MappedResource()
  {
    if (resource_) {
      // Leaving by an exception, which is the error to report: this one's is not.
      cudaGraphicsUnmapResources(1, resource_, stream_);
    }
  }

  MappedResource(const MappedResource &) = delete;
  MappedResource & operator=(const MappedResource &) = delete;

  /// Unmaps now; throws as cuda_check. The resource is not unmapped again.
  void unmap()
  {
    cuda_check(cudaGraphicsUnmapResources(1, std::exchange(resource_, nullptr), stream_),
      "unmap");
  }

private:
  cudaGraphicsResource_t * resource_;  // null once unmapped
  cudaStream_t stream_;
};
#endif

}  // namespace

void RosidlBufferSensors::ensure_gpu()
{
  if (packer_ready_) {
    return;
  }
  std::string error;
  if (!packer_.init(error)) {
    throw std::runtime_error(error);
  }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
  if (storage_ == Storage::kCuda) {
    cuda_check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "stream");
  }
#endif
  packer_ready_ = true;
}

unsigned int RosidlBufferSensors::source(Sensor & s, const Output & o)
{
  std::string error;
  if (s.camera) {
    s.camera->PrepareForExternalSampling();
    return s.camera->RenderTextureGLId();
  }
  const unsigned int id = ogre_texture(
    o.source_texture.empty() ? s.source_texture : o.source_texture, error);
  if (!id) {
    throw std::runtime_error(error);
  }
  return id;
}

void RosidlBufferSensors::report_check(bool differ, const std::string & text)
{
  if (differ) {
    gzwarn << "[gz_sensors_rosidl_buffer] " << text << "\n";
  } else {
    gzmsg << "[gz_sensors_rosidl_buffer] " << text << "\n";
  }
}

void RosidlBufferSensors::convert(Sensor & s, Output & o, unsigned int src, unsigned int dst)
{
  auto run = [&](bool flip) {
      std::string error;
      if (!packer_.convert(o.kind, src, o.elements, o.rows, flip, dst, error, s.geometry,
        s.overlay_texture))
      {
        throw std::runtime_error(error);
      }
    };
  if (!o.order.decided()) {
    Bytes expected(o.bytes());
    fill_cpu(s, o, expected.data());
    const bool floats = o.kind == Kind::kCloudFromRays;
    // Rows as in the texture, reversed. The order is told by `evidence`, which takes the
    // sign of a value that is not finite as it is (the z of a ring with no return is
    // +-inf as the ring is over or under the horizon: reversed, it differs); what is
    // said of the frame is `differ`, which does not (see NotFinite). The values whose
    // sign is a rounding are those of both orders, and tip neither.
    size_t evidence[2], differ[2];
    for (bool flip : {false, true}) {
      run(flip);
      const Bytes got = GlPacker::read(dst, o.kind, o.elements, o.rows);
      evidence[flip] = mismatches(got, expected, floats, 1e-5f, NotFinite::kSame,
          kLidarPointWords);
      differ[flip] = mismatches(got, expected, floats, 1e-5f, NotFinite::kAny,
          kLidarPointWords);
    }
    o.order.add(evidence[0], evidence[1], o.rows);
    std::ostringstream m;
    m << s.cfg.name << " kind " << o.kind << " (" << packer_.source_info(o.kind) << "), ";
    const std::string of = of_elements(expected.size(), floats);
    if (o.order.without_evidence()) {
      m << "no frame in " << o.order.frames() << " told the order of its rows (" << differ[0]
        << of << " differ from the CPU readback, in the texture's order and reversed): "
        << "taking the texture's, and the CPU readback stops";
      report_check(true, m.str());
    } else if (o.order.decided()) {
      m << "frame " << o.order.frames() << ": rows "
        << (o.order.flipped() ? "reversed" : "as in the texture") << ", "
        << differ[o.order.flipped()] << of << " differ from the CPU readback ("
        << differ[!o.order.flipped()] << " in the other order)";
      report_check(differ[o.order.flipped()] > 0, m.str());
    } else if (o.order.frames() == 1) {
      m << "its first frame does not tell the order of its rows (" << differ[0] << of
        << " differ from the CPU readback, in the texture's order and reversed): waiting "
        << "for a frame that does, with the CPU readback, for " << RowOrderCheck::kMaxFrames
        << " frames at most";
      report_check(differ[0] > 0, m.str());
    }
    if (o.order.decided()) {
      reference_[&o] = std::move(expected);
    }
  }
  run(o.order.flipped());
}

void RosidlBufferSensors::update_overlay(Sensor & s, const Output & o)
{
  if (!s.overlay_texture) {
    s.overlay.assign(o.bytes(), 0);
    s.overlay_texture = GlPacker::make_overlay(o.elements, o.rows);
  }
  int first = o.rows, end = 0;
  for (const auto & box : s.boxes) {
    s.boxes_camera->DrawBoundingBox(s.overlay.data(), gz::math::Color::Green, box);
    if (s.cfg.box_type == gz::rendering::BoundingBoxType::BBT_BOX3D) {
      // Lines between projected corners: anywhere in the image.
      first = 0;
      end = o.rows;
    } else {
      // The rows DrawBoundingBox draws a 2D box on.
      const double half = box.Size().Y() / 2;
      first = std::min(first, std::max(0, static_cast<int>(box.Center().Y() - half)));
      end = std::max(end, std::min(o.rows, static_cast<int>(box.Center().Y() + half) + 1));
    }
  }
  const int up_first = std::min(first, s.overlay_first);
  const int up_end = std::max(end, s.overlay_end);
  if (up_first < up_end) {
    GlPacker::upload_overlay(s.overlay_texture, o.elements, s.overlay.data(), up_first,
      up_end - up_first);
  }
  s.overlay_first = first;
  s.overlay_end = end;
  for (const auto & box : s.boxes) {
    s.boxes_camera->DrawBoundingBox(s.overlay.data(), gz::math::Color::Black, box);
  }
}

void RosidlBufferSensors::check_message(Sensor & s, Output & o, std::span<const uint8_t> got)
{
  auto it = reference_.find(&o);
  if (it == reference_.end()) {
    return;
  }
  const bool floats = o.kind == Kind::kCloudFromRays;
  const size_t differ = mismatches(got, it->second, floats, 1e-5f, NotFinite::kAny,
      kLidarPointWords);
  std::ostringstream m;
  m << s.cfg.name << " kind " << o.kind << ": first message (" << to_string(storage_)
    << " storage): " << differ << of_elements(it->second.size(), floats)
    << " differ from the CPU readback";
  report_check(differ > 0, m.str());
  reference_.erase(it);
  bool all = true;
  for (const auto & out : s.outputs) {
    all = all && reference_.count(&out) == 0 && out.order.decided();
  }
  s.checked = all;
}

bool RosidlBufferSensors::fill_gpu(Sensor & s, Output & o, rosidl::Buffer<uint8_t> & data)
{
  ensure_gpu();
  const unsigned int src = source(s, o);
  o.source_id = src;
  if (o.kind == Kind::kRgbBoxesFromCamera) {
    update_overlay(s, o);
  }
  const size_t bytes = o.bytes();
  if (storage_ == Storage::kCpu) {
    // No accelerator: the message's bytes, converted into a texture as for the others, are
    // read back to CPU memory, on whatever OpenGL 4.5 the server renders with. It is the
    // storage that every build has, and the one the CI tests the gpu mode's conversions in.
    if (!o.texture) {
      o.texture = packer_.make_texture(o.kind, o.elements, o.rows);
    }
    convert(s, o, src, o.texture);
    // The read waits for the conversion.
    Bytes rows = GlPacker::read(o.texture, o.kind, o.elements, o.rows);
    if (rows.size() != bytes) {
      throw std::runtime_error("kind " + std::to_string(o.kind) + ": the conversion read " +
              "back " + std::to_string(rows.size()) + " bytes of " + std::to_string(bytes));
    }
    if (reference_.count(&o)) {
      check_message(s, o, rows);
    }
    data = std::move(rows);
    return true;
  }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
  if (storage_ == Storage::kCuda) {
    if (!o.texture) {
      o.texture = packer_.make_texture(o.kind, o.elements, o.rows);
      cuda_check(cudaGraphicsGLRegisterImage(
          &o.resource, o.texture, GL_TEXTURE_2D, cudaGraphicsRegisterFlagsReadOnly),
        "cudaGraphicsGLRegisterImage");
    }
    convert(s, o, src, o.texture);
    data = cuda_buffer_backend::allocate_buffer(bytes);
    {
      MappedResource mapped(o.resource, stream_);
      cudaArray_t array = nullptr;
      cuda_check(cudaGraphicsSubResourceGetMappedArray(&array, o.resource, 0, 0), "array");
      const size_t row = bytes / o.rows;
      {
        auto wh = cuda_buffer_backend::from_output_buffer(data, stream_);
        cuda_check(cudaMemcpy2DFromArrayAsync(wh.get_ptr(), row, array, 0, 0, row, o.rows,
          cudaMemcpyDeviceToDevice, stream_), "copy");
      }
      // Unmapping orders the copy before GL touches the texture again; the
      // consumer waits for the copy through the buffer's own event.
      mapped.unmap();
    }
    if (reference_.count(&o)) {
      Bytes got(bytes);
      {
        auto rh = cuda_buffer_backend::from_input_buffer(data, stream_);
        cuda_check(cudaMemcpyAsync(got.data(), rh.get_ptr(), bytes, cudaMemcpyDeviceToHost,
          stream_), "check");
      }
      cuda_check(cudaStreamSynchronize(stream_), "check sync");
      check_message(s, o, got);
    }
    return true;
  }
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
  if (storage_ == Storage::kQc) {
    data = qc_buffer_backend::allocate_buffer(bytes);
    const auto mapping = qc_buffer_backend::get_block_mapping(data);
    const auto identity = qc_buffer_backend::get_block_identity(data);
    if (!mapping || !identity) {
      throw std::runtime_error("qc buffer without a pooled block");
    }
    const auto key = std::make_tuple(identity->pool_instance_id, identity->block_id,
        mapping->fd, static_cast<int>(o.kind), o.elements, o.rows);
    unsigned int dmabuf_texture = 0;
    if (!o.copied_into_dmabuf) {
      auto it = dmabuf_textures_.find(key);
      if (it == dmabuf_textures_.end()) {
        std::string error;
        const unsigned int tex = packer_.texture_from_dmabuf(
          mapping->fd, o.kind, o.elements, o.rows, error);
        if (tex) {
          it = dmabuf_textures_.emplace(key, tex).first;
        } else {
          // Not every dma-buf is imported into GL: on the IQ-9075 those of one row are not
          // (eglCreateImageKHR fails with 0x3003, issue 14). A small output is then
          // converted into a texture of its own and its rows copied into the qc buffer: one
          // row of a lidar, a few kB a frame. A larger one stops its sensor (kMaxCopiedBytes).
          // Decided by the first block whose import fails, for the output's life: the pool's
          // blocks of a size are alike, and the import is not tried again.
          if (bytes > kMaxCopiedBytes) {
            throw std::runtime_error(
                    "its qc buffer is not imported into GL (" + error + "), and at " +
                    std::to_string(bytes) + " bytes a frame it is not copied into instead " +
                    "(at most " + std::to_string(kMaxCopiedBytes) + ")");
          }
          o.copied_into_dmabuf = true;
          gzwarn << "[gz_sensors_rosidl_buffer] " << s.cfg.name << " kind " << o.kind << ", " <<
            o.elements << " x " << o.rows << ": its qc buffer is not imported into GL (" <<
            error << "): converted into a texture and copied into the buffer, " << bytes <<
            " bytes a frame\n";
        }
      }
      if (!o.copied_into_dmabuf) {
        dmabuf_texture = it->second;
      }
    }
    if (o.copied_into_dmabuf) {
      if (!o.texture) {
        o.texture = packer_.make_texture(o.kind, o.elements, o.rows);
      }
      convert(s, o, src, o.texture);
      // The read waits for the conversion.
      const auto rows = GlPacker::read(o.texture, o.kind, o.elements, o.rows);
      if (rows.size() != bytes) {
        throw std::runtime_error("kind " + std::to_string(o.kind) + ": the conversion read " +
                "back " + std::to_string(rows.size()) + " bytes of " + std::to_string(bytes));
      }
      // A CPU write of the dma-buf: its lines are written to memory at the end, for a
      // reader on another device.
      uint8_t * p = qc_buffer_backend::get_data_ptr(data);
      {
        const CpuAccess write(mapping->fd, DMA_BUF_SYNC_WRITE);
        std::memcpy(p, rows.data(), bytes);
        if (!write.ok()) {
          warn_sync_failure(sync_failures_, s.cfg.name, write.error(),
            "a reader on another device may not see the copy");
        }
      }
      if (reference_.count(&o)) {
        check_message(s, o, {p, bytes});
      }
      return true;
    }
    convert(s, o, src, dmabuf_texture);
    // The HTP does not wait for GPU fences: the data must be complete before
    // anyone can read the message, so an incomplete one is not published.
    std::string wait_error;
    if (!packer_.finish(wait_error)) {
      // Logged the first time and every 100th: a stalled GPU fails every frame.
      if (incomplete_frames_++ % 100 == 0) {
        gzwarn << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": a frame is not published, "
               << "its qc buffer is not complete: " << wait_error << " (" << incomplete_frames_
               << " so far)\n";
      }
      if (reference_.erase(&o)) {
        // Its first frame: the check against the CPU readback is made again, whole,
        // with the next one (the reference is this frame's).
        o.order = RowOrderCheck();
      }
      return false;
    }
    // The qc pool's blocks are mapped cached on the CPU, and a block is used again, frame
    // after frame: the CPU's caches can still hold lines of an earlier frame of it (a CPU
    // reader of that message, as the backend's copy for a subscriber that does not take qc
    // buffers), and a CPU read of this frame would return them instead of what the GPU
    // wrote. So the CPU's lines of the block are invalidated now, before the message goes
    // out, for every CPU reader of it (the caches are the CPU's, not a process's): a read
    // fetches the frame from memory: this plugin's check below as well. (CpuAccess: the start
    // and end of a CPU read.)
    {
      const CpuAccess read(mapping->fd);
      if (!read.ok()) {
        warn_sync_failure(sync_failures_, s.cfg.name, read.error(),
          "a CPU reader of its qc buffers may see an earlier frame");
      }
    }
    if (reference_.count(&o)) {
      const uint8_t * p = qc_buffer_backend::get_data_ptr(data);
      check_message(s, o, {p, bytes});  // where it is: no copy
    }
    return true;
  }
#endif
  (void)src;
  (void)bytes;
  (void)data;
  throw std::runtime_error(
          std::string("storage '") + to_string(storage_) +
          "' is not available for the gpu mode");
}

}  // namespace gz_sensors_rosidl_buffer
