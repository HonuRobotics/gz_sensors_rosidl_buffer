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

#ifndef RENDERING__GL_PACKER_HPP_
#define RENDERING__GL_PACKER_HPP_

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "rendering/range_noise.hpp"

namespace gz_sensors_rosidl_buffer
{

/// Angles of a lidar's rays: first ray and step, horizontal and vertical; and the noise
/// of its ranges, with the seed of the frame.
struct LidarGeometry
{
  float angle_min = 0, angle_step = 0, vertical_min = 0, vertical_step = 0;
  RangeNoise noise;
  uint32_t seed = 0;
};

/// A GL or EGL code (an error, a framebuffer status, a format) as the headers and the
/// documentation write it: "0x0502" (GL_INVALID_OPERATION).
std::string gl_code(unsigned int code);

/// Turns what Gazebo renders into the bytes of a ROS message, on the GPU.
///
/// Each conversion is one draw into an RGBA8 image whose texels hold four
/// consecutive bytes of the message data: a texel row is a message row, so the
/// image is (row bytes / 4) texels wide. That image is either a texture of its own
/// (then copied elsewhere, e.g. by CUDA) or a dma-buf imported through EGL (then the
/// draw writes the message storage directly).
///
/// Conversions:
///   kRgbFromCamera   camera texture (RGBA8, sRGB-encoded) -> rgb8, 3 bytes/pixel.
///                    Read through an RGBA8 view: the stored bytes, no decoding.
///   kRgbFromDepth    depth camera texture (RGBA32UI: point xyz, packed color) ->
///                    rgb8 from the packed color, 3 bytes/pixel.
///   kDepthFromDepth  same texture -> 32FC1 depth (the point's x), 4 bytes/pixel; also
///                    the depth camera's, whose texture then holds no color.
///   kCloudFromDepth  same texture -> PointCloud2 points x, y, z (float32, the
///                    texture's own bits) and rgb (bytes B, G, R, 0), 16 bytes.
///   kCloudFromRays   GPU lidar texture (RGBA32F: range, intensity) -> PointCloud2
///                    points x, y, z, intensity (float32), ring (uint16), 24 bytes;
///                    with the lidar's range noise (range_noise.hpp), if it has one.
///   kMono16FromThermal  thermal camera texture (R16_UNORM: temperature / resolution)
///                    -> mono16, 2 bytes/pixel (little endian).
///   kMono8FromThermal   thermal camera texture (R8_UNORM) -> mono8, 1 byte/pixel.
///   kLabelsFromSegmentation  segmentation camera texture rendered as a labels map
///                    (RGBA8) -> rgb8 labels map, as gz-rendering computes it from the
///                    colored map (background label 0 in every channel), 3 bytes/pixel.
///   kRgbBoxesFromCamera  as kRgbFromCamera, with the pixels an overlay (RGB8, in
///                    message row order) sets replaced by the overlay's: the boxes
///                    gz-sensors' BoundingBoxCameraSensor draws on its image.
///   kCloudFromDepthGray  depth camera texture (no color) -> PointCloud2 points as
///                    kCloudFromDepth, but rgb is the depth as a gray, scaled by the
///                    frame's farthest depth (gz-sensors' DepthCameraSensor). A compute
///                    pass finds that depth first (GL 4.3); the gray is computed in double
///                    precision where the GL has it (GL_ARB_gpu_shader_fp64).
///
/// Every call needs the render thread's GL context to be current. The GL state a
/// draw changes is restored afterwards, so Ogre's own state tracking stays valid.
///
/// The context must be OpenGL 4.5 or later (kMinMajor.kMinMinor): texture views (4.3), the
/// depth reduction's compute shader (4.3), glClearTexImage (4.4) and direct state access
/// (4.5: glCreateTextures, glTextureStorage2D, glTextureSubImage2D, glGetTextureImage,
/// glGetTextureSubImage, glGetTexture*Parameteriv). init() checks it.
class GlPacker
{
public:
  /// The OpenGL version the conversions need.
  static constexpr int kMinMajor = 4, kMinMinor = 5;

  /// Whether a context of OpenGL `major`.`minor` can run the conversions.
  static bool version_supported(int major, int minor);

  /// A conversion: the message data it writes (an rgb8, 32FC1, mono16 or mono8 image, a
  /// labels map, a point cloud) From the render texture it reads. kKinds is their number.
  enum Kind
  {
    kRgbFromCamera = 0, kRgbFromDepth, kDepthFromDepth, kCloudFromRays, kCloudFromDepth,
    kMono16FromThermal, kMono8FromThermal, kLabelsFromSegmentation, kRgbBoxesFromCamera,
    kCloudFromDepthGray, kKinds
  };

  /// Bytes per element (pixel or point) of the output of a conversion.
  static int element_bytes(Kind kind);

  /// Lidar geometry, for kCloudFromRays.
  using Rays = LidarGeometry;

  GlPacker() = default;
  /// Touches no GL: a packer is destroyed where its owner is, which need not be where its
  /// context is current (the plugin's goes in the simulation thread). What it made is
  /// deleted by release(), before; without it, it stays with the context.
  ~GlPacker() = default;
  /// The GL objects have one owner: it can move, not be copied. The one moved from is as
  /// new (nothing to release).
  GlPacker(const GlPacker &) = delete;
  GlPacker & operator=(const GlPacker &) = delete;
  /// Takes the GL objects of `other`. What this one had made must have been released.
  GlPacker(GlPacker && other) noexcept;
  GlPacker & operator=(GlPacker && other) noexcept;

  /// Compile the programs. Returns false and sets `error` on failure: a context older
  /// than OpenGL kMinMajor.kMinMinor, or a shader that does not compile or link (what was
  /// made until then is released).
  bool init(std::string & error);

  /// Deletes every GL object the packer made and still has: its programs, vertex array and
  /// sampler, the depth reduction's program and texture, and the framebuffers and views of
  /// the textures it converted (see forget). Not the textures of make_texture,
  /// texture_from_dmabuf and make_overlay, which are their callers' (delete_texture). With
  /// the packer's context current. The packer is then as new: init() makes it usable again.
  void release();

  /// Whether init() succeeded and release() was not called since.
  bool ready() const {return ready_;}

  /// A texture to convert into, for elements x rows of `kind`.
  unsigned int make_texture(Kind kind, int elements, int rows);

  /// A texture whose storage is the dma-buf `fd` (linear, rows of elements x
  /// element bytes, no padding): converting into it writes the dma-buf. Returns 0
  /// and sets `error` on failure.
  unsigned int texture_from_dmabuf(
    int fd, Kind kind, int elements, int rows, std::string & error);

  /// Convert `src` (elements x rows) into `dst`. `flip` reverses the row order.
  /// `overlay` is the overlay texture of kRgbBoxesFromCamera. Returns false and sets
  /// `error` on a GL error.
  bool convert(
    Kind kind, unsigned int src, int elements, int rows, bool flip, unsigned int dst,
    std::string & error, const Rays & rays = Rays(), unsigned int overlay = 0);

  /// An overlay texture for kRgbBoxesFromCamera: RGB8, width x height, all zero
  /// (no pixel replaced).
  static unsigned int make_overlay(int width, int height);

  /// Upload rows [`first`, `first` + `count`) of `rgb` (width x height RGB8, tightly
  /// packed, message row order) into the overlay texture.
  static void upload_overlay(
    unsigned int tex, int width, const uint8_t * rgb, int first, int count);

  /// Wait until the GPU has finished every command issued so far, `timeout_ns` at most.
  /// Returns false and sets `error` if it has not by then, or the wait failed: what the
  /// commands write (a dma-buf, for a reader that does not wait for GPU fences) may then
  /// be incomplete.
  bool finish(std::string & error, uint64_t timeout_ns = 2000000000ull);

  /// Bytes of a converted image, read back through GL (for checking).
  static std::vector<uint8_t> read(unsigned int tex, Kind kind, int elements, int rows);

  /// Range and intensity of the `elements` rays of row `row` of a GPU lidar texture
  /// (RGBA32F), read back to the CPU: 2 floats per ray. Empty on a GL error.
  static std::vector<float> read_rays_row(unsigned int tex, int row, int elements);

  /// Forget what was made for a texture that is going (a sensor destroyed): its GL name
  /// can come back for another one.
  void forget(unsigned int texture);

  /// Deletes a texture of make_texture, texture_from_dmabuf or make_overlay (0: nothing),
  /// and what was made for it (forget).
  void delete_texture(unsigned int texture);

  /// What the source texture of each kind's first conversion looked like.
  const std::string & source_info(Kind kind) const {return src_info_[kind];}

private:
  /// A conversion's GL program and the locations of its uniforms (-1: it has none).
  struct Program
  {
    unsigned int id = 0;
    int src = -1, size = -1, flip = -1, rays = -1, overlay = -1, noise = -1, limits = -1,
      seed = -1, depth_max = -1;
  };

  /// The framebuffer that writes into `texture`, made once for each (0 if it cannot be).
  unsigned int framebuffer_for(unsigned int texture);
  /// The farthest depth of depth camera texture `src` into depth_max_ (compute pass).
  bool reduce_depth_max(unsigned int src, int width, int height, std::string & error);
  /// The RGBA8 texels a row of `elements` of a kind's output takes.
  static int texels(Kind kind, int elements) {return elements * element_bytes(kind) / 4;}

  /// Exchanges everything with `other` (the moves).
  void swap_with(GlPacker & other) noexcept;

  bool ready_ = false;
  Program programs_[kKinds];
  unsigned int vao_ = 0;
  unsigned int sampler_ = 0;  // nearest: what the conversions sample their sources with
  unsigned int reduce_ = 0, depth_max_ = 0;  // kCloudFromDepthGray's reduction
  std::map<unsigned int, unsigned int> framebuffers_;  // of each texture converted into
  std::map<unsigned int, unsigned int> views_;  // RGBA8, of each camera texture converted
  std::string src_info_[kKinds];
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // RENDERING__GL_PACKER_HPP_
