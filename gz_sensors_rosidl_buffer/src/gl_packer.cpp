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

#define GL_GLEXT_PROTOTYPES 1
#include "gl_packer.hpp"

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <GL/glext.h>

#include <string>
#include <vector>

#ifndef DRM_FORMAT_ABGR8888
// fourcc 'AB24': bytes R, G, B, A in memory.
#define DRM_FORMAT_ABGR8888 0x34324241
#endif

namespace gz_sensors_rosidl_buffer
{

namespace
{

const char * kVertex = R"(#version 330 core
void main()
{
  // One triangle that covers the viewport.
  vec2 p = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";

// Shared by every conversion: output texel (x, y) holds bytes 4x .. 4x+3 of
// message row y; row y comes from source row y, or the mirrored one with flip.
const char * kCommon = R"(#version 330 core
uniform ivec2 size;
uniform int flip;
layout(location = 0) out vec4 color;
vec4 bytes_of(uint u)
{
  return vec4(float(u & 255u), float((u >> 8) & 255u), float((u >> 16) & 255u),
              float(u >> 24)) / 255.0;
}
int src_row(int y) { return flip == 1 ? size.y - 1 - y : y; }
)";

const char * kShaderRgbFromCamera = R"(
uniform sampler2D src;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int row = src_row(o.y);
  vec4 r;
  for (int k = 0; k < 4; ++k) {
    int b = o.x * 4 + k;
    int px = b / 3;
    r[k] = texelFetch(src, ivec2(px, row), 0)[b - px * 3];
  }
  color = r;
}
)";

// As kRgbFromCamera; where the overlay has a color (not black) that color instead,
// as gz-sensors draws the bounding boxes into the camera image.
const char * kShaderRgbBoxesFromCamera = R"(
uniform sampler2D src;
uniform sampler2D overlay;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int row = src_row(o.y);
  vec4 r;
  for (int k = 0; k < 4; ++k) {
    int b = o.x * 4 + k;
    int px = b / 3;
    vec3 m = texelFetch(overlay, ivec2(px, o.y), 0).rgb;
    r[k] = any(notEqual(m, vec3(0.0))) ? m[b - px * 3] :
      texelFetch(src, ivec2(px, row), 0)[b - px * 3];
  }
  color = r;
}
)";

// The depth camera packs the color as R << 24 | G << 16 | B << 8 | A.
const char * kShaderRgbFromDepth = R"(
uniform usampler2D src;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int row = src_row(o.y);
  vec4 r;
  for (int k = 0; k < 4; ++k) {
    int b = o.x * 4 + k;
    int px = b / 3;
    uint c = texelFetch(src, ivec2(px, row), 0).w;
    r[k] = float((c >> uint(24 - 8 * (b - px * 3))) & 255u) / 255.0;
  }
  color = r;
}
)";

const char * kShaderDepthFromDepth = R"(
uniform usampler2D src;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  color = bytes_of(texelFetch(src, ivec2(o.x, src_row(o.y)), 0).x);
}
)";

// Points as gz-sensors' GpuLidarSensor writes them: x, y, z, intensity (float32),
// ring (uint16), padding to 24 bytes: 6 texels per point.
// With the lidar's range noise (kRangeNoiseGlsl, before this) on the range.
const char * kShaderCloudFromRays = R"(
uniform sampler2D src;
uniform vec4 rays;  // angle min, angle step, vertical min, vertical step
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int p = o.x / 6;
  int word = o.x - p * 6;
  vec4 t = texelFetch(src, ivec2(p, src_row(o.y)), 0);
  float range = noisy_range(t.x, uint(p + o.y * size.x));
  float azimuth = rays.x + float(p) * rays.y;
  float inclination = rays.z + float(o.y) * rays.w;
  uint u = 0u;
  if (word == 0) u = floatBitsToUint(range * cos(inclination) * cos(azimuth));
  else if (word == 1) u = floatBitsToUint(range * cos(inclination) * sin(azimuth));
  else if (word == 2) u = floatBitsToUint(range * sin(inclination));
  else if (word == 3) u = floatBitsToUint(t.y);
  else if (word == 4) u = uint(o.y) & 65535u;
  color = bytes_of(u);
}
)";

// Points as gz-sensors' RgbdCameraSensor writes them (PointCloudUtil::FillMsg, fields
// "xyz" and "rgb" not memory aligned): x, y, z (float32) copied bit for bit from the
// depth camera's point, then the color as the float32 "rgb" of PCL and RViz, little
// endian: bytes B, G, R, 0. The texture packs R << 24 | G << 16 | B << 8 | A, so that
// word is the packed color shifted right by 8. 4 texels per point.
const char * kShaderCloudFromDepth = R"(
uniform usampler2D src;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int p = o.x / 4;
  int word = o.x - p * 4;
  uvec4 t = texelFetch(src, ivec2(p, src_row(o.y)), 0);
  uint u = t.w >> 8u;
  if (word == 0) u = t.x;
  else if (word == 1) u = t.y;
  else if (word == 2) u = t.z;
  color = bytes_of(u);
}
)";

// The thermal camera's texture holds temperature / resolution, normalized to the
// texture's unsigned range: sampled as a float, scaled back to the integer stored.
const char * kShaderMono16FromThermal = R"(
uniform sampler2D src;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int row = src_row(o.y);
  uint a = uint(round(texelFetch(src, ivec2(o.x * 2, row), 0).r * 65535.0));
  uint b = uint(round(texelFetch(src, ivec2(o.x * 2 + 1, row), 0).r * 65535.0));
  color = bytes_of(a | (b << 16));
}
)";

const char * kShaderMono8FromThermal = R"(
uniform sampler2D src;
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int row = src_row(o.y);
  vec4 r;
  for (int k = 0; k < 4; ++k) {
    r[k] = round(texelFetch(src, ivec2(o.x * 4 + k, row), 0).r * 255.0) / 255.0;
  }
  color = r;
}
)";

// Segmentation camera texture rendered as a labels map (RGBA8: semantic, the label in
// R, G, B; panoptic, instance low and high bytes, label) -> rgb8, as the labels map
// gz-rendering computes from the colored map: there, every item of the background label
// is the background, that label in all three channels. (Rendered directly, a panoptic
// map numbers those items as instances, as any other label.)
const char * kShaderLabelsFromSegmentation = R"(
uniform sampler2D src;
const float background = 0.0;  // the background label, which gz-sensors never changes
void main()
{
  ivec2 o = ivec2(gl_FragCoord.xy);
  int row = src_row(o.y);
  vec4 r;
  for (int k = 0; k < 4; ++k) {
    int b = o.x * 4 + k;
    int px = b / 3;
    vec4 t = texelFetch(src, ivec2(px, row), 0);
    r[k] = round(t.z * 255.0) == background ? background / 255.0 : t[b - px * 3];
  }
  color = r;
}
)";

bool compile(GLuint shader, const std::vector<const char *> & sources, std::string & error)
{
  glShaderSource(shader, static_cast<GLsizei>(sources.size()), sources.data(), nullptr);
  glCompileShader(shader);
  GLint ok = 0;
  glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
  if (!ok) {
    char log[2048] = {0};
    glGetShaderInfoLog(shader, sizeof(log) - 1, nullptr, log);
    error = std::string("shader: ") + log;
  }
  return ok;
}

/// The GL state a draw changes, captured so it can be put back.
struct SavedState
{
  GLint draw_fb, read_fb, program, vao, active_texture, texture_2d, sampler, texture_2d_1,
    sampler_1;
  GLint viewport[4];
  GLboolean color_mask[4];
  GLboolean srgb, blend, depth, cull, scissor, stencil;

  SavedState()
  {
    glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &draw_fb);
    glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &read_fb);
    glGetIntegerv(GL_CURRENT_PROGRAM, &program);
    glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao);
    glGetIntegerv(GL_ACTIVE_TEXTURE, &active_texture);
    glActiveTexture(GL_TEXTURE1);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &texture_2d_1);
    glGetIntegerv(GL_SAMPLER_BINDING, &sampler_1);
    glActiveTexture(GL_TEXTURE0);
    glGetIntegerv(GL_TEXTURE_BINDING_2D, &texture_2d);
    glGetIntegerv(GL_SAMPLER_BINDING, &sampler);
    glGetIntegerv(GL_VIEWPORT, viewport);
    glGetBooleanv(GL_COLOR_WRITEMASK, color_mask);
    srgb = glIsEnabled(GL_FRAMEBUFFER_SRGB);
    blend = glIsEnabled(GL_BLEND);
    depth = glIsEnabled(GL_DEPTH_TEST);
    cull = glIsEnabled(GL_CULL_FACE);
    scissor = glIsEnabled(GL_SCISSOR_TEST);
    stencil = glIsEnabled(GL_STENCIL_TEST);
  }

  static void set(GLenum cap, GLboolean on)
  {
    if (on) {
      glEnable(cap);
    } else {
      glDisable(cap);
    }
  }

  ~SavedState()
  {
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, draw_fb);
    glBindFramebuffer(GL_READ_FRAMEBUFFER, read_fb);
    glUseProgram(program);
    glBindVertexArray(vao);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, texture_2d_1);
    glBindSampler(1, sampler_1);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, texture_2d);
    glBindSampler(0, sampler);
    glActiveTexture(active_texture);
    glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
    glColorMask(color_mask[0], color_mask[1], color_mask[2], color_mask[3]);
    set(GL_FRAMEBUFFER_SRGB, srgb);
    set(GL_BLEND, blend);
    set(GL_DEPTH_TEST, depth);
    set(GL_CULL_FACE, cull);
    set(GL_SCISSOR_TEST, scissor);
    set(GL_STENCIL_TEST, stencil);
  }
};

/// Name of the first GL call since the last check that raised an error, if any.
void first_error(const char * step, std::string & where)
{
  const GLenum e = glGetError();
  if (e != GL_NO_ERROR && where.empty()) {
    where = std::string(step) + " (0x" + std::to_string(e) + ")";
  }
}

GLuint g_sampler = 0;

}  // namespace

int GlPacker::element_bytes(Kind kind)
{
  switch (kind) {
    case kMono8FromThermal:
      return 1;
    case kMono16FromThermal:
      return 2;
    case kRgbFromCamera:
    case kRgbFromDepth:
    case kLabelsFromSegmentation:
    case kRgbBoxesFromCamera:
      return 3;
    case kDepthFromDepth:
      return 4;
    case kCloudFromRays:
      return 24;
    case kCloudFromDepth:
      return 16;
    default:
      return 0;
  }
}

bool GlPacker::init(std::string & error)
{
  const char * bodies[kKinds] = {kShaderRgbFromCamera, kShaderRgbFromDepth, kShaderDepthFromDepth,
    kShaderCloudFromRays, kShaderCloudFromDepth, kShaderMono16FromThermal,
    kShaderMono8FromThermal, kShaderLabelsFromSegmentation, kShaderRgbBoxesFromCamera};
  for (int k = 0; k < kKinds; ++k) {
    GLuint vs = glCreateShader(GL_VERTEX_SHADER);
    GLuint fs = glCreateShader(GL_FRAGMENT_SHADER);
    std::vector<const char *> sources = {kCommon, bodies[k]};
    if (k == kCloudFromRays) {
      sources.insert(sources.begin() + 1, kRangeNoiseGlsl);
    }
    if (!compile(vs, {kVertex}, error) || !compile(fs, sources, error)) {
      error = "conversion " + std::to_string(k) + ": " + error;
      return false;
    }
    GLuint program = glCreateProgram();
    glAttachShader(program, vs);
    glAttachShader(program, fs);
    glLinkProgram(program);
    glDeleteShader(vs);
    glDeleteShader(fs);
    GLint ok = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &ok);
    if (!ok) {
      char log[2048] = {0};
      glGetProgramInfoLog(program, sizeof(log) - 1, nullptr, log);
      error = "conversion " + std::to_string(k) + ": link: " + log;
      return false;
    }
    programs_[k] = {program, glGetUniformLocation(program, "src"),
      glGetUniformLocation(program, "size"), glGetUniformLocation(program, "flip"),
      glGetUniformLocation(program, "rays"), glGetUniformLocation(program, "overlay"),
      glGetUniformLocation(program, "noise"), glGetUniformLocation(program, "limits"),
      glGetUniformLocation(program, "seed")};
  }
  GLint vao_saved = 0;
  glGetIntegerv(GL_VERTEX_ARRAY_BINDING, &vao_saved);
  glGenVertexArrays(1, &vao_);
  glBindVertexArray(vao_saved);
  // Nearest sampling: integer textures are incomplete with linear filtering.
  if (!g_sampler) {
    glGenSamplers(1, &g_sampler);
    glSamplerParameteri(g_sampler, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glSamplerParameteri(g_sampler, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  }
  const GLenum err = glGetError();
  if (err != GL_NO_ERROR) {
    error = "GL error " + std::to_string(err) + " while setting up";
    return false;
  }
  return true;
}

unsigned int GlPacker::make_texture(Kind kind, int elements, int rows)
{
  GLint saved = 0;
  glActiveTexture(GL_TEXTURE0);
  glGetIntegerv(GL_TEXTURE_BINDING_2D, &saved);
  GLuint tex = 0;
  glGenTextures(1, &tex);
  glBindTexture(GL_TEXTURE_2D, tex);
  glTexStorage2D(GL_TEXTURE_2D, 1, GL_RGBA8, texels(kind, elements), rows);
  glBindTexture(GL_TEXTURE_2D, saved);
  return tex;
}

unsigned int GlPacker::texture_from_dmabuf(
  int fd, Kind kind, int elements, int rows, std::string & error)
{
  static auto create_image = reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(
    eglGetProcAddress("eglCreateImageKHR"));
  static auto destroy_image = reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(
    eglGetProcAddress("eglDestroyImageKHR"));
  static auto target_texture = reinterpret_cast<PFNGLEGLIMAGETARGETTEXTURE2DOESPROC>(
    eglGetProcAddress("glEGLImageTargetTexture2DOES"));
  if (!create_image || !target_texture) {
    error = "EGL image import is not available";
    return 0;
  }
  const EGLint attrs[] = {
    EGL_WIDTH, texels(kind, elements),
    EGL_HEIGHT, rows,
    EGL_LINUX_DRM_FOURCC_EXT, DRM_FORMAT_ABGR8888,
    EGL_DMA_BUF_PLANE0_FD_EXT, fd,
    EGL_DMA_BUF_PLANE0_OFFSET_EXT, 0,
    EGL_DMA_BUF_PLANE0_PITCH_EXT, elements * element_bytes(kind),
    EGL_NONE
  };
  EGLImageKHR image = create_image(
    eglGetCurrentDisplay(), EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attrs);
  if (image == EGL_NO_IMAGE_KHR) {
    error = "eglCreateImageKHR failed: 0x" + std::to_string(eglGetError());
    return 0;
  }
  GLint saved = 0;
  glActiveTexture(GL_TEXTURE0);
  glGetIntegerv(GL_TEXTURE_BINDING_2D, &saved);
  GLuint tex = 0;
  glGenTextures(1, &tex);
  glBindTexture(GL_TEXTURE_2D, tex);
  target_texture(GL_TEXTURE_2D, image);
  glBindTexture(GL_TEXTURE_2D, saved);
  // The texture keeps the storage alive; the EGLImage handle can go.
  if (destroy_image) {
    destroy_image(eglGetCurrentDisplay(), image);
  }
  const GLenum err = glGetError();
  if (err != GL_NO_ERROR) {
    error = "GL error " + std::to_string(err) + " binding the dma-buf";
    glDeleteTextures(1, &tex);
    return 0;
  }
  return tex;
}

unsigned int GlPacker::framebuffer_for(unsigned int texture)
{
  auto it = framebuffers_.find(texture);
  if (it != framebuffers_.end()) {
    return it->second;
  }
  GLuint fb = 0;
  glGenFramebuffers(1, &fb);
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, fb);
  glFramebufferTexture2D(GL_DRAW_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, texture, 0);
  const GLenum draw = GL_COLOR_ATTACHMENT0;
  glDrawBuffers(1, &draw);
  framebuffers_[texture] = fb;
  return fb;
}

bool GlPacker::convert(
  Kind kind, unsigned int src, int elements, int rows, bool flip, unsigned int dst,
  std::string & error, const Rays & rays, unsigned int overlay)
{
  // Errors left by other GL users of this context are not ours.
  while (glGetError() != GL_NO_ERROR) {}
  GLuint fetch = src;
  if (kind == kRgbFromCamera || kind == kRgbBoxesFromCamera) {
    // Read the bytes as stored: an RGBA8 (not sRGB) view of the same storage.
    auto view = views_.find(src);
    if (view == views_.end()) {
      GLuint v = 0;
      glGenTextures(1, &v);
      glTextureView(v, GL_TEXTURE_2D, src, GL_RGBA8, 0, 1, 0, 1);
      if (glGetError() != GL_NO_ERROR) {
        glDeleteTextures(1, &v);
        error = "cannot make an RGBA8 view of the camera texture";
        return false;
      }
      view = views_.emplace(src, v).first;
    }
    fetch = view->second;
  }
  if (src_info_[kind].empty()) {
    GLint target = 0, w = 0, h = 0, fmt = 0;
    glGetTextureParameteriv(src, GL_TEXTURE_TARGET, &target);
    glGetTextureLevelParameteriv(src, 0, GL_TEXTURE_WIDTH, &w);
    glGetTextureLevelParameteriv(src, 0, GL_TEXTURE_HEIGHT, &h);
    glGetTextureLevelParameteriv(src, 0, GL_TEXTURE_INTERNAL_FORMAT, &fmt);
    src_info_[kind] = "texture " + std::to_string(src) + ": target " + std::to_string(target) +
      ", " + std::to_string(w) + "x" + std::to_string(h) + ", format " + std::to_string(fmt);
    while (glGetError() != GL_NO_ERROR) {}
  }
  const Program & p = programs_[kind];
  std::string where;
  {
    SavedState saved;
    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, framebuffer_for(dst));
    const GLenum status = glCheckFramebufferStatus(GL_DRAW_FRAMEBUFFER);
    if (status != GL_FRAMEBUFFER_COMPLETE) {
      error = "output framebuffer incomplete: 0x" + std::to_string(status);
      return false;
    }
    first_error("bind framebuffer", where);
    glViewport(0, 0, texels(kind, elements), rows);
    glDisable(GL_FRAMEBUFFER_SRGB);
    glDisable(GL_BLEND);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_STENCIL_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glUseProgram(p.id);
    glBindVertexArray(vao_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, fetch);
    glBindSampler(0, g_sampler);
    if (p.overlay >= 0) {
      glActiveTexture(GL_TEXTURE1);
      glBindTexture(GL_TEXTURE_2D, overlay);
      glBindSampler(1, g_sampler);
      glUniform1i(p.overlay, 1);
      glActiveTexture(GL_TEXTURE0);
    }
    first_error("bind source", where);
    glUniform1i(p.src, 0);
    glUniform2i(p.size, elements, rows);
    glUniform1i(p.flip, flip ? 1 : 0);
    if (p.rays >= 0) {
      glUniform4f(p.rays, rays.angle_min, rays.angle_step, rays.vertical_min,
        rays.vertical_step);
    }
    if (p.noise >= 0) {
      const RangeNoise & n = rays.noise;
      glUniform4f(p.noise, n.mean, n.stddev, n.precision, n.on ? 1.0f : 0.0f);
      glUniform2f(p.limits, n.near, n.far);
      glUniform1ui(p.seed, rays.seed);
    }
    first_error("uniforms", where);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    first_error("draw", where);
  }
  first_error("restoring state", where);
  if (!where.empty()) {
    error = "GL error in " + where + "; source " + src_info_[kind];
    return false;
  }
  return true;
}

unsigned int GlPacker::make_overlay(int width, int height)
{
  GLuint tex = 0;
  glCreateTextures(GL_TEXTURE_2D, 1, &tex);
  glTextureStorage2D(tex, 1, GL_RGB8, width, height);
  const uint8_t zero[3] = {0, 0, 0};
  glClearTexImage(tex, 0, GL_RGB, GL_UNSIGNED_BYTE, zero);
  return tex;
}

void GlPacker::upload_overlay(
  unsigned int tex, int width, const uint8_t * rgb, int first, int count)
{
  if (count <= 0) {
    return;
  }
  // Unpack with no padding, row length or skips, whatever the context had set.
  const GLenum params[] = {GL_UNPACK_ALIGNMENT, GL_UNPACK_ROW_LENGTH, GL_UNPACK_SKIP_ROWS,
    GL_UNPACK_SKIP_PIXELS, GL_UNPACK_IMAGE_HEIGHT, GL_UNPACK_SKIP_IMAGES, GL_UNPACK_SWAP_BYTES,
    GL_UNPACK_LSB_FIRST};
  GLint saved[8];
  for (int i = 0; i < 8; ++i) {
    glGetIntegerv(params[i], &saved[i]);
    glPixelStorei(params[i], i == 0 ? 1 : 0);
  }
  GLint unpack_buffer = 0;
  glGetIntegerv(GL_PIXEL_UNPACK_BUFFER_BINDING, &unpack_buffer);
  glBindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
  glTextureSubImage2D(tex, 0, 0, first, width, count, GL_RGB, GL_UNSIGNED_BYTE,
    rgb + static_cast<size_t>(first) * width * 3);
  for (int i = 0; i < 8; ++i) {
    glPixelStorei(params[i], saved[i]);
  }
  glBindBuffer(GL_PIXEL_UNPACK_BUFFER, unpack_buffer);
}

void GlPacker::finish()
{
  GLsync sync = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
  glClientWaitSync(sync, GL_SYNC_FLUSH_COMMANDS_BIT, 2000000000ull);
  glDeleteSync(sync);
}

namespace
{

/// Packs pixels into client memory with no padding, row length or skips, whatever
/// the context had set, and restores the context's settings when it goes.
class TightPacking
{
public:
  TightPacking()
  {
    for (int i = 0; i < 8; ++i) {
      glGetIntegerv(kParams[i], &saved_[i]);
      glPixelStorei(kParams[i], i == 0 ? 1 : 0);
    }
    glGetIntegerv(GL_PIXEL_PACK_BUFFER_BINDING, &pack_buffer_);
    glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
    while (glGetError() != GL_NO_ERROR) {}
  }
  ~TightPacking()
  {
    for (int i = 0; i < 8; ++i) {
      glPixelStorei(kParams[i], saved_[i]);
    }
    glBindBuffer(GL_PIXEL_PACK_BUFFER, pack_buffer_);
  }

private:
  static constexpr GLenum kParams[8] = {GL_PACK_ALIGNMENT, GL_PACK_ROW_LENGTH,
    GL_PACK_SKIP_ROWS, GL_PACK_SKIP_PIXELS, GL_PACK_IMAGE_HEIGHT, GL_PACK_SKIP_IMAGES,
    GL_PACK_SWAP_BYTES, GL_PACK_LSB_FIRST};
  GLint saved_[8];
  GLint pack_buffer_ = 0;
};

}  // namespace

std::vector<uint8_t> GlPacker::read(unsigned int tex, Kind kind, int elements, int rows)
{
  std::vector<uint8_t> out(static_cast<size_t>(elements) * element_bytes(kind) * rows);
  TightPacking packing;
  glGetTextureImage(tex, 0, GL_RGBA, GL_UNSIGNED_BYTE, static_cast<GLsizei>(out.size()),
    out.data());
  if (glGetError() != GL_NO_ERROR) {
    out.clear();
  }
  return out;
}

std::vector<float> GlPacker::read_rays_row(unsigned int tex, int row, int elements)
{
  // Only the red (range) and green (intensity) channels of one row: 8 bytes a ray.
  std::vector<float> out(static_cast<size_t>(elements) * 2);
  TightPacking packing;
  glGetTextureSubImage(tex, 0, 0, row, 0, elements, 1, 1, GL_RG, GL_FLOAT,
    static_cast<GLsizei>(out.size() * sizeof(float)), out.data());
  if (glGetError() != GL_NO_ERROR) {
    out.clear();
  }
  return out;
}

}  // namespace gz_sensors_rosidl_buffer
