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
// The GPU conversions, for real: a headless EGL context (a software GL is enough), small
// source textures laid out as Gazebo's render textures, converted and compared with the
// message bytes computed here on the CPU. Skipped only where no OpenGL context can be made.

#define GL_GLEXT_PROTOTYPES 1
#include <EGL/egl.h>
#include <GL/gl.h>
#include <GL/glext.h>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "rendering/first_frame_check.hpp"
#include "rendering/gl_packer.hpp"
#include "rendering/gl_test_context.hpp"
#include "rendering/range_noise.hpp"

using gz_sensors_rosidl_buffer::GlPacker;
using gz_sensors_rosidl_buffer::gl_code;
using gz_sensors_rosidl_buffer::test::Context;
using gz_sensors_rosidl_buffer::test::renderer;
using Bytes = std::vector<uint8_t>;

namespace
{

/// A texture of immutable storage (as Ogre's, and what a texture view needs) with `data`.
GLuint texture(
  GLenum internal, int width, int height, GLenum format, GLenum type, const void * data)
{
  GLuint tex = 0;
  glGenTextures(1, &tex);
  glBindTexture(GL_TEXTURE_2D, tex);
  glTexStorage2D(GL_TEXTURE_2D, 1, internal, width, height);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, width, height, format, type, data);
  glBindTexture(GL_TEXTURE_2D, 0);
  return tex;
}

uint32_t bits(float v)
{
  uint32_t u;
  std::memcpy(&u, &v, 4);
  return u;
}

void put(Bytes & out, uint32_t v)
{
  for (int b = 0; b < 4; ++b) {
    out.push_back(static_cast<uint8_t>(v >> (8 * b)));
  }
}

float float_at(const Bytes & bytes, size_t offset)
{
  float v;
  std::memcpy(&v, &bytes[offset], 4);
  return v;
}

/// The fixture: a context and a packer ready to convert, or the test skipped.
class GlPackerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!context_.ok()) {
      GTEST_SKIP() << "no OpenGL context (EGL device, surfaceless or default display)";
    }
    std::string error;
    ASSERT_TRUE(packer_.init(error)) << error << " (" << renderer() << ")";
    RecordProperty("renderer", renderer());
    std::printf("GL context: %s\n", renderer().c_str());
  }

  /// `src` converted into a texture of its own, read back.
  Bytes convert(
    GlPacker::Kind kind, GLuint src, int elements, int rows, bool flip,
    const GlPacker::Rays & rays = GlPacker::Rays(), GLuint overlay = 0)
  {
    const GLuint dst = packer_.make_texture(kind, elements, rows);
    std::string error;
    EXPECT_TRUE(packer_.convert(kind, src, elements, rows, flip, dst, error, rays, overlay)) <<
      error;
    Bytes out = GlPacker::read(dst, kind, elements, rows);
    // Its GL name can come back for the next one: the packer's framebuffer of it goes too.
    packer_.forget(dst);
    glDeleteTextures(1, &dst);
    return out;
  }

  Context context_;
  GlPacker packer_;
};

/// Rows of `row_bytes` in the other order.
Bytes flipped(const Bytes & bytes, size_t row_bytes)
{
  Bytes out;
  for (size_t end = bytes.size(); end >= row_bytes; end -= row_bytes) {
    out.insert(out.end(), bytes.begin() + (end - row_bytes), bytes.begin() + end);
  }
  return out;
}

/// A camera's texture: RGBA8, sRGB encoded, `width` x `height`, every byte different from
/// its neighbours'; and the rgb8 image of it.
GLuint camera_texture(int width, int height, Bytes & rgb)
{
  Bytes rgba;
  for (int i = 0; i < width * height; ++i) {
    const uint8_t p[4] = {static_cast<uint8_t>(i * 7 + 1), static_cast<uint8_t>(i * 5 + 100),
      static_cast<uint8_t>(255 - i * 3), 255};
    rgba.insert(rgba.end(), p, p + 4);
    rgb.insert(rgb.end(), p, p + 3);
  }
  return texture(GL_SRGB8_ALPHA8, width, height, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
}

}  // namespace

TEST(GlCode, IsHexAsTheHeadersWriteIt)
{
  EXPECT_EQ("0x0502", gl_code(GL_INVALID_OPERATION));
  EXPECT_EQ("0x0500", gl_code(GL_INVALID_ENUM));
  EXPECT_EQ("0x8CD6", gl_code(GL_FRAMEBUFFER_INCOMPLETE_ATTACHMENT));
  EXPECT_EQ("0x3003", gl_code(EGL_BAD_ALLOC));
  EXPECT_EQ("0x0000", gl_code(GL_NO_ERROR));
  EXPECT_EQ("0x8C43", gl_code(GL_SRGB8_ALPHA8));
}

TEST(GlVersion, NeedsDirectStateAccess)
{
  EXPECT_TRUE(GlPacker::version_supported(4, 5));
  EXPECT_TRUE(GlPacker::version_supported(4, 6));
  EXPECT_TRUE(GlPacker::version_supported(5, 0));
  EXPECT_FALSE(GlPacker::version_supported(4, 4));
  EXPECT_FALSE(GlPacker::version_supported(4, 3));
  EXPECT_FALSE(GlPacker::version_supported(3, 3));
  EXPECT_FALSE(GlPacker::version_supported(3, 6));
}

TEST_F(GlPackerTest, RgbFromCamera)
{
  const int w = 8, h = 4;
  Bytes rgb;
  const GLuint src = camera_texture(w, h, rgb);
  EXPECT_EQ(rgb, convert(GlPacker::kRgbFromCamera, src, w, h, false));
  EXPECT_EQ(flipped(rgb, w * 3), convert(GlPacker::kRgbFromCamera, src, w, h, true));
  EXPECT_NE(std::string::npos, packer_.source_info(GlPacker::kRgbFromCamera).find(
      "format " + gl_code(GL_SRGB8_ALPHA8))) << packer_.source_info(GlPacker::kRgbFromCamera);
  packer_.forget(src);
  glDeleteTextures(1, &src);
}

TEST_F(GlPackerTest, RgbBoxesFromCamera)
{
  const int w = 8, h = 4;
  Bytes rgb;
  const GLuint src = camera_texture(w, h, rgb);
  // The overlay, in message row order: a green pixel, a line of row 2; elsewhere nothing.
  Bytes overlay(rgb.size(), 0);
  auto draw = [&](int x, int y) {
      overlay[(y * w + x) * 3 + 1] = 255;
    };
  draw(3, 0);
  for (int x = 1; x < 7; ++x) {
    draw(x, 2);
  }
  const GLuint tex = GlPacker::make_overlay(w, h);
  GlPacker::upload_overlay(tex, w, overlay.data(), 0, h);
  for (bool flip : {false, true}) {
    Bytes expected = flip ? flipped(rgb, w * 3) : rgb;
    for (size_t i = 0; i < expected.size(); i += 3) {
      if (overlay[i + 1]) {
        std::memcpy(&expected[i], &overlay[i], 3);
      }
    }
    EXPECT_EQ(expected, convert(GlPacker::kRgbBoxesFromCamera, src, w, h, flip,
      GlPacker::Rays(), tex)) << "flip " << flip;
  }
  // Only the rows uploaded change: row 2 cleared, row 0 kept.
  std::fill(overlay.begin(), overlay.end(), 0);
  GlPacker::upload_overlay(tex, w, overlay.data(), 2, 1);
  Bytes expected = rgb;
  expected[3 * 3] = 0;
  expected[3 * 3 + 1] = 255;
  expected[3 * 3 + 2] = 0;
  EXPECT_EQ(expected, convert(GlPacker::kRgbBoxesFromCamera, src, w, h, false,
    GlPacker::Rays(), tex));
  packer_.forget(src);
  glDeleteTextures(1, &src);
  glDeleteTextures(1, &tex);
}

// The depth camera's texture: the point's x (the depth), y, z as float bits, and the color
// packed R << 24 | G << 16 | B << 8 | A.
TEST_F(GlPackerTest, DepthCameraTexture)
{
  const int w = 4, h = 3;
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<uint32_t> texels;
  Bytes rgb, depth, cloud, gray;
  for (int i = 0; i < w * h; ++i) {
    // Depths 1, 2, 4, 8 (the farthest) and the sky: grays that are exact in any precision.
    const float x = i == 5 ? inf : i == 6 ? -inf : static_cast<float>(1 << (i % 4));
    const float y = 0.25f * static_cast<float>(i) - 1.0f, z = -0.5f * static_cast<float>(i);
    const uint32_t r = 10 + i, g = 100 + i, b = 200 + i;
    const uint32_t texel[4] = {bits(x), bits(y), bits(z), r << 24 | g << 16 | b << 8 | 255};
    texels.insert(texels.end(), texel, texel + 4);
    rgb.insert(rgb.end(), {static_cast<uint8_t>(r), static_cast<uint8_t>(g),
        static_cast<uint8_t>(b)});
    put(depth, bits(x));
    for (Bytes * points : {&cloud, &gray}) {
      put(*points, bits(x));
      put(*points, bits(y));
      put(*points, bits(z));
    }
    put(cloud, b | g << 8 | r << 16);  // bytes B, G, R, 0
    // 255 - depth * 255 / farthest, as an unsigned char; 0 for the sky.
    const uint32_t level = std::isinf(x) ? 0 : static_cast<uint32_t>(255.0 - x * (255.0 / 8.0));
    put(gray, level * 0x10101u);
  }
  const GLuint src = texture(GL_RGBA32UI, w, h, GL_RGBA_INTEGER, GL_UNSIGNED_INT,
      texels.data());
  for (bool flip : {false, true}) {
    auto expect = [flip](const Bytes & bytes, size_t row) {
        return flip ? flipped(bytes, row) : bytes;
      };
    EXPECT_EQ(expect(rgb, w * 3), convert(GlPacker::kRgbFromDepth, src, w, h, flip));
    EXPECT_EQ(expect(depth, w * 4), convert(GlPacker::kDepthFromDepth, src, w, h, flip));
    EXPECT_EQ(expect(cloud, w * 16), convert(GlPacker::kCloudFromDepth, src, w, h, flip));
    EXPECT_EQ(expect(gray, w * 16), convert(GlPacker::kCloudFromDepthGray, src, w, h, flip));
  }
  glDeleteTextures(1, &src);
}

// A frame with no finite depth: every gray is 0, as on the CPU (255 / 0 there).
TEST_F(GlPackerTest, DepthGrayOfAnEmptyFrame)
{
  const int w = 4, h = 2;
  const uint32_t sky = bits(std::numeric_limits<float>::infinity());
  std::vector<uint32_t> texels;
  Bytes expected;
  for (int i = 0; i < w * h; ++i) {
    texels.insert(texels.end(), {sky, sky, sky, 0u});
    for (uint32_t word : {sky, sky, sky, 0u}) {
      put(expected, word);
    }
  }
  const GLuint src = texture(GL_RGBA32UI, w, h, GL_RGBA_INTEGER, GL_UNSIGNED_INT,
      texels.data());
  EXPECT_EQ(expected, convert(GlPacker::kCloudFromDepthGray, src, w, h, false));
  glDeleteTextures(1, &src);
}

TEST_F(GlPackerTest, Thermal)
{
  const int w = 8, h = 3;
  std::vector<uint16_t> kelvin;
  Bytes mono16, mono8, levels;
  for (int i = 0; i < w * h; ++i) {
    const uint16_t v = static_cast<uint16_t>(28815 + 1237 * i);  // 288.15 K and up
    kelvin.push_back(v);
    mono16.push_back(static_cast<uint8_t>(v & 0xFF));
    mono16.push_back(static_cast<uint8_t>(v >> 8));
    levels.push_back(static_cast<uint8_t>(i * 11));
  }
  mono8 = levels;
  const GLuint l16 = texture(GL_R16, w, h, GL_RED, GL_UNSIGNED_SHORT, kelvin.data());
  const GLuint l8 = texture(GL_R8, w, h, GL_RED, GL_UNSIGNED_BYTE, levels.data());
  EXPECT_EQ(mono16, convert(GlPacker::kMono16FromThermal, l16, w, h, false));
  EXPECT_EQ(flipped(mono16, w * 2), convert(GlPacker::kMono16FromThermal, l16, w, h, true));
  EXPECT_EQ(mono8, convert(GlPacker::kMono8FromThermal, l8, w, h, false));
  EXPECT_EQ(flipped(mono8, w), convert(GlPacker::kMono8FromThermal, l8, w, h, true));
  glDeleteTextures(1, &l16);
  glDeleteTextures(1, &l8);
}

// A labels map rendered directly: the pixels of the background label (0, in B) are 0 in
// every channel, the others as they are.
TEST_F(GlPackerTest, LabelsFromSegmentation)
{
  const int w = 4, h = 2;
  const uint8_t rgba[w * h * 4] = {
    10, 10, 10, 255, 7, 1, 0, 255, 3, 0, 20, 255, 0, 0, 0, 255,
    1, 2, 30, 255, 255, 255, 0, 0, 20, 20, 20, 255, 0, 9, 1, 255};
  const Bytes expected = {
    10, 10, 10, 0, 0, 0, 3, 0, 20, 0, 0, 0,
    1, 2, 30, 0, 0, 0, 20, 20, 20, 0, 9, 1};
  const GLuint src = texture(GL_RGBA8, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
  EXPECT_EQ(expected, convert(GlPacker::kLabelsFromSegmentation, src, w, h, false));
  EXPECT_EQ(flipped(expected, w * 3),
    convert(GlPacker::kLabelsFromSegmentation, src, w, h, true));
  glDeleteTextures(1, &src);
}

// A lidar's default geometry (a full turn, flat rings) with no return: the points are not
// finite on every axis, with the sign the factor gives where it is not zero; where it is
// (y at +-pi, z), which of +inf, -inf and NaN is the GPU's rounding: not compared.
TEST_F(GlPackerTest, CloudFromRaysWithoutReturnOverAFullTurn)
{
  const int w = 64, h = 4;
  const float inf = std::numeric_limits<float>::infinity();
  const float pi = 3.14159265358979323846f;
  std::vector<float> texels;
  for (int i = 0; i < w * h; ++i) {
    texels.insert(texels.end(), {inf, 0.0f, 0.0f, 0.0f});
  }
  const GLuint src = texture(GL_RGBA32F, w, h, GL_RGBA, GL_FLOAT, texels.data());
  GlPacker::Rays rays;
  rays.angle_min = -pi;
  rays.angle_step = 2 * pi / (w - 1);
  const Bytes got = convert(GlPacker::kCloudFromRays, src, w, h, false, rays);
  ASSERT_EQ(static_cast<size_t>(w * h * 24), got.size());
  for (int j = 0; j < h; ++j) {
    for (int i = 0; i < w; ++i) {
      const std::string where = "ray " + std::to_string(i) + " ring " + std::to_string(j);
      const size_t at = static_cast<size_t>(j * w + i) * 24;
      const float az = rays.angle_min + static_cast<float>(i) * rays.angle_step;
      const float x = float_at(got, at), y = float_at(got, at + 4);
      EXPECT_EQ(std::cos(az) > 0 ? inf : -inf, x) << where;
      if (i > 0 && i < w - 1) {
        EXPECT_EQ(std::sin(az) > 0 ? inf : -inf, y) << where;
      } else {
        EXPECT_FALSE(std::isfinite(y)) << where << ": " << y;
      }
      EXPECT_FALSE(std::isfinite(float_at(got, at + 8))) << where;
    }
  }
  glDeleteTextures(1, &src);
}

// The lidar's texture (range, intensity) into points, as the cpu mode computes them from
// the same ranges: with and without the range noise, whose samples are the same on both.
TEST_F(GlPackerTest, CloudFromRays)
{
  const int w = 8, h = 3;
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> texels;
  for (int i = 0; i < w * h; ++i) {
    const float range = i == 4 ? inf : i == 9 ? -inf : i == 13 ? std::nanf("") :
      1.0f + 0.37f * static_cast<float>(i);
    texels.insert(texels.end(), {range, 100.0f + static_cast<float>(i), 0.0f, 0.0f});
  }
  const GLuint src = texture(GL_RGBA32F, w, h, GL_RGBA, GL_FLOAT, texels.data());
  GlPacker::Rays rays;
  rays.angle_min = -1.2f;
  rays.angle_step = 2.4f / (w - 1);
  rays.vertical_min = -0.26f;
  rays.vertical_step = 0.52f / (h - 1);
  rays.seed = 12345u;
  for (bool noise : {false, true}) {
    if (noise) {
      rays.noise = {true, 0.02f, 0.05f, 0.001f, 0.5f, 8.0f};
    }
    for (bool flip : {false, true}) {
      const Bytes got = convert(GlPacker::kCloudFromRays, src, w, h, flip, rays);
      ASSERT_EQ(static_cast<size_t>(w * h * 24), got.size());
      // The layout the gpu mode's check takes a lidar's point to have (kLidarPointWords)
      // is the one read here: six words, the last two of them (the ring and the padding,
      // below) no floats. A conversion with another layout fails this test, and with it
      // tells that the constant is to change.
      ASSERT_EQ(24u, gz_sensors_rosidl_buffer::kLidarPointWords.step * 4);
      ASSERT_EQ(0b110000u, gz_sensors_rosidl_buffer::kLidarPointWords.exact);
      for (int j = 0; j < h; ++j) {
        for (int i = 0; i < w; ++i) {
          const std::string where = "noise " + std::to_string(noise) + " flip " +
            std::to_string(flip) + " ray " + std::to_string(i) + " ring " + std::to_string(j);
          // Message row j: ring j, its ranges from the texture's row j or its mirror.
          const float * texel = &texels[((flip ? h - 1 - j : j) * w + i) * 4];
          float r = texel[0];
          if (noise) {
            r = gz_sensors_rosidl_buffer::noisy_range(rays.noise, r,
                static_cast<uint32_t>(j * w + i), rays.seed);
          }
          const float az = rays.angle_min + static_cast<float>(i) * rays.angle_step;
          const float incl = rays.vertical_min + static_cast<float>(j) * rays.vertical_step;
          const float xyz[3] = {r * std::cos(incl) * std::cos(az),
            r * std::cos(incl) * std::sin(az), r * std::sin(incl)};
          const size_t at = static_cast<size_t>(j * w + i) * 24;
          for (int a = 0; a < 3; ++a) {
            const float v = float_at(got, at + 4 * a);
            if (std::isfinite(xyz[a])) {
              // The same operations, up to the rounding of the GPU's log, cos and sin
              // (and, with a precision, of a range at the edge of a step).
              EXPECT_NEAR(xyz[a], v, noise ? 2e-3 : 1e-5 * std::max(1.0f, std::fabs(xyz[a]))) <<
                where << " axis " << a;
            } else {
              EXPECT_TRUE(std::isnan(xyz[a]) ? std::isnan(v) : v == xyz[a]) << where <<
                " axis " << a << ": " << v << " for " << xyz[a];
            }
          }
          EXPECT_EQ(texel[1], float_at(got, at + 12)) << where;
          uint32_t ring[2];
          std::memcpy(ring, &got[at + 16], 8);
          EXPECT_EQ(static_cast<uint32_t>(j), ring[0]) << where;
          EXPECT_EQ(0u, ring[1]) << where;
        }
      }
    }
  }
  // The LaserScan's ring: range and intensity of one row, read back.
  const std::vector<float> row = GlPacker::read_rays_row(src, 1, w);
  ASSERT_EQ(static_cast<size_t>(w * 2), row.size());
  for (int i = 0; i < w; ++i) {
    const float range = texels[(w + i) * 4];
    EXPECT_TRUE(std::isnan(range) ? std::isnan(row[i * 2]) : row[i * 2] == range) << i;
    EXPECT_EQ(texels[(w + i) * 4 + 1], row[i * 2 + 1]) << i;
  }
  EXPECT_TRUE(GlPacker::read_rays_row(src, h, w).empty());  // no such row: a GL error
  while (glGetError() != GL_NO_ERROR) {}
  glDeleteTextures(1, &src);
}

// Ogre tracks the GL state itself: a conversion leaves it as it found it.
TEST_F(GlPackerTest, ConvertRestoresTheGlState)
{
  const int w = 8, h = 4;
  Bytes rgb;
  const GLuint src = camera_texture(w, h, rgb);
  const GLuint dst = packer_.make_texture(GlPacker::kRgbFromCamera, w, h);
  GLuint other = 0, fb = 0, vao = 0;
  glGenTextures(1, &other);
  glGenFramebuffers(1, &fb);
  glGenVertexArrays(1, &vao);
  glBindFramebuffer(GL_FRAMEBUFFER, fb);
  glBindVertexArray(vao);
  glViewport(1, 2, 30, 40);
  glEnable(GL_BLEND);
  glEnable(GL_DEPTH_TEST);
  glEnable(GL_SCISSOR_TEST);
  glEnable(GL_FRAMEBUFFER_SRGB);
  glColorMask(GL_TRUE, GL_FALSE, GL_TRUE, GL_FALSE);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, other);
  glActiveTexture(GL_TEXTURE3);
  std::string error;
  ASSERT_TRUE(packer_.convert(GlPacker::kRgbFromCamera, src, w, h, false, dst, error)) << error;
  EXPECT_EQ(rgb, GlPacker::read(dst, GlPacker::kRgbFromCamera, w, h));

  GLint value[4] = {0, 0, 0, 0};
  glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, value);
  EXPECT_EQ(static_cast<GLint>(fb), value[0]);
  glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, value);
  EXPECT_EQ(static_cast<GLint>(fb), value[0]);
  glGetIntegerv(GL_VERTEX_ARRAY_BINDING, value);
  EXPECT_EQ(static_cast<GLint>(vao), value[0]);
  glGetIntegerv(GL_CURRENT_PROGRAM, value);
  EXPECT_EQ(0, value[0]);
  glGetIntegerv(GL_ACTIVE_TEXTURE, value);
  EXPECT_EQ(GL_TEXTURE3, value[0]);
  glActiveTexture(GL_TEXTURE0);
  glGetIntegerv(GL_TEXTURE_BINDING_2D, value);
  EXPECT_EQ(static_cast<GLint>(other), value[0]);
  glGetIntegerv(GL_SAMPLER_BINDING, value);
  EXPECT_EQ(0, value[0]);
  glGetIntegerv(GL_VIEWPORT, value);
  EXPECT_EQ(1, value[0]);
  EXPECT_EQ(2, value[1]);
  EXPECT_EQ(30, value[2]);
  EXPECT_EQ(40, value[3]);
  GLboolean mask[4];
  glGetBooleanv(GL_COLOR_WRITEMASK, mask);
  EXPECT_TRUE(mask[0] && !mask[1] && mask[2] && !mask[3]);
  EXPECT_TRUE(glIsEnabled(GL_BLEND));
  EXPECT_TRUE(glIsEnabled(GL_DEPTH_TEST));
  EXPECT_TRUE(glIsEnabled(GL_SCISSOR_TEST));
  EXPECT_TRUE(glIsEnabled(GL_FRAMEBUFFER_SRGB));
  EXPECT_FALSE(glIsEnabled(GL_CULL_FACE));
  EXPECT_EQ(static_cast<GLenum>(GL_NO_ERROR), glGetError());

  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glBindVertexArray(0);
  packer_.forget(src);
  packer_.forget(dst);
  glDeleteTextures(1, &src);
  glDeleteTextures(1, &dst);
  glDeleteTextures(1, &other);
  glDeleteFramebuffers(1, &fb);
  glDeleteVertexArrays(1, &vao);
}

// A GL error of a conversion is reported with its code in hex and the step it was in.
TEST_F(GlPackerTest, AFailedConversionSaysWhy)
{
  const int w = 8, h = 4;
  const GLuint dst = packer_.make_texture(GlPacker::kDepthFromDepth, w, h);
  std::string error;
  // No such source texture.
  EXPECT_FALSE(packer_.convert(GlPacker::kDepthFromDepth, 987654u, w, h, false, dst, error));
  EXPECT_NE(std::string::npos, error.find("GL error in bind source (0x0502)")) << error;
  // Nothing to draw into.
  error.clear();
  Bytes rgb;
  const GLuint src = camera_texture(w, h, rgb);
  EXPECT_FALSE(packer_.convert(GlPacker::kRgbFromCamera, src, w, h, false, 987655u, error));
  EXPECT_FALSE(error.empty());
  EXPECT_EQ(std::string::npos, error.find("0x3")) << error;  // 36xxx: a decimal after 0x
  while (glGetError() != GL_NO_ERROR) {}
  packer_.forget(src);
  packer_.forget(987655u);
  glDeleteTextures(1, &src);
  glDeleteTextures(1, &dst);
}

// A camera texture whose storage has no RGBA8 view (texels of 64 bits, not 32) is
// refused, with why.
TEST_F(GlPackerTest, ASourceWithoutAnRgba8ViewIsRefused)
{
  const int w = 8, h = 4;
  const std::vector<float> zeros(static_cast<size_t>(w) * h * 4, 0.0f);
  const GLuint src = texture(GL_RGBA16F, w, h, GL_RGBA, GL_FLOAT, zeros.data());
  const GLuint dst = packer_.make_texture(GlPacker::kRgbFromCamera, w, h);
  std::string error;
  EXPECT_FALSE(packer_.convert(GlPacker::kRgbFromCamera, src, w, h, false, dst, error));
  EXPECT_EQ("cannot make an RGBA8 view of the camera texture", error);
  EXPECT_EQ(static_cast<GLenum>(GL_NO_ERROR), glGetError());
  packer_.forget(dst);
  glDeleteTextures(1, &src);
  glDeleteTextures(1, &dst);
}

// What is not a dma-buf is not imported: no texture, and the reason.
TEST_F(GlPackerTest, WhatIsNoDmaBufIsNotImported)
{
  std::string error;
  EXPECT_EQ(0u, packer_.texture_from_dmabuf(-1, GlPacker::kRgbFromCamera, 64, 4, error));
  // EGL's error code (0x30..), or that this EGL has no image import at all.
  EXPECT_TRUE(error.find("eglCreateImageKHR failed: 0x30") == 0 ||
    error == "EGL image import is not available") << error;
  while (glGetError() != GL_NO_ERROR) {}
}

// Reading back a texture that is none gives nothing; no rows of an overlay is no upload;
// a kind that is none has no bytes.
TEST_F(GlPackerTest, NothingOfWhatIsNotThere)
{
  EXPECT_TRUE(GlPacker::read(987656u, GlPacker::kRgbFromCamera, 8, 4).empty());
  EXPECT_TRUE(GlPacker::read_rays_row(987656u, 0, 8).empty());
  while (glGetError() != GL_NO_ERROR) {}
  const int w = 8, h = 4;
  const GLuint overlay = GlPacker::make_overlay(w, h);
  const Bytes rgb(static_cast<size_t>(w) * h * 3, 200);
  GlPacker::upload_overlay(overlay, w, rgb.data(), 0, 0);
  EXPECT_EQ(static_cast<GLenum>(GL_NO_ERROR), glGetError());
  Bytes got(rgb.size(), 1);
  glGetTextureImage(overlay, 0, GL_RGB, GL_UNSIGNED_BYTE, static_cast<GLsizei>(got.size()),
    got.data());
  EXPECT_EQ(Bytes(rgb.size(), 0), got);
  glDeleteTextures(1, &overlay);
  EXPECT_EQ(0, GlPacker::element_bytes(static_cast<GlPacker::Kind>(99)));
}

// finish() returns once the GPU is done, and says so when it is not in time.
TEST_F(GlPackerTest, Finish)
{
  const int w = 8, h = 4;
  Bytes rgb;
  const GLuint src = camera_texture(w, h, rgb);
  const GLuint dst = packer_.make_texture(GlPacker::kRgbFromCamera, w, h);
  std::string error;
  ASSERT_TRUE(packer_.convert(GlPacker::kRgbFromCamera, src, w, h, false, dst, error)) << error;
  EXPECT_TRUE(packer_.finish(error)) << error;
  EXPECT_TRUE(error.empty()) << error;
  EXPECT_EQ(rgb, GlPacker::read(dst, GlPacker::kRgbFromCamera, w, h));
  packer_.forget(src);
  packer_.forget(dst);
  glDeleteTextures(1, &src);
  glDeleteTextures(1, &dst);
}

namespace
{

/// The names, of those up to `limit`, that are GL objects of the context: programs,
/// shaders, textures, framebuffers, samplers and vertex arrays, in that order. Not the
/// programs and shaders that are deleted (GL_DELETE_STATUS) and that the context still
/// has: a driver may keep the program of its last draw until the next one (Mesa does).
std::vector<std::vector<GLuint>> objects(GLuint limit = 512)
{
  std::vector<std::vector<GLuint>> found(6);
  for (GLuint name = 1; name <= limit; ++name) {
    GLint deleted = GL_FALSE;
    if (glIsProgram(name)) {
      glGetProgramiv(name, GL_DELETE_STATUS, &deleted);
    } else if (glIsShader(name)) {
      glGetShaderiv(name, GL_DELETE_STATUS, &deleted);
    }
    const GLboolean is[6] = {glIsProgram(name) && !deleted, glIsShader(name) && !deleted,
      glIsTexture(name), glIsFramebuffer(name), glIsSampler(name), glIsVertexArray(name)};
    for (int kind = 0; kind < 6; ++kind) {
      if (is[kind]) {
        found[kind].push_back(name);
      }
    }
  }
  return found;
}

/// The packer used as the plugin uses it: a camera, a bounding box camera's overlay and
/// the depth reduction, whose textures stay (as a sensor's).
struct Used
{
  GLuint camera = 0, depth = 0, image = 0, cloud = 0, overlay = 0;
};

Used use(GlPacker & packer)
{
  const int w = 8, h = 4;
  Used used;
  Bytes rgb;
  used.camera = camera_texture(w, h, rgb);
  used.image = packer.make_texture(GlPacker::kRgbBoxesFromCamera, w, h);
  used.overlay = GlPacker::make_overlay(w, h);
  std::string error;
  EXPECT_TRUE(packer.convert(GlPacker::kRgbBoxesFromCamera, used.camera, w, h, false,
    used.image, error, GlPacker::Rays(), used.overlay)) << error;
  const std::vector<uint32_t> points(w * h * 4, bits(1.0f));
  used.depth = texture(GL_RGBA32UI, w, h, GL_RGBA_INTEGER, GL_UNSIGNED_INT, points.data());
  used.cloud = packer.make_texture(GlPacker::kCloudFromDepthGray, w, h);
  EXPECT_TRUE(packer.convert(GlPacker::kCloudFromDepthGray, used.depth, w, h, false,
    used.cloud, error)) << error;
  return used;
}

}  // namespace

TEST_F(GlPackerTest, ReleaseDeletesWhatThePackerMade)
{
  // The fixture's packer goes first: the context is as before any packer.
  packer_.release();
  EXPECT_FALSE(packer_.ready());
  const auto before = objects();

  GlPacker packer;
  std::string error;
  ASSERT_TRUE(packer.init(error)) << error;
  EXPECT_TRUE(packer.ready());
  const Used used = use(packer);
  const auto made = objects();
  EXPECT_GT(made[0].size(), before[0].size());  // programs
  EXPECT_GT(made[2].size(), before[2].size());  // textures
  EXPECT_GT(made[3].size(), before[3].size());  // framebuffers
  EXPECT_GT(made[4].size(), before[4].size());  // the sampler
  EXPECT_GT(made[5].size(), before[5].size());  // the vertex array

  // A sensor's textures, as the plugin deletes them; then the packer's own.
  packer.forget(used.camera);
  packer.delete_texture(used.image);
  packer.delete_texture(used.cloud);
  packer.delete_texture(used.overlay);
  packer.delete_texture(0);
  EXPECT_FALSE(glIsTexture(used.image));
  EXPECT_FALSE(glIsTexture(used.overlay));
  packer.release();
  EXPECT_FALSE(packer.ready());
  // The test's own sources.
  glDeleteTextures(1, &used.camera);
  glDeleteTextures(1, &used.depth);
  EXPECT_EQ(before, objects());
  EXPECT_EQ(static_cast<GLenum>(GL_NO_ERROR), glGetError());
  // Nothing left to release.
  packer.release();
  EXPECT_EQ(before, objects());
}

TEST_F(GlPackerTest, ReleaseAlsoDeletesWhatWasNotForgotten)
{
  packer_.release();
  const auto before = objects();
  GlPacker packer;
  std::string error;
  ASSERT_TRUE(packer.init(error)) << error;
  // The framebuffers and the view of textures still there go with the packer.
  const Used used = use(packer);
  packer.release();
  for (const GLuint tex : {used.camera, used.depth, used.image, used.cloud, used.overlay}) {
    EXPECT_TRUE(glIsTexture(tex));
    glDeleteTextures(1, &tex);
  }
  EXPECT_EQ(before, objects());
}

TEST_F(GlPackerTest, InitAgainAfterRelease)
{
  packer_.release();
  const auto before = objects();
  std::string error;
  ASSERT_TRUE(packer_.init(error)) << error;
  const auto once = objects();
  // A second init() without a release leaves nothing of the first.
  ASSERT_TRUE(packer_.init(error)) << error;
  EXPECT_EQ(once[0].size(), objects()[0].size());
  EXPECT_EQ(once[4].size(), objects()[4].size());
  const int w = 8, h = 4;
  Bytes rgb;
  const GLuint src = camera_texture(w, h, rgb);
  EXPECT_EQ(rgb, convert(GlPacker::kRgbFromCamera, src, w, h, false));
  packer_.forget(src);
  glDeleteTextures(1, &src);
  packer_.release();
  EXPECT_EQ(before, objects());
}

TEST_F(GlPackerTest, AMovedPackerTakesTheObjects)
{
  packer_.release();
  const auto before = objects();
  GlPacker first;
  std::string error;
  ASSERT_TRUE(first.init(error)) << error;
  const Used used = use(first);
  const auto made = objects();
  // As the plugin hands its packer to the render thread when it is destroyed.
  GlPacker second(std::move(first));
  EXPECT_TRUE(second.ready());
  EXPECT_FALSE(first.ready());  // NOLINT: the moved-from state is specified
  first.release();
  EXPECT_EQ(made, objects());
  // It still converts.
  const int w = 8, h = 4;
  EXPECT_TRUE(second.convert(GlPacker::kRgbBoxesFromCamera, used.camera, w, h, true,
    used.image, error, GlPacker::Rays(), used.overlay)) << error;
  GlPacker third;
  third = std::move(second);
  third.release();
  for (const GLuint tex : {used.camera, used.depth, used.image, used.cloud, used.overlay}) {
    glDeleteTextures(1, &tex);
  }
  EXPECT_EQ(before, objects());
}

TEST_F(GlPackerTest, ItsDestructorNeedsNoContext)
{
  // The plugin is destroyed in the simulation thread, where no context is current.
  auto packer = std::make_unique<GlPacker>();
  std::string error;
  ASSERT_TRUE(packer->init(error)) << error;
  const auto made = objects();
  const EGLDisplay display = eglGetCurrentDisplay();
  const EGLSurface draw = eglGetCurrentSurface(EGL_DRAW), read = eglGetCurrentSurface(EGL_READ);
  const EGLContext context = eglGetCurrentContext();
  ASSERT_TRUE(eglMakeCurrent(display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT));
  packer.reset();
  ASSERT_TRUE(eglMakeCurrent(display, draw, read, context));
  // And it deleted nothing: what it made stays with the context.
  EXPECT_EQ(made, objects());
}
