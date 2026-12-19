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
// GlPacker on a context older than it needs. A process of its own: Mesa reads the version
// it is told to report once, when the driver is loaded.

#include <gtest/gtest.h>

#include <cstdio>
#include <cstdlib>
#include <string>

#include "rendering/gl_packer.hpp"
#include "rendering/gl_test_context.hpp"

using gz_sensors_rosidl_buffer::GlPacker;
using gz_sensors_rosidl_buffer::test::Context;
using gz_sensors_rosidl_buffer::test::renderer;

// Refused with the reason, before any shader is compiled.
TEST(GlOlderContext, IsRefused)
{
  // Mesa gives its latest version whatever is asked for, unless told otherwise.
  setenv("MESA_GL_VERSION_OVERRIDE", "3.3", 1);
  Context context(3, 3);
  if (!context.ok()) {
    GTEST_SKIP() << "no OpenGL 3.3 context";
  }
  GLint major = 0, minor = 0;
  glGetIntegerv(GL_MAJOR_VERSION, &major);
  glGetIntegerv(GL_MINOR_VERSION, &minor);
  std::printf("GL context: %s\n", renderer().c_str());
  if (GlPacker::version_supported(major, minor)) {
    GTEST_SKIP() << "the driver gives its latest version when asked for 3.3: " << renderer();
  }
  GlPacker packer;
  std::string error;
  EXPECT_FALSE(packer.init(error));
  EXPECT_NE(std::string::npos, error.find("needs OpenGL 4.5")) << error;
  EXPECT_NE(std::string::npos, error.find(std::to_string(major) + "." + std::to_string(minor))) <<
    error;
  EXPECT_EQ(static_cast<GLenum>(GL_NO_ERROR), glGetError());
}
