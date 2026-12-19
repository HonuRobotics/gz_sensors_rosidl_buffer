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

#ifndef RENDERING__GL_TEST_CONTEXT_HPP_
#define RENDERING__GL_TEST_CONTEXT_HPP_

#define GL_GLEXT_PROTOTYPES 1
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <GL/glext.h>

#include <string>

namespace gz_sensors_rosidl_buffer
{
namespace test
{

/// An OpenGL context without a window, current in this thread: on a display of EGL's
/// device platform (as Gazebo's headless rendering), the surfaceless platform or the
/// default display, whichever makes one.
class Context
{
public:
  /// `major`.`minor`: the version asked for (a driver may give a later one).
  explicit Context(int major = 4, int minor = 5)
  {
    for (int platform = 0; platform < 3 && !ok_; ++platform) {
      display_ = display(platform);
      if (display_ == EGL_NO_DISPLAY || !eglInitialize(display_, nullptr, nullptr)) {
        continue;
      }
      ok_ = make(major, minor);
      if (!ok_) {
        eglTerminate(display_);
      }
    }
  }

  ~Context()
  {
    if (!ok_) {
      return;
    }
    eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    if (surface_ != EGL_NO_SURFACE) {
      eglDestroySurface(display_, surface_);
    }
    eglDestroyContext(display_, context_);
    eglTerminate(display_);
  }

  Context(const Context &) = delete;
  Context & operator=(const Context &) = delete;

  bool ok() const {return ok_;}

private:
  static EGLDisplay display(int platform)
  {
    const char * client = eglQueryString(EGL_NO_DISPLAY, EGL_EXTENSIONS);
    const std::string extensions = client ? client : "";
    auto get_platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(
      eglGetProcAddress("eglGetPlatformDisplayEXT"));
    if (platform == 0) {
      auto query_devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(
        eglGetProcAddress("eglQueryDevicesEXT"));
      EGLDeviceEXT devices[8];
      EGLint count = 0;
      if (extensions.find("EGL_EXT_platform_device") == std::string::npos ||
        !get_platform_display || !query_devices || !query_devices(8, devices, &count) ||
        count < 1)
      {
        return EGL_NO_DISPLAY;
      }
      return get_platform_display(EGL_PLATFORM_DEVICE_EXT, devices[0], nullptr);
    }
    if (platform == 1) {
      if (extensions.find("EGL_MESA_platform_surfaceless") == std::string::npos ||
        !get_platform_display)
      {
        return EGL_NO_DISPLAY;
      }
      return get_platform_display(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
    }
    return eglGetDisplay(EGL_DEFAULT_DISPLAY);
  }

  bool make(int major, int minor)
  {
    if (!eglBindAPI(EGL_OPENGL_API)) {
      return false;
    }
    const EGLint config_attrs[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE,
      EGL_OPENGL_BIT, EGL_NONE};
    EGLConfig config;
    EGLint count = 0;
    if (!eglChooseConfig(display_, config_attrs, &config, 1, &count) || count < 1) {
      return false;
    }
    const EGLint context_attrs[] = {EGL_CONTEXT_MAJOR_VERSION, major,
      EGL_CONTEXT_MINOR_VERSION, minor, EGL_CONTEXT_OPENGL_PROFILE_MASK,
      EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT, EGL_NONE};
    context_ = eglCreateContext(display_, config, EGL_NO_CONTEXT, context_attrs);
    if (context_ == EGL_NO_CONTEXT) {
      return false;
    }
    if (eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, context_)) {
      return true;
    }
    // No EGL_KHR_surfaceless_context: a pbuffer nothing is drawn into.
    const EGLint surface_attrs[] = {EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE};
    surface_ = eglCreatePbufferSurface(display_, config, surface_attrs);
    if (surface_ != EGL_NO_SURFACE && eglMakeCurrent(display_, surface_, surface_, context_)) {
      return true;
    }
    if (surface_ != EGL_NO_SURFACE) {
      eglDestroySurface(display_, surface_);
      surface_ = EGL_NO_SURFACE;
    }
    eglDestroyContext(display_, context_);
    return false;
  }

  EGLDisplay display_ = EGL_NO_DISPLAY;
  EGLContext context_ = EGL_NO_CONTEXT;
  EGLSurface surface_ = EGL_NO_SURFACE;
  bool ok_ = false;
};

inline std::string renderer()
{
  GLint major = 0, minor = 0;
  glGetIntegerv(GL_MAJOR_VERSION, &major);
  glGetIntegerv(GL_MINOR_VERSION, &minor);
  const GLubyte * name = glGetString(GL_RENDERER);
  return "OpenGL " + std::to_string(major) + "." + std::to_string(minor) + ", " +
         (name ? reinterpret_cast<const char *>(name) : "?");
}

}  // namespace test
}  // namespace gz_sensors_rosidl_buffer

#endif  // RENDERING__GL_TEST_CONTEXT_HPP_
