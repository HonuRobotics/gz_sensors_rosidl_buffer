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
// the sensors made in the render scene, with their publishers, and destroyed.

#include "plugin/rosidl_buffer_sensors.hpp"

#include <dlfcn.h>

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <utility>
#include <vector>

#include <Compositor/OgreCompositorManager2.h>  // NOLINT(build/include_order): no C header
#include <OgreRectangle2D.h>
#include <OgreRoot.h>

#include <gz/common/Console.hh>
#include <gz/math/Helpers.hh>
#include <gz/rendering/BoundingBox.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/CameraLens.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GaussianNoisePass.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderPassSystem.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/Utils.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/WideAngleCamera.hh>
#include <sdf/Element.hh>

#include "compression/cloudini/cloudini_output.hpp"
#include "compression/compression.hpp"
#include "compression/image/image_encoders.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "plugin/sensor_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rendering/gl_packer.hpp"
#include "rosidl_buffer/buffer.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_runtime.h>
#endif

namespace gz_sensors_rosidl_buffer
{

namespace
{

/// Sets the size of a wide angle camera's cube map faces. The abstract
/// WideAngleCamera has no setter, only gz-rendering-ogre2's Ogre2WideAngleCamera,
/// whose library cannot be linked here (see ogre_texture): its symbol is looked up in
/// the library that has the camera's vtable. Returns false if it is not there.
bool set_env_texture_size(const gz::rendering::WideAngleCameraPtr & camera, uint32_t size)
{
  // The complete object: the Ogre2WideAngleCamera itself, if that is what it is.
  void * object = dynamic_cast<void *>(camera.get());
  const std::string type = typeid(*camera).name();
  if (type.find("20Ogre2WideAngleCamera") == std::string::npos) {
    return false;
  }
  Dl_info info;
  if (!dladdr(*reinterpret_cast<void **>(object), &info) || !info.dli_fname) {
    return false;
  }
  void * lib = dlopen(info.dli_fname, RTLD_LAZY | RTLD_NOLOAD);
  if (!lib) {
    return false;
  }
  // gz::rendering::v<major>::Ogre2WideAngleCamera::SetEnvTextureSize(unsigned int)
  const std::string ns = "v" + std::to_string(GZ_RENDERING_MAJOR_VERSION);
  const std::string symbol = "_ZN2gz9rendering" + std::to_string(ns.size()) + ns +
    "20Ogre2WideAngleCamera17SetEnvTextureSizeEj";
  auto set = reinterpret_cast<void (*)(void *, unsigned int)>(dlsym(lib, symbol.c_str()));
  dlclose(lib);
  if (!set) {
    return false;
  }
  set(object, size);
  return true;
}

/// A lens as gz-sensors' WideAngleCameraSensor makes it from SDF.
void make_lens(const sdf::ElementConstPtr & el, gz::rendering::CameraLens & lens)
{
  const std::string type = el ? el->Get<std::string>("type", "stereographic").first :
    "stereographic";
  if (type == "custom") {
    auto f = el->FindElement("custom_function");
    auto get = [&f](const char * key, double def) {
        return f ? f->Get<double>(key, def).first : def;
      };
    const std::string fun = f ? f->Get<std::string>("fun", "tan").first : "tan";
    lens.SetCustomMappingFunction(get("c1", 1), get("c2", 1),
      fun == "sin" ? gz::rendering::AFT_SIN :
      fun == "tan" ? gz::rendering::AFT_TAN : gz::rendering::AFT_IDENTITY,
      get("f", 1), get("c3", 0));
  } else if (type == "equidistant") {
    lens.SetType(gz::rendering::MFT_EQUIDISTANT);
  } else if (type == "equisolid_angle") {
    lens.SetType(gz::rendering::MFT_EQUISOLID_ANGLE);
  } else if (type == "orthographic") {
    lens.SetType(gz::rendering::MFT_ORTHOGRAPHIC);
  } else if (type == "gnomonical" || type == "gnomonic") {
    lens.SetType(gz::rendering::MFT_GNOMONIC);
  } else {
    if (type != "stereographic") {
      gzwarn << "[gz_sensors_rosidl_buffer] unknown lens type [" << type
             << "], using stereographic\n";
    }
    lens.SetType(gz::rendering::MFT_STEREOGRAPHIC);
  }
  if (el) {
    lens.SetScaleToHFOV(el->Get<bool>("scale_to_hfov", true).first);
    lens.SetCutOffAngle(el->Get<double>("cutoff_angle", M_PI / 2).first);
  }
}

}  // namespace

void RosidlBufferSensors::add_pending()
{
  std::vector<Config> configs;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    configs.swap(pending_);
  }
  std::vector<Config> waiting;
  std::vector<geometry_msgs::msg::TransformStamped> tfs;
  for (auto & c : configs) {
    if (!c.parent.empty() && !scene_->VisualByName(c.parent)) {
      if (waiting_logged_.insert(c.parent).second) {
        gzmsg << "[gz_sensors_rosidl_buffer] waiting for link [" << c.parent
              << "] in the render scene\n";
      }
      waiting.push_back(std::move(c));
      continue;
    }
    if (setup(c) && c.publish_tf && !c.parent.empty()) {
      tfs.push_back(transform(c));
    }
  }
  if (!tfs.empty()) {
    // It keeps every transform sent, and publishes them all each time.
    if (!tf_static_) {
      tf_static_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*node_);
    }
    tf_static_->sendTransform(tfs);
  }
  if (!waiting.empty()) {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_.insert(pending_.end(), waiting.begin(), waiting.end());
  }
}

namespace
{

/// The names of the sensors that live (NameClaim), of every instance.
struct Names
{
  std::mutex mutex;
  std::set<std::string> taken;
};

Names & names()
{
  static auto * all = new Names();  // not destroyed: sensors may outlive the statics
  return *all;
}

}  // namespace

void RosidlBufferSensors::NameClaim::take(const std::string & name)
{
  std::lock_guard<std::mutex> lock(names().mutex);
  if (!names().taken.insert(name).second) {
    throw std::runtime_error("the plugin already has a sensor named " + name +
            ": two sensors with the same name?");
  }
  name_ = name;
}

RosidlBufferSensors::NameClaim::~NameClaim()
{
  if (!name_.empty()) {
    std::lock_guard<std::mutex> lock(names().mutex);
    names().taken.erase(name_);
  }
}

std::string RosidlBufferSensors::render_name(const std::string & sensor)
{
  static std::atomic<uint64_t> made{0};
  return "rosidl_buffer#" + std::to_string(made++) + "_" + sensor;
}

bool RosidlBufferSensors::setup(const Config & c)
{
  auto s = std::make_unique<Sensor>();
  try {
    const gz::rendering::VisualPtr parent = c.parent.empty() ?
      scene_->RootVisual() : scene_->VisualByName(c.parent);
    s->cfg = c;
    s->created_event = render_events_;
    if (!c.parent.empty()) {
      s->link = parent;
    }
    s->name.take(c.name);
    if (c.visibility_mask && !applies_visibility_mask(c.type)) {
      gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": gz-rendering's "
             << to_string(c.type) << " does not apply <visibility_mask>: it sees every "
             << "visual, as Gazebo's own sensor of that kind\n";
    }
    Sensor * sp = s.get();
    const rclcpp::QoS qos = ros_qos(c.qos);
    if (c.type == SensorType::kCamera) {
      s->camera = made(scene_->CreateCamera(render_name(c.name)), "camera");
      set_camera(*s->camera, c);
      add_noise_pass(s->camera, c);
      parent->AddChild(s->camera);
      s->outputs.push_back(image_output(Kind::kRgbFromCamera, c, c.topic, "rgb8"));
    } else if (c.type == SensorType::kBoundingBoxCamera) {
      // As gz-sensors' BoundingBoxCameraSensor: a bounding box camera for the boxes
      // and a camera, at the same pose, for the image they are drawn on.
      s->boxes_camera = made(scene_->CreateBoundingBoxCamera(render_name(c.name + "_boxes")),
          "bounding box camera");
      set_camera(*s->boxes_camera, c);
      s->boxes_camera->SetBoundingBoxType(c.box_type);
      parent->AddChild(s->boxes_camera);
      // Its PostRender computes the boxes only for a subscriber.
      s->c1 = s->boxes_camera->ConnectNewBoundingBoxes(
        [sp](const std::vector<gz::rendering::BoundingBox> & boxes) {sp->boxes = boxes;});
      s->camera = made(scene_->CreateCamera(render_name(c.name)), "camera");
      set_camera(*s->camera, c);
      parent->AddChild(s->camera);
      s->outputs.push_back(image_output(Kind::kRgbBoxesFromCamera, c, c.image_topic,
        "rgb8"));
      const std::string & boxes = c.boxes_topic;
      if (c.box_type == gz::rendering::BoundingBoxType::BBT_BOX3D) {
        s->boxes_pub = node_->create_publisher<vision_msgs::msg::Detection3DArray>(boxes, qos);
      } else {
        s->boxes_pub = node_->create_publisher<vision_msgs::msg::Detection2DArray>(boxes, qos);
      }
    } else if (c.type == SensorType::kRgbdCamera || c.type == SensorType::kDepthCamera) {
      // As gz-sensors' RgbdCameraSensor and DepthCameraSensor: one depth camera gives
      // both images of the first, the depth image of the second.
      s->depth = made(scene_->CreateDepthCamera(render_name(c.name)),
          "depth camera");
      set_view(*s->depth, c);
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_DEPTH_CLIP
      // <depth_camera><clip>, as gz-sensors sets it: the depth camera marks what lies
      // outside, in the depth image and the points alike
      if (c.depth_far > 0.0) {
        s->depth->SetDepthFarClipPlane(c.depth_far);
      }
      if (c.depth_near > 0.0) {
        s->depth->SetDepthNearClipPlane(c.depth_near);
      }
#endif
      s->depth->SetAntiAliasing(c.anti_aliasing);
      s->depth->CreateDepthTexture();
      add_noise_pass(s->depth, c);
      parent->AddChild(s->depth);
      s->c1 = s->depth->ConnectNewDepthFrame(
        [sp](const float * d, unsigned int w, unsigned int h, unsigned int, const std::string &) {
          sp->depth_frame.assign(d, d + static_cast<size_t>(w) * h);
        });
      s->source_texture = s->depth->Name() + "_depth1";
      if (c.type == SensorType::kRgbdCamera) {
        // Connected from the start: the depth camera renders color only while
        // someone wants the RGB point cloud. Before the first PreRender too, so even
        // the first frame has its colors (gz-rendering pull request 1492 fixes that for
        // a sensor that connects between PreRender and Render, as RgbdCameraSensor).
        s->c2 = s->depth->ConnectNewRgbPointCloud(
          [sp](const float * d, unsigned int w, unsigned int h, unsigned int ch,
          const std::string &) {
            sp->cloud_frame.assign(d, d + static_cast<size_t>(w) * h * ch);
          });
        s->outputs.push_back(image_output(Kind::kRgbFromDepth, c, c.image_topic, "rgb8"));
        s->outputs.push_back(image_output(Kind::kDepthFromDepth, c, c.depth_topic, "32FC1"));
        if (c.points) {
          // As RgbdCameraSensor, from the same render: the points the depth camera
          // computed and their colors (the texture of the two images above).
          s->outputs.push_back(
            cloud_output(Kind::kCloudFromDepth, c.width, c.height, c, c.points_topic));
          s->outputs.back().on_demand = true;
        }
      } else {
        // Never connected to the RGB point cloud, so its color passes are skipped:
        // the same texture, with the points and no color.
        s->outputs.push_back(image_output(Kind::kDepthFromDepth, c, c.topic, "32FC1"));
        if (c.points) {
          // As DepthCameraSensor: the points, colored with the depth (no color pass).
          s->outputs.push_back(
            cloud_output(Kind::kCloudFromDepthGray, c.width, c.height, c, c.points_topic));
          s->outputs.back().on_demand = true;
        }
      }
    } else if (c.type == SensorType::kWideAngleCamera) {
      // As gz-sensors' WideAngleCameraSensor: six faces of a cube map, then one pass
      // that projects them through the lens into a 2D texture, laid out as a
      // camera's (RGBA8 sRGB, the stored bytes are the image).
      s->wide = made(scene_->CreateWideAngleCamera(render_name(c.name)),
          "wide angle camera");
      set_view(*s->wide, c);
      gz::rendering::CameraLens lens;
      make_lens(c.lens, lens);
      s->wide->SetLens(lens);
      s->wide->SetAntiAliasing(c.anti_aliasing);
      s->wide->SetImageFormat(gz::rendering::PF_R8G8B8);
      if (!set_env_texture_size(s->wide, static_cast<uint32_t>(c.env_texture_size))) {
        gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": cannot set the cube map "
               << "size (not an ogre2 wide angle camera); it stays the engine's default\n";
      }
      parent->AddChild(s->wide);
      s->c1 = s->wide->ConnectNewWideAngleFrame(
        [sp](const unsigned char * d, unsigned int w, unsigned int h, unsigned int ch,
        const std::string &) {
          sp->image_frame.assign(d, d + static_cast<size_t>(w) * h * ch);
        });
      // Ogre2WideAngleCamera's final texture; RenderTextureGLId is not this one.
      s->source_texture = s->wide->Name() + "_wideAngleCameraStitchTex1";
      s->outputs.push_back(image_output(Kind::kRgbFromCamera, c, c.topic, "rgb8"));
    } else if (c.type == SensorType::kThermalCamera) {
      // As gz-sensors' ThermalCameraSensor.
      s->thermal = made(scene_->CreateThermalCamera(render_name(c.name)),
          "thermal camera");
      set_view(*s->thermal, c);
      s->thermal->SetImageFormat(c.eight_bit ? gz::rendering::PF_L8 : gz::rendering::PF_L16);
      s->thermal->SetAmbientTemperature(static_cast<float>(c.ambient));
      s->thermal->SetAmbientTemperatureRange(static_cast<float>(c.ambient_range));
      s->thermal->SetMinTemperature(static_cast<float>(c.min_temp));
      s->thermal->SetMaxTemperature(static_cast<float>(c.max_temp));
      s->thermal->SetLinearResolution(static_cast<float>(c.resolution));
      parent->AddChild(s->thermal);
      s->c1 = s->thermal->ConnectNewThermalFrame(
        [sp](const uint16_t * d, unsigned int w, unsigned int h, unsigned int,
        const std::string &) {
          sp->thermal_frame.assign(d, d + static_cast<size_t>(w) * h);
        });
      // R16_UNORM (L16) or R8_UNORM (L8), created by its first PreRender.
      s->source_texture = s->thermal->Name() + "_thermal";
      s->outputs.push_back(image_output(
          c.eight_bit ? Kind::kMono8FromThermal : Kind::kMono16FromThermal, c, c.topic,
          c.eight_bit ? "mono8" : "mono16"));
    } else if (c.type == SensorType::kSegmentationCamera) {
      // As gz-sensors' SegmentationCameraSensor: a colored map, and the labels map that
      // gz-rendering computes from its CPU readback (the colors of the items, to their
      // labels).
      s->segmentation = segmentation_camera(render_name(c.name), c, true, parent);
      s->c1 = s->segmentation->ConnectNewSegmentationFrame(
        [sp](const uint8_t * d, unsigned int, unsigned int, unsigned int, const std::string &) {
          sp->colored_frame = d;
        });
      s->outputs.push_back(image_output(Kind::kRgbFromCamera, c, c.topic + "/colored_map",
        "rgb8"));
      s->outputs.back().source_texture = s->segmentation->Name() + "_segmentation";
      s->outputs.push_back(image_output(Kind::kLabelsFromSegmentation, c,
        c.topic + "/labels_map", "rgb8"));
      if (mode_ == Mode::kGpu) {
        // No texture has the labels map: a second camera renders the same view in label
        // colors (a draw in flat colors, without lights), which the GPU converts.
        s->labels = segmentation_camera(render_name(c.name + "_labels"), c, false, parent);
        s->outputs.back().source_texture = s->labels->Name() + "_segmentation";
      }
    } else {
      // As gz-sensors' GpuLidarSensor.
      s->rays = made(scene_->CreateGpuRays(render_name(c.name)), "GPU lidar");
      s->rays->SetNearClipPlane(c.near);
      s->rays->SetFarClipPlane(c.far);
      s->rays->SetClamp(false);
      s->rays->SetAngleMin(c.min_angle);
      s->rays->SetAngleMax(c.max_angle);
      s->rays->SetVerticalAngleMin(c.vertical_min);
      s->rays->SetVerticalAngleMax(c.vertical_max);
      s->rays->SetRayCount(c.samples);
      s->rays->SetVerticalRayCount(c.vertical_samples);
      s->rays->SetLocalPose(c.pose);
      if (c.visibility_mask) {
        s->rays->SetVisibilityMask(*c.visibility_mask);
      }
      parent->AddChild(s->rays);
      s->c1 = s->rays->ConnectNewGpuRaysFrame(
        [sp](const float * d, unsigned int w, unsigned int h, unsigned int ch,
        const std::string &) {
          sp->rays_frame.assign(d, d + static_cast<size_t>(w) * h * ch);
        });
      s->source_texture = s->rays->Name() + "_second_pass";
      const Output o = cloud_output(Kind::kCloudFromRays,
          static_cast<int>(s->rays->RangeCount()),
          static_cast<int>(s->rays->VerticalRangeCount()), c, c.topic);
      s->outputs.push_back(o);
      const float hstep = o.elements > 1 ?
        static_cast<float>((c.max_angle - c.min_angle) / (o.elements - 1)) : 0.f;
      const float vstep = o.rows > 1 ?
        static_cast<float>((c.vertical_max - c.vertical_min) / (o.rows - 1)) : 0.f;
      s->geometry.angle_min = static_cast<float>(c.min_angle);
      s->geometry.angle_step = hstep;
      s->geometry.vertical_min = static_cast<float>(c.vertical_min);
      s->geometry.vertical_step = vstep;
      if (c.noise) {
        s->geometry.noise = {true, static_cast<float>(c.noise_mean + c.noise_bias),
          static_cast<float>(c.noise_stddev), static_cast<float>(c.noise_precision),
          static_cast<float>(c.near), static_cast<float>(c.far)};
        gzmsg << "[gz_sensors_rosidl_buffer] " << c.name << ": range noise, mean "
              << c.noise_mean << " m, stddev " << c.noise_stddev << " m, bias "
              << c.noise_bias << " m, precision " << c.noise_precision << " m\n";
      }
      if (c.laser_scan) {
        s->scan_pub = node_->create_publisher<sensor_msgs::msg::LaserScan>(c.scan_topic, qos);
        if (mode_ == Mode::kGpu) {
          gzmsg << "[gz_sensors_rosidl_buffer] " << c.name << ": " << c.scan_topic
                << " (LaserScan) has no rosidl::Buffer field: in the gpu mode its ring "
                << o.rows / 2 << " is read back to the CPU (" << o.elements * 8
                << " bytes a frame)\n";
        }
      }
    }
    if (c.type != SensorType::kLidar) {
      camera_info(*s);
    }
    for (auto & o : s->outputs) {
      attach_compression(*s, o);
    }
    s->listened = listened_to(*s);
    s->id = ++sensors_made_;
    sensors_.push_back(std::move(s));
  } catch (const std::exception & e) {
    gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": cannot create the sensor: "
          << e.what() << "\n";
    // `s` is only moved from on success: what was made of the sensor is still in it.
    unpublish(*s);
    destroy(std::move(s));
    return false;
  }
  return true;
}

void RosidlBufferSensors::camera_info(Sensor & s)
{
  const Config & c = s.cfg;
  auto & info = s.info;
  info.header.frame_id = frame_of(c);
  info.width = c.width;
  info.height = c.height;
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  // <distortion> is not applied to the images: no distortion, gz-sensors' default.
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.0);
  // fx, fy, cx, cy of K and of P, and P's tx, ty.
  double k[4] = {}, p[4] = {}, tx = 0, ty = 0;
  if (s.wide) {
    // As WideAngleCameraSensor: the focal length is the slope of the lens mapping
    // r = c1 f fun(theta / c2 + c3) (r in half image widths) at theta = 0.
    gz::rendering::CameraLens lens;
    make_lens(c.lens, lens);
    double f = lens.F(), r = 1.0;
    if (lens.ScaleToHFOV() && !gz::math::equal(lens.C2(), 0.0)) {
      r = lens.C1() * lens.ApplyMappingFunction(static_cast<float>(
            c.hfov / 2.0 / lens.C2() + lens.C3()));
      if (!gz::math::equal(r, 0.0)) {
        f = 1.0 / r;
      }
    }
    double focal = c.width / 2.0 / std::tan(c.hfov / 2.0);  // a degenerate lens
    if (!gz::math::equal(lens.C2(), 0.0) && !gz::math::equal(r, 0.0)) {
      focal = c.width / 2.0 * lens.C1() * f / lens.C2();
    }
    k[0] = p[0] = k[1] = p[1] = focal;
    k[2] = p[2] = c.width / 2.0;
    k[3] = p[3] = c.height / 2.0;
    // The equidistant and gnomonical lenses are these models with no distortion; the
    // others have no exact match.
    if (lens.Type() == gz::rendering::MFT_EQUIDISTANT) {
      info.distortion_model = "equidistant";
      info.d.assign(4, 0.0);
    }
  } else {
    // All the cameras of the sensor, the one the intrinsics come from first.
    std::vector<gz::rendering::CameraPtr> cams = cameras_of(s);
    auto set_projection = [&](const double * v, double skew) {
        const auto m = projection_matrix(c.width, c.height, v[0], v[1], v[2], v[3], skew,
            c.near, c.far);
        for (auto & cam : cams) {
          cam->SetProjectionMatrix(m);
        }
      };
    const auto intrinsics = c.lens ? c.lens->FindElement("intrinsics") : nullptr;
    if (intrinsics) {
      // SDF's defaults.
      k[0] = intrinsics->Get<double>("fx", 277).first;
      k[1] = intrinsics->Get<double>("fy", 277).first;
      k[2] = intrinsics->Get<double>("cx", 160).first;
      k[3] = intrinsics->Get<double>("cy", 120).first;
      set_projection(k, intrinsics->Get<double>("s", 0).first);
    }
    const auto projection = c.lens ? c.lens->FindElement("projection") : nullptr;
    if (projection) {
      p[0] = projection->Get<double>("p_fx", 277).first;
      p[1] = projection->Get<double>("p_fy", 277).first;
      p[2] = projection->Get<double>("p_cx", 160).first;
      p[3] = projection->Get<double>("p_cy", 120).first;
      tx = projection->Get<double>("tx", 0).first;
      ty = projection->Get<double>("ty", 0).first;
      set_projection(p, 0);
    }
    s.k_from_camera = !intrinsics;
    s.p_from_camera = !projection;
  }
  if (c.has_baseline) {
    tx = -p[0] * c.baseline;  // CameraSensor::SetBaseline
  }
  info.k = {k[0], 0, k[2], 0, k[1], k[3], 0, 0, 1};
  info.p = {p[0], 0, p[2], tx, 0, p[1], p[3], ty, 0, 0, 1, 0};
  // What the camera's projection gives, now and again after its first render.
  camera_intrinsics(s);
  s.intrinsics_pending = s.k_from_camera || s.p_from_camera;
  s.info_pub = node_->create_publisher<sensor_msgs::msg::CameraInfo>(
    c.info_topic, ros_qos(c.qos));
}

std::vector<gz::rendering::CameraPtr> RosidlBufferSensors::cameras_of(const Sensor & s)
{
  std::vector<gz::rendering::CameraPtr> cams;
  for (gz::rendering::CameraPtr cam : {
      std::static_pointer_cast<gz::rendering::Camera>(s.boxes_camera),
      std::static_pointer_cast<gz::rendering::Camera>(s.depth),
      std::static_pointer_cast<gz::rendering::Camera>(s.thermal),
      std::static_pointer_cast<gz::rendering::Camera>(s.segmentation),
      std::static_pointer_cast<gz::rendering::Camera>(s.labels), s.camera})
  {
    if (cam) {
      cams.push_back(cam);
    }
  }
  return cams;
}

void RosidlBufferSensors::camera_intrinsics(Sensor & s)
{
  if (!s.k_from_camera && !s.p_from_camera) {
    return;
  }
  const Config & c = s.cfg;
  const auto m = gz::rendering::projectionToCameraIntrinsic(
    cameras_of(s).front()->ProjectionMatrix(), c.width, c.height);
  auto & info = s.info;
  if (s.k_from_camera) {
    info.k[0] = m(0, 0);
    info.k[2] = m(0, 2);
    info.k[4] = m(1, 1);
    info.k[5] = m(1, 2);
  }
  if (s.p_from_camera) {
    info.p[0] = m(0, 0);
    info.p[2] = m(0, 2);
    info.p[5] = m(1, 1);
    info.p[6] = m(1, 2);
    if (c.has_baseline) {
      info.p[3] = -info.p[0] * c.baseline;  // CameraSensor::SetBaseline
    }
  }
}

void RosidlBufferSensors::attach_compression(Sensor & s, Output & o)
{
  const compression::Settings & set = s.cfg.compression;
  if (!set.enabled) {
    return;
  }
  const std::string raw = o.pub->get_topic_name();
  std::unique_ptr<compression::Encoder> encoder;
  std::unique_ptr<compression::Sink> sink;
  std::string why_not, note;
  const rclcpp::QoS qos = ros_qos(s.cfg.qos);
  if (is_cloud(o.kind)) {
    // cloudini with stage 1 on the GPU when the cloud is a cuda_buffer (gpu mode, cuda
    // storage) and the encoder is auto or gpu; else on the CPU (in the gpu mode, from a
    // copy made in the worker thread).
    const bool gpu_input = mode_ == Mode::kGpu && storage_ == Storage::kCuda;
    const bool gpu = set.encoder != "cpu" && gpu_input && compression::have_cloudini_gpu();
    if (set.encoder == "gpu" && !gpu) {
      gzwarn << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": " << raw
             << ": the GPU cloudini encoder needs "
             << (compression::have_cloudini_gpu() ? "the gpu mode with cuda storage" :
      "a build with cuda_buffer and a CUDA compiler") << ", using the CPU one\n";
    }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CLOUDINI_GPU
    if (gpu) {
      try {
        encoder = std::make_unique<compression::CloudiniGpuOutputEncoder>(
          compression::cloudini_settings(set));
      } catch (const std::exception & e) {
        gzwarn << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": " << raw
               << ": no GPU cloudini encoder (" << e.what() << "), using the CPU one\n";
      }
    }
#endif
    if (!encoder) {
      encoder = std::make_unique<compression::CloudiniCpuEncoder>(
        compression::cloudini_settings(set));
    }
    sink = std::make_unique<compression::CompressedCloudSink>(*node_, raw, qos);
  } else {
    // A labels map is data: lossless. The GPU encoder (nvJPEG) where the frames are
    // cuda buffers (auto) or when asked for (gpu).
    bool warn = false;
    encoder = compression::make_image_encoder(set, o.encoding,
        o.kind == Kind::kLabelsFromSegmentation,
        mode_ == Mode::kGpu ? storage_ : Storage::kCpu, why_not, note, warn);
    if (warn) {
      gzwarn << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": " << raw
             << ": <encoder>gpu</encoder> but " << note << "\n";
    }
    if (encoder) {
      sink = std::make_unique<compression::CompressedImageSink>(*node_, raw, qos);
    }
  }
  if (!encoder || !sink) {
    gzmsg << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": " << raw
          << " has no compressed topic: " << why_not << "\n";
    return;
  }
  gzmsg << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": " << sink->topic() << " ("
        << encoder->describe() << (note.empty() ? "" : "; " + note)
        << "), encoded while subscribed\n";
  o.compressed = std::make_shared<compression::Channel>(s.cfg.name, std::move(encoder),
      std::move(sink));
  if (!pool_) {
    pool_ = std::make_unique<compression::Pool>(compression_threads_);
    gzmsg << "[gz_sensors_rosidl_buffer] compression: " << pool_->threads()
          << " worker threads\n";
  }
}

bool RosidlBufferSensors::compressing(const Output & o)
{
  return o.compressed && o.compressed->wanted();
}

void RosidlBufferSensors::unpublish(Sensor & s)
{
  for (auto & o : s.outputs) {
    reference_.erase(&o);
    if (o.compressed && pool_) {
      pool_->close(*o.compressed);
    }
    if (publisher_) {
      publisher_->drain(&o);
    }
    o.compressed.reset();
    o.pub.reset();
  }
  s.scan_pub.reset();
  s.boxes_pub.reset();
  s.info_pub.reset();
}

void RosidlBufferSensors::release_gpu(Sensor & s, GlPacker & packer)
{
  for (auto & o : s.outputs) {
    // A view of the camera texture, whose GL name the next texture made can have.
    if (o.source_id) {
      packer.forget(o.source_id);
      o.source_id = 0;
    }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    if (o.resource) {
      // Before its texture goes. It waits for the copies that read it.
      const cudaError_t err = cudaGraphicsUnregisterResource(o.resource);
      if (err != cudaSuccess) {
        gzerr << "[gz_sensors_rosidl_buffer] " << s.cfg.name
              << ": cudaGraphicsUnregisterResource: " << cudaGetErrorString(err) << "\n";
      }
      o.resource = nullptr;
    }
#endif
    packer.delete_texture(o.texture);
    o.texture = 0;
  }
  packer.delete_texture(s.overlay_texture);
  s.overlay_texture = 0;
}

void RosidlBufferSensors::destroy(std::unique_ptr<Sensor> s)
{
  destroy(std::move(s), packer_);
}

void RosidlBufferSensors::destroy(std::unique_ptr<Sensor> s, GlPacker & packer)
{
  release_gpu(*s, packer);
  // The render objects' events call into the Sensor: not after this.
  s->c1.reset();
  s->c2.reset();
  // Ogre's compositor draws every full screen pass with one triangle (or quad), which
  // stays linked to the material of the last pass drawn. gz-rendering's depth and thermal
  // cameras destroy their materials with themselves: if that last pass was theirs, the
  // triangle is left with a material that is gone, and the next full screen pass of any
  // sensor (Gazebo's own too) crashes or throws in Ogre (HlmsDatablock: "mHlmsGlobalIndex
  // out of date"). So it is unlinked first; every pass links its own material before it
  // draws.
  if (Ogre::Root * root = Ogre::Root::getSingletonPtr()) {
    Ogre::CompositorManager2 * compositor = root->getCompositorManager2();
    compositor->getSharedFullscreenTriangle()->_setNullDatablock();
    compositor->getSharedFullscreenQuad()->_setNullDatablock();
  }
  Remains remains;
  const std::vector<gz::rendering::SensorPtr> objects = {s->camera, s->depth, s->wide,
    s->rays, s->thermal, s->segmentation, s->labels, s->boxes_camera};
  for (const auto & object : objects) {
    if (!object) {
      continue;
    }
    if (scene_->HasSensor(object)) {
      scene_->DestroySensor(object);
    }
    remains.objects.push_back(object);
  }
  s.reset();
  if (!remains.objects.empty()) {
    // Never emptied nor deleted, on purpose (see Remains): one entry per sensor destroyed.
    static auto * destroyed = new std::vector<Remains>();
    destroyed->push_back(std::move(remains));
  }
}

geometry_msgs::msg::TransformStamped RosidlBufferSensors::transform(const Config & c)
{
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id = link_frame(c.parent);
  t.child_frame_id = frame_of(c);
  t.transform.translation.x = c.pose.Pos().X();
  t.transform.translation.y = c.pose.Pos().Y();
  t.transform.translation.z = c.pose.Pos().Z();
  t.transform.rotation.w = c.pose.Rot().W();
  t.transform.rotation.x = c.pose.Rot().X();
  t.transform.rotation.y = c.pose.Rot().Y();
  t.transform.rotation.z = c.pose.Rot().Z();
  return t;
}

gz::rendering::SegmentationCameraPtr RosidlBufferSensors::segmentation_camera(
  const std::string & name, const Config & c, bool colored,
  const gz::rendering::VisualPtr & parent)
{
  auto cam = made(scene_->CreateSegmentationCamera(name), "segmentation camera");
  cam->SetSegmentationType(c.panoptic ? gz::rendering::SegmentationType::ST_PANOPTIC :
    gz::rendering::SegmentationType::ST_SEMANTIC);
  cam->EnableColoredMap(colored);
  set_view(*cam, c);
  parent->AddChild(cam);
  return cam;
}

void RosidlBufferSensors::add_noise_pass(const gz::rendering::CameraPtr & camera, const Config & c)
{
  if (!c.noise) {
    return;
  }
  auto system = scene_->Engine()->RenderPassSystem();
  auto pass = system ? std::dynamic_pointer_cast<gz::rendering::GaussianNoisePass>(
    system->Create<gz::rendering::GaussianNoisePass>()) : nullptr;
  if (!pass) {
    gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": the render engine has no "
           << "Gaussian noise pass; no noise\n";
    return;
  }
  pass->SetMean(c.noise_mean);
  pass->SetStdDev(c.noise_stddev);
  pass->SetEnabled(true);
  camera->AddRenderPass(pass);
  gzmsg << "[gz_sensors_rosidl_buffer] " << c.name << ": Gaussian noise, mean "
        << c.noise_mean << ", stddev " << c.noise_stddev << "\n";
}

void RosidlBufferSensors::set_view(gz::rendering::Camera & camera, const Config & c)
{
  camera.SetImageWidth(c.width);
  camera.SetImageHeight(c.height);
  camera.SetNearClipPlane(c.near);
  camera.SetFarClipPlane(c.far);
  camera.SetAspectRatio(static_cast<double>(c.width) / c.height);
  camera.SetHFOV(c.hfov);
  camera.SetLocalPose(c.pose);
  if (c.visibility_mask) {
    camera.SetVisibilityMask(*c.visibility_mask);
  }
}

void RosidlBufferSensors::set_camera(gz::rendering::Camera & camera, const Config & c)
{
  set_view(camera, c);
  camera.SetImageFormat(gz::rendering::PF_R8G8B8);
  camera.SetAntiAliasing(c.anti_aliasing);
}

RosidlBufferSensors::Output RosidlBufferSensors::image_output(
  Kind kind, const Config & c, const std::string & topic,
  const std::string & encoding)
{
  Output o;
  o.kind = kind;
  o.elements = c.width;
  o.rows = c.height;
  o.encoding = encoding;
  o.pub = node_->create_publisher<sensor_msgs::msg::Image>(topic, ros_qos(c.qos));
  return o;
}

RosidlBufferSensors::Output RosidlBufferSensors::cloud_output(
  Kind kind, int elements, int rows, const Config & c, const std::string & topic)
{
  Output o;
  o.kind = kind;
  o.elements = elements;
  o.rows = rows;
  o.pub = node_->create_publisher<sensor_msgs::msg::PointCloud2>(topic, ros_qos(c.qos));
  return o;
}

}  // namespace gz_sensors_rosidl_buffer
