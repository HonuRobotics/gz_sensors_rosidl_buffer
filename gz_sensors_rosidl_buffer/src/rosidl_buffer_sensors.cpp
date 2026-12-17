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
// A Gazebo system that renders sensors and publishes their data in ROS 2 from the
// render thread, without gz-transport or ros_gz_bridge in between, in rosidl::Buffer
// messages: in CPU memory, or left in accelerator memory.
//
//   <plugin filename="gz_sensors_rosidl_buffer-system"
//           name="gz_sensors_rosidl_buffer::RosidlBufferSensors">
//     <mode>gpu</mode>          <!-- cpu | gpu -->
//     <storage>cuda</storage>   <!-- gpu mode: cuda | qc -->
//     <rate>30</rate>           <!-- Hz, every sensor -->
//     <log_timing>false</log_timing>           <!-- optional: render and publish times -->
//     <camera name="cam0">                     <!-- sensor_msgs/Image rgb8 -->
//       <parent>robot::base_link</parent>       <!-- optional: <model>::<link> -->
//       <pose>0 0 0.5 0 0.1 0</pose>            <!-- in the parent link, or the world -->
//       <width>1280</width><height>720</height>
//       <horizontal_fov>1.5</horizontal_fov><near>0.1</near><far>30</far>
//       <anti_aliasing>4</anti_aliasing>
//       <topic>/cam0/image</topic>
//     </camera>
//     <rgbd_camera name="cam1">                <!-- rgb8 /<name>/image, 32FC1 /<name>/depth -->
//       (same elements as camera; anti_aliasing defaults to 2, as the RGB-D sensor)
//     </rgbd_camera>
//     <bounding_box_camera name="cam2">        <!-- rgb8 /<name>/image, boxes /<name>/boxes -->
//       (same elements as camera; anti_aliasing defaults to 0, as the sensor's camera)
//       <box_type>2d</box_type>  <!-- 2d (visible_2d) | full_2d | 3d, as Gazebo's <box_type> -->
//     </bounding_box_camera>
//     <lidar name="lidar0">                    <!-- sensor_msgs/PointCloud2 /<name>/points -->
//       <pose>0 0 1 0 0 0</pose>
//       <samples>1800</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle>
//       <vertical_samples>32</vertical_samples>
//       <vertical_min_angle>-0.26</vertical_min_angle><vertical_max_angle>0.26</vertical_max_angle>
//       <near>0.1</near><far>30</far>
//     </lidar>
//   </plugin>
//
// Modes:
//   cpu   reads each sensor's data back to the CPU, as Gazebo's sensors do, and
//         publishes it in CPU rosidl::Buffers;
//   gpu   converts each sensor's data into message bytes on the GPU, into
//         accelerator storage (cuda_buffer or qc_buffer): it never goes through the
//         CPU. The first frame of each sensor is checked against a CPU readback.
//
// The data and message layouts are those of Gazebo's sensors and ros_gz_bridge: an
// rgbd_camera gives the color and depth images of one depth camera render, a lidar
// gives the point cloud of a gpu_lidar (x, y, z, intensity, ring; 24-byte points).
// A bounding_box_camera is gz-sensors' BoundingBoxCameraSensor: a camera image with the
// boxes drawn on it in green, and the boxes of the objects with a label (gz-sim's Label
// system) in vision_msgs/Detection2DArray (2d, full_2d: pixels) or Detection3DArray (3d:
// in the camera's view frame, x right, y up, z backwards), as ros_gz_bridge converts
// them. gz-rendering computes the boxes on the CPU, so they are published from the CPU
// in both modes; in the gpu mode the image, boxes drawn, stays on the GPU. It needs
// vision_msgs at build time (GZ_SENSORS_ROSIDL_BUFFER_HAVE_VISION_MSGS).
//
// A sensor with a <parent> link moves with it (it is a child of the link's visual in
// the render scene, as Gazebo's sensors are) and the plugin publishes its pose in
// /tf_static, from the link frame (the link name) to the sensor frame (its name,
// the frame_id of its messages; x forward, as Gazebo's sensors). The sensors are
// created once every parent link is in the render scene.
//
// The world must load the Sensors system (gz-sim-sensors-system) before this one:
// these sensors render in its events::Render callback (render thread, after Gazebo's
// sensors, inside the frame's scene PreRender/PostRender). A subscriber of that event
// makes the Sensors system update the scene at every simulation step, unless
//   - gz-sim has events::OnDemandRenderConnections (gz-sim pull request 4405;
//     GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER, found by CMake): the plugin then
//     asks for the frames it needs with ForceRender; or
//   - the Sensors system is told how often to emit the event (<render_event_rate>,
//     where Gazebo has it): set it to the highest sensor rate.

#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include <OgreRenderSystem.h>
#include <OgreResourceTransition.h>
#include <OgreRoot.h>
#include <OgreTextureGpu.h>
#include <OgreTextureGpuManager.h>

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/math/Pose3.hh>
#include <gz/plugin/Register.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/PixelBuffer.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/rendering/Events.hh>
#include <sdf/Element.hh>

#include "gl_packer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_VISION_MSGS
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#endif

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_gl_interop.h>
#include <cuda_runtime.h>
#include "cuda_buffer/cuda_buffer_api.hpp"
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
#include "qc_buffer/qc_buffer_api.hpp"
#endif

namespace gz_sensors_rosidl_buffer
{

namespace
{

using Kind = GlPacker::Kind;

/// The storages this build can write in the gpu mode.
std::string built_storages()
{
  std::string out;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
  out += "cuda";
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
  out += out.empty() ? "qc" : " qc";
#endif
  return out;
}

bool storage_built(const std::string & storage)
{
  return (" " + built_storages() + " ").find(" " + storage + " ") != std::string::npos;
}
using Bytes = std::vector<uint8_t>;

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
void cuda_check(cudaError_t err, const char * what)
{
  if (err != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(err));
  }
}
#endif

void put_u32(uint8_t * dst, uint32_t v) {std::memcpy(dst, &v, 4);}
void put_f32(uint8_t * dst, float v) {std::memcpy(dst, &v, 4);}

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

/// Bytes that differ; for float data (`floats`), elements that differ by more
/// than `tol` relative (NaN and Inf must match exactly).
size_t mismatches(const Bytes & a, const Bytes & b, bool floats = false, float tol = 0)
{
  if (a.size() != b.size()) {
    return std::max(a.size(), b.size());
  }
  size_t n = 0;
  if (!floats) {
    for (size_t i = 0; i < a.size(); ++i) {
      n += a[i] != b[i];
    }
    return n;
  }
  for (size_t i = 0; i + 4 <= a.size(); i += 4) {
    float x, y;
    std::memcpy(&x, &a[i], 4);
    std::memcpy(&y, &b[i], 4);
    if (std::isfinite(x) && std::isfinite(y)) {
      n += std::fabs(x - y) > tol * std::max(1.0f, std::fabs(x));
    } else {
      n += std::memcmp(&a[i], &b[i], 4) != 0 && !(std::isnan(x) && std::isnan(y));
    }
  }
  return n;
}

struct Config
{
  std::string type;  // camera | rgbd_camera | bounding_box_camera | lidar
  std::string name;
  std::string parent;  // <model>::<link>, empty: the world
  gz::math::Pose3d pose;
  int width = 1280, height = 720;
  double hfov = 1.5, near = 0.1, far = 30.0;
  int anti_aliasing = 4;
  std::string topic;
  // bounding_box_camera
  gz::rendering::BoundingBoxType box_type = gz::rendering::BoundingBoxType::BBT_VISIBLEBOX2D;
  // lidar
  int samples = 1800, vertical_samples = 1;
  double min_angle = -M_PI, max_angle = M_PI, vertical_min = 0, vertical_max = 0;
};

}  // namespace

class RosidlBufferSensors
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemReset,
  public gz::sim::ISystemPreUpdate
{
public:
  ~RosidlBufferSensors() override
  {
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
    on_demand_connection_.reset();
#endif
    render_connection_.reset();
    // The ROS side goes before the process exits: rclcpp's global context would else
    // shut ROS down from exit(), and the rosidl::Buffer backends' libraries be unloaded
    // while publishers made with them are still alive (a crash at exit).
    for (auto & s : sensors_) {
      for (auto & o : s->outputs) {
        o.pub.reset();
      }
      s->boxes_pub.reset();
    }
    tf_static_.reset();
    node_.reset();
    if (owns_context_ && rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager & events) override
  {
    mode_ = sdf->Get<std::string>("mode", "cpu").first;
    storage_ = sdf->Get<std::string>("storage", "cpu").first;
    const double rate = sdf->Get<double>("rate", 30.0).first;
    period_ns_ = static_cast<int64_t>(1e9 / rate);
    log_timing_ = sdf->Get<bool>("log_timing", false).first;
    if (mode_ != "cpu" && mode_ != "gpu") {
      gzerr << "[gz_sensors_rosidl_buffer] unknown mode [" << mode_ << "] (cpu or gpu)\n";
      failed_ = true;
      return;
    }
    if (mode_ == "gpu" && !storage_built(storage_)) {
      gzerr << "[gz_sensors_rosidl_buffer] storage '" << storage_ << "' is not available for "
            << "the gpu mode: this build has [" << built_storages() << "]\n";
      failed_ = true;
      return;
    }
    for (const char * type : {"camera", "rgbd_camera", "bounding_box_camera", "lidar"}) {
      for (auto el = sdf->FindElement(type); el; el = el->GetNextElement(type)) {
        Config c;
        c.type = type;
        c.name = el->Get<std::string>("name");
#ifndef GZ_SENSORS_ROSIDL_BUFFER_HAVE_VISION_MSGS
        if (c.type == "bounding_box_camera") {
          gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": this build has no "
                << "bounding_box_camera: it needs vision_msgs when the plugin is built\n";
          continue;
        }
#endif
        if (c.type == "bounding_box_camera") {
          // As gz-sensors' BoundingBoxCameraSensor reads <box_type>.
          const auto box = el->Get<std::string>("box_type", "2d").first;
          if (box == "full_2d" || box == "full_box_2d") {
            c.box_type = gz::rendering::BoundingBoxType::BBT_FULLBOX2D;
          } else if (box == "2d" || box == "visible_2d" || box == "visible_box_2d") {
            c.box_type = gz::rendering::BoundingBoxType::BBT_VISIBLEBOX2D;
          } else if (box == "3d") {
            c.box_type = gz::rendering::BoundingBoxType::BBT_BOX3D;
          } else {
            gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": unknown box_type [" << box
                  << "] (2d, visible_2d, full_2d or 3d)\n";
            continue;
          }
        }
        c.parent = el->Get<std::string>("parent", "").first;
        c.pose = el->Get<gz::math::Pose3d>("pose", gz::math::Pose3d()).first;
        c.width = el->Get<int>("width", c.width).first;
        c.height = el->Get<int>("height", c.height).first;
        c.hfov = el->Get<double>("horizontal_fov", c.hfov).first;
        c.near = el->Get<double>("near", c.near).first;
        c.far = el->Get<double>("far", c.far).first;
        // The defaults of Gazebo's sensors: the RGB-D sensor's depth camera has 2, the
        // bounding box sensor's camera none.
        const int aa = c.type == "rgbd_camera" ? 2 : c.type == "bounding_box_camera" ? 0 : 4;
        c.anti_aliasing = el->Get<int>("anti_aliasing", aa).first;
        c.samples = el->Get<int>("samples", c.samples).first;
        c.vertical_samples = el->Get<int>("vertical_samples", c.vertical_samples).first;
        c.min_angle = el->Get<double>("min_angle", c.min_angle).first;
        c.max_angle = el->Get<double>("max_angle", c.max_angle).first;
        c.vertical_min = el->Get<double>("vertical_min_angle", c.vertical_min).first;
        c.vertical_max = el->Get<double>("vertical_max_angle", c.vertical_max).first;
        const std::string suffix = c.type == "lidar" ? "/points" : "/image";
        c.topic = el->Get<std::string>("topic", "/" + c.name + suffix).first;
        if (c.type != "lidar" && (c.width * 3) % 4 != 0) {
          gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": width * 3 must be a multiple of 4\n";
          continue;
        }
        // qc_buffer storage is imported into GL as a dma-buf, which takes rows of a
        // multiple of 64 bytes.
        const int row_bytes = c.type == "lidar" ? c.samples * 24 : c.width * 3;
        if (mode_ == "gpu" && storage_ == "qc" && row_bytes % 64 != 0) {
          gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": with qc storage a row must be "
                << "a multiple of 64 bytes (" << row_bytes << "): use a width that is a "
                << "multiple of 64 pixels, or a multiple of 8 lidar samples\n";
          continue;
        }
        configs_.push_back(c);
      }
    }
    if (!rclcpp::ok()) {
      // Gazebo handles the signals itself.
      rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
      owns_context_ = true;
    }
    node_ = rclcpp::Node::make_shared("gz_sensors_rosidl_buffer");
    events_ = &events;
    render_connection_ = events.Connect<gz::sim::events::Render>([this]() {on_render();});
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
    // That one connection only needs the frames PreUpdate asks for.
    on_demand_connection_ = events.Connect<gz::sim::events::OnDemandRenderConnections>(
      [](unsigned int & count) {++count;});
#endif
    // The Sensors system starts rendering only once the world has a rendering
    // sensor; these are not Gazebo sensors, so ask for it (Sensors must come before
    // this system in the world file, to be listening already).
    events.Emit<gz::sim::events::ForceRender>();
    gzmsg << "[gz_sensors_rosidl_buffer] RosidlBufferSensors: mode " << mode_ << ", storage " << storage_ << ", "
          << configs_.size() << " sensors at " << rate << " Hz, frames "
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
          << "on demand\n";
#else
          << "paced by the Sensors system\n";
#endif
  }

  /// Keep the sensors and publishers across a reset of the simulation. (Gazebo
  /// destroys and recreates a system without this; the render scene, with these
  /// sensors in it, is not recreated.)
  void Reset(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    requested_slot_ = -1;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override
  {
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
    if (!events_ || info.paused) {
      return;
    }
    const int64_t slot = slot_of(info.simTime);
    if (slot != requested_slot_) {
      requested_slot_ = slot;
      events_->Emit<gz::sim::events::ForceRender>();
    }
#else
    (void)info;
#endif
  }

private:
  /// One message stream of a sensor, and where the GPU path converts it.
  struct Output
  {
    Kind kind;
    int elements = 0, rows = 0;
    std::string encoding;  // images
    rclcpp::PublisherBase::SharedPtr pub;
    unsigned int texture = 0;  // CUDA path: converted image, copied to the buffer
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    cudaGraphicsResource_t resource = nullptr;
#endif
    std::optional<bool> flip;
    size_t bytes() const {return static_cast<size_t>(elements) * GlPacker::element_bytes(kind) *
             rows;}
  };

  struct Sensor
  {
    Config cfg;
    gz::rendering::CameraPtr camera;
    gz::rendering::DepthCameraPtr depth;
    gz::rendering::GpuRaysPtr rays;
    gz::rendering::BoundingBoxCameraPtr boxes_camera;  // bounding_box_camera (and `camera`)
    std::vector<gz::rendering::BoundingBox> boxes;  // its boxes in the latest frame
    rclcpp::PublisherBase::SharedPtr boxes_pub;
    // gpu mode: the boxes drawn as gz-sensors draws them, uploaded as the overlay of
    // kRgbBoxesFromCamera; the rows the GPU copy has boxes in.
    Bytes overlay;
    unsigned int overlay_texture = 0;
    int overlay_first = 0, overlay_end = 0;
    std::vector<Output> outputs;
    std::string source_texture;  // Ogre texture name (depth, lidar)
    GlPacker::Rays geometry;
    gz::common::ConnectionPtr c1, c2;
    // Latest CPU readback (depth frame, rgb point cloud, lidar frame).
    std::vector<float> depth_frame, cloud_frame, rays_frame;
    bool checked = false;
  };

  // --- setup --------------------------------------------------------------

  /// Creates the sensors once the scene and every parent link visual exist.
  bool setup()
  {
    auto scene = gz::rendering::sceneFromFirstRenderEngine();
    if (!scene) {
      return false;
    }
    for (const auto & c : configs_) {
      if (!c.parent.empty() && !scene->VisualByName(c.parent)) {
        if (!waiting_logged_) {
          gzmsg << "[gz_sensors_rosidl_buffer] waiting for link [" << c.parent << "] in the render scene\n";
          waiting_logged_ = true;
        }
        return false;
      }
    }
    scene_ = scene;
    publish_static_tfs();
    for (const auto & c : configs_) {
      const gz::rendering::VisualPtr parent = c.parent.empty() ?
        scene_->RootVisual() : scene_->VisualByName(c.parent);
      auto s = std::make_unique<Sensor>();
      s->cfg = c;
      Sensor * sp = s.get();
      if (c.type == "camera") {
        s->camera = scene_->CreateCamera("rosidl_buffer_" + c.name);
        set_camera(*s->camera, c);
        parent->AddChild(s->camera);
        s->outputs.push_back(image_output(Kind::kRgbFromCamera, c, c.topic, "rgb8"));
      } else if (c.type == "bounding_box_camera") {
        // As gz-sensors' BoundingBoxCameraSensor: a bounding box camera for the boxes
        // and a camera, at the same pose, for the image they are drawn on.
        s->boxes_camera = scene_->CreateBoundingBoxCamera("rosidl_buffer_" + c.name);
        set_camera(*s->boxes_camera, c);
        s->boxes_camera->SetBoundingBoxType(c.box_type);
        parent->AddChild(s->boxes_camera);
        // Its PostRender computes the boxes only for a subscriber.
        s->c1 = s->boxes_camera->ConnectNewBoundingBoxes(
          [sp](const std::vector<gz::rendering::BoundingBox> & boxes) {sp->boxes = boxes;});
        s->camera = scene_->CreateCamera("rosidl_buffer_" + c.name + "_rgbCamera");
        set_camera(*s->camera, c);
        parent->AddChild(s->camera);
        s->outputs.push_back(image_output(Kind::kRgbBoxesFromCamera, c, "/" + c.name + "/image",
          "rgb8"));
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_VISION_MSGS
        const std::string boxes = "/" + c.name + "/boxes";
        if (c.box_type == gz::rendering::BoundingBoxType::BBT_BOX3D) {
          s->boxes_pub = node_->create_publisher<vision_msgs::msg::Detection3DArray>(boxes, 3);
        } else {
          s->boxes_pub = node_->create_publisher<vision_msgs::msg::Detection2DArray>(boxes, 3);
        }
#endif
      } else if (c.type == "rgbd_camera") {
        // As gz-sensors' RgbdCameraSensor: one depth camera gives both images.
        s->depth = scene_->CreateDepthCamera("rosidl_buffer_" + c.name);
        s->depth->SetImageWidth(c.width);
        s->depth->SetImageHeight(c.height);
        s->depth->SetNearClipPlane(c.near);
        s->depth->SetFarClipPlane(c.far);
        s->depth->SetLocalPose(c.pose);
        s->depth->SetAntiAliasing(c.anti_aliasing);
        s->depth->SetAspectRatio(static_cast<double>(c.width) / c.height);
        s->depth->SetHFOV(c.hfov);
        s->depth->CreateDepthTexture();
        parent->AddChild(s->depth);
        // Connected from the start: the depth camera renders color only while
        // someone wants the RGB point cloud.
        s->c1 = s->depth->ConnectNewDepthFrame(
          [sp](const float * d, unsigned int w, unsigned int h, unsigned int, const std::string &) {
            sp->depth_frame.assign(d, d + static_cast<size_t>(w) * h);
          });
        s->c2 = s->depth->ConnectNewRgbPointCloud(
          [sp](const float * d, unsigned int w, unsigned int h, unsigned int ch,
          const std::string &) {
            sp->cloud_frame.assign(d, d + static_cast<size_t>(w) * h * ch);
          });
        s->source_texture = s->depth->Name() + "_depth1";
        s->outputs.push_back(image_output(Kind::kRgbFromDepth, c, "/" + c.name + "/image",
          "rgb8"));
        s->outputs.push_back(image_output(Kind::kDepthFromDepth, c, "/" + c.name + "/depth",
          "32FC1"));
      } else {
        // As gz-sensors' GpuLidarSensor.
        s->rays = scene_->CreateGpuRays("rosidl_buffer_" + c.name);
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
        parent->AddChild(s->rays);
        s->c1 = s->rays->ConnectNewGpuRaysFrame(
          [sp](const float * d, unsigned int w, unsigned int h, unsigned int ch,
          const std::string &) {
            sp->rays_frame.assign(d, d + static_cast<size_t>(w) * h * ch);
          });
        s->source_texture = s->rays->Name() + "_second_pass";
        Output o;
        o.kind = Kind::kCloudFromRays;
        o.elements = static_cast<int>(s->rays->RangeCount());
        o.rows = static_cast<int>(s->rays->VerticalRangeCount());
        o.pub = node_->create_publisher<sensor_msgs::msg::PointCloud2>(c.topic, 3);
        s->outputs.push_back(o);
        const float hstep = o.elements > 1 ?
          static_cast<float>((c.max_angle - c.min_angle) / (o.elements - 1)) : 0.f;
        const float vstep = o.rows > 1 ?
          static_cast<float>((c.vertical_max - c.vertical_min) / (o.rows - 1)) : 0.f;
        s->geometry = {static_cast<float>(c.min_angle), hstep,
          static_cast<float>(c.vertical_min), vstep};
      }
      sensors_.push_back(std::move(s));
    }
    return true;
  }

  void publish_static_tfs()
  {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    for (const auto & c : configs_) {
      if (c.parent.empty()) {
        continue;
      }
      geometry_msgs::msg::TransformStamped t;
      t.header.frame_id = c.parent.substr(c.parent.rfind("::") + 2);
      t.child_frame_id = c.name;
      t.transform.translation.x = c.pose.Pos().X();
      t.transform.translation.y = c.pose.Pos().Y();
      t.transform.translation.z = c.pose.Pos().Z();
      t.transform.rotation.w = c.pose.Rot().W();
      t.transform.rotation.x = c.pose.Rot().X();
      t.transform.rotation.y = c.pose.Rot().Y();
      t.transform.rotation.z = c.pose.Rot().Z();
      tfs.push_back(t);
    }
    if (!tfs.empty()) {
      tf_static_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*node_);
      tf_static_->sendTransform(tfs);
    }
  }

  /// The image properties of a camera sensor.
  static void set_camera(gz::rendering::Camera & camera, const Config & c)
  {
    camera.SetImageWidth(c.width);
    camera.SetImageHeight(c.height);
    camera.SetImageFormat(gz::rendering::PF_R8G8B8);
    camera.SetAspectRatio(static_cast<double>(c.width) / c.height);
    camera.SetHFOV(c.hfov);
    camera.SetNearClipPlane(c.near);
    camera.SetFarClipPlane(c.far);
    camera.SetAntiAliasing(c.anti_aliasing);
    camera.SetLocalPose(c.pose);
  }

  Output image_output(Kind kind, const Config & c, const std::string & topic,
    const std::string & encoding)
  {
    Output o;
    o.kind = kind;
    o.elements = c.width;
    o.rows = c.height;
    o.encoding = encoding;
    o.pub = node_->create_publisher<sensor_msgs::msg::Image>(topic, 3);
    return o;
  }

  // --- per frame ------------------------------------------------------------

  /// Which sensor period a sim time is in. A sensor frame is the first one
  /// rendered in its period; comparing with != also works after a reset.
  int64_t slot_of(const std::chrono::steady_clock::duration & sim_time) const
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(sim_time).count() / period_ns_;
  }

  void on_render()
  {
    ++render_events_;
    if (failed_) {
      return;
    }
    if (!scene_) {
      // Render from the next update on: the scene's PreRender must have taken the
      // new sensors into Ogre's scene graph first.
      setup();
      return;
    }
    const int64_t sim_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      scene_->Time()).count();
    // One frame per period, whatever else makes the scene render.
    const int64_t slot = slot_of(scene_->Time());
    if (slot == rendered_slot_) {
      return;
    }
    rendered_slot_ = slot;
    using Clock = std::chrono::steady_clock;
    try {
      for (auto & s : sensors_) {
        const auto t0 = Clock::now();
        render(*s);
        const auto t1 = Clock::now();
        for (size_t i = 0; i < s->outputs.size(); ++i) {
          publish(*s, s->outputs[i], sim_ns);
        }
        if (s->boxes_pub) {
          publish_boxes(*s, sim_ns);
        }
        const auto t2 = Clock::now();
        timing_[0] += std::chrono::duration<double, std::milli>(t1 - t0).count();
        timing_[1] += std::chrono::duration<double, std::milli>(t2 - t1).count();
        if (++timed_ % 300 == 0 && log_timing_) {
          gzmsg << "[gz_sensors_rosidl_buffer] mean per sensor frame over " << timed_ << ": render "
                << timing_[0] / timed_ << " ms, " << mode_ << " convert + publish "
                << timing_[1] / timed_ << " ms; " << render_events_ << " render events by sim time "
                << sim_ns * 1e-9 << " s\n";
        }
      }
    } catch (const std::exception & e) {
      gzerr << "[gz_sensors_rosidl_buffer] " << e.what() << "\n";
      failed_ = true;
    }
  }

  void render(Sensor & s)
  {
    if (s.boxes_camera) {
      // PostRender reads the camera's labels back and computes the boxes (into
      // s.boxes): on the CPU, in both modes.
      s.boxes.clear();
      s.boxes_camera->Render();
      s.boxes_camera->PostRender();
    }
    if (s.camera) {
      s.camera->Render();
      s.camera->PostRender();
      return;
    }
    gz::rendering::CameraPtr cam = s.depth ?
      std::static_pointer_cast<gz::rendering::Camera>(s.depth) :
      std::static_pointer_cast<gz::rendering::Camera>(s.rays);
    cam->Render();
    // PostRender reads the data back to the CPU: the CPU path, and the reference
    // the GPU path is checked against on its first frame.
    if (mode_ == "cpu" || !s.checked) {
      cam->PostRender();
    }
  }

  template<typename MsgT>
  std::unique_ptr<MsgT> header(const Sensor & s, int64_t sim_ns)
  {
    auto msg = std::make_unique<MsgT>();
    msg->header.stamp.sec = static_cast<int32_t>(sim_ns / 1000000000);
    msg->header.stamp.nanosec = static_cast<uint32_t>(sim_ns % 1000000000);
    msg->header.frame_id = s.cfg.name;
    return msg;
  }

  void publish(Sensor & s, Output & o, int64_t sim_ns)
  {
    rosidl::Buffer<uint8_t> data;
    if (mode_ == "cpu") {
      data = rosidl::Buffer<uint8_t>();
      data.resize(o.bytes());
      fill_cpu(s, o, data.data());
    } else {
      fill_gpu(s, o, data);
    }
    if (o.kind == Kind::kCloudFromRays) {
      auto msg = header<sensor_msgs::msg::PointCloud2>(s, sim_ns);
      msg->height = o.rows;
      msg->width = o.elements;
      using PF = sensor_msgs::msg::PointField;
      auto field = [](const std::string & n, uint32_t off, uint8_t type) {
          PF f;
          f.name = n;
          f.offset = off;
          f.datatype = type;
          f.count = 1;
          return f;
        };
      msg->fields = {field("x", 0, PF::FLOAT32), field("y", 4, PF::FLOAT32),
        field("z", 8, PF::FLOAT32), field("intensity", 12, PF::FLOAT32),
        field("ring", 16, PF::UINT16)};
      msg->is_bigendian = false;
      msg->point_step = 24;
      msg->row_step = 24 * o.elements;
      msg->is_dense = false;
      msg->data = std::move(data);
      std::static_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>>(o.pub)
      ->publish(std::move(msg));
    } else {
      auto msg = header<sensor_msgs::msg::Image>(s, sim_ns);
      msg->height = o.rows;
      msg->width = o.elements;
      msg->encoding = o.encoding;
      msg->step = o.elements * GlPacker::element_bytes(o.kind);
      msg->data = std::move(data);
      std::static_pointer_cast<rclcpp::Publisher<sensor_msgs::msg::Image>>(o.pub)
      ->publish(std::move(msg));
    }
  }

  /// The boxes as ros_gz_bridge converts gz-sensors' messages: a detection per box,
  /// its label as class_id with score 1, and no header of its own.
  void publish_boxes(const Sensor & s, int64_t sim_ns)
  {
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_VISION_MSGS
    if (s.cfg.box_type == gz::rendering::BoundingBoxType::BBT_BOX3D) {
      auto msg = header<vision_msgs::msg::Detection3DArray>(s, sim_ns);
      msg->detections.resize(s.boxes.size());
      for (size_t i = 0; i < s.boxes.size(); ++i) {
        const auto & box = s.boxes[i];
        auto & d = msg->detections[i];
        d.results.resize(1);
        d.results[0].hypothesis.class_id = std::to_string(box.Label());
        d.results[0].hypothesis.score = 1.0;
        d.bbox.center.position.x = box.Center().X();
        d.bbox.center.position.y = box.Center().Y();
        d.bbox.center.position.z = box.Center().Z();
        d.bbox.center.orientation.x = box.Orientation().X();
        d.bbox.center.orientation.y = box.Orientation().Y();
        d.bbox.center.orientation.z = box.Orientation().Z();
        d.bbox.center.orientation.w = box.Orientation().W();
        d.bbox.size.x = box.Size().X();
        d.bbox.size.y = box.Size().Y();
        d.bbox.size.z = box.Size().Z();
      }
      std::static_pointer_cast<rclcpp::Publisher<vision_msgs::msg::Detection3DArray>>(
        s.boxes_pub)->publish(std::move(msg));
    } else {
      auto msg = header<vision_msgs::msg::Detection2DArray>(s, sim_ns);
      msg->detections.resize(s.boxes.size());
      for (size_t i = 0; i < s.boxes.size(); ++i) {
        const auto & box = s.boxes[i];
        auto & d = msg->detections[i];
        d.results.resize(1);
        d.results[0].hypothesis.class_id = std::to_string(box.Label());
        d.results[0].hypothesis.score = 1.0;
        // Through the corners, as gz-sensors sends them and ros_gz_bridge takes them.
        const auto min = box.Center() - box.Size() * 0.5;
        const auto max = box.Center() + box.Size() * 0.5;
        d.bbox.center.position.x = (min.X() + max.X()) / 2;
        d.bbox.center.position.y = (min.Y() + max.Y()) / 2;
        d.bbox.size_x = max.X() - min.X();
        d.bbox.size_y = max.Y() - min.Y();
      }
      std::static_pointer_cast<rclcpp::Publisher<vision_msgs::msg::Detection2DArray>>(
        s.boxes_pub)->publish(std::move(msg));
    }
#else
    (void)s;
    (void)sim_ns;
#endif
  }

  /// The message bytes from the CPU readback (camera: read back here).
  void fill_cpu(Sensor & s, const Output & o, uint8_t * out)
  {
    const size_t n = static_cast<size_t>(o.elements) * o.rows;
    switch (o.kind) {
      case Kind::kRgbFromCamera: {
          gz::rendering::PixelBuffer buffer(
            o.elements, o.rows, gz::rendering::PF_R8G8B8, out, o.bytes());
          if (!s.camera->CopyTo(buffer)) {
            throw std::runtime_error("CopyTo failed");
          }
          break;
        }
      case Kind::kRgbBoxesFromCamera: {
          gz::rendering::PixelBuffer buffer(
            o.elements, o.rows, gz::rendering::PF_R8G8B8, out, o.bytes());
          if (!s.camera->CopyTo(buffer)) {
            throw std::runtime_error("CopyTo failed");
          }
          // As BoundingBoxCameraSensor::Update.
          for (const auto & box : s.boxes) {
            s.boxes_camera->DrawBoundingBox(out, gz::math::Color::Green, box);
          }
          break;
        }
      case Kind::kRgbFromDepth:
        // As RgbdCameraSensor: the color packed in the 4th float of each point.
        for (size_t i = 0; i < n && i * 4 + 3 < s.cloud_frame.size(); ++i) {
          uint32_t c;
          std::memcpy(&c, &s.cloud_frame[i * 4 + 3], 4);
          out[i * 3] = (c >> 24) & 0xFF;
          out[i * 3 + 1] = (c >> 16) & 0xFF;
          out[i * 3 + 2] = (c >> 8) & 0xFF;
        }
        break;
      case Kind::kDepthFromDepth:
        std::memcpy(out, s.depth_frame.data(), std::min(n, s.depth_frame.size()) * 4);
        break;
      case Kind::kCloudFromRays: {
          // As GpuLidarSensor: ranges and intensities, 3 channels per ray.
          const auto & g = s.geometry;
          for (int j = 0; j < o.rows; ++j) {
            const float incl = g.vertical_min + static_cast<float>(j) * g.vertical_step;
            for (int i = 0; i < o.elements; ++i) {
              const size_t idx = (static_cast<size_t>(j) * o.elements + i) * 3;
              if (idx + 1 >= s.rays_frame.size()) {
                continue;
              }
              const float az = g.angle_min + static_cast<float>(i) * g.angle_step;
              const float r = s.rays_frame[idx];
              uint8_t * p = out + (static_cast<size_t>(j) * o.elements + i) * 24;
              put_f32(p, r * std::cos(incl) * std::cos(az));
              put_f32(p + 4, r * std::cos(incl) * std::sin(az));
              put_f32(p + 8, r * std::sin(incl));
              put_f32(p + 12, s.rays_frame[idx + 1]);
              put_u32(p + 16, static_cast<uint32_t>(j) & 0xFFFF);
              put_u32(p + 20, 0);
            }
          }
          break;
        }
      default:
        break;
    }
  }

  bool ensure_gpu()
  {
    if (packer_ready_) {
      return true;
    }
    std::string error;
    if (!packer_.init(error)) {
      throw std::runtime_error(error);
    }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    if (storage_ == "cuda") {
      cuda_check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "stream");
    }
#endif
    packer_ready_ = true;
    return true;
  }

  unsigned int source(Sensor & s)
  {
    std::string error;
    if (s.camera) {
      s.camera->PrepareForExternalSampling();
      return s.camera->RenderTextureGLId();
    }
    const unsigned int id = ogre_texture(s.source_texture, error);
    if (!id) {
      throw std::runtime_error(error);
    }
    return id;
  }

  /// Convert into `dst`; on a sensor's first frame, find the row order that
  /// matches the CPU readback.
  void convert(Sensor & s, Output & o, unsigned int src, unsigned int dst)
  {
    std::string error;
    if (!o.flip) {
      Bytes expected(o.bytes());
      fill_cpu(s, o, expected.data());
      const bool floats = o.kind == Kind::kCloudFromRays;
      size_t best = SIZE_MAX;
      for (bool f : {false, true}) {
        if (!packer_.convert(o.kind, src, o.elements, o.rows, f, dst, error, s.geometry,
          s.overlay_texture))
        {
          throw std::runtime_error(error);
        }
        const Bytes got = GlPacker::read(dst, o.kind, o.elements, o.rows);
        const size_t n = mismatches(got, expected, floats, 1e-5f);
        gzmsg << "[gz_sensors_rosidl_buffer] " << s.cfg.name << " kind " << o.kind << " (" << packer_.source_info(
          o.kind) << ") flip=" << f << ": " << n << " of " << expected.size() / (floats ? 4 : 1)
              << (floats ? " floats" : " bytes") << " differ from the CPU readback\n";
        if (n < best) {
          best = n;
          o.flip = f;
        }
      }
      reference_[&o] = std::move(expected);
    }
    if (!packer_.convert(o.kind, src, o.elements, o.rows, *o.flip, dst, error, s.geometry,
      s.overlay_texture))
    {
      throw std::runtime_error(error);
    }
  }

  /// The overlay of a bounding_box_camera's image: its boxes drawn by gz-rendering, as
  /// on the CPU image, into a black image whose changed rows are uploaded (with the
  /// rows of the previous frame's boxes, to clear them). Then the boxes are drawn
  /// again in black, which clears that image for the next frame.
  void update_overlay(Sensor & s, const Output & o)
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

  /// Check the first message's bytes against the CPU readback, once.
  void check_message(Sensor & s, Output & o, const Bytes & got)
  {
    auto it = reference_.find(&o);
    if (it == reference_.end()) {
      return;
    }
    const bool floats = o.kind == Kind::kCloudFromRays;
    gzmsg << "[gz_sensors_rosidl_buffer] " << s.cfg.name << " kind " << o.kind << ": first message (" << storage_
          << " storage): " << mismatches(got, it->second, floats, 1e-5f) << " of "
          << it->second.size() / (floats ? 4 : 1) << (floats ? " floats" : " bytes")
          << " differ from the CPU readback\n";
    reference_.erase(it);
    bool all = true;
    for (const auto & out : s.outputs) {
      all = all && reference_.count(&out) == 0 && out.flip.has_value();
    }
    s.checked = all;
  }

  void fill_gpu(Sensor & s, Output & o, rosidl::Buffer<uint8_t> & data)
  {
    ensure_gpu();
    const unsigned int src = source(s);
    if (o.kind == Kind::kRgbBoxesFromCamera) {
      update_overlay(s, o);
    }
    const size_t bytes = o.bytes();
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    if (storage_ == "cuda") {
      if (!o.texture) {
        o.texture = packer_.make_texture(o.kind, o.elements, o.rows);
        cuda_check(cudaGraphicsGLRegisterImage(
            &o.resource, o.texture, GL_TEXTURE_2D, cudaGraphicsRegisterFlagsReadOnly),
          "cudaGraphicsGLRegisterImage");
      }
      convert(s, o, src, o.texture);
      data = cuda_buffer_backend::allocate_buffer(bytes);
      cuda_check(cudaGraphicsMapResources(1, &o.resource, stream_), "map");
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
      cuda_check(cudaGraphicsUnmapResources(1, &o.resource, stream_), "unmap");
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
      return;
    }
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
    if (storage_ == "qc") {
      data = qc_buffer_backend::allocate_buffer(bytes);
      const auto mapping = qc_buffer_backend::get_block_mapping(data);
      const auto identity = qc_buffer_backend::get_block_identity(data);
      if (!mapping || !identity) {
        throw std::runtime_error("qc buffer without a pooled block");
      }
      const auto key = std::make_tuple(identity->pool_instance_id, identity->block_id,
          mapping->fd, static_cast<int>(o.kind), o.elements, o.rows);
      auto it = dmabuf_textures_.find(key);
      if (it == dmabuf_textures_.end()) {
        std::string error;
        const unsigned int tex = packer_.texture_from_dmabuf(
          mapping->fd, o.kind, o.elements, o.rows, error);
        if (!tex) {
          throw std::runtime_error(s.cfg.name + " (kind " + std::to_string(o.kind) + ", " +
                  std::to_string(o.elements) + " x " + std::to_string(o.rows) + "): " + error);
        }
        it = dmabuf_textures_.emplace(key, tex).first;
      }
      convert(s, o, src, it->second);
      // The HTP does not wait for GPU fences: the data must be complete before
      // anyone can read the message.
      packer_.finish();
      if (reference_.count(&o)) {
        const uint8_t * p = qc_buffer_backend::get_data_ptr(data);
        check_message(s, o, Bytes(p, p + bytes));
      }
      return;
    }
#endif
    (void)src;
    (void)bytes;
    throw std::runtime_error("storage '" + storage_ + "' is not available for the gpu mode");
  }

  std::string mode_, storage_;
  int64_t period_ns_ = 0;
  gz::sim::EventManager * events_ = nullptr;
  int64_t requested_slot_ = -1;  // simulation thread only
  int64_t rendered_slot_ = -1;  // render thread only
  uint64_t render_events_ = 0;  // render thread only
  std::vector<Config> configs_;
  std::vector<std::unique_ptr<Sensor>> sensors_;
  gz::rendering::ScenePtr scene_;  // set once the sensors exist
  bool waiting_logged_ = false;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_;
  GlPacker packer_;
  bool packer_ready_ = false;
  bool failed_ = false;
  std::map<const Output *, Bytes> reference_;
  std::map<std::tuple<uint64_t, uint64_t, int, int, int, int>, unsigned int> dmabuf_textures_;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
  cudaStream_t stream_ = nullptr;
#endif
  double timing_[2] = {0, 0};
  uint64_t timed_ = 0;
  rclcpp::Node::SharedPtr node_;
  bool owns_context_ = false;
  gz::common::ConnectionPtr render_connection_;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
  gz::common::ConnectionPtr on_demand_connection_;
#endif
  bool log_timing_ = false;
};

}  // namespace gz_sensors_rosidl_buffer

GZ_ADD_PLUGIN(
  gz_sensors_rosidl_buffer::RosidlBufferSensors, gz::sim::System,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemConfigure, gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemReset,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemPreUpdate)
