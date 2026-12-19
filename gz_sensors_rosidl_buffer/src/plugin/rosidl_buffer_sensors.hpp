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
// The plugin's system, RosidlBufferSensors: what it does and its SDF are described in
// rosidl_buffer_sensors.cpp. Its methods are defined there and in
// rosidl_buffer_sensors_{discovery,setup,render,gpu}.cpp.

#ifndef PLUGIN__ROSIDL_BUFFER_SENSORS_HPP_
#define PLUGIN__ROSIDL_BUFFER_SENSORS_HPP_

#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>
#include <dlfcn.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <typeinfo>
#include <utility>
#include <vector>

#include <OgreRenderSystem.h>
#include <OgreResourceTransition.h>
#include <OgreRoot.h>
#include <OgreTextureGpu.h>
#include <OgreTextureGpuManager.h>

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/math/Helpers.hh>
#include <gz/math/Matrix3.hh>
#include <gz/math/Matrix4.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Rand.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GaussianNoisePass.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/PixelBuffer.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderPassSystem.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/WideAngleCamera.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/rendering/Utils.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Atmosphere.hh>
#include <gz/sim/components/BoundingBoxCamera.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/DepthCamera.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/SegmentationCamera.hh>
#include <gz/sim/components/ThermalCamera.hh>
#include <gz/sim/components/WideAngleCamera.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/System.hh>
#include <gz/sim/rendering/Events.hh>
#include <sdf/Camera.hh>
#include <sdf/Element.hh>
#include <sdf/Lidar.hh>
#include <sdf/Sensor.hh>

#include "plugin/render_schedule.hpp"
#include "plugin/stereo_baselines.hpp"
#include "compression/cuda_utils.hpp"
#include "compression/cloudini/cloudini_output.hpp"
#include "compression/compression.hpp"
#include "rendering/first_frame_check.hpp"
#include "rendering/gl_packer.hpp"
#include "compression/image/image_encoders.hpp"
#include "plugin/sensor_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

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

using Kind = GlPacker::Kind;
using Bytes = std::vector<uint8_t>;

class RosidlBufferSensors
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemReset,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  ~RosidlBufferSensors() override;

  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager & events) override;

  /// Hands sensors to the render thread to make, and their rates to PreUpdate's frame
  /// requests (simulation thread).
  void queue(std::vector<Config> configs);

  /// Tells PreUpdate's frame requests which sensors there are now: those that exist and
  /// those still queued, not the ones that went with their model or could not be created
  /// (render thread).
  void schedule_frames();

  /// A sensor's <noise>, as gz-sensors takes SDF's <noise> of the sensors it applies one
  /// to (its camera's for the cameras, its lidar's for the lidar): only Gaussian noise
  /// (`type` an attribute, as in SDF, or an element), and none when it would change
  /// nothing.
  static void configure_noise(const sdf::Element & el, Config & c);

  /// The elements of a thermal_camera; false if they are not valid.
  static bool configure_thermal(
    const sdf::Element & el, double ambient, double gradient, Config & c);

  static void check_thermal_resolution(Config & c);

  /// Says which elements of the <qos> of `parent` (the plugin's element or a sensor's,
  /// `who`) do nothing (see unknown_qos_elements).
  static void warn_unknown_qos(const sdf::Element & parent, const std::string & who);

  /// Whether a sensor can be made as configured (see invalid_reason); logged if not.
  bool valid(const Config & c) const;

  // --- SDF sensors ----------------------------------------------------------

  /// Whether an entity is in the model the plugin is in (any, in a world).
  bool in_scope(const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e) const;

  /// Whether an entity is in a model that has this plugin, taking its SDF sensors.
  static bool in_own_model(const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e);

  /// The new SDF sensors of a type (`C`, a gz-sim sensor component), into `found`.
  template<typename C>
  void find(
    const gz::sim::EntityComponentManager & ecm, SensorType type,
    std::vector<std::pair<gz::sim::Entity, Config>> & found)
  {
    ecm.Each<C, gz::sim::components::ParentEntity>(
      [&](const gz::sim::Entity & e, const C * sensor,
      const gz::sim::components::ParentEntity * link) -> bool
      {
        if (!known_.insert(e).second || !in_scope(ecm, e)) {
          return true;
        }
        Config c;
        if (sdf_config(ecm, e, link->Data(), sensor->Data(), type, c) && valid(c)) {
          found.emplace_back(e, std::move(c));
        }
        return true;
      });
  }

  /// The stereo baseline Gazebo's Sensors system gives a camera sensor (all but lidars)
  /// that is not the first one of its link: the Y distance to that first one, in the
  /// CameraInfo's P (tx = -fx baseline), for stereo pairs. If the first one's topic has
  /// "right" and the other's "left", the first one gets it (StereoBaselines). A link is
  /// its entity: one of a model spawned again starts anew.
  void stereo_baselines(
    const gz::sim::EntityComponentManager & ecm,
    std::vector<std::pair<gz::sim::Entity, Config>> & found);

  /// The Config of an SDF <sensor> as Gazebo's Sensors system and gz-sensors make that
  /// sensor (name, topics, frame, camera and lidar properties); false if the plugin cannot
  /// make it. What the plugin does not do (distortion, ...) is logged.
  bool sdf_config(
    const gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity, gz::sim::Entity link,
    const sdf::Sensor & sensor, SensorType type, Config & c) const;

  /// Keep the sensors and publishers across a reset of the simulation. (Gazebo
  /// destroys and recreates a system without this; the render scene, with these
  /// sensors in it, is not recreated.)
  /// The sensors' periods start again at the reset time, as gz-sensors' sensors do
  /// (the Sensors system sets their next update time to it): every sensor renders at
  /// the first frame after the reset.
  void Reset(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override;

  /// On demand, a frame at the first step of any sensor's period: the next one is the
  /// earliest of the sensors' next periods, so the steps in between render nothing
  /// (RenderSchedule).
  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override;

  /// Finds the SDF sensors (<sdf_sensors>): those of the world or the model at the first
  /// update, then those of each model spawned. After the step, so that every entity made
  /// in it is there; they are created in the render thread.
  void PostUpdate(const gz::sim::UpdateInfo &, const gz::sim::EntityComponentManager & ecm)
  override;

private:
  /// One message stream of a sensor, and where the GPU path converts it.
  struct Output
  {
    Kind kind;
    int elements = 0, rows = 0;
    std::string encoding;  // images
    bool on_demand = false;  // only converted and published while subscribed
    std::string source_texture;  // Ogre texture name, when not the sensor's
    unsigned int source_id = 0;  // GL name of the texture last converted
    rclcpp::PublisherBase::SharedPtr pub;
    // Its compressed twin (<compression>), if any: encoded in the worker pool.
    std::shared_ptr<compression::Channel> compressed;
    unsigned int texture = 0;  // CUDA path: converted image, copied to the buffer
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    cudaGraphicsResource_t resource = nullptr;
#endif
    // gpu mode: the order of its rows in the source texture, found on its first frames.
    RowOrderCheck order;
    size_t bytes() const
    {
      return static_cast<size_t>(elements) * GlPacker::element_bytes(kind) *
             rows;
    }
  };

  struct Sensor
  {
    Config cfg;
    // The period (slot_of) of its latest frame; none yet, or since a reset.
    int64_t slot = std::numeric_limits<int64_t>::min();
    gz::rendering::CameraPtr camera;
    gz::rendering::DepthCameraPtr depth;
    gz::rendering::WideAngleCameraPtr wide;
    gz::rendering::GpuRaysPtr rays;
    gz::rendering::ThermalCameraPtr thermal;
    // Segmentation: the colored map; in the gpu mode also the labels map.
    gz::rendering::SegmentationCameraPtr segmentation, labels;
    gz::rendering::BoundingBoxCameraPtr boxes_camera;  // bounding_box_camera (and `camera`)
    std::vector<gz::rendering::BoundingBox> boxes;  // its boxes in the latest frame
    rclcpp::PublisherBase::SharedPtr boxes_pub;
    // gpu mode: the boxes drawn as gz-sensors draws them, uploaded as the overlay of
    // kRgbBoxesFromCamera; the rows the GPU copy has boxes in.
    Bytes overlay;
    unsigned int overlay_texture = 0;
    int overlay_first = 0, overlay_end = 0;
    std::vector<Output> outputs;
    std::string source_texture;  // Ogre texture name (depth, wide angle, lidar, thermal)
    GlPacker::Rays geometry;
    gz::common::ConnectionPtr c1, c2;
    // Latest CPU readback (depth frame, rgb point cloud, lidar frame, wide angle image).
    std::vector<float> depth_frame, cloud_frame, rays_frame;
    Bytes image_frame;
    std::vector<uint16_t> thermal_frame;  // also L8, a value per uint16_t
    // The segmentation camera's own buffer of its latest colored map readback.
    const uint8_t * colored_frame = nullptr;
    bool checked = false;
    // LaserScan of a lidar (<laser_scan>): not a rosidl::Buffer, so not an Output.
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub;
    bool scan_checked = false;
    // Cameras: their CameraInfo (no rosidl::Buffer), the same every frame but the stamp.
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub;
    sensor_msgs::msg::CameraInfo info;
    uint64_t created_event = 0;  // the render event it was created in
    gz::rendering::VisualPtr link;  // the parent link's visual, if any
  };

  // --- setup --------------------------------------------------------------

  /// Creates the queued sensors whose parent link is in the render scene; the others wait
  /// for it (a model spawned later, or not in the scene yet).
  void add_pending();

  /// A name for a render sensor, which the scene must not have: throws if it does (two
  /// sensors with the same name, also of two instances of the plugin). The scene is not
  /// asked for a second one: gz-rendering's ogre2 sensors crash (in Ogre's destroyCamera,
  /// from their own failed initialization) instead of failing.
  std::string unused(std::string name) const;

  /// A render object the scene was asked for; throws if the scene did not make it (the
  /// render engine has no such sensor: the plugin needs ogre2).
  template<typename PtrT>
  static PtrT made(PtrT object, const char * what)
  {
    if (!object) {
      throw std::runtime_error(std::string("the render scene cannot create its ") + what +
              " (a render engine other than ogre2?)");
    }
    return object;
  }

  /// Creates the sensor of `c`, whose parent link is in the render scene. Returns false if
  /// it cannot be made (e.g. a name that gives an invalid ROS topic): logged, what was made
  /// of it destroyed, and the other sensors go on. Nothing may leave the render event's
  /// callback: Gazebo's render thread does not catch it.
  bool setup(const Config & c);

  /// A camera's CameraInfo, as gz-sensors' CameraSensor fills it (PopulateInfo, after
  /// UpdateLensIntrinsicsAndProjection) and ros_gz_bridge converts it. An SDF-style
  /// <lens><intrinsics> or <projection> sets the projection of the camera(s) too.
  void camera_info(Sensor & s);

  /// The compressed twin of an output, as its sensor's <compression> asks: an encoder for
  /// its kind and the publisher of its compressed topic.
  void attach_compression(Sensor & s, Output & o);

  /// Whether an output's compressed twin has subscribers.
  static bool compressing(const Output & o);

  /// Stops a sensor's publishers.
  void unpublish(Sensor & s);

  /// Deletes what the gpu mode made for a sensor in the render thread's GL context, which
  /// must be current (render thread): the textures its outputs are converted into, with
  /// their CUDA registrations, its overlay, and what `packer` (the one that converted
  /// them) keeps of its textures. A sensor that was not made whole, or never converted,
  /// has none of them. The messages published do not need them: each has a buffer of its
  /// own (cuda: a copy of the texture, in order before this; qc: the pool's block, which
  /// a texture of the instance, not of the sensor, writes). Throws nothing.
  static void release_gpu(Sensor & s, GlPacker & packer);

  /// Destroys a sensor of this instance (see the other destroy).
  void destroy(std::unique_ptr<Sensor> s);

  /// Destroys a sensor, which is unpublished (render thread): what the gpu mode made for
  /// it with `packer`, its instance's (release_gpu), and its render objects, unless the
  /// scene destroyed them already (with its link's visual). Of the Sensor only its
  /// references to the render objects are kept, for good (see Remains); the rest (its
  /// frames read back, its overlay) is freed. It can be a sensor that was not made whole.
  void destroy(std::unique_ptr<Sensor> s, GlPacker & packer);

  /// The pose of a sensor in its parent link, from the link's frame (its name).
  static geometry_msgs::msg::TransformStamped transform(const Config & c);

  gz::rendering::SegmentationCameraPtr segmentation_camera(
    const std::string & name, const Config & c, bool colored,
    const gz::rendering::VisualPtr & parent);

  /// Gaussian noise as gz-sensors' ImageGaussianNoiseModel adds it to a camera: a render
  /// pass of gz-rendering (color: sign(z) |z|^2.1 of a sample z per pixel added to R, G
  /// and B, in 0-1; depth cameras: z added to the point, |z|^2.1 to the color). It is in
  /// the texture both modes read, so they publish the same noisy frame.
  void add_noise_pass(const gz::rendering::CameraPtr & camera, const Config & c);

  /// The image properties of a camera sensor.
  static void set_camera(gz::rendering::Camera & camera, const Config & c);

  Output image_output(
    Kind kind, const Config & c, const std::string & topic,
    const std::string & encoding);

  // --- per frame ------------------------------------------------------------

  void on_render();

  void render(Sensor & s);

  template<typename MsgT>
  std::unique_ptr<MsgT> header(const Sensor & s, int64_t sim_ns)
  {
    auto msg = std::make_unique<MsgT>();
    msg->header.stamp.sec = static_cast<int32_t>(sim_ns / 1000000000);
    msg->header.stamp.nanosec = static_cast<uint32_t>(sim_ns % 1000000000);
    msg->header.frame_id = frame_of(s.cfg);
    return msg;
  }

  void publish(Sensor & s, Output & o, int64_t sim_ns);

  /// Publishes an output's message and, while its compressed topic has subscribers, hands
  /// it to the encoder: shared, read in a worker thread (the raw publisher does not keep
  /// it: inter-process publishing writes it out before returning).
  template<typename MsgT>
  void send(Output & o, std::unique_ptr<MsgT> msg)
  {
    auto pub = std::static_pointer_cast<rclcpp::Publisher<MsgT>>(o.pub);
    if (!compressing(o)) {
      pub->publish(std::move(msg));
      return;
    }
    std::shared_ptr<const MsgT> shared(std::move(msg));
    if (pub->get_subscription_count() > 0) {
      pub->publish(*shared);
    }
    pool_->post(o.compressed, compression::Input(shared));
  }

  /// The middle ring of a lidar as ros_gz_bridge makes a LaserScan of a gpu_lidar:
  /// from the CPU readback, or (gpu mode) from that one row of the lidar texture.
  void publish_scan(Sensor & s, int64_t sim_ns);

  /// The boxes as ros_gz_bridge converts gz-sensors' messages: a detection per box,
  /// its label as class_id with score 1, and no header of its own.
  void publish_boxes(const Sensor & s, int64_t sim_ns);

  /// The message bytes from the CPU readback (camera: read back here).
  void fill_cpu(Sensor & s, const Output & o, uint8_t * out);

  bool ensure_gpu();

  unsigned int source(Sensor & s, const Output & o);

  /// A line of the gpu mode's checks against the CPU readback: a warning when they differ.
  static void report_check(bool differ, const std::string & text);

  /// Convert into `dst`. On an output's first frames, find the row order that matches the
  /// CPU readback (first_frame_check.hpp): both orders are compared with it, frame after
  /// frame until one tells them apart (a frame that is the same upside down does not, and
  /// is the same message either way), at most RowOrderCheck::kMaxFrames. The sensor is
  /// read back to the CPU meanwhile (it is not `checked`), and the frame that decides is
  /// the one whose message is checked (check_message).
  void convert(Sensor & s, Output & o, unsigned int src, unsigned int dst);

  /// The overlay of a bounding_box_camera's image: its boxes drawn by gz-rendering, as
  /// on the CPU image, into a black image whose changed rows are uploaded (with the
  /// rows of the previous frame's boxes, to clear them). Then the boxes are drawn
  /// again in black, which clears that image for the next frame.
  void update_overlay(Sensor & s, const Output & o);

  /// Check the bytes of the first message with its rows in order (the frame that told the
  /// order, see convert) against the CPU readback, once. The sensor is `checked`, and no
  /// longer read back to the CPU, when every output's was.
  void check_message(Sensor & s, Output & o, const Bytes & got);

  /// Returns false if the data could not be completed in time (qc storage: the GPU did not
  /// finish, see GlPacker::finish): the message is then not to be published. That passes
  /// (a GPU stalled under load, a suspend), so the sensors go on; what cannot be recovered
  /// from throws.
  bool fill_gpu(Sensor & s, Output & o, rosidl::Buffer<uint8_t> & data);

  Mode mode_ = Mode::kCpu;
  Storage storage_ = Storage::kCpu;
  std::string storage_name_;  // <storage> as written: the cpu mode logs it, whatever it is
  gz::sim::EventManager * events_ = nullptr;
  // Where the sensors' periods start: 0, or the time of the latest reset. Set by Reset
  // (simulation thread) before it counts the reset, for the render thread.
  std::atomic<int64_t> origin_ns_{0};
  std::atomic<uint64_t> resets_{0};
  uint64_t seen_resets_ = 0;  // render thread only
  uint64_t incomplete_frames_ = 0;  // qc storage: not published (fill_gpu); render thread only
  // When the sensors are due: PreUpdate asks for a frame then.
  RenderSchedule schedule_;
  uint64_t render_events_ = 0;  // render thread only
  double ambient_ = 288.15, gradient_ = -0.0065;  // the world's atmosphere
  // SDF sensors: whether the plugin takes them, and the model it is in (a world: none).
  bool sdf_sensors_ = false;
  gz::sim::Entity scope_ = gz::sim::kNullEntity;
  std::string scope_name_;
  bool scanned_ = false;  // simulation thread only
  // SDF cameras: the first one of each link, for stereo baselines (simulation thread only).
  StereoBaselines stereo_;
  std::set<gz::sim::Entity> known_;  // simulation thread only
  // A world's plugin: the SDF sensors found in the last step (see PostUpdate).
  std::vector<std::pair<gz::sim::Entity, Config>> candidates_;
  /// The models whose own plugin takes their SDF sensors (Configure and the destructor
  /// write it; PostUpdate, in a thread of each system, reads it).
  static std::set<gz::sim::Entity> & own_models()
  {
    static std::set<gz::sim::Entity> models;
    return models;
  }
  static std::mutex & models_mutex() {static std::mutex m; return m;}
  /// What is left of a sensor destroyed: its render objects, which the scene has destroyed
  /// (DestroySensor, or with the link's visual) and which are never let go of. Their last
  /// reference runs gz-rendering's destructors, which destroy the Ogre objects again:
  /// that is not safe for every kind of sensor (an Ogre2DepthCamera whose initialization
  /// failed crashes there, in Ogre::SceneManager::destroyCamera; an Ogre2WideAngleCamera
  /// destroys its workspaces), nor when: at exit the static objects go after the render
  /// engine. A few shared pointers per sensor destroyed, not its frames: each entry is
  /// small, but the list of them (see destroy) grows by one per sensor destroyed for the
  /// life of the process, and is never emptied.
  struct Remains
  {
    std::vector<gz::rendering::SensorPtr> objects;
  };
  /// What an instance destroyed leaves for the render thread to destroy (see the
  /// destructor): its sensors, and what its gpu mode made in the GL context for all of
  /// them (the packer's programs, the textures of the qc storage's dma-bufs, the CUDA
  /// stream).
  struct Orphan
  {
    std::vector<std::unique_ptr<Sensor>> sensors;
    GlPacker packer;
    std::vector<unsigned int> textures;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    cudaStream_t stream = nullptr;
#endif
  };
  struct Orphans
  {
    std::mutex mutex;
    std::vector<Orphan> instances;
  };
  static Orphans & orphans() {static auto * o = new Orphans(); return *o;}
  /// The render event's way to this instance, which can be destroyed while the render
  /// thread runs (a model's plugin, with the model).
  struct Guard
  {
    std::mutex mutex;
    RosidlBufferSensors * self = nullptr;
  };
  std::shared_ptr<Guard> guard_ = std::make_shared<Guard>();
  // Sensors to create in the render thread: those of the plugin's elements and the SDF
  // sensors found by PostUpdate.
  std::mutex pending_mutex_;
  std::vector<Config> pending_;
  std::vector<std::unique_ptr<Sensor>> sensors_;
  gz::rendering::ScenePtr scene_;
  std::set<std::string> waiting_logged_;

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
  // Compression: the plugin's <compression> (every sensor's default) and the worker pool,
  // made with the first compressed output.
  compression::Settings compression_;
  Qos qos_;  // the plugin's <qos>: the default of every sensor
  unsigned int compression_threads_ = 1;
  std::unique_ptr<compression::Pool> pool_;
  uint64_t timed_ = 0;
  rclcpp::Node::SharedPtr node_;
  bool configured_ = false;
  /// The instances configured (the world's and the models'), and whether one of them
  /// initialized rclcpp. Systems are made and destroyed in the simulation thread.
  static int & instances() {static int n = 0; return n;}
  static bool & owns_context() {static bool owns = false; return owns;}

  gz::common::ConnectionPtr render_connection_;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
  gz::common::ConnectionPtr on_demand_connection_;
#endif
  bool log_timing_ = false;
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__ROSIDL_BUFFER_SENSORS_HPP_
