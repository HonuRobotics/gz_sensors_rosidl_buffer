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

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <span>  // NOLINT(build/include_order): C++20, unknown to cpplint
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <gz/common/Event.hh>
#include <gz/rendering/BoundingBox.hh>
#include <gz/rendering/RenderTypes.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <sdf/Element.hh>
#include <sdf/Sensor.hh>

#include "compression/compression.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "plugin/publish_queue.hpp"
#include "plugin/render_schedule.hpp"
#include "plugin/sensor_config.hpp"
#include "plugin/stereo_baselines.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rendering/first_frame_check.hpp"
#include "rendering/gl_packer.hpp"
#include "rosidl_buffer/buffer.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_runtime.h>
#endif

namespace tf2_ros
{
class StaticTransformBroadcaster;
}  // namespace tf2_ros

namespace gz_sensors_rosidl_buffer
{

/// What an output is converted from and into (see GlPacker::Kind).
using Kind = GlPacker::Kind;
/// The bytes of a message's data, or of a readback.
using Bytes = std::vector<uint8_t>;

/// Whether a kind of output is a point cloud (a PointCloud2); the others are images.
inline bool is_cloud(Kind kind)
{
  return kind == Kind::kCloudFromRays || kind == Kind::kCloudFromDepth ||
         kind == Kind::kCloudFromDepthGray;
}

/// The plugin's system (see rosidl_buffer_sensors.cpp for what it does and its SDF). Three
/// threads run it: gz-sim's simulation thread (Configure, Reset, PreUpdate and the
/// destructor), the thread gz-sim runs its PostUpdate in (one of its workers, when the
/// world has several systems with one) and Gazebo's render thread (on_render, from the
/// Sensors system's events::Render, and all it calls). Each member says which one uses it
/// when it is not the render thread only.
class RosidlBufferSensors
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemReset,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  /// Stops the publishers and leaves the sensors, and what the gpu mode made in the GL
  /// context, to the render thread (see Orphan). Simulation thread.
  ~RosidlBufferSensors() override;

  /// Reads the plugin's element, makes the node and queues the sensors of its elements;
  /// with an error in it (logged) the plugin makes no sensor. Simulation thread.
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager & events) override;

  /// Hands sensors to the render thread to make, and their rates to PreUpdate's frame
  /// requests (Configure's thread or PostUpdate's).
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

  /// An 8-bit thermal camera's resolution, at least 1 K as gz-sensors asks: 3 K, with a
  /// warning, if it is less.
  static void check_thermal_resolution(Config & c);

  /// Says which elements of the <qos> of `parent` (the plugin's element or a sensor's,
  /// `who`) do nothing (see unknown_qos_elements).
  static void warn_unknown_qos(const sdf::Element & parent, const std::string & who);

  /// Whether a sensor can be made as configured (see invalid_reason); logged if not.
  bool valid(const Config & c) const;

  // --- SDF sensors ----------------------------------------------------------

  /// The name of an entity under its world, as gz-sim scopes it (<model>::<link>::<sensor>,
  /// with any nested models).
  static std::string scoped_name(
    const gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity);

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
  /// the first frame after the reset. Simulation thread.
  void Reset(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override;

  /// On demand, a frame at the first step of any sensor's period: the next one is the
  /// earliest of the sensors' next periods, so the steps in between render nothing
  /// (RenderSchedule). Simulation thread.
  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override;

  /// Finds the SDF sensors (<sdf_sensors>): those of the world or the model at the first
  /// update, then those of each model spawned. After the step, so that every entity made
  /// in it is there; they are created in the render thread. Called in a thread of
  /// gz-sim's, not always the simulation's.
  void PostUpdate(const gz::sim::UpdateInfo &, const gz::sim::EntityComponentManager & ecm)
  override;

private:
  /// One message stream of a sensor, and where the GPU path converts it.
  struct Output
  {
    Kind kind;
    // The message's size: the pixels or points of a row, and the rows.
    int elements = 0, rows = 0;
    std::string encoding;  // images
    bool on_demand = false;  // only converted and published while subscribed
    std::string source_texture;  // Ogre texture name, when not the sensor's
    unsigned int source_id = 0;  // GL name of the texture last converted
    rclcpp::PublisherBase::SharedPtr pub;  // of Image or PointCloud2, as is_cloud(kind)
    // Its compressed twin (<compression>), if any: encoded in the worker pool.
    std::shared_ptr<compression::Channel> compressed;
    // The converted image when it is copied into the message's buffer: the CUDA path's, and
    // the qc path's for a buffer that is not imported into GL (copied_into_dmabuf).
    unsigned int texture = 0;
    bool copied_into_dmabuf = false;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    cudaGraphicsResource_t resource = nullptr;
#endif
    // gpu mode: the order of its rows in the source texture, found on its first frames.
    RowOrderCheck order;
    /// The size of the message's data, in bytes.
    size_t bytes() const
    {
      return static_cast<size_t>(elements) * GlPacker::element_bytes(kind) *
             rows;
    }
  };

  /// A sensor's name, its own while the sensor lives: no two sensors of the plugin, of
  /// whatever instance, have one (their topics are named after it). It is not by their
  /// names in the render scene that two are told, which are never those of another
  /// (render_name).
  class NameClaim
  {
public:
    NameClaim() = default;
    NameClaim(const NameClaim &) = delete;
    NameClaim & operator=(const NameClaim &) = delete;
    ~NameClaim();
    /// Takes `name`; throws if a sensor that lives has it.
    void take(const std::string & name);

private:
    std::string name_;  // empty: none taken
  };

  /// A sensor made: its render objects (those of its kind; the others are null), its
  /// outputs and other publishers, and its latest frame.
  struct Sensor
  {
    Config cfg;
    NameClaim name;  // cfg.name, from setup() until the sensor is destroyed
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
    GlPacker::Rays geometry;  // lidar: the angles of its rays and its range noise
    // gz-rendering's new frame events, which fill the readbacks below and the boxes.
    gz::common::ConnectionPtr c1, c2;
    // Latest CPU readback (depth frame, rgb point cloud, lidar frame, wide angle image).
    std::vector<float> depth_frame, cloud_frame, rays_frame;
    Bytes image_frame;
    std::vector<uint16_t> thermal_frame;  // also L8, a value per uint16_t
    // The segmentation camera's own buffer of its latest colored map readback.
    const uint8_t * colored_frame = nullptr;
    // gpu mode: every output's first message was checked; no more CPU readback.
    bool checked = false;
    // Rendered at least once: its first frame is rendered whoever listens (see wanted).
    bool rendered = false;
    // Whether one of its topics has a subscriber (listened_to), for wanted() here and for
    // PreUpdate's frame requests on the simulation thread; and what tells it apart there.
    RenderSchedule::Wanted listened;
    uint64_t id = 0;
    // LaserScan of a lidar (<laser_scan>): not a rosidl::Buffer, so not an Output.
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub;
    bool scan_checked = false;  // gpu mode: its first LaserScan was checked
    // Cameras: their CameraInfo (no rosidl::Buffer), the same every frame but the stamp.
    rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub;
    sensor_msgs::msg::CameraInfo info;
    // Its K and P are the camera's projection unless a <lens> gives them (the
    // <intrinsics> K, the <projection> P); taken again after the first render (see
    // camera_intrinsics).
    bool k_from_camera = false, p_from_camera = false, intrinsics_pending = false;
    uint64_t created_event = 0;  // the render event it was created in
    gz::rendering::VisualPtr link;  // the parent link's visual, if any
  };

  // --- setup --------------------------------------------------------------

  /// Creates the queued sensors whose parent link is in the render scene; the others wait
  /// for it (a model spawned later, or not in the scene yet).
  void add_pending();

  /// A name in the render scene for an object of the sensor `sensor` (its name, with what
  /// tells its objects apart if it has several): one that is never used twice in the
  /// process. gz-rendering's ogre2 sensors leave things named after them when they are
  /// destroyed (a bounding box or segmentation camera, the compositor node definition of
  /// its workspace; a wide angle camera, its Ogre camera), and a second one of the name
  /// fails or, in the scene's PreRender, throws what nothing catches: a model spawned
  /// again would end the server. Nor does the scene take two sensors of a name (they
  /// crash in Ogre's destroyCamera, from their own failed initialization).
  /// rosidl_buffer#<n>_<sensor>: other systems find the cameras by it (README, "Render
  /// passes of other systems"); keep it.
  static std::string render_name(const std::string & sensor);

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

  /// The K and P of a camera's CameraInfo that come from its projection matrix (see
  /// Sensor::k_from_camera). gz-rendering's ogre2 thermal, segmentation and bounding box
  /// cameras give the projection they render with only once they made their render
  /// texture, in their first render: before it, Ogre's default (a vertical field of view
  /// of pi/4, not the sensor's). So camera_info takes them, and the render event takes them
  /// again after the sensor's first render.
  void camera_intrinsics(Sensor & s);

  /// The cameras of a (non wide angle) camera sensor, the one its intrinsics come from
  /// first.
  static std::vector<gz::rendering::CameraPtr> cameras_of(const Sensor & s);

  /// The compressed twin of an output, as its sensor's <compression> asks: an encoder for
  /// its kind and the publisher of its compressed topic.
  void attach_compression(Sensor & s, Output & o);

  /// Whether an output's compressed twin has subscribers.
  static bool compressing(const Output & o);

  /// Whether a sensor is rendered in a frame it is due in: while one of its topics has a
  /// subscriber (listened), as gz-sensors renders a sensor only while it has connections;
  /// and always for its first frame, until its camera's intrinsics are taken, and with
  /// <always_render> (always_wanted). The gpu mode checks its outputs on the frames it
  /// publishes, once someone listens. Render thread.
  bool wanted(const Sensor & s) const;
  bool always_wanted(const Sensor & s) const;

  /// Whether one of a sensor's topics has a subscriber: an output, raw or compressed, its
  /// LaserScan, its boxes or its CameraInfo. It holds its publishers weakly, so it can be
  /// called from any thread, also once the sensor is gone (false then).
  static RenderSchedule::Wanted listened_to(const Sensor & s);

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

  /// A segmentation camera of `c` under `parent`, for the colored map or (not `colored`)
  /// the labels map, named `name` in the scene; throws as made.
  gz::rendering::SegmentationCameraPtr segmentation_camera(
    const std::string & name, const Config & c, bool colored,
    const gz::rendering::VisualPtr & parent);

  /// Gaussian noise as gz-sensors' ImageGaussianNoiseModel adds it to a camera: a render
  /// pass of gz-rendering (color: sign(z) |z|^2.1 of a sample z per pixel added to R, G
  /// and B, in 0-1; depth cameras: z added to the point, |z|^2.1 to the color). It is in
  /// the texture both modes read, so they publish the same noisy frame.
  void add_noise_pass(const gz::rendering::CameraPtr & camera, const Config & c);

  /// What every kind of camera takes from its Config: the size of its image, its clip
  /// planes, its field of view and its pose.
  static void set_view(gz::rendering::Camera & camera, const Config & c);

  /// The image properties of a camera sensor.
  static void set_camera(gz::rendering::Camera & camera, const Config & c);

  /// An output of an image of the size of `c`, and its publisher, with the QoS of `c`.
  Output image_output(
    Kind kind, const Config & c, const std::string & topic,
    const std::string & encoding);

  /// An output of points, `rows` of `elements`, and its publisher, with the QoS of `c`.
  Output cloud_output(
    Kind kind, int elements, int rows, const Config & c, const std::string & topic);

  // --- per frame ------------------------------------------------------------

  /// The render event (render thread, inside the frame's scene PreRender/PostRender):
  /// destroys the sensors that are gone, makes the queued ones, and renders and publishes
  /// those whose period starts at this frame's simulation time. Nothing leaves it: what a
  /// the gpu mode's conversion of a sensor's output throws is logged and stops that
  /// sensor, which is destroyed as one whose link is gone (the others go on); anything
  /// else (ensure_gpu, the rendering, the cpu mode's readback, the making and destroying
  /// of sensors) is logged and stops the plugin's sensors (`failed_`).
  void on_render();

  /// Renders a sensor (its camera, or gz-rendering's sensor, which reads the frame back
  /// to the CPU unless the gpu mode has checked it).
  void render(Sensor & s);

  /// The stamp of a frame: its simulation time.
  static builtin_interfaces::msg::Time stamp_of(int64_t sim_ns)
  {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(sim_ns / 1000000000);
    stamp.nanosec = static_cast<uint32_t>(sim_ns % 1000000000);
    return stamp;
  }

  /// A new message of a sensor's frame, with its stamp and frame_id.
  template<typename MsgT>
  std::unique_ptr<MsgT> header(const Sensor & s, int64_t sim_ns)
  {
    auto msg = std::make_unique<MsgT>();
    msg->header.stamp = stamp_of(sim_ns);
    msg->header.frame_id = frame_of(s.cfg);
    return msg;
  }

  /// Publishes an output's message of the frame: its data from the CPU readback
  /// (fill_cpu) or, in the gpu mode, converted on the GPU into the storage's buffer
  /// (fill_gpu).
  void publish(Sensor & s, Output & o, int64_t sim_ns);

  /// Publishes an output's message and, while its compressed topic has subscribers, hands
  /// it to the encoder: shared, read in a worker thread (the raw publisher does not keep
  /// it: inter-process publishing writes it out before returning).
  /// With <publish_threads>, the raw message is published in one of those threads
  /// (PublishQueue), not here in the render thread.
  template<typename MsgT>
  void send(Output & o, std::unique_ptr<MsgT> msg)
  {
    auto pub = std::static_pointer_cast<rclcpp::Publisher<MsgT>>(o.pub);
    if (!compressing(o)) {
      if (publisher_) {
        // std::function needs a copyable job: the message moves through a shared holder,
        // and is published by unique_ptr (no copy, also intra-process).
        auto holder = std::make_shared<std::unique_ptr<MsgT>>(std::move(msg));
        publisher_->post(&o, [pub, holder] {pub->publish(std::move(*holder));},
          pub->get_topic_name());
      } else {
        pub->publish(std::move(msg));
      }
      return;
    }
    std::shared_ptr<const MsgT> shared(std::move(msg));
    if (pub->get_subscription_count() > 0) {
      if (publisher_) {
        publisher_->post(&o, [pub, shared] {pub->publish(*shared);}, pub->get_topic_name());
      } else {
        pub->publish(*shared);
      }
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

  /// The gpu mode's GL programs (and the cuda storage's stream), made at the first
  /// conversion, with the render thread's GL context current. Throws if they cannot
  /// be made (an OpenGL older than 4.5, CUDA).
  void ensure_gpu();

  /// The GL name of the texture an output is converted from: the camera's render texture,
  /// or the Ogre texture of the output or of its sensor. Throws if there is none.
  unsigned int source(Sensor & s, const Output & o);

  /// A line of the gpu mode's checks against the CPU readback: a warning when they differ.
  static void report_check(bool differ, const std::string & text);

  /// Convert into `dst`. On an output's first frames, find the row order that matches the
  /// CPU readback (first_frame_check.hpp): both orders are compared with it, frame after
  /// frame until one tells them apart (a frame that is the same upside down does not, and
  /// is the same message either way), at most RowOrderCheck::kMaxFrames. A cloud's order
  /// is told with an infinity as itself; what is said of the frame takes any float that
  /// is not finite as another (NotFinite). The sensor is read back to the CPU meanwhile
  /// (it is not `checked`), and the frame that decides is the one whose message is
  /// checked (check_message). Throws if the conversion fails.
  void convert(Sensor & s, Output & o, unsigned int src, unsigned int dst);

  /// The overlay of a bounding_box_camera's image: its boxes drawn by gz-rendering, as
  /// on the CPU image, into a black image whose changed rows are uploaded (with the
  /// rows of the previous frame's boxes, to clear them). Then the boxes are drawn
  /// again in black, which clears that image for the next frame.
  void update_overlay(Sensor & s, const Output & o);

  /// Check the bytes of the first message with its rows in order (the frame that told the
  /// order, see convert) against the CPU readback, once (a cloud's floats that are not
  /// finite as NotFinite::kAny). The sensor is `checked`, and no longer read back to the
  /// CPU, when every output's was.
  void check_message(Sensor & s, Output & o, std::span<const uint8_t> got);

  /// Returns false if the data could not be completed in time (qc storage: the GPU did not
  /// finish, see GlPacker::finish): the message is then not to be published. That passes
  /// (a GPU stalled under load, a suspend), so the sensors go on; what cannot be recovered
  /// from throws.
  bool fill_gpu(Sensor & s, Output & o, rosidl::Buffer<uint8_t> & data);

  // <mode> and <storage>, set by Configure. The storage is only read in the gpu mode.
  Mode mode_ = Mode::kCpu;
  Storage storage_ = Storage::kCpu;
  std::string storage_name_;  // <storage> as written: the cpu mode logs it, whatever it is
  gz::sim::EventManager * events_ = nullptr;  // gz-sim's, for PreUpdate's ForceRender
  // Where the sensors' periods start: 0, or the time of the latest reset. Set by Reset
  // (simulation thread) before it counts the reset, for the render thread.
  std::atomic<int64_t> origin_ns_{0};
  std::atomic<uint64_t> resets_{0};  // counted by Reset, seen by the render thread
  uint64_t seen_resets_ = 0;  // render thread only
  uint64_t incomplete_frames_ = 0;  // qc storage: not published (fill_gpu); render thread only
  uint64_t sync_failures_ = 0;  // qc storage: DMA_BUF_IOCTL_SYNC that failed; render thread
  // When the sensors are due: PreUpdate asks for a frame then.
  RenderSchedule schedule_;
  // An entity was marked for removal (PostUpdate's thread): PreUpdate asks for a frame.
  std::atomic<bool> removed_{false};
  uint64_t render_events_ = 0;  // render thread only
  uint64_t sensors_made_ = 0;  // render thread only: the latest Sensor::id
  double ambient_ = 288.15, gradient_ = -0.0065;  // the world's atmosphere
  // SDF sensors: whether the plugin takes them, and the model it is in (a world: none).
  bool sdf_sensors_ = false;
  gz::sim::Entity scope_ = gz::sim::kNullEntity;
  std::string scope_name_;  // that model's scoped name
  bool scanned_ = false;  // the first PostUpdate looked for sensors; PostUpdate's thread only
  // SDF cameras: the first one of each link, for stereo baselines (PostUpdate's thread only).
  StereoBaselines stereo_;
  std::set<gz::sim::Entity> known_;  // the SDF sensors seen; PostUpdate's thread only
  // A world's plugin: the SDF sensors found in the last step (see PostUpdate).
  std::vector<std::pair<gz::sim::Entity, Config>> candidates_;
  /// The models whose own plugin takes their SDF sensors (Configure and the destructor
  /// write it; PostUpdate, in a thread of each system, reads it).
  static std::set<gz::sim::Entity> & own_models()
  {
    static std::set<gz::sim::Entity> models;
    return models;
  }
  /// Guards own_models().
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
  /// The instances destroyed whose remains wait for a render event, of any instance.
  struct Orphans
  {
    std::mutex mutex;
    std::vector<Orphan> instances;
  };
  /// Never deleted: a destructor at exit must find it.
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
  // The sensors made (render thread; the destructor hands them over).
  std::vector<std::unique_ptr<Sensor>> sensors_;
  gz::rendering::ScenePtr scene_;  // the render scene, from the first render event
  std::set<std::string> waiting_logged_;  // the parent links a wait was logged for

  // The sensors' poses in their links, on /tf_static (made with the first one).
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_;
  GlPacker packer_;  // gpu mode: the conversions
  bool packer_ready_ = false;  // ensure_gpu made them
  // An error stopped the plugin's sensors (Configure's, or one in the render thread).
  std::atomic<bool> failed_{false};
  // gpu mode: the CPU readback of the frame that told an output's row order, which its
  // first message is checked against (check_message).
  std::map<const Output *, Bytes> reference_;
  // qc storage: the GL texture of each dma-buf (a block of the buffers' pool, for a kind
  // and size of output) the conversions write into.
  std::map<std::tuple<uint64_t, uint64_t, int, int, int, int>, unsigned int> dmabuf_textures_;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
  cudaStream_t stream_ = nullptr;  // cuda storage: the copies from the textures
#endif
  // <log_timing>: the milliseconds spent rendering, and converting and publishing, over
  // `timed_` sensor frames.
  double timing_[2] = {0, 0};
  // Compression: the plugin's <compression> (every sensor's default) and the worker pool,
  // made with the first compressed output.
  compression::Settings compression_;
  Qos qos_;  // the plugin's <qos>: the default of every sensor
  unsigned int compression_threads_ = 1;
  std::unique_ptr<compression::Pool> pool_;
  uint64_t timed_ = 0;
  /// The ROS context of the plugin's nodes: one of the plugin's own, shared by its
  /// instances (the world's and the models') and shut down with the last of them. Not
  /// rclcpp's default context, which is whoever's initialized it (another system of the
  /// server, as gz_ros2_control): the plugin neither initializes nor shuts down that one,
  /// and its nodes take none of its arguments (remappings, a namespace).
  struct Ros
  {
    /// Initializes the context, without arguments.
    Ros();
    /// Shuts it down.
    ~Ros();
    Ros(const Ros &) = delete;
    Ros & operator=(const Ros &) = delete;

    rclcpp::Context::SharedPtr context;
  };
  /// The instances' Ros: the one there is, or a new one if no instance has one now.
  static std::shared_ptr<Ros> ros();
  std::shared_ptr<Ros> ros_;  // from Configure, until the node is gone
  rclcpp::Node::SharedPtr node_;  // never spun: it only publishes

  // events::Render, or events::OnDemandRender where gz-sim has it: on_render
  gz::common::ConnectionPtr render_connection_;
  bool log_timing_ = false;  // <log_timing>
  bool always_render_ = false;  // <always_render>: render with no subscriber too
  unsigned int publish_threads_ = 1;  // <publish_threads>; 0: publish in the render thread
  std::unique_ptr<PublishQueue> publisher_;  // with publish_threads_
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__ROSIDL_BUFFER_SENSORS_HPP_
