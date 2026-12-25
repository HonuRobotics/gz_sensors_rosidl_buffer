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
//     <rate>30</rate>           <!-- Hz, the sensors' default <update_rate> -->
//     <log_timing>false</log_timing>           <!-- optional: render and publish times -->
//     <always_render>false</always_render>     <!-- optional: render with no subscriber too -->
//     <sdf_sensors>false</sdf_sensors>  <!-- optional: also the SDF <sensor>s (see below) -->
//     <compression>...</compression>  <!-- optional: every sensor's default (see below) -->
//     <compression_threads>4</compression_threads>  <!-- optional: the encoders' threads -->
//     <publish_threads>1</publish_threads>  <!-- optional: publish the raw messages off the
//                                                render thread; 0: in it (see README) -->
//     <qos>                           <!-- optional: of every publisher; also in a sensor -->
//       <depth>3</depth>                        <!-- the last N messages, at least 1 -->
//       <reliability>reliable</reliability>     <!-- reliable | best_effort -->
//     </qos>
//     <camera name="cam0">                     <!-- sensor_msgs/Image rgb8 -->
//       <parent>robot::base_link</parent>       <!-- optional: <model>::<link> -->
//       <pose>0 0 0.5 0 0.1 0</pose>            <!-- in the parent link, or the world -->
//       <update_rate>30</update_rate>  <!-- optional, Hz (every sensor); default <rate> -->
//       <width>1280</width><height>720</height>
//       <horizontal_fov>1.5</horizontal_fov><near>0.1</near><far>30</far>
//       <anti_aliasing>4</anti_aliasing>
//       <visibility_mask>7</visibility_mask>  <!-- optional (every sensor); see README -->
//       <topic>/cam0/image</topic>
//       <camera_info_topic>/cam0/camera_info</camera_info_topic>  <!-- optional -->
//       <lens>                    <!-- optional, as SDF's camera <lens>: the projection -->
//         <intrinsics><fx>277</fx><fy>277</fy><cx>160</cx><cy>120</cy><s>0</s></intrinsics>
//         <projection><p_fx>277</p_fx><p_fy>277</p_fy><p_cx>160</p_cx><p_cy>120</p_cy>
//           <tx>0</tx><ty>0</ty></projection>
//       </lens>
//       <noise type="gaussian">                 <!-- optional, as SDF's camera <noise> -->
//         <mean>0</mean><stddev>0.007</stddev>  <!-- color, 0 to 1 -->
//       </noise>
//     </camera>
//     <rgbd_camera name="cam1">                <!-- rgb8 /<name>/image, 32FC1 /<name>/depth -->
//       (same elements as camera; anti_aliasing defaults to 2, as the RGB-D sensor;
//        <noise> in meters, on the depth and the points)
//       <points>true</points>                  <!-- optional: PointCloud2 /<name>/points -->
//     </rgbd_camera>
//     <depth_camera name="cam2">               <!-- 32FC1 /<name>/depth -->
//       (same elements as camera; anti_aliasing defaults to 2, as the depth sensor;
//        <noise> in meters)
//       <points>true</points>                  <!-- optional: PointCloud2 /<name>/points -->
//     </depth_camera>
//     <wide_angle_camera name="cam3">       <!-- sensor_msgs/Image rgb8 /<name>/image -->
//       (same elements as camera; horizontal_fov can be over pi, anti_aliasing defaults to 2)
//       <lens>                                   <!-- optional, as SDF's camera <lens> -->
//         <type>stereographic</type>  <!-- gnomonical | stereographic | equidistant |
//                                          equisolid_angle | orthographic | custom -->
//         <scale_to_hfov>true</scale_to_hfov>
//         <custom_function>             <!-- type custom: r = c1 f fun(theta / c2 + c3) -->
//           <c1>1</c1><c2>1</c2><c3>0</c3><f>1</f><fun>tan</fun>  <!-- sin | tan | id -->
//         </custom_function>
//         <cutoff_angle>1.5707</cutoff_angle>   <!-- rad from the axis; black beyond it -->
//         <env_texture_size>512</env_texture_size>  <!-- cube map face size, pixels -->
//       </lens>
//     </wide_angle_camera>
//     <segmentation_camera name="cam4">  <!-- rgb8 <topic>/colored_map, <topic>/labels_map -->
//       (same elements as camera, but anti_aliasing; <topic> defaults to /<name>)
//       <segmentation_type>semantic</segmentation_type>  <!-- semantic | panoptic (instance) -->
//     </segmentation_camera>
//     <bounding_box_camera name="cam5">        <!-- rgb8 /<name>/image, boxes /<name>/boxes -->
//       (same elements as camera; anti_aliasing defaults to 0, as the sensor's camera)
//       <box_type>2d</box_type>  <!-- 2d (visible_2d) | full_2d | 3d, as Gazebo's <box_type> -->
//     </bounding_box_camera>
//     <lidar name="lidar0">                    <!-- sensor_msgs/PointCloud2 /<name>/points -->
//       <pose>0 0 1 0 0 0</pose>
//       <samples>1800</samples><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle>
//       <vertical_samples>32</vertical_samples>
//       <vertical_min_angle>-0.26</vertical_min_angle><vertical_max_angle>0.26</vertical_max_angle>
//       <near>0.1</near><far>30</far>
//       <laser_scan>true</laser_scan>         <!-- optional: also sensor_msgs/LaserScan -->
//       <scan_topic>/lidar0/scan</scan_topic>  <!-- optional, default /<name>/scan -->
//       <noise type="gaussian">                <!-- optional, as SDF's lidar <noise> -->
//         <mean>0</mean><stddev>0.01</stddev>  <!-- m, on the ranges -->
//         <bias_mean>0</bias_mean><bias_stddev>0</bias_stddev>  <!-- optional, m -->
//         <precision>0</precision>             <!-- optional: ranges rounded to it, m -->
//       </noise>
//     </lidar>
//     <thermal_camera name="cam6">         <!-- sensor_msgs/Image mono16 /<name>/image -->
//       (the elements of camera but anti_aliasing, and:)
//       <format>L16</format>                   <!-- L16: mono16 | L8: mono8 -->
//       <resolution>0.01</resolution>          <!-- K per unit: 0.01 (L16), 3 (L8) -->
//       <min_temp>0</min_temp><max_temp>655.35</max_temp>  <!-- optional clamp, K -->
//       <ambient_temperature>288.15</ambient_temperature>  <!-- optional, K -->
//       <ambient_temperature_range>0</ambient_temperature_range>  <!-- optional, K -->
//     </thermal_camera>
//   </plugin>
//
// Modes:
//   cpu   reads each sensor's data back to the CPU, as Gazebo's sensors do, and
//         publishes it in CPU rosidl::Buffers;
//   gpu   converts each sensor's data into message bytes on the GPU, into
//         accelerator storage (cuda_buffer or qc_buffer): it never goes through the
//         CPU. On its first frames each output is checked against a CPU readback, which
//         also tells the order of the rows of its texture (first_frame_check.hpp): until
//         a frame that is not the same upside down, 300 frames at most. A warning says
//         what differs; floats of a cloud that are not finite (no return) are the same.
// <mode> defaults to cpu. <storage> must be given in the gpu mode, as one this build has:
// without it (or with another value) the plugin logs an error with the storages it was
// built with and makes no sensor.
//
// ROS side: one node per instance of the plugin, gz_sensors_rosidl_buffer (a model's plugin:
// gz_sensors_rosidl_buffer_<model>, its scoped name with the characters ROS does not allow
// as `_`), in a ROS context of the plugin's own, which its instances share and the last of
// them shuts down: rclcpp's default context is left to whoever initializes it (another
// system of the server, as gz_ros2_control), and the nodes take none of its arguments. The
// node is never spun: it only publishes, so it is made without what needs an executor to
// answer or nobody writes to (no parameter services or events, no type description
// service, no /rosout: the plugin logs with Gazebo's console).
// Every publisher of a sensor, its CameraInfo and compressed topics too, has the sensor's
// <qos>, by default the plugin's, by default the last 3 messages, reliable (volatile); a
// <qos> that is not valid is an error (the plugin's: no sensors; a sensor's: that sensor
// is left out), an element it does not have (a <durability>) a warning. /tf_static has
// tf2_ros' static broadcaster's own.
//
// The data and message layouts are those of Gazebo's sensors and ros_gz_bridge:
//   camera               the image of a camera.
//   rgbd_camera          the color and depth images of one depth camera render and, while
//                        it has subscribers (16 bytes a pixel), the colored point cloud
//                        (x, y, z, rgb; 16-byte points, organized as the image);
//                        <points>false</points> removes it.
//   depth_camera         the depth image: its render skips the color passes. While it has
//                        subscribers, the point cloud (x, y, z, rgb; 16-byte points,
//                        organized as the image) with the depth as a gray for color, 255 at
//                        the camera to 0 at the frame's farthest finite depth (and the sky),
//                        as Gazebo's; <points>false</points> removes it. In the gpu mode a
//                        compute pass finds that farthest depth on the GPU.
//   wide_angle_camera    the image of a wide angle camera: a cube map projected through
//                        the lens.
//   thermal_camera       each pixel the temperature in Kelvin divided by <resolution> (L16
//                        with the default 0.01: Kelvin * 100). Objects get a temperature
//                        from gz-sim's Thermal system in their visual
//                        (gz-sim-thermal-system, <temperature> or <heat_signature>);
//                        everything else is at the ambient temperature, which, with its
//                        range, defaults to the world's <atmosphere> as in Gazebo.
//   segmentation_camera  the colored map and the labels map: semantic, every pixel of the
//                        labels map is its item's label (R = G = B); panoptic, the item's
//                        instance (R low byte, G high byte) and label (B). Labels come
//                        from gz-sim's Label system (gz-sim-label-system, <label> 0-255);
//                        unlabeled items and the background are 0.
//   bounding_box_camera  a camera image with the boxes drawn on it in green, and the boxes
//                        of the labelled objects in vision_msgs/Detection2DArray (2d,
//                        full_2d: pixels) or Detection3DArray (3d: in the camera's view
//                        frame, x right, y up, z backwards). gz-rendering computes the
//                        boxes on the CPU, so they are published from the CPU in both
//                        modes; in the gpu mode the image stays on the GPU.
//   lidar                the point cloud of a gpu_lidar (x, y, z, intensity, ring;
//                        24-byte points) and, with <laser_scan>, the LaserScan
//                        ros_gz_bridge makes of its scan: the middle ring
//                        (vertical_samples / 2; the only one of a 2D lidar), ranges
//                        clamped as gz-sensors' Lidar does (NaN -> far, finite ranges into
//                        [near, far], +-inf kept), time_increment and scan_time 0.
//                        LaserScan has no rosidl::Buffer (float32[] ranges and
//                        intensities): in the gpu mode that one ring is read back from the
//                        GPU (8 bytes a ray); the point cloud stays on the GPU.
//
// Every camera (all but lidar) also publishes sensor_msgs/CameraInfo with the stamp and
// frame_id of its images, every frame, as gz-sensors' camera sensors and ros_gz_bridge:
// on <camera_info_topic>, by default next to the image (/cam0/image: /cam0/camera_info;
// the rgbd_camera's and bounding_box_camera's /<name>/camera_info, the
// segmentation_camera's <topic>/camera_info). K and P are those of the rendering camera
// (from horizontal_fov and the size: f = width / 2 / tan(hfov / 2), c = the image center)
// or of <lens><intrinsics> and <projection>, which set the camera's projection as in
// Gazebo; R the identity; D plumb_bob zeros (<distortion> is not supported). A
// wide_angle_camera's K and P use the focal length of its lens at the center, its D is
// equidistant zeros for an equidistant lens (its <lens> has no <intrinsics>). CameraInfo
// has no rosidl::Buffer: it is published from the CPU in both modes.
//
// Each sensor renders and publishes once per period of its <update_rate>, at the first
// simulation step of the period, as Gazebo's sensors (gz-sensors' Sensor::Update): the
// periods start at sim time 0 or at a reset, and the messages are stamped with the sim
// time of the step. A rate that does not divide the step size keeps its mean rate (7 Hz
// with 1 ms steps: frames 142 or 143 ms apart); <update_rate> 0 renders at every step.
//
// Noise (<noise>, Gaussian only) where Gazebo's sensors have it, as they add it:
//   camera               gz-rendering's Gaussian noise render pass (ImageGaussianNoiseModel):
//                        a sample z per pixel, sign(z) |z|^2.1 added to R, G and B (0 to 1)
//                        in the shader.
//   rgbd_camera,         the depth camera's Gaussian noise pass: a sample per pixel (m)
//   depth_camera         added to the point's x, y and z, so to the depth (and |sample|^2.1
//                        to the color of an rgbd_camera).
//   lidar                as gz-sensors' Lidar::ApplyNoise: range + bias + N(mean, stddev),
//                        rounded to <precision>, then clamped (NaN -> far, finite ranges
//                        into [near, far]), in the point cloud and the LaserScan. gz-sensors
//                        does it on the CPU after the readback; here the samples are a
//                        hash of the ray and the frame (range_noise.hpp), computed by the
//                        conversion shader in the gpu mode and on the CPU in the cpu mode.
// The render passes noise the texture itself, so both modes publish the same frame, and
// the gpu mode's check of the first frames compares like with like. The other sensors have no
// noise in Gazebo; their <noise> is ignored, with a warning.
//
// A sensor with a <parent> link moves with it (it is a child of the link's visual in
// the render scene, as Gazebo's sensors are) and the plugin publishes its pose in
// /tf_static, from the link frame (the link name) to the sensor frame (its name,
// the frame_id of its messages; x forward, as Gazebo's sensors). Each sensor is
// created once its parent link is in the render scene, and destroyed when that link
// leaves it (its model was removed); a model spawned again gets new ones. Of two sensors
// with one name the second is not made (an error), in one instance of the plugin or two.
//
// SDF sensors: with <sdf_sensors>true</sdf_sensors> the plugin also makes the standard SDF
// <sensor>s of the world (on links, in models included or spawned later, and those of a URDF
// through <gazebo> tags) of the types camera, rgbd_camera (rgbd), depth_camera (depth),
// wideanglecamera, thermal_camera (thermal), segmentation_camera (segmentation),
// boundingbox_camera and gpu_lidar (gpu_ray): from gz-sim's sensor components, with the
// <camera> and <lidar> properties gz-sensors takes, and the names, topics and frames of
// Gazebo's sensors and ros_gz_bridge, so that nodes made for those work unchanged:
//   name      <model>::<link>::<sensor>; the frame_id is <frame_id> (or <gz_frame_id>) if
//             set, else the name, with its pose in /tf_static from the link (not when the
//             frame is the sensor's own: the robot's TF tree has it).
//   topics    from <topic>, relative to the model's namespace, else Gazebo's default
//             (/world/<world>/model/<model>/link/<link>/sensor/<sensor>/image, ...), as
//             gz-sensors: camera, wide angle and thermal <topic>; depth camera <topic>
//             and <topic>/points; RGB-D camera <topic>/image, <topic>/depth_image,
//             <topic>/points; segmentation <topic>/colored_map, <topic>/labels_map;
//             bounding box <topic> (boxes) and <topic>_image; gpu_lidar <topic> (LaserScan,
//             always) and <topic>/points. Characters ROS does not allow become `_`.
//             CameraInfo on <camera_info_topic>, else
//             as gz-sensors: <topic>/camera_info for RGB-D and segmentation cameras, the
//             image topic's last part replaced by camera_info for the others; a camera
//             that is not the first of its link has the stereo baseline Gazebo's Sensors
//             system gives it (P's tx = -fx * the Y distance to the first one).
//   rate      <update_rate> (SDF's default 0: every simulation step, as in Gazebo).
// Applied as for the plugin's elements: <noise> (camera, RGB-D and depth cameras, lidar),
// <lens> (<intrinsics>, <projection>; a wide angle camera's mapping). A thermal camera takes
// <resolution>, <min_temp> and <max_temp> from gz-sim's ThermalSensor system in it.
// Not applied, and logged: <distortion>, <triggered>, camera image formats other than
// R8G8B8 (the image is rgb8), a lidar <resolution> other than 1; <depth_camera><clip> with
// a gz-rendering whose depth camera has no depth range of its own (gz-rendering 10).
// In a model (a <plugin> of the model, or a URDF's <gazebo><plugin>) <sdf_sensors> is true by
// default and takes that model's sensors (with its nested models'); a world's plugin then
// leaves them to it. Gazebo's Sensors system also makes its own sensor of each of them, but
// renders it only while it has gz-transport subscribers (ros_gz_bridge, gz topic): without
// them it costs no render time, only its render targets' memory. The sensors of a model
// spawned later start once its links are in the render scene, and stop when it is removed.
//
// Compression: a sensor's <compression> (or the plugin's, the default of every sensor and
// of the SDF sensors; each element of a sensor's replaces the plugin's) gives its outputs a
// compressed topic each, next to the raw one, as the standard transports publish them, so
// their subscribers (image_transport, point_cloud_transport) decode them unchanged:
//   <compression>
//     <enabled>true</enabled>
//     <format>jpeg</format>            <!-- images: jpeg | png -->
//     <jpeg_quality>95</jpeg_quality>  <!-- 1 to 100 -->
//     <png_level>3</png_level>         <!-- 0 to 9 -->
//     <encoder>auto</encoder>          <!-- auto | cpu | gpu -->
//   </compression>
//   images         <topic>/compressed, sensor_msgs/CompressedImage, as
//                  compressed_image_transport: rgb8 and mono8 JPEG, or PNG; mono16 (thermal)
//                  and the segmentation camera's labels map (data) always PNG; the depth
//                  images (32FC1) none (they would need compressedDepth).
// The frames are encoded in a pool of worker threads (<compression_threads>), off the render
// thread, and only while the compressed topic has subscribers: the render thread hands over
// the message it published (one frame waiting per output; a newer one replaces it).
// Encoders (<encoder>): in the gpu mode with cuda storage, auto takes nvJPEG for the JPEGs
// (builds with CUDA::nvjpeg): it encodes the cuda buffer in place and only the JPEG comes
// back to the CPU (an integrated GPU: its NVJPG hardware engine). Otherwise, and for PNG, the CPU
// encoders, which in the gpu mode copy the frame from the GPU, in the worker thread. gpu
// asks for nvJPEG (a warning and the CPU without it), cpu for the CPU.
// See compression.hpp, image_encoders.hpp and nvjpeg_encoder.cpp.
// Point clouds (lidar, rgbd_camera and depth_camera points): <cloud>/cloudini,
// point_cloud_interfaces/CompressedPointCloud2 as point_cloud_transport's cloudini plugin
// (cloudini_lib, version 6; <cloudini_resolution> on x, y, z and the other float fields,
// refined to the data as that plugin does; rgb and integers exact; <cloudini_compression>
// zstd | lz4). <nonfinite>keep</nonfinite> keeps +-inf (sky, no return) exact, in raw
// chunks; nan turns them into NaN, 5 to 9 times smaller; see cloudini_encoder.hpp. The
// on-demand clouds render for a cloudini subscriber too. <encoder>: in the gpu mode with
// cuda storage, auto (default) and gpu take the GPU cloudini encoder (cloudini_gpu.hpp:
// stage 1 in CUDA kernels reading the cloud's cuda_buffer, only its output, 1.5 to 7
// times smaller, copied to the CPU for ZSTD / LZ4; same format and decoded values as the
// CPU encoder); cpu (or a build without CUDA) copies the cloud to the CPU, in the worker
// thread, for the CPU encoder.
//
// The world must load the Sensors system (gz-sim-sensors-system) before this one:
// these sensors render in its events::Render callback (render thread, after Gazebo's
// sensors, inside the frame's scene PreRender/PostRender). A subscriber of that event
// makes the Sensors system update the scene at every simulation step, unless
//   - gz-sim has events::OnDemandRender (gz-sim pull request 4405;
//     GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER, found by CMake), emitted at the
//     same place as events::Render: the plugin then renders in that one instead and asks
//     for the frames it needs with ForceRender, at the steps where some sensor's
//     period starts (camera 30 Hz and lidar 10 Hz: 30 frames per sim second); or
//   - the Sensors system is told how often to emit the event (<render_event_rate>,
//     where Gazebo has it): set it to the highest sensor rate.

#include "plugin/rosidl_buffer_sensors.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Rand.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Atmosphere.hh>
#include <gz/sim/components/BoundingBoxCamera.hh>
#include <gz/sim/components/Camera.hh>
#include <gz/sim/components/DepthCamera.hh>
#include <gz/sim/components/GpuLidar.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/RgbdCamera.hh>
#include <gz/sim/components/SegmentationCamera.hh>
#include <gz/sim/components/ThermalCamera.hh>
#include <gz/sim/components/WideAngleCamera.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/rendering/Events.hh>
#include <sdf/Element.hh>

#include "compression/compression.hpp"
#include "plugin/sensor_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

namespace gz_sensors_rosidl_buffer
{

namespace
{

/// Whether this build can write `storage` in the gpu mode (never the CPU's).
bool storage_built(Storage storage)
{
  switch (storage) {
    case Storage::kCpu:
      return false;
    case Storage::kCuda:
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
      return true;
#else
      return false;
#endif
    case Storage::kQc:
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
      return true;
#else
      return false;
#endif
  }
  return false;
}

/// The storages this build can write in the gpu mode, for the error that names them.
std::string built_storages()
{
  std::string out;
  for (const Storage s : {Storage::kCuda, Storage::kQc}) {
    if (storage_built(s)) {
      out += (out.empty() ? "" : " ") + std::string(to_string(s));
    }
  }
  return out;
}

}  // namespace

RosidlBufferSensors::~RosidlBufferSensors()
{
  // A model's plugin goes when the model is removed, while the render thread runs: wait
  // for a render event of this instance to end, and keep later ones out.
  {
    std::lock_guard<std::mutex> lock(guard_->mutex);
    guard_->self = nullptr;
  }
  render_connection_.reset();
  // The ROS side goes here, publishers first, and not at exit(): there the rosidl::Buffer
  // backends' libraries, which the middleware loaded for the context, can be unloaded
  // while publishers made with them are still alive (a crash at exit).
  for (auto & s : sensors_) {
    unpublish(*s);
  }
  // The encodes and publishes in flight finish before the node goes.
  pool_.reset();
  publisher_.reset();
  tf_static_.reset();
  node_.reset();
  // The render objects, and what the gpu mode made in the render thread's GL context
  // (which is not current here), can only be destroyed in the render thread: by the next
  // render event of another instance (before it makes its sensors, which may have the
  // same names). At exit there is none, and the scene, which owns the render objects,
  // stays with them (e.g. Ogre2WideAngleCamera's destructor destroys its Ogre workspaces,
  // which are gone once Gazebo has shut the render engine down: a crash), as the GL
  // objects with their context.
  {
    Orphan gone;
    gone.sensors = std::move(sensors_);
    gone.packer = std::move(packer_);
    for (const auto & [key, texture] : dmabuf_textures_) {
      (void)key;
      gone.textures.push_back(texture);
    }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    gone.stream = stream_;
#endif
    std::lock_guard<std::mutex> lock(orphans().mutex);
    orphans().instances.push_back(std::move(gone));
  }
  if (sdf_sensors_ && scope_ != gz::sim::kNullEntity) {
    std::lock_guard<std::mutex> lock(models_mutex());
    own_models().erase(scope_);
  }
  // The plugin's context is shared by every instance (a world's, and those of models):
  // the last one to let go of it shuts it down.
  ros_.reset();
}

RosidlBufferSensors::Ros::Ros()
: context(std::make_shared<rclcpp::Context>())
{
  rclcpp::InitOptions options;
  // Gazebo handles the signals and destroys the plugin, which shuts the context down.
  options.shutdown_on_signal = false;
  // The plugin logs with Gazebo's console; rclcpp's logging is the process's, and is set
  // up with the default context by whoever initializes that one.
  options.auto_initialize_logging(false);
  context->init(0, nullptr, options);
}

RosidlBufferSensors::Ros::~Ros()
{
  try {
    context->shutdown("the last gz_sensors_rosidl_buffer system is gone");
  } catch (const std::exception & e) {
    gzerr << "[gz_sensors_rosidl_buffer] shutting down the ROS context: " << e.what() << "\n";
  }
}

std::shared_ptr<RosidlBufferSensors::Ros> RosidlBufferSensors::ros()
{
  static std::mutex mutex;
  static std::weak_ptr<Ros> shared;
  std::lock_guard<std::mutex> lock(mutex);
  auto ros = shared.lock();
  if (!ros) {
    ros = std::make_shared<Ros>();
    shared = ros;
  }
  return ros;
}

void RosidlBufferSensors::Configure(
  const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
  gz::sim::EntityComponentManager & ecm, gz::sim::EventManager & events)
{
  const std::string mode = sdf->Get<std::string>("mode", to_string(Mode::kCpu)).first;
  storage_name_ = sdf->Get<std::string>("storage", to_string(Storage::kCpu)).first;
  const double rate = sdf->Get<double>("rate", 30.0).first;
  log_timing_ = sdf->Get<bool>("log_timing", false).first;
  always_render_ = sdf->Get<bool>("always_render", false).first;
  // The plugin's <compression>: the default of every sensor (the SDF sensors take it).
  compression_ = compression::read_settings(sdf, compression::Settings(), "plugin");
  compression_threads_ = compression::read_threads(sdf);
  {
    const int threads = sdf->Get<int>("publish_threads", 1).first;
    publish_threads_ = static_cast<unsigned int>(std::clamp(threads, 0, 16));
    if (threads != static_cast<int>(publish_threads_)) {
      gzwarn << "[gz_sensors_rosidl_buffer] <publish_threads> " << threads
             << " out of [0, 16], using " << publish_threads_ << "\n";
    }
    if (publish_threads_ > 0) {
      publisher_ = std::make_unique<PublishQueue>(publish_threads_);
    }
  }
  // The plugin's <qos>: the default of every sensor (the SDF sensors take it).
  std::string qos_error;
  warn_unknown_qos(*sdf, "the plugin");
  if (!read_qos(*sdf, Qos(), qos_, qos_error)) {
    gzerr << "[gz_sensors_rosidl_buffer] " << qos_error << "\n";
    failed_ = true;
    return;
  }
  if (!mode_of(mode, mode_)) {
    gzerr << "[gz_sensors_rosidl_buffer] unknown mode [" << mode << "] (cpu or gpu)\n";
    failed_ = true;
    return;
  }
  // A name that is no storage is refused in the gpu mode alone (no build has it): the
  // cpu mode does not look at it.
  const bool storage_known = storage_of(storage_name_, storage_);
  if (mode_ == Mode::kGpu && !(storage_known && storage_built(storage_))) {
    gzerr << "[gz_sensors_rosidl_buffer] storage '" << storage_name_
          << "' is not available for "
          << "the gpu mode: this build has [" << built_storages() << "]\n";
    failed_ = true;
    return;
  }
  // The thermal cameras' ambient temperature, as Gazebo's Sensors system sets it.
  const auto world = ecm.EntityByComponents(gz::sim::components::World());
  if (auto atmosphere = ecm.Component<gz::sim::components::Atmosphere>(world)) {
    ambient_ = atmosphere->Data().Temperature().Kelvin();
    gradient_ = atmosphere->Data().TemperatureGradient();
  }
  // In a model (also a URDF's <gazebo> plugin) the plugin takes that model's SDF
  // sensors; in a world, every SDF sensor if asked to.
  std::string node_name = "gz_sensors_rosidl_buffer";
  if (ecm.Component<gz::sim::components::Model>(entity)) {
    scope_ = entity;
    scope_name_ = scoped_name(ecm, entity);
    node_name += ros_topic("/" + scope_name_);
    std::replace(node_name.begin(), node_name.end(), '/', '_');
  }
  sdf_sensors_ = sdf->Get<bool>("sdf_sensors", scope_ != gz::sim::kNullEntity).first;
  if (sdf_sensors_ && scope_ != gz::sim::kNullEntity) {
    std::lock_guard<std::mutex> lock(models_mutex());
    own_models().insert(scope_);
  }
  std::vector<Config> configs;
  for (const SensorType type : kSensorTypes) {
    const char * element = to_string(type);
    for (auto el = sdf->FindElement(element); el; el = el->GetNextElement(element)) {
      Config c;
      c.type = type;
      c.name = el->Get<std::string>("name");
      if (c.type == SensorType::kBoundingBoxCamera) {
        // As gz-sensors' BoundingBoxCameraSensor reads <box_type>.
        const auto box = el->Get<std::string>("box_type", "2d").first;
        if (!box_type_of(box, c.box_type)) {
          gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": unknown box_type [" << box
                << "] (2d, visible_2d, full_2d or 3d)\n";
          continue;
        }
      }
      c.rate = el->Get<double>("update_rate", rate).first;
      c.period_ns = period_of(c.rate);
      c.parent = el->Get<std::string>("parent", "").first;
      c.pose = el->Get<gz::math::Pose3d>("pose", gz::math::Pose3d()).first;
      c.width = el->Get<int>("width", c.width).first;
      c.height = el->Get<int>("height", c.height).first;
      c.hfov = el->Get<double>("horizontal_fov", c.hfov).first;
      c.near = el->Get<double>("near", c.near).first;
      c.far = el->Get<double>("far", c.far).first;
      c.anti_aliasing = el->Get<int>("anti_aliasing", default_anti_aliasing(c.type)).first;
      if (el->HasElement("visibility_mask")) {
        const auto text = el->Get<std::string>("visibility_mask");
        uint32_t mask = 0;
        if (!visibility_mask_of(text, mask)) {
          gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": visibility_mask must be a "
                << "number from 0 to 4294967295 (or 0x and hexadecimal), not [" << text
                << "]\n";
          continue;
        }
        c.visibility_mask = mask;
      }
      if (el->HasElement("lens")) {
        c.lens = el->FindElement("lens");
        c.env_texture_size = c.lens->Get<int>("env_texture_size", c.env_texture_size).first;
      }
      c.points = el->Get<bool>("points", c.points).first;
      c.samples = el->Get<int>("samples", c.samples).first;
      c.vertical_samples = el->Get<int>("vertical_samples", c.vertical_samples).first;
      c.min_angle = el->Get<double>("min_angle", c.min_angle).first;
      c.max_angle = el->Get<double>("max_angle", c.max_angle).first;
      c.vertical_min = el->Get<double>("vertical_min_angle", c.vertical_min).first;
      c.vertical_max = el->Get<double>("vertical_max_angle", c.vertical_max).first;
      if (c.type == SensorType::kThermalCamera && !configure_thermal(*el, ambient_, gradient_,
          c))
      {
        continue;
      }
      configure_noise(*el, c);
      c.compression = compression::read_settings(el, compression_, c.name);
      warn_unknown_qos(*el, c.name);
      if (!read_qos(*el, qos_, c.qos, qos_error)) {
        gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": " << qos_error << "\n";
        continue;
      }
      const std::string suffix = c.type == SensorType::kLidar ? "/points" :
        c.type == SensorType::kDepthCamera ? "/depth" : c.type ==
        SensorType::kSegmentationCamera ? "" : "/image";
      c.topic = el->Get<std::string>("topic", "/" + c.name + suffix).first;
      c.image_topic = "/" + c.name + "/image";
      c.depth_topic = "/" + c.name + "/depth";
      c.points_topic = "/" + c.name + "/points";
      c.boxes_topic = "/" + c.name + "/boxes";
      if (c.type == SensorType::kLidar) {
        c.laser_scan = el->Get<bool>("laser_scan", false).first;
        c.scan_topic = el->Get<std::string>("scan_topic", "/" + c.name + "/scan").first;
      } else {
        c.info_topic = el->Get<std::string>("camera_info_topic", default_info_topic(c)).first;
      }
      if (c.type == SensorType::kSegmentationCamera) {
        const auto seg = el->Get<std::string>("segmentation_type", "semantic").first;
        if (!panoptic_of(seg, c.panoptic)) {
          gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": segmentation_type must be "
                << "semantic, panoptic or instance, not [" << seg << "]\n";
          continue;
        }
      }
      if (valid(c)) {
        configs.push_back(c);
      }
    }
  }
  ros_ = ros();
  // The node only publishes and is never spun: it starts nothing that needs an executor
  // to answer (the parameter services, the type description service) and nothing
  // nobody writes to (the parameter events, and /rosout: the plugin logs with Gazebo's
  // console).
  node_ = rclcpp::Node::make_shared(
    node_name, rclcpp::NodeOptions()
    .context(ros_->context)
    .start_parameter_services(false)
    .start_parameter_event_publisher(false)
    .enable_rosout(false)
    .append_parameter_override("start_type_description_service", false));
  events_ = &events;
  guard_->self = this;
  auto render = [guard = guard_]() {
      std::lock_guard<std::mutex> lock(guard->mutex);
      if (guard->self) {
        guard->self->on_render();
      }
    };
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
  // Only the frames PreUpdate asks for (and those others render).
  render_connection_ = events.Connect<gz::sim::events::OnDemandRender>(render);
#else
  render_connection_ = events.Connect<gz::sim::events::Render>(render);
#endif
  // The Sensors system starts rendering only once the world has a rendering
  // sensor; these are not Gazebo sensors, so ask for it (Sensors must come before
  // this system in the world file, to be listening already).
  events.Emit<gz::sim::events::ForceRender>();
  std::string rates;
  for (const auto & c : configs) {
    if (c.rate != rate) {
      std::ostringstream r;
      r << (rates.empty() ? " (" : ", ") << c.name << " ";
      if (c.period_ns > 0) {
        r << c.rate << " Hz";
      } else {
        r << "every step";
      }
      rates += r.str();
    }
  }
  gzmsg << "[gz_sensors_rosidl_buffer] RosidlBufferSensors"
        << (scope_name_.empty() ? "" : " of model " + scope_name_)
        << ": mode " << to_string(mode_) << ", storage " << storage_name_ << ", "
        << configs.size() << " sensors at " << rate << " Hz"
        << (rates.empty() ? "" : rates + ")")
        << (sdf_sensors_ ? std::string(" and the SDF sensors of ") +
  (scope_name_.empty() ? "the world" : "the model") : std::string())
        << ", frames "
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
        << "on demand\n";
#else
        << "paced by the Sensors system\n";
#endif
  queue(std::move(configs));
}

void RosidlBufferSensors::queue(std::vector<Config> configs)
{
  if (configs.empty()) {
    return;
  }
  // Under the lock schedule_frames() reads the queue with: a sensor is in the schedule
  // from here on, whenever the render thread looks.
  std::lock_guard<std::mutex> lock(pending_mutex_);
  for (const auto & c : configs) {
    // Also asks for a frame at the next step: the new sensors' first.
    schedule_.add(c.period_ns);
  }
  pending_.insert(pending_.end(), configs.begin(), configs.end());
}

void RosidlBufferSensors::schedule_frames()
{
  // A sensor that renders only while someone listens asks for the frames of its periods
  // only then: the simulation thread checks, so that a subscriber that comes gets frames
  // even if nothing else makes the scene render.
  std::vector<RenderSchedule::Sensor> sensors;
  for (const auto & s : sensors_) {
    sensors.emplace_back(s->cfg.period_ns,
      always_wanted(*s) ? RenderSchedule::Wanted() : s->listened, s->id);
  }
  std::lock_guard<std::mutex> lock(pending_mutex_);
  for (const auto & c : pending_) {
    sensors.emplace_back(c.period_ns);
  }
  schedule_.set(std::move(sensors));
}

void RosidlBufferSensors::configure_noise(const sdf::Element & el, Config & c)
{
  if (!el.HasElement("noise")) {
    return;
  }
  const auto n = el.FindElement("noise");
  const std::string type = n->Get<std::string>("type", "none").first;
  const bool lidar = c.type == SensorType::kLidar;
  if (!lidar && c.type != SensorType::kCamera && c.type != SensorType::kRgbdCamera &&
    c.type != SensorType::kDepthCamera)
  {
    gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": Gazebo's " << to_string(c.type)
           << " has no noise; <noise> ignored\n";
    return;
  }
  if (type == "none") {
    return;
  }
  if (type != "gaussian") {
    gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": only Gaussian noise is "
           << "supported, as in Gazebo; noise type [" << type << "] ignored\n";
    return;
  }
  c.noise_mean = n->Get<double>("mean", 0.0).first;
  c.noise_stddev = n->Get<double>("stddev", 0.0).first;
  if (lidar) {
    // As GaussianNoiseModel::Load: the bias is drawn once, with a random sign.
    const double bias_mean = n->Get<double>("bias_mean", 0.0).first;
    const double bias_stddev = n->Get<double>("bias_stddev", 0.0).first;
    c.noise_bias = bias_stddev > 0.0 ?
      gz::math::Rand::DblNormal(bias_mean, bias_stddev) : bias_mean;
    if (gz::math::Rand::DblUniform() < 0.5) {
      c.noise_bias = -c.noise_bias;
    }
    c.noise_precision = std::max(0.0, n->Get<double>("precision", 0.0).first);
    if (n->HasElement("dynamic_bias_stddev")) {
      // gz-sensors' lidar applies its noise without a time step: no dynamic bias.
      gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": a lidar's noise has no "
             << "dynamic bias in Gazebo; dynamic_bias_stddev ignored\n";
    }
  }
  c.noise = c.noise_mean != 0.0 || c.noise_stddev != 0.0 || c.noise_bias != 0.0 ||
    c.noise_precision > 0.0;
}

bool RosidlBufferSensors::configure_thermal(
  const sdf::Element & el, double ambient, double gradient, Config & c)
{
  const std::string format = el.Get<std::string>("format", "L16").first;
  if (format != "L16" && format != "L8") {
    gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": unknown format [" << format
          << "] (L16 or L8)\n";
    return false;
  }
  c.eight_bit = format == "L8";
  c.resolution = el.Get<double>("resolution", c.eight_bit ? 3.0 : 0.01).first;
  check_thermal_resolution(c);
  c.min_temp = el.Get<double>("min_temp", c.min_temp).first;
  c.max_temp = el.Get<double>("max_temp", c.max_temp).first;
  c.ambient = el.Get<double>("ambient_temperature", ambient).first;
  c.ambient_range = el.Get<double>("ambient_temperature_range",
      ambient_range_of(c, gradient)).first;
  return true;
}

void RosidlBufferSensors::warn_unknown_qos(const sdf::Element & parent, const std::string & who)
{
  for (const auto & name : unknown_qos_elements(parent)) {
    gzwarn << "[gz_sensors_rosidl_buffer] " << who << ": <qos> has no <" << name
           << ">, it is ignored (<depth> and <reliability> are what it has)\n";
  }
}

bool RosidlBufferSensors::valid(const Config & c) const
{
  const std::string reason = invalid_reason(c, mode_, storage_);
  if (!reason.empty()) {
    gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": " << reason << "\n";
  }
  return reason.empty();
}

void RosidlBufferSensors::Reset(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &)
{
  origin_ns_ = to_ns(info.simTime);
  ++resets_;
  schedule_.request();
}

void RosidlBufferSensors::PreUpdate(
  const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &)
{
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
  if (!events_ || info.paused) {
    return;
  }
  // The sensors of a removed model, and what a removed model's own plugin left
  // (orphans), go in on_render only: a frame for them too, whatever the schedule says.
  // Idle sensors ask for none, and this instance may have no sensors left at all.
  // A failed instance returns from on_render before it takes the orphans: it asks
  // for no frame for them, or it would ask at every step for good.
  bool cleanup = removed_.exchange(false);
  if (!cleanup && !failed_) {
    std::lock_guard<std::mutex> lock(orphans().mutex);
    cleanup = !orphans().instances.empty();
  }
  if (schedule_.due(to_ns(info.simTime), origin_ns_) || cleanup) {
    events_->Emit<gz::sim::events::ForceRender>();
  }
#else
  (void)info;
#endif
}

void RosidlBufferSensors::PostUpdate(
  const gz::sim::UpdateInfo &, const gz::sim::EntityComponentManager & ecm)
{
  // Something goes at the end of this step: the next one renders, so that on_render
  // drops the sensors whose link went (the render scene removes it in that frame).
  if (ecm.HasEntitiesMarkedForRemoval()) {
    removed_ = true;
  }
  if (!sdf_sensors_) {
    return;
  }
  // The world's plugin takes the sensors it found one step later, but those of a model
  // with its own plugin: gz-sim configures a spawned model's plugins at the start of
  // the step after the one that made the model.
  std::vector<Config> taken;
  for (auto & [e, c] : candidates_) {
    if (in_own_model(ecm, e)) {
      gzmsg << "[gz_sensors_rosidl_buffer] SDF sensor " << c.name << ": left to its "
            << "model's own gz_sensors_rosidl_buffer plugin\n";
      continue;
    }
    taken.push_back(std::move(c));
  }
  candidates_.clear();
  queue(std::move(taken));
  if (scanned_ && !ecm.HasNewEntities()) {
    return;
  }
  scanned_ = true;
  // In the order of gz-sim's RenderUtil, which decides the first camera of each link.
  std::vector<std::pair<gz::sim::Entity, Config>> found;
  find<gz::sim::components::Camera>(ecm, SensorType::kCamera, found);
  find<gz::sim::components::DepthCamera>(ecm, SensorType::kDepthCamera, found);
  find<gz::sim::components::RgbdCamera>(ecm, SensorType::kRgbdCamera, found);
  find<gz::sim::components::GpuLidar>(ecm, SensorType::kLidar, found);
  find<gz::sim::components::ThermalCamera>(ecm, SensorType::kThermalCamera, found);
  find<gz::sim::components::SegmentationCamera>(ecm, SensorType::kSegmentationCamera, found);
  find<gz::sim::components::BoundingBoxCamera>(ecm, SensorType::kBoundingBoxCamera, found);
  find<gz::sim::components::WideAngleCamera>(ecm, SensorType::kWideAngleCamera, found);
  stereo_baselines(ecm, found);
  if (scope_ == gz::sim::kNullEntity) {
    candidates_.insert(candidates_.end(), found.begin(), found.end());
  } else {
    std::vector<Config> configs;
    for (auto & f : found) {
      configs.push_back(std::move(f.second));
    }
    queue(std::move(configs));
  }
}

}  // namespace gz_sensors_rosidl_buffer

GZ_ADD_PLUGIN(
  gz_sensors_rosidl_buffer::RosidlBufferSensors, gz::sim::System,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemConfigure,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemReset,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemPreUpdate,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemPostUpdate)
