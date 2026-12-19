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
//     <sdf_sensors>false</sdf_sensors>  <!-- optional: also the SDF <sensor>s (see below) -->
//     <compression>...</compression>  <!-- optional: every sensor's default (see below) -->
//     <compression_threads>4</compression_threads>  <!-- optional: the encoders' threads -->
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
//         CPU. The first frame of each sensor is checked against a CPU readback.
// <mode> defaults to cpu. <storage> must be given in the gpu mode, as one this build has:
// without it (or with another value) the plugin logs an error with the storages it was
// built with and makes no sensor.
//
// ROS side: one node per instance of the plugin, gz_sensors_rosidl_buffer (a model's plugin:
// gz_sensors_rosidl_buffer_<model>, its scoped name with the characters ROS does not allow
// as `_`), made in rclcpp's default context (initialized here, without signal handlers, if
// nothing did before). The node is never spun: it only publishes, so it is made without
// what needs an executor to answer or nobody writes to (no parameter services or events,
// no type description service, no /rosout: the plugin logs with Gazebo's console).
// Every publisher of a sensor, its CameraInfo and compressed topics too, has the sensor's
// <qos>, by default the plugin's, by default the last 3 messages, reliable (volatile); a
// <qos> that is not valid is an error (the plugin's: no sensors; a sensor's: that sensor
// is left out). /tf_static has tf2_ros' static broadcaster's own.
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
// the gpu mode's first frame check compares like with like. The other sensors have no
// noise in Gazebo; their <noise> is ignored, with a warning.
//
// A sensor with a <parent> link moves with it (it is a child of the link's visual in
// the render scene, as Gazebo's sensors are) and the plugin publishes its pose in
// /tf_static, from the link frame (the link name) to the sensor frame (its name,
// the frame_id of its messages; x forward, as Gazebo's sensors). Each sensor is
// created once its parent link is in the render scene.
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
// Not applied, and logged: <distortion>, <triggered>, <depth_camera><clip>, camera image
// formats other than R8G8B8 (the image is rgb8), a lidar <resolution> other than 1.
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
//   - gz-sim has events::OnDemandRenderConnections (gz-sim pull request 4405;
//     GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER, found by CMake): the plugin then
//     asks for the frames it needs with ForceRender, at the steps where some sensor's
//     period starts (camera 30 Hz and lidar 10 Hz: 30 frames per sim second); or
//   - the Sensors system is told how often to emit the event (<render_event_rate>,
//     where Gazebo has it): set it to the highest sensor rate.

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
#include <gz/plugin/Register.hh>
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

namespace
{

using Kind = GlPacker::Kind;

/// The storages this build can write in the gpu mode.
std::string built_storages()
{
  std::string out;
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
  out += to_string(Storage::kCuda);
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
  out += (out.empty() ? "" : " ") + std::string(to_string(Storage::kQc));
#endif
  return out;
}

/// The last part of the default topic of an SDF sensor, as gz-sim's RenderUtil names it
/// (an RGB-D camera: none).
const char * sdf_topic_suffix(SensorType type)
{
  switch (type) {
    case SensorType::kCamera:
    case SensorType::kThermalCamera:
    case SensorType::kWideAngleCamera:
      return "image";
    case SensorType::kDepthCamera:
      return "depth_image";
    case SensorType::kLidar:
      return "scan";
    case SensorType::kSegmentationCamera:
      return "segmentation";
    case SensorType::kBoundingBoxCamera:
      return "boundingbox";
    case SensorType::kRgbdCamera:
      return "";
  }
  return "";
}

bool storage_built(const std::string & storage)
{
  return (" " + built_storages() + " ").find(" " + storage + " ") != std::string::npos;
}
using Bytes = std::vector<uint8_t>;

void put_u32(uint8_t * dst, uint32_t v) {std::memcpy(dst, &v, 4);}
void put_f32(uint8_t * dst, float v) {std::memcpy(dst, &v, 4);}

/// Whether the x, y, z (first three floats) of every point are finite.
bool all_finite(const uint8_t * points, size_t count, size_t step)
{
  for (size_t i = 0; i < count; ++i) {
    float xyz[3];
    std::memcpy(xyz, points + i * step, 12);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
      return false;
    }
  }
  return true;
}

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

class RosidlBufferSensors
  : public gz::sim::System,
  public gz::sim::ISystemConfigure,
  public gz::sim::ISystemReset,
  public gz::sim::ISystemPreUpdate,
  public gz::sim::ISystemPostUpdate
{
public:
  ~RosidlBufferSensors() override
  {
    // A model's plugin goes when the model is removed, while the render thread runs: wait
    // for a render event of this instance to end, and keep later ones out.
    {
      std::lock_guard<std::mutex> lock(guard_->mutex);
      guard_->self = nullptr;
    }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
    on_demand_connection_.reset();
#endif
    render_connection_.reset();
    // The ROS side goes before the process exits: rclcpp's global context would else
    // shut ROS down from exit(), and the rosidl::Buffer backends' libraries be unloaded
    // while publishers made with them are still alive (a crash at exit).
    for (auto & s : sensors_) {
      unpublish(*s);
    }
    // The encodes in flight finish (their channels publish) before the node goes.
    pool_.reset();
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
    // The context is shared by every instance (a world's, and those of models): the last
    // one shuts it down, if one of them made it.
    if (sdf_sensors_ && scope_ != gz::sim::kNullEntity) {
      std::lock_guard<std::mutex> lock(models_mutex());
      own_models().erase(scope_);
    }
    if (configured_ && --instances() == 0 && owns_context() && rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager & events) override
  {
    const std::string mode = sdf->Get<std::string>("mode", to_string(Mode::kCpu)).first;
    storage_name_ = sdf->Get<std::string>("storage", to_string(Storage::kCpu)).first;
    const double rate = sdf->Get<double>("rate", 30.0).first;
    log_timing_ = sdf->Get<bool>("log_timing", false).first;
    // The plugin's <compression>: the default of every sensor (the SDF sensors take it).
    compression_ = compression::read_settings(sdf, compression::Settings(), "plugin");
    compression_threads_ = compression::read_threads(sdf);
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
    storage_of(storage_name_, storage_);
    if (mode_ == Mode::kGpu && !storage_built(storage_name_)) {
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
      scope_name_ = gz::sim::removeParentScope(
        gz::sim::scopedName(entity, ecm, "::", false), "::");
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
        // The defaults of Gazebo's sensors: the RGB-D, depth and wide angle sensors' cameras
        // have 2, the bounding box sensor's camera none.
        const int aa = c.type == SensorType::kCamera ? 4 : c.type ==
          SensorType::kBoundingBoxCamera ? 0 : 2;
        c.anti_aliasing = el->Get<int>("anti_aliasing", aa).first;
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
    if (!rclcpp::ok()) {
      // Gazebo handles the signals itself.
      rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
      owns_context() = true;
    }
    ++instances();
    configured_ = true;
    // The node only publishes and is never spun: it starts nothing that needs an executor
    // to answer (the parameter services, the type description service) and nothing
    // nobody writes to (the parameter events, and /rosout: the plugin logs with Gazebo's
    // console).
    node_ = rclcpp::Node::make_shared(
      node_name, rclcpp::NodeOptions()
      .start_parameter_services(false)
      .start_parameter_event_publisher(false)
      .enable_rosout(false)
      .append_parameter_override("start_type_description_service", false));
    events_ = &events;
    guard_->self = this;
    render_connection_ = events.Connect<gz::sim::events::Render>(
      [guard = guard_]() {
        std::lock_guard<std::mutex> lock(guard->mutex);
        if (guard->self) {
          guard->self->on_render();
        }
      });
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
    // That one connection only needs the frames PreUpdate asks for.
    on_demand_connection_ = events.Connect<gz::sim::events::OnDemandRenderConnections>(
      [](unsigned int & count) {++count;});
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

  /// Hands sensors to the render thread to make, and their rates to PreUpdate's frame
  /// requests (simulation thread).
  void queue(std::vector<Config> configs)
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

  /// Tells PreUpdate's frame requests which sensors there are now: those that exist and
  /// those still queued, not the ones that went with their model or could not be created
  /// (render thread).
  void schedule_frames()
  {
    std::vector<int64_t> periods;
    for (const auto & s : sensors_) {
      periods.push_back(s->cfg.period_ns);
    }
    std::lock_guard<std::mutex> lock(pending_mutex_);
    for (const auto & c : pending_) {
      periods.push_back(c.period_ns);
    }
    schedule_.set(std::move(periods));
  }

  /// A sensor's <noise>, as gz-sensors takes SDF's <noise> of the sensors it applies one
  /// to (its camera's for the cameras, its lidar's for the lidar): only Gaussian noise
  /// (`type` an attribute, as in SDF, or an element), and none when it would change
  /// nothing.
  static void configure_noise(const sdf::Element & el, Config & c)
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

  /// The elements of a thermal_camera; false if they are not valid.
  static bool configure_thermal(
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
    if (c.eight_bit && c.resolution < 1.0) {
      // As ThermalCameraSensor: 255 steps of 0.01 K would span 2.55 K only.
      gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": an L8 thermal camera needs a "
             << "resolution of at least 1 K; using 3 (0 to 765 K)\n";
      c.resolution = 3.0;
    }
    c.min_temp = el.Get<double>("min_temp", c.min_temp).first;
    c.max_temp = el.Get<double>("max_temp", c.max_temp).first;
    c.ambient = el.Get<double>("ambient_temperature", ambient).first;
    // As Gazebo's Sensors system: the atmosphere's gradient over the height the
    // camera sees at its far plane.
    const double vfov = 2.0 * std::atan(std::tan(c.hfov / 2.0) * c.height / c.width);
    c.ambient_range = el.Get<double>("ambient_temperature_range",
        std::fabs(gradient * std::tan(vfov / 2.0) * c.far * 2.0)).first;
    return true;
  }

  static void check_thermal_resolution(Config & c)
  {
    if (c.eight_bit && c.resolution < 1.0) {
      // As ThermalCameraSensor: 255 steps of 0.01 K would span 2.55 K only.
      gzwarn << "[gz_sensors_rosidl_buffer] " << c.name << ": an L8 thermal camera needs a "
             << "resolution of at least 1 K; using 3 (0 to 765 K)\n";
      c.resolution = 3.0;
    }
  }

  /// Says which elements of the <qos> of `parent` (the plugin's element or a sensor's,
  /// `who`) do nothing (see unknown_qos_elements).
  static void warn_unknown_qos(const sdf::Element & parent, const std::string & who)
  {
    for (const auto & name : unknown_qos_elements(parent)) {
      gzwarn << "[gz_sensors_rosidl_buffer] " << who << ": <qos> has no <" << name
             << ">, it is ignored (<depth> and <reliability> are what it has)\n";
    }
  }

  /// Whether a sensor can be made as configured (see invalid_reason); logged if not.
  bool valid(const Config & c) const
  {
    const std::string reason = invalid_reason(c, mode_, storage_);
    if (!reason.empty()) {
      gzerr << "[gz_sensors_rosidl_buffer] " << c.name << ": " << reason << "\n";
    }
    return reason.empty();
  }

  // --- SDF sensors ----------------------------------------------------------

  /// Whether an entity is in the model the plugin is in (any, in a world).
  bool in_scope(const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e) const
  {
    if (scope_ == gz::sim::kNullEntity) {
      return true;
    }
    for (; e != gz::sim::kNullEntity; ) {
      if (e == scope_) {
        return true;
      }
      auto parent = ecm.Component<gz::sim::components::ParentEntity>(e);
      e = parent ? parent->Data() : gz::sim::kNullEntity;
    }
    return false;
  }

  /// Whether an entity is in a model that has this plugin, taking its SDF sensors.
  static bool in_own_model(const gz::sim::EntityComponentManager & ecm, gz::sim::Entity e)
  {
    std::lock_guard<std::mutex> lock(models_mutex());
    for (; e != gz::sim::kNullEntity; ) {
      if (own_models().count(e)) {
        return true;
      }
      auto parent = ecm.Component<gz::sim::components::ParentEntity>(e);
      e = parent ? parent->Data() : gz::sim::kNullEntity;
    }
    return false;
  }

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
    std::vector<std::pair<gz::sim::Entity, Config>> & found)
  {
    stereo_.forget_if([&ecm](gz::sim::Entity link) {return !ecm.HasEntity(link);});
    std::vector<StereoCamera> cameras;
    std::vector<Config *> configs;  // of each of `cameras`
    for (auto & [e, c] : found) {
      if (c.type == SensorType::kLidar) {
        continue;
      }
      // The link find() took the sensor from.
      const auto * link = ecm.Component<gz::sim::components::ParentEntity>(e);
      cameras.push_back({link ? link->Data() : gz::sim::kNullEntity, c.pose.Pos().Y(), c.topic});
      configs.push_back(&c);
    }
    std::vector<size_t> late;
    for (const auto & b : stereo_.pair(cameras, &late)) {
      configs[b.camera]->has_baseline = true;
      configs[b.camera]->baseline = b.baseline;
    }
    for (const size_t camera : late) {
      gzwarn << "[gz_sensors_rosidl_buffer] SDF sensor " << configs[camera]->name
             << ": the stereo baseline of the right camera of its link, made earlier, is "
             << "not set\n";
    }
  }

  /// The Config of an SDF <sensor> as Gazebo's Sensors system and gz-sensors make that
  /// sensor (name, topics, frame, camera and lidar properties); false if the plugin cannot
  /// make it. What the plugin does not do (distortion, ...) is logged.
  bool sdf_config(
    const gz::sim::EntityComponentManager & ecm, gz::sim::Entity entity, gz::sim::Entity link,
    const sdf::Sensor & sensor, SensorType type, Config & c) const
  {
    c.type = type;
    // As gz-sim's RenderUtil names Gazebo's sensor (<model>::<link>::<sensor>, unique) and
    // SceneManager the link's visual (<model>::<link>, with any nested models).
    c.name = gz::sim::removeParentScope(gz::sim::scopedName(entity, ecm, "::", false), "::");
    c.parent = gz::sim::removeParentScope(gz::sim::scopedName(link, ecm, "::", false), "::");
    // In the link, resolved from the SDF pose and its relative_to by gz-sim.
    if (auto pose = ecm.Component<gz::sim::components::Pose>(entity)) {
      c.pose = pose->Data();
    }
    // As gz-sensors' Sensor: <frame_id>, the deprecated <gz_frame_id>, else the name.
    auto el = sensor.Element();
    c.frame_id = sensor.FrameId();
    if (c.frame_id.empty() && el && el->HasElement("gz_frame_id")) {
      c.frame_id = el->Get<std::string>("gz_frame_id");
    }
    c.publish_tf = c.frame_id.empty();
    c.compression = compression_;
    c.qos = qos_;
    // As Gazebo: 0 (SDF's default) updates at every simulation step.
    c.rate = sensor.UpdateRate();
    c.period_ns = period_of(c.rate);
    auto warn = [&c](const std::string & what) {
        gzwarn << "[gz_sensors_rosidl_buffer] SDF sensor " << c.name << ": " << what << "\n";
      };

    // The base topic, as gz-sim's RenderUtil (AddNewSensor): <topic>, relative to the
    // model's namespace, or /world/<world>/model/<model>/link/<link>/sensor/<name>/<suffix>
    // (an RGB-D camera: without suffix).
    const std::string suffix = sdf_topic_suffix(type);
    gz::sim::TopicNameOptions topic_options;
    topic_options.sdfElementName = "topic";
    topic_options.topicNamespace = gz::sim::scopedNamespace(ecm, entity);
    const std::string prefix = gz::sim::scopedName(entity, ecm);
    if (!suffix.empty()) {
      topic_options.defaultTopicPrefix = prefix;
      topic_options.defaultTopicSuffix = suffix;
    } else if (topic_options.topicNamespace.empty()) {
      topic_options.defaultTopicSuffix = prefix;
    } else if (topic_options.topicNamespace != "/") {
      const auto & ns = topic_options.topicNamespace;
      topic_options.defaultTopicSuffix = ns.front() == '/' ? ns : "/" + ns;
    }
    if (!el) {
      el = std::make_shared<sdf::Element>();
    }
    const std::string base = gz::sim::resolvedTopicName(el, topic_options);
    if (base.empty()) {
      warn("no valid topic");
      return false;
    }
    // The topics of each gz-sensors sensor, from the base one.
    auto topic = [&base](const std::string & s) {return ros_topic(base + s);};
    c.topic = topic("");
    if (type == SensorType::kRgbdCamera) {
      c.image_topic = topic("/image");
      c.depth_topic = topic("/depth_image");
      c.points_topic = topic("/points");
    } else if (type == SensorType::kBoundingBoxCamera) {
      c.boxes_topic = topic("");
      c.image_topic = topic("_image");
    } else if (type == SensorType::kLidar) {
      c.scan_topic = topic("");
      c.topic = topic("/points");
      c.laser_scan = true;
    } else if (type == SensorType::kDepthCamera) {
      c.points_topic = topic("/points");
    }

    if (type == SensorType::kLidar) {
      const sdf::Lidar * lidar = sensor.LidarSensor();
      if (!lidar) {
        warn("no <lidar> element");
        return false;
      }
      // As gz-sensors' GpuLidarSensor: a ray per sample.
      c.samples = static_cast<int>(lidar->HorizontalScanSamples());
      c.min_angle = lidar->HorizontalScanMinAngle().Radian();
      c.max_angle = lidar->HorizontalScanMaxAngle().Radian();
      c.vertical_samples = static_cast<int>(lidar->VerticalScanSamples());
      c.vertical_min = lidar->VerticalScanMinAngle().Radian();
      c.vertical_max = lidar->VerticalScanMaxAngle().Radian();
      c.near = lidar->RangeMin();
      c.far = lidar->RangeMax();
      if (lidar->HorizontalScanResolution() != 1.0 || lidar->VerticalScanResolution() != 1.0) {
        warn("<resolution> other than 1 is not applied (a ray per sample)");
      }
      if (lidar->Element()) {
        configure_noise(*lidar->Element(), c);
      }
      return true;
    }

    const sdf::Camera * cam = sensor.CameraSensor();
    if (!cam) {
      warn("no <camera> element");
      return false;
    }
    c.width = static_cast<int>(cam->ImageWidth());
    c.height = static_cast<int>(cam->ImageHeight());
    c.hfov = cam->HorizontalFov().Radian();
    c.near = cam->NearClip();
    c.far = cam->FarClip();
    // As the plugin's elements: Gazebo's camera takes <anti_aliasing>, its other sensors
    // their own.
    c.anti_aliasing = type == SensorType::kCamera ? static_cast<int>(cam->AntiAliasingValue()) :
      type == SensorType::kBoundingBoxCamera ? 0 : 2;
    if (cam->Element()) {
      configure_noise(*cam->Element(), c);
      // <intrinsics> and <projection> (the projection, and CameraInfo); a wide angle
      // camera's mapping.
      if (cam->Element()->HasElement("lens")) {
        c.lens = cam->Element()->FindElement("lens");
        c.env_texture_size = c.lens->Get<int>("env_texture_size", c.env_texture_size).first;
      }
    }
    // CameraInfo, as gz-sim (<camera_info_topic>, relative to the namespace) and
    // gz-sensors: RGB-D and segmentation cameras under their base topic, the others next
    // to it (its last part replaced).
    const std::string info = cam->CameraInfoTopic();
    std::string info_base;
    if (!info.empty() && info != "__default__" && cam->Element()) {
      gz::sim::TopicNameOptions info_options;
      info_options.sdfElementName = "camera_info_topic";
      info_options.topicNamespace = topic_options.topicNamespace;
      info_base = gz::sim::resolvedTopicName(cam->Element(), info_options);
    }
    if (!info_base.empty()) {
      c.info_topic = ros_topic(info_base);
    } else if (type == SensorType::kRgbdCamera || type == SensorType::kSegmentationCamera) {
      c.info_topic = topic("/camera_info");
    } else {
      c.info_topic = ros_topic(base.substr(0, base.rfind('/')) + "/camera_info");
    }
    if (cam->DistortionK1() != 0 || cam->DistortionK2() != 0 || cam->DistortionK3() != 0 ||
      cam->DistortionP1() != 0 || cam->DistortionP2() != 0)
    {
      warn("<distortion> is not applied");
    }
    if (cam->Triggered()) {
      warn("<triggered> is not supported: it publishes at its rate");
    }
    if (cam->HasDepthCamera() && (cam->HasDepthNearClip() || cam->HasDepthFarClip())) {
      warn("<depth_camera><clip> is not applied (the depth is clipped at <clip>)");
    }
    if (type == SensorType::kCamera && cam->PixelFormat() != sdf::PixelFormatType::RGB_INT8) {
      warn("image format " + cam->PixelFormatStr() + " is not supported: it publishes rgb8");
    }
    if (type == SensorType::kSegmentationCamera && cam->HasSegmentationType() &&
      !panoptic_of(cam->SegmentationType(), c.panoptic))
    {
      warn("unknown segmentation_type " + cam->SegmentationType());
      return false;
    }
    if (type == SensorType::kBoundingBoxCamera && cam->HasBoundingBoxType() &&
      !box_type_of(cam->BoundingBoxType(), c.box_type))
    {
      warn("unknown box_type " + cam->BoundingBoxType());
      return false;
    }
    if (type == SensorType::kThermalCamera) {
      // As ThermalCameraSensor: L8 or else L16; the resolution and the temperature range
      // of gz-sim's ThermalSensor system, if the sensor has it.
      c.eight_bit = cam->PixelFormat() == sdf::PixelFormatType::L_INT8;
      c.resolution = 0.01;
      for (auto p = el->FindElement("plugin"); p; p = p->GetNextElement("plugin")) {
        const auto file = p->Get<std::string>("filename");
        const auto name = p->Get<std::string>("name");
        if (file.find("thermal-sensor") != std::string::npos ||
          name.find("ThermalSensor") != std::string::npos)
        {
          c.resolution = p->Get<double>("resolution", c.resolution).first;
          c.min_temp = p->Get<double>("min_temp", c.min_temp).first;
          c.max_temp = p->Get<double>("max_temp", c.max_temp).first;
        }
      }
      check_thermal_resolution(c);
      c.ambient = ambient_;
      c.ambient_range = ambient_range_of(c, gradient_);
    }
    return true;
  }

  /// Keep the sensors and publishers across a reset of the simulation. (Gazebo
  /// destroys and recreates a system without this; the render scene, with these
  /// sensors in it, is not recreated.)
  /// The sensors' periods start again at the reset time, as gz-sensors' sensors do
  /// (the Sensors system sets their next update time to it): every sensor renders at
  /// the first frame after the reset.
  void Reset(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override
  {
    origin_ns_ = to_ns(info.simTime);
    ++resets_;
    schedule_.request();
  }

  /// On demand, a frame at the first step of any sensor's period: the next one is the
  /// earliest of the sensors' next periods, so the steps in between render nothing
  /// (RenderSchedule).
  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager &) override
  {
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_ON_DEMAND_RENDER
    if (!events_ || info.paused) {
      return;
    }
    if (schedule_.due(to_ns(info.simTime), origin_ns_)) {
      events_->Emit<gz::sim::events::ForceRender>();
    }
#else
    (void)info;
#endif
  }

  /// Finds the SDF sensors (<sdf_sensors>): those of the world or the model at the first
  /// update, then those of each model spawned. After the step, so that every entity made
  /// in it is there; they are created in the render thread.
  void PostUpdate(const gz::sim::UpdateInfo &, const gz::sim::EntityComponentManager & ecm)
  override
  {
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
  void add_pending()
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

  /// A name for a render sensor, which the scene must not have: throws if it does (two
  /// sensors with the same name, also of two instances of the plugin). The scene is not
  /// asked for a second one: gz-rendering's ogre2 sensors crash (in Ogre's destroyCamera,
  /// from their own failed initialization) instead of failing.
  std::string unused(std::string name) const
  {
    if (scene_->HasSensorName(name)) {
      throw std::runtime_error("the render scene already has a sensor named " + name +
              ": two sensors with the same name?");
    }
    return name;
  }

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
  bool setup(const Config & c)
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
      Sensor * sp = s.get();
      const rclcpp::QoS qos = ros_qos(c.qos);
      if (c.type == SensorType::kCamera) {
        s->camera = made(scene_->CreateCamera(unused("rosidl_buffer_" + c.name)), "camera");
        set_camera(*s->camera, c);
        add_noise_pass(s->camera, c);
        parent->AddChild(s->camera);
        s->outputs.push_back(image_output(Kind::kRgbFromCamera, c, c.topic, "rgb8"));
      } else if (c.type == SensorType::kBoundingBoxCamera) {
        // As gz-sensors' BoundingBoxCameraSensor: a bounding box camera for the boxes
        // and a camera, at the same pose, for the image they are drawn on.
        // The sensor's name in the scene is its image camera's, below. The bounding box
        // camera has one that is never used again in the process: gz-rendering's
        // Ogre2BoundingBoxCamera leaves the compositor node definition of its workspace
        // (named after a hash of the camera's name) when it is destroyed, and a second
        // camera of that name makes Ogre throw in the scene's PreRender, which nothing
        // catches: a model spawned again would end the server. It does not start as the
        // name of a sensor in the scene does ("rosidl_buffer_"), so it is that of no
        // sensor, whatever a sensor is called.
        static std::atomic<uint64_t> made_so_far{0};
        const std::string base = unused("rosidl_buffer_" + c.name);
        s->boxes_camera = made(scene_->CreateBoundingBoxCamera(
              unused("rosidl_buffer#boxes" + std::to_string(made_so_far++) + "_" + c.name)),
            "bounding box camera");
        set_camera(*s->boxes_camera, c);
        s->boxes_camera->SetBoundingBoxType(c.box_type);
        parent->AddChild(s->boxes_camera);
        // Its PostRender computes the boxes only for a subscriber.
        s->c1 = s->boxes_camera->ConnectNewBoundingBoxes(
          [sp](const std::vector<gz::rendering::BoundingBox> & boxes) {sp->boxes = boxes;});
        s->camera = made(scene_->CreateCamera(base), "camera");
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
        s->depth = made(scene_->CreateDepthCamera(unused("rosidl_buffer_" + c.name)),
            "depth camera");
        s->depth->SetImageWidth(c.width);
        s->depth->SetImageHeight(c.height);
        s->depth->SetNearClipPlane(c.near);
        s->depth->SetFarClipPlane(c.far);
        s->depth->SetLocalPose(c.pose);
        s->depth->SetAntiAliasing(c.anti_aliasing);
        s->depth->SetAspectRatio(static_cast<double>(c.width) / c.height);
        s->depth->SetHFOV(c.hfov);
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
            Output o;
            o.kind = Kind::kCloudFromDepth;
            o.elements = c.width;
            o.rows = c.height;
            o.on_demand = true;
            o.pub = node_->create_publisher<sensor_msgs::msg::PointCloud2>(c.points_topic, qos);
            s->outputs.push_back(o);
          }
        } else {
          // Never connected to the RGB point cloud, so its color passes are skipped:
          // the same texture, with the points and no color.
          s->outputs.push_back(image_output(Kind::kDepthFromDepth, c, c.topic, "32FC1"));
          if (c.points) {
            // As DepthCameraSensor: the points, colored with the depth (no color pass).
            Output o;
            o.kind = Kind::kCloudFromDepthGray;
            o.elements = c.width;
            o.rows = c.height;
            o.on_demand = true;
            o.pub = node_->create_publisher<sensor_msgs::msg::PointCloud2>(c.points_topic, qos);
            s->outputs.push_back(o);
          }
        }
      } else if (c.type == SensorType::kWideAngleCamera) {
        // As gz-sensors' WideAngleCameraSensor: six faces of a cube map, then one pass
        // that projects them through the lens into a 2D texture, laid out as a
        // camera's (RGBA8 sRGB, the stored bytes are the image).
        s->wide = made(scene_->CreateWideAngleCamera(unused("rosidl_buffer_" + c.name)),
            "wide angle camera");
        s->wide->SetImageWidth(c.width);
        s->wide->SetImageHeight(c.height);
        s->wide->SetNearClipPlane(c.near);
        s->wide->SetFarClipPlane(c.far);
        s->wide->SetLocalPose(c.pose);
        gz::rendering::CameraLens lens;
        make_lens(c.lens, lens);
        s->wide->SetLens(lens);
        s->wide->SetAntiAliasing(c.anti_aliasing);
        s->wide->SetAspectRatio(static_cast<double>(c.width) / c.height);
        s->wide->SetHFOV(c.hfov);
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
        s->thermal = made(scene_->CreateThermalCamera(unused("rosidl_buffer_" + c.name)),
            "thermal camera");
        s->thermal->SetImageWidth(c.width);
        s->thermal->SetImageHeight(c.height);
        s->thermal->SetImageFormat(c.eight_bit ? gz::rendering::PF_L8 : gz::rendering::PF_L16);
        s->thermal->SetNearClipPlane(c.near);
        s->thermal->SetFarClipPlane(c.far);
        s->thermal->SetAmbientTemperature(static_cast<float>(c.ambient));
        s->thermal->SetAmbientTemperatureRange(static_cast<float>(c.ambient_range));
        s->thermal->SetMinTemperature(static_cast<float>(c.min_temp));
        s->thermal->SetMaxTemperature(static_cast<float>(c.max_temp));
        s->thermal->SetLinearResolution(static_cast<float>(c.resolution));
        s->thermal->SetAspectRatio(static_cast<double>(c.width) / c.height);
        s->thermal->SetHFOV(c.hfov);
        s->thermal->SetLocalPose(c.pose);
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
        s->segmentation = segmentation_camera("rosidl_buffer_" + c.name, c, true, parent);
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
          s->labels = segmentation_camera("rosidl_buffer_" + c.name + "_labels", c, false,
            parent);
          s->outputs.back().source_texture = s->labels->Name() + "_segmentation";
        }
      } else {
        // As gz-sensors' GpuLidarSensor.
        s->rays = made(scene_->CreateGpuRays(unused("rosidl_buffer_" + c.name)), "GPU lidar");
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
        o.pub = node_->create_publisher<sensor_msgs::msg::PointCloud2>(c.topic, qos);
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

  /// A camera's CameraInfo, as gz-sensors' CameraSensor fills it (PopulateInfo, after
  /// UpdateLensIntrinsicsAndProjection) and ros_gz_bridge converts it. An SDF-style
  /// <lens><intrinsics> or <projection> sets the projection of the camera(s) too.
  void camera_info(Sensor & s)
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
    double k[4], p[4], tx = 0, ty = 0;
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
      // The camera the intrinsics come from, and all the cameras of the sensor.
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
      auto from_camera = [&](double * out) {
          const auto m = gz::rendering::projectionToCameraIntrinsic(
            cams.front()->ProjectionMatrix(), c.width, c.height);
          out[0] = m(0, 0);
          out[1] = m(1, 1);
          out[2] = m(0, 2);
          out[3] = m(1, 2);
        };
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
      } else {
        from_camera(k);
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
      } else {
        from_camera(p);
      }
    }
    if (c.has_baseline) {
      tx = -p[0] * c.baseline;  // CameraSensor::SetBaseline
    }
    info.k = {k[0], 0, k[2], 0, k[1], k[3], 0, 0, 1};
    info.p = {p[0], 0, p[2], tx, 0, p[1], p[3], ty, 0, 0, 1, 0};
    s.info_pub = node_->create_publisher<sensor_msgs::msg::CameraInfo>(
      c.info_topic, ros_qos(c.qos));
  }

  /// The compressed twin of an output, as its sensor's <compression> asks: an encoder for
  /// its kind and the publisher of its compressed topic.
  void attach_compression(Sensor & s, Output & o)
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
    if (o.kind == Kind::kCloudFromRays || o.kind == Kind::kCloudFromDepth ||
      o.kind == Kind::kCloudFromDepthGray)
    {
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
          to_string(mode_ == Mode::kGpu ? storage_ : Storage::kCpu), why_not,
          note, warn);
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

  /// Whether an output's compressed twin has subscribers.
  static bool compressing(const Output & o)
  {
    return o.compressed && o.compressed->wanted();
  }

  /// Stops a sensor's publishers.
  void unpublish(Sensor & s)
  {
    for (auto & o : s.outputs) {
      reference_.erase(&o);
      if (o.compressed && pool_) {
        pool_->close(*o.compressed);
      }
      o.compressed.reset();
      o.pub.reset();
    }
    s.scan_pub.reset();
    s.boxes_pub.reset();
    s.info_pub.reset();
  }

  /// Deletes what the gpu mode made for a sensor in the render thread's GL context, which
  /// must be current (render thread): the textures its outputs are converted into, with
  /// their CUDA registrations, its overlay, and what `packer` (the one that converted
  /// them) keeps of its textures. A sensor that was not made whole, or never converted,
  /// has none of them. The messages published do not need them: each has a buffer of its
  /// own (cuda: a copy of the texture, in order before this; qc: the pool's block, which
  /// a texture of the instance, not of the sensor, writes). Throws nothing.
  static void release_gpu(Sensor & s, GlPacker & packer)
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

  /// Destroys a sensor of this instance (see the other destroy).
  void destroy(std::unique_ptr<Sensor> s)
  {
    destroy(std::move(s), packer_);
  }

  /// Destroys a sensor, which is unpublished (render thread): what the gpu mode made for
  /// it with `packer`, its instance's (release_gpu), and its render objects, unless the
  /// scene destroyed them already (with its link's visual). Of the Sensor only its
  /// references to the render objects are kept, for good (see Remains); the rest (its
  /// frames read back, its overlay) is freed. It can be a sensor that was not made whole.
  void destroy(std::unique_ptr<Sensor> s, GlPacker & packer)
  {
    release_gpu(*s, packer);
    // The render objects' events call into the Sensor: not after this.
    s->c1.reset();
    s->c2.reset();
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

  /// The pose of a sensor in its parent link, from the link's frame (its name).
  static geometry_msgs::msg::TransformStamped transform(const Config & c)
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

  gz::rendering::SegmentationCameraPtr segmentation_camera(
    const std::string & name, const Config & c, bool colored,
    const gz::rendering::VisualPtr & parent)
  {
    auto cam = made(scene_->CreateSegmentationCamera(unused(name)), "segmentation camera");
    cam->SetSegmentationType(c.panoptic ? gz::rendering::SegmentationType::ST_PANOPTIC :
      gz::rendering::SegmentationType::ST_SEMANTIC);
    cam->EnableColoredMap(colored);
    cam->SetImageWidth(c.width);
    cam->SetImageHeight(c.height);
    cam->SetNearClipPlane(c.near);
    cam->SetFarClipPlane(c.far);
    cam->SetAspectRatio(static_cast<double>(c.width) / c.height);
    cam->SetHFOV(c.hfov);
    cam->SetLocalPose(c.pose);
    parent->AddChild(cam);
    return cam;
  }

  /// Gaussian noise as gz-sensors' ImageGaussianNoiseModel adds it to a camera: a render
  /// pass of gz-rendering (color: sign(z) |z|^2.1 of a sample z per pixel added to R, G
  /// and B, in 0-1; depth cameras: z added to the point, |z|^2.1 to the color). It is in
  /// the texture both modes read, so they publish the same noisy frame.
  void add_noise_pass(const gz::rendering::CameraPtr & camera, const Config & c)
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

  Output image_output(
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

  // --- per frame ------------------------------------------------------------

  void on_render()
  {
    ++render_events_;
    if (failed_) {
      return;
    }
    if (!scene_) {
      scene_ = gz::rendering::sceneFromFirstRenderEngine();
      if (!scene_) {
        return;
      }
    }
    // First the sensors that are going, whose names and GL textures new ones can reuse.
    {
      // What the instances that are gone left (a model's, with the model): their sensors,
      // then what their gpu mode made for all of them.
      std::vector<Orphan> gone;
      {
        std::lock_guard<std::mutex> lock(orphans().mutex);
        gone.swap(orphans().instances);
      }
      for (auto & instance : gone) {
        for (auto & s : instance.sensors) {
          destroy(std::move(s), instance.packer);
        }
        for (const unsigned int texture : instance.textures) {
          instance.packer.delete_texture(texture);
        }
        if (instance.packer.ready()) {
          instance.packer.release();
        }
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
        if (instance.stream) {
          // The copies queued on it finish first (CUDA frees the stream after them).
          cudaStreamDestroy(instance.stream);
        }
#endif
      }
    }
    // Those whose link is gone (its model was removed; a model spawned again since has a
    // link visual of the same name, but not the same).
    for (auto it = sensors_.begin(); it != sensors_.end(); ) {
      const auto & link = (*it)->link;
      if (link && scene_->VisualById(link->Id()) != link) {
        gzmsg << "[gz_sensors_rosidl_buffer] " << (*it)->cfg.name << ": its link ["
              << (*it)->cfg.parent << "] is gone from the render scene; the sensor stops\n";
        unpublish(**it);
        destroy(std::move(*it));
        it = sensors_.erase(it);
      } else {
        ++it;
      }
    }
    // New sensors render from the next event on: the scene's PreRender must have taken
    // them into Ogre's scene graph first.
    add_pending();
    schedule_frames();
    const int64_t sim_ns = to_ns(scene_->Time());
    const uint64_t resets = resets_;
    if (resets != seen_resets_) {
      seen_resets_ = resets;
      for (auto & s : sensors_) {
        s->slot = std::numeric_limits<int64_t>::min();
      }
    }
    const int64_t origin = origin_ns_;
    if (sim_ns < origin) {
      return;  // a frame of the simulation before its reset
    }
    using Clock = std::chrono::steady_clock;
    try {
      for (size_t i = 0; i < sensors_.size(); ++i) {
        auto & s = sensors_[i];
        if (s->created_event == render_events_) {
          continue;
        }
        // One frame per period of the sensor, whatever else makes the scene render.
        const int64_t slot = slot_of(sim_ns, origin, s->cfg.period_ns);
        if (slot == s->slot) {
          continue;
        }
        s->slot = slot;
        // The lidar noise of this frame: new for every frame and sensor, the same in
        // both modes and runs.
        s->geometry.seed = noise_hash(static_cast<uint32_t>(slot)) ^
          noise_hash(static_cast<uint32_t>(i) + 0x9e3779b9u);
        const auto t0 = Clock::now();
        render(*s);
        const auto t1 = Clock::now();
        for (auto & o : s->outputs) {
          // In the gpu mode only once the sensor's first frame is checked: the check
          // needs every output, and later frames skip the CPU readback.
          if (o.on_demand && (mode_ == Mode::kCpu || s->checked) &&
            o.pub->get_subscription_count() == 0 && !compressing(o))
          {
            continue;
          }
          publish(*s, o, sim_ns);
        }
        if (s->scan_pub) {
          publish_scan(*s, sim_ns);
        }
        if (s->boxes_pub) {
          publish_boxes(*s, sim_ns);
        }
        if (s->info_pub) {
          // The stamp of the frame's images.
          s->info.header.stamp.sec = static_cast<int32_t>(sim_ns / 1000000000);
          s->info.header.stamp.nanosec = static_cast<uint32_t>(sim_ns % 1000000000);
          s->info_pub->publish(s->info);
        }
        const auto t2 = Clock::now();
        timing_[0] += std::chrono::duration<double, std::milli>(t1 - t0).count();
        timing_[1] += std::chrono::duration<double, std::milli>(t2 - t1).count();
        if (++timed_ % 300 == 0 && log_timing_) {
          gzmsg << "[gz_sensors_rosidl_buffer] mean per sensor frame over " << timed_ << ": render "
                << timing_[0] / timed_ << " ms, " << to_string(mode_) << " convert + publish "
                << timing_[1] / timed_ << " ms; " << render_events_ << " render events by sim time "
                << sim_ns * 1e-9 << " s\n";
          for (auto & sensor : sensors_) {
            for (auto & out : sensor->outputs) {
              const std::string line = out.compressed ? out.compressed->report() : "";
              if (!line.empty()) {
                gzmsg << "[gz_sensors_rosidl_buffer] compression: " << line << "\n";
              }
            }
          }
        }
      }
    } catch (const std::exception & e) {
      gzerr << "[gz_sensors_rosidl_buffer] " << e.what() << "\n";
      failed_ = true;
      // Nothing is published from here on: no frame is asked for either, also for the
      // sensors of a model spawned later, which are still queued (PostUpdate).
      schedule_.stop();
    }
  }

  void render(Sensor & s)
  {
    if (s.segmentation) {
      s.segmentation->Render();
      if (s.labels) {
        s.labels->Render();
      }
      if (mode_ == Mode::kCpu || !s.checked) {
        s.segmentation->PostRender();
      }
      return;
    }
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
      std::static_pointer_cast<gz::rendering::Camera>(s.depth) : s.wide ?
      std::static_pointer_cast<gz::rendering::Camera>(s.wide) : s.thermal ?
      std::static_pointer_cast<gz::rendering::Camera>(s.thermal) :
      std::static_pointer_cast<gz::rendering::Camera>(s.rays);
    cam->Render();
    // PostRender reads the data back to the CPU: the CPU path, and the reference
    // the GPU path is checked against on its first frame.
    if (mode_ == Mode::kCpu || !s.checked) {
      cam->PostRender();
    }
  }

  template<typename MsgT>
  std::unique_ptr<MsgT> header(const Sensor & s, int64_t sim_ns)
  {
    auto msg = std::make_unique<MsgT>();
    msg->header.stamp.sec = static_cast<int32_t>(sim_ns / 1000000000);
    msg->header.stamp.nanosec = static_cast<uint32_t>(sim_ns % 1000000000);
    msg->header.frame_id = frame_of(s.cfg);
    return msg;
  }

  void publish(Sensor & s, Output & o, int64_t sim_ns)
  {
    rosidl::Buffer<uint8_t> data;
    if (mode_ == Mode::kCpu) {
      data = rosidl::Buffer<uint8_t>();
      data.resize(o.bytes());
      fill_cpu(s, o, data.data());
    } else if (!fill_gpu(s, o, data)) {
      return;  // not complete in time: this frame of the output is not published
    }
    if (o.kind == Kind::kCloudFromRays || o.kind == Kind::kCloudFromDepth ||
      o.kind == Kind::kCloudFromDepthGray)
    {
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
      const uint32_t step = GlPacker::element_bytes(o.kind);
      if (o.kind == Kind::kCloudFromRays) {
        msg->fields = {field("x", 0, PF::FLOAT32), field("y", 4, PF::FLOAT32),
          field("z", 8, PF::FLOAT32), field("intensity", 12, PF::FLOAT32),
          field("ring", 16, PF::UINT16)};
        msg->is_dense = false;
      } else {
        msg->fields = {field("x", 0, PF::FLOAT32), field("y", 4, PF::FLOAT32),
          field("z", 8, PF::FLOAT32), field("rgb", 12, PF::FLOAT32)};
        // Gazebo sets it when every point is finite. The gpu mode does not look at
        // the points (that would be a reduction per frame): false, which is always
        // correct. In practice the sky (+inf) makes it false anyway.
        msg->is_dense = mode_ == Mode::kCpu && all_finite(data.data(), o.bytes() / step, step);
      }
      msg->is_bigendian = false;
      msg->point_step = step;
      msg->row_step = step * o.elements;
      msg->data = std::move(data);
      send<sensor_msgs::msg::PointCloud2>(o, std::move(msg));
    } else {
      auto msg = header<sensor_msgs::msg::Image>(s, sim_ns);
      msg->height = o.rows;
      msg->width = o.elements;
      msg->encoding = o.encoding;
      msg->step = o.elements * GlPacker::element_bytes(o.kind);
      msg->data = std::move(data);
      send<sensor_msgs::msg::Image>(o, std::move(msg));
    }
  }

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
  void publish_scan(Sensor & s, int64_t sim_ns)
  {
    const Output & cloud = s.outputs.front();
    const int count = cloud.elements;
    const int ring = cloud.rows / 2;
    // Range and intensity of each ray of the ring.
    std::vector<float> rays;
    auto from_readback = [&]() {
        std::vector<float> out(static_cast<size_t>(count) * 2, NAN);
        for (int i = 0; i < count; ++i) {
          const size_t idx = (static_cast<size_t>(ring) * count + i) * 3;
          if (idx + 1 < s.rays_frame.size()) {
            out[i * 2] = s.rays_frame[idx];
            out[i * 2 + 1] = s.rays_frame[idx + 1];
          }
        }
        return out;
      };
    if (mode_ == Mode::kCpu) {
      rays = from_readback();
    } else {
      // The point cloud's conversion finds the row order on its first frames (until then
      // the frames are the same with their rows reversed).
      const int row = cloud.order.flipped() ? cloud.rows - 1 - ring : ring;
      rays = GlPacker::read_rays_row(source(s, cloud), row, count);
      if (rays.empty()) {
        throw std::runtime_error(s.cfg.name + ": cannot read the lidar texture back");
      }
    }
    // The ranges of the point cloud's ring: with its noise (computed again here, the
    // same samples), as gz-sensors makes both of the noisy ranges.
    auto add_noise = [&](std::vector<float> & ranges) {
        const auto & g = s.geometry;
        if (!g.noise.on) {
          return;
        }
        for (int i = 0; i < count; ++i) {
          ranges[i * 2] = noisy_range(g.noise, ranges[i * 2],
            static_cast<uint32_t>(ring) * static_cast<uint32_t>(count) + i, g.seed);
        }
      };
    add_noise(rays);
    auto msg = header<sensor_msgs::msg::LaserScan>(s, sim_ns);
    const auto & c = s.cfg;
    msg->angle_min = static_cast<float>(c.min_angle);
    msg->angle_max = static_cast<float>(c.max_angle);
    msg->angle_increment = s.geometry.angle_step;
    // Not in gz::msgs::LaserScan: ros_gz_bridge sets them to 0.
    msg->time_increment = 0.0f;
    msg->scan_time = 0.0f;
    msg->range_min = static_cast<float>(c.near);
    msg->range_max = static_cast<float>(c.far);
    msg->ranges.resize(count);
    msg->intensities.resize(count);
    for (int i = 0; i < count; ++i) {
      // As gz::sensors::Lidar::Clamp (the ray texture is not clamped: SetClamp(false)).
      double r = rays[i * 2];
      if (std::isnan(r)) {
        r = c.far;
      } else if (std::isfinite(r)) {
        r = std::clamp(r, c.near, c.far);
      }
      msg->ranges[i] = static_cast<float>(r);
      msg->intensities[i] = rays[i * 2 + 1];
    }
    if (mode_ == Mode::kGpu && !s.scan_checked && cloud.order.decided()) {
      // Once the point cloud knows its row order, in the frame that told it, which was
      // also read back (PostRender, as every frame until the sensor is checked): compare
      // the ring with it.
      std::vector<float> expected = from_readback();
      add_noise(expected);
      Bytes a(rays.size() * 4), b(expected.size() * 4);
      std::memcpy(a.data(), rays.data(), a.size());
      std::memcpy(b.data(), expected.data(), b.size());
      const size_t differ = mismatches(a, b, true, 1e-5f);
      std::ostringstream m;
      m << c.name << " LaserScan ring " << ring << " (row "
        << (cloud.order.flipped() ? cloud.rows - 1 - ring : ring)
        << " of the texture): first message: " << differ << " of " << rays.size()
        << " floats differ from the CPU readback";
      report_check(differ > 0, m.str());
      s.scan_checked = true;
    }
    s.scan_pub->publish(std::move(msg));
  }

  /// The boxes as ros_gz_bridge converts gz-sensors' messages: a detection per box,
  /// its label as class_id with score 1, and no header of its own.
  void publish_boxes(const Sensor & s, int64_t sim_ns)
  {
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
  }

  /// The message bytes from the CPU readback (camera: read back here).
  void fill_cpu(Sensor & s, const Output & o, uint8_t * out)
  {
    const size_t n = static_cast<size_t>(o.elements) * o.rows;
    switch (o.kind) {
      case Kind::kRgbFromCamera: {
          if (s.wide) {
            // Read back in PostRender, as WideAngleCameraSensor gets it.
            std::memcpy(out, s.image_frame.data(), std::min(o.bytes(), s.image_frame.size()));
            break;
          }
          if (s.segmentation) {
            if (!s.colored_frame) {
              throw std::runtime_error(s.cfg.name + ": no colored map read back");
            }
            std::memcpy(out, s.colored_frame, o.bytes());
            break;
          }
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
      case Kind::kCloudFromDepth:
        // As RgbdCameraSensor (PointCloudUtil::FillMsg): x, y, z as the depth camera
        // gives them, then the color as bytes B, G, R, 0 (the 4th byte is never written).
        for (size_t i = 0; i < n && i * 4 + 3 < s.cloud_frame.size(); ++i) {
          uint8_t * p = out + i * 16;
          std::memcpy(p, &s.cloud_frame[i * 4], 12);
          uint32_t c;
          std::memcpy(&c, &s.cloud_frame[i * 4 + 3], 4);
          put_u32(p + 12, c >> 8);
        }
        break;
      case Kind::kCloudFromDepthGray: {
          // As DepthCameraSensor: x, y, z of the depth camera's points (all four channels
          // are read back, with or without color), and the color of ConvertDepthToImage,
          // in FillMsg's bytes B, G, R (the 4th byte is never written).
          const float * points = s.depth->DepthData();
          if (!points || s.depth_frame.size() < n) {
            throw std::runtime_error(s.cfg.name + ": no depth frame read back");
          }
          float max_depth = 0;
          for (size_t i = 0; i < n; ++i) {
            if (s.depth_frame[i] > max_depth && !std::isinf(s.depth_frame[i])) {
              max_depth = s.depth_frame[i];
            }
          }
          const double factor = 255 / max_depth;
          for (size_t i = 0; i < n; ++i) {
            uint8_t * p = out + i * 16;
            std::memcpy(p, points + i * 4, 12);
            // Gazebo's expression as it is, so that it compiles the same: out of range
            // (+-inf depths) the conversion is undefined; gcc on x86-64 gives 0, and so
            // does the GPU conversion.
            const auto d = static_cast<unsigned char>(255 - (s.depth_frame[i] * factor));
            p[12] = p[13] = p[14] = d;
            p[15] = 0;
          }
          break;
        }
      case Kind::kMono16FromThermal:
        std::memcpy(out, s.thermal_frame.data(), std::min(n, s.thermal_frame.size()) * 2);
        break;
      case Kind::kMono8FromThermal:
        // As ThermalCameraSensor: the frame has the 8-bit values in uint16_t.
        for (size_t i = 0; i < n && i < s.thermal_frame.size(); ++i) {
          out[i] = static_cast<uint8_t>(s.thermal_frame[i]);
        }
        break;
      case Kind::kLabelsFromSegmentation:
        // From the colored map last read back, as SegmentationCameraSensor.
        s.segmentation->LabelMapFromColoredBuffer(out);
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
              float r = s.rays_frame[idx];
              if (g.noise.on) {
                r = noisy_range(g.noise, r,
                  static_cast<uint32_t>(j) * static_cast<uint32_t>(o.elements) + i, g.seed);
              }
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
    if (storage_ == Storage::kCuda) {
      cuda_check(cudaStreamCreateWithFlags(&stream_, cudaStreamNonBlocking), "stream");
    }
#endif
    packer_ready_ = true;
    return true;
  }

  unsigned int source(Sensor & s, const Output & o)
  {
    std::string error;
    if (s.camera) {
      s.camera->PrepareForExternalSampling();
      return s.camera->RenderTextureGLId();
    }
    const unsigned int id = ogre_texture(
      o.source_texture.empty() ? s.source_texture : o.source_texture, error);
    if (!id) {
      throw std::runtime_error(error);
    }
    return id;
  }

  /// A line of the gpu mode's checks against the CPU readback: a warning when they differ.
  static void report_check(bool differ, const std::string & text)
  {
    if (differ) {
      gzwarn << "[gz_sensors_rosidl_buffer] " << text << "\n";
    } else {
      gzmsg << "[gz_sensors_rosidl_buffer] " << text << "\n";
    }
  }

  /// Convert into `dst`. On an output's first frames, find the row order that matches the
  /// CPU readback (first_frame_check.hpp): both orders are compared with it, frame after
  /// frame until one tells them apart (a frame that is the same upside down does not, and
  /// is the same message either way), at most RowOrderCheck::kMaxFrames. The sensor is
  /// read back to the CPU meanwhile (it is not `checked`), and the frame that decides is
  /// the one whose message is checked (check_message).
  void convert(Sensor & s, Output & o, unsigned int src, unsigned int dst)
  {
    auto run = [&](bool flip) {
        std::string error;
        if (!packer_.convert(o.kind, src, o.elements, o.rows, flip, dst, error, s.geometry,
          s.overlay_texture))
        {
          throw std::runtime_error(error);
        }
      };
    if (!o.order.decided()) {
      Bytes expected(o.bytes());
      fill_cpu(s, o, expected.data());
      const bool floats = o.kind == Kind::kCloudFromRays;
      // Rows as in the texture, reversed. The order is told by `evidence`, which takes the
      // sign of a value that is not finite as it is (the z of a ring with no return is
      // +-inf as the ring is over or under the horizon: reversed, it differs); what is
      // said of the frame is `differ`, which does not (see NotFinite). The values whose
      // sign is a rounding are those of both orders, and tip neither.
      size_t evidence[2], differ[2];
      for (bool flip : {false, true}) {
        run(flip);
        const Bytes got = GlPacker::read(dst, o.kind, o.elements, o.rows);
        evidence[flip] = mismatches(got, expected, floats, 1e-5f);
        differ[flip] = mismatches(got, expected, floats, 1e-5f, NotFinite::kAny);
      }
      o.order.add(evidence[0], evidence[1], o.rows);
      std::ostringstream m;
      m << s.cfg.name << " kind " << o.kind << " (" << packer_.source_info(o.kind) << "), ";
      const std::string of = " of " + std::to_string(expected.size() / (floats ? 4 : 1)) +
        (floats ? " floats" : " bytes");
      if (o.order.without_evidence()) {
        m << "no frame in " << o.order.frames() << " told the order of its rows (" << differ[0]
          << of << " differ from the CPU readback, in the texture's order and reversed): "
          << "taking the texture's, and the CPU readback stops";
        report_check(true, m.str());
      } else if (o.order.decided()) {
        m << "frame " << o.order.frames() << ": rows "
          << (o.order.flipped() ? "reversed" : "as in the texture") << ", "
          << differ[o.order.flipped()] << of << " differ from the CPU readback ("
          << differ[!o.order.flipped()] << " in the other order)";
        report_check(differ[o.order.flipped()] > 0, m.str());
      } else if (o.order.frames() == 1) {
        m << "its first frame does not tell the order of its rows (" << differ[0] << of
          << " differ from the CPU readback, in the texture's order and reversed): waiting "
          << "for a frame that does, with the CPU readback, for " << RowOrderCheck::kMaxFrames
          << " frames at most";
        report_check(differ[0] > 0, m.str());
      }
      if (o.order.decided()) {
        reference_[&o] = std::move(expected);
      }
    }
    run(o.order.flipped());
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

  /// Check the bytes of the first message with its rows in order (the frame that told the
  /// order, see convert) against the CPU readback, once. The sensor is `checked`, and no
  /// longer read back to the CPU, when every output's was.
  void check_message(Sensor & s, Output & o, const Bytes & got)
  {
    auto it = reference_.find(&o);
    if (it == reference_.end()) {
      return;
    }
    const bool floats = o.kind == Kind::kCloudFromRays;
    const size_t differ = mismatches(got, it->second, floats, 1e-5f, NotFinite::kAny);
    std::ostringstream m;
    m << s.cfg.name << " kind " << o.kind << ": first message (" << to_string(storage_)
      << " storage): "
      << differ << " of " << it->second.size() / (floats ? 4 : 1)
      << (floats ? " floats" : " bytes") << " differ from the CPU readback";
    report_check(differ > 0, m.str());
    reference_.erase(it);
    bool all = true;
    for (const auto & out : s.outputs) {
      all = all && reference_.count(&out) == 0 && out.order.decided();
    }
    s.checked = all;
  }

  /// Returns false if the data could not be completed in time (qc storage: the GPU did not
  /// finish, see GlPacker::finish): the message is then not to be published. That passes
  /// (a GPU stalled under load, a suspend), so the sensors go on; what cannot be recovered
  /// from throws.
  bool fill_gpu(Sensor & s, Output & o, rosidl::Buffer<uint8_t> & data)
  {
    ensure_gpu();
    const unsigned int src = source(s, o);
    o.source_id = src;
    if (o.kind == Kind::kRgbBoxesFromCamera) {
      update_overlay(s, o);
    }
    const size_t bytes = o.bytes();
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
    if (storage_ == Storage::kCuda) {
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
      return true;
    }
#endif
#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_QC_BUFFER
    if (storage_ == Storage::kQc) {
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
      // anyone can read the message, so an incomplete one is not published.
      std::string wait_error;
      if (!packer_.finish(wait_error)) {
        // Logged the first time and every 100th: a stalled GPU fails every frame.
        if (incomplete_frames_++ % 100 == 0) {
          gzwarn << "[gz_sensors_rosidl_buffer] " << s.cfg.name << ": a frame is not published, "
                 << "its qc buffer is not complete: " << wait_error << " (" << incomplete_frames_
                 << " so far)\n";
        }
        if (reference_.erase(&o)) {
          // Its first frame: the check against the CPU readback is made again, whole,
          // with the next one (the reference is this frame's).
          o.order = RowOrderCheck();
        }
        return false;
      }
      if (reference_.count(&o)) {
        const uint8_t * p = qc_buffer_backend::get_data_ptr(data);
        check_message(s, o, Bytes(p, p + bytes));
      }
      return true;
    }
#endif
    (void)src;
    (void)bytes;
    (void)data;
    throw std::runtime_error(
            std::string("storage '") + to_string(storage_) +
            "' is not available for the gpu mode");
  }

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

GZ_ADD_PLUGIN(
  gz_sensors_rosidl_buffer::RosidlBufferSensors, gz::sim::System,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemConfigure,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemReset,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemPreUpdate,
  gz_sensors_rosidl_buffer::RosidlBufferSensors::ISystemPostUpdate)
