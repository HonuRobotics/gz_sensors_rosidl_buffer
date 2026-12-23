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
// the render event, the sensors rendered and their messages published, with the data read
// back to the CPU.

#include "plugin/rosidl_buffer_sensors.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <span>  // NOLINT(build/include_order): C++20, unknown to cpplint
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Color.hh>
#include <gz/rendering/BoundingBoxCamera.hh>
#include <gz/rendering/Camera.hh>
#include <gz/rendering/DepthCamera.hh>
#include <gz/rendering/GpuRays.hh>
#include <gz/rendering/PixelBuffer.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/SegmentationCamera.hh>
#include <gz/rendering/ThermalCamera.hh>
#include <gz/rendering/WideAngleCamera.hh>

#include "compression/compression.hpp"
#include "plugin/sensor_config.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rendering/first_frame_check.hpp"
#include "rendering/gl_packer.hpp"
#include "rosidl_buffer/buffer.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"

#ifdef GZ_SENSORS_ROSIDL_BUFFER_HAVE_CUDA_BUFFER
#include <cuda_runtime.h>
#endif

namespace gz_sensors_rosidl_buffer
{

namespace
{

/// A value into a message's bytes, which need not be aligned.
void put_u32(uint8_t * dst, uint32_t v) {std::memcpy(dst, &v, 4);}
void put_f32(uint8_t * dst, float v) {std::memcpy(dst, &v, 4);}

/// Whether the x, y, z (first three floats) of every whole point of `step` bytes in
/// `points` are finite.
bool all_finite(std::span<const uint8_t> points, size_t step)
{
  for (size_t at = 0; step >= 12 && at + step <= points.size(); at += step) {
    float xyz[3];
    std::memcpy(xyz, points.data() + at, 12);
    if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2])) {
      return false;
    }
  }
  return true;
}

}  // namespace

void RosidlBufferSensors::on_render()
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
    if (mode_ == Mode::kGpu && !sensors_.empty()) {
      // What every sensor converts with: without it none can, and the plugin stops.
      ensure_gpu();
    }
    // The sensors that the gpu mode could not convert an output of (see below).
    std::vector<size_t> stopped;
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
      // Nobody listens: not rendered, as gz-sensors renders a sensor only while it has
      // connections. A subscriber that comes gets frames from the next period on.
      if (!wanted(*s)) {
        continue;
      }
      // The lidar noise of this frame: new for every frame and sensor, the same in
      // both modes and runs.
      s->geometry.seed = noise_hash(static_cast<uint32_t>(slot)) ^
        noise_hash(static_cast<uint32_t>(i) + 0x9e3779b9u);
      const auto t0 = Clock::now();
      render(*s);
      s->rendered = true;
      if (s->intrinsics_pending) {
        // Rendered once: its camera now has the projection it renders with.
        camera_intrinsics(*s);
        s->intrinsics_pending = false;
      }
      const auto t1 = Clock::now();
      try {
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
      } catch (const std::exception & e) {
        if (mode_ != Mode::kGpu) {
          throw;
        }
        // The gpu mode's conversion of an output: the texture or the buffer it is
        // written into could not be made, imported or registered, or the conversion or
        // the copy failed. It is this sensor's, whose frames would all fail the same:
        // it stops, and the others go on. (What the rendering of a sensor throws is
        // not caught here: the render engine is then in a state nobody knows, and the
        // plugin stops, below.) An output of this frame published before the one that
        // threw is whole; that one, and what comes after it, is not published.
        gzerr << "[gz_sensors_rosidl_buffer] " << s->cfg.name << ": " << e.what()
              << "; the sensor stops, the plugin's other sensors go on\n";
        stopped.push_back(i);
        continue;
      }
      if (s->scan_pub) {
        publish_scan(*s, sim_ns);
      }
      if (s->boxes_pub) {
        publish_boxes(*s, sim_ns);
      }
      if (s->info_pub) {
        // The stamp of the frame's images.
        s->info.header.stamp = stamp_of(sim_ns);
        s->info_pub->publish(s->info);
      }
      const auto t2 = Clock::now();
      timing_[0] += std::chrono::duration<double, std::milli>(t1 - t0).count();
      timing_[1] += std::chrono::duration<double, std::milli>(t2 - t1).count();
      if (++timed_ % 300 == 0 && log_timing_) {
        // With <publish_threads> the raw messages are only posted here: the waits are
        // the render thread's for a publisher still busy with the frame before.
        gzmsg << "[gz_sensors_rosidl_buffer] mean per sensor frame over " << timed_ << ": render "
              << timing_[0] / timed_ << " ms, " << to_string(mode_)
              << (publisher_ ? " convert + post " : " convert + publish ")
              << timing_[1] / timed_ << " ms; " << render_events_ << " render events by sim time "
              << sim_ns * 1e-9 << " s\n";
        if (publisher_) {
          gzmsg << "[gz_sensors_rosidl_buffer] publish threads: " << publisher_->threads()
                << "; the render thread waited for a publish " << publisher_->waits()
                << " times, " << publisher_->wait_ns() * 1e-6 << " ms in all\n";
        }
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
    // As a sensor whose link is gone (above): it is not made again, a model spawned
    // again being other sensors.
    for (auto i = stopped.rbegin(); i != stopped.rend(); ++i) {
      unpublish(*sensors_[*i]);
      destroy(std::move(sensors_[*i]));
      sensors_.erase(sensors_.begin() + static_cast<std::ptrdiff_t>(*i));
    }
  } catch (const std::exception & e) {
    gzerr << "[gz_sensors_rosidl_buffer] " << e.what() << "\n";
    failed_ = true;
    // Nothing is published from here on: no frame is asked for either, also for the
    // sensors of a model spawned later, which are still queued (PostUpdate).
    schedule_.stop();
  }
}

void RosidlBufferSensors::render(Sensor & s)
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

void RosidlBufferSensors::publish(Sensor & s, Output & o, int64_t sim_ns)
{
  rosidl::Buffer<uint8_t> data;
  if (mode_ == Mode::kCpu) {
    data = rosidl::Buffer<uint8_t>();
    data.resize(o.bytes());
    fill_cpu(s, o, data.data());
  } else if (!fill_gpu(s, o, data)) {
    return;  // not complete in time: this frame of the output is not published
  }
  if (is_cloud(o.kind)) {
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
      msg->is_dense = mode_ == Mode::kCpu && all_finite({data.data(), o.bytes()}, step);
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

void RosidlBufferSensors::publish_scan(Sensor & s, int64_t sim_ns)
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

void RosidlBufferSensors::publish_boxes(const Sensor & s, int64_t sim_ns)
{
  // A message of `msg`'s type with a detection per box, whose bbox `fill` sets.
  auto send = [&](auto msg, auto && fill) {
      using MsgT = typename decltype(msg)::element_type;
      msg->detections.resize(s.boxes.size());
      for (size_t i = 0; i < s.boxes.size(); ++i) {
        const auto & box = s.boxes[i];
        auto & d = msg->detections[i];
        d.results.resize(1);
        d.results[0].hypothesis.class_id = std::to_string(box.Label());
        d.results[0].hypothesis.score = 1.0;
        fill(box, d.bbox);
      }
      std::static_pointer_cast<rclcpp::Publisher<MsgT>>(s.boxes_pub)->publish(std::move(msg));
    };
  if (s.cfg.box_type == gz::rendering::BoundingBoxType::BBT_BOX3D) {
    send(header<vision_msgs::msg::Detection3DArray>(s, sim_ns),
      [](const gz::rendering::BoundingBox & box, vision_msgs::msg::BoundingBox3D & bbox) {
        bbox.center.position.x = box.Center().X();
        bbox.center.position.y = box.Center().Y();
        bbox.center.position.z = box.Center().Z();
        bbox.center.orientation.x = box.Orientation().X();
        bbox.center.orientation.y = box.Orientation().Y();
        bbox.center.orientation.z = box.Orientation().Z();
        bbox.center.orientation.w = box.Orientation().W();
        bbox.size.x = box.Size().X();
        bbox.size.y = box.Size().Y();
        bbox.size.z = box.Size().Z();
      });
  } else {
    send(header<vision_msgs::msg::Detection2DArray>(s, sim_ns),
      [](const gz::rendering::BoundingBox & box, vision_msgs::msg::BoundingBox2D & bbox) {
        // Through the corners, as gz-sensors sends them and ros_gz_bridge takes them.
        const auto min = box.Center() - box.Size() * 0.5;
        const auto max = box.Center() + box.Size() * 0.5;
        bbox.center.position.x = (min.X() + max.X()) / 2;
        bbox.center.position.y = (min.Y() + max.Y()) / 2;
        bbox.size_x = max.X() - min.X();
        bbox.size_y = max.Y() - min.Y();
      });
  }
}

void RosidlBufferSensors::fill_cpu(Sensor & s, const Output & o, uint8_t * out)
{
  const size_t n = static_cast<size_t>(o.elements) * o.rows;
  // The camera's image, read back here.
  auto copy_camera = [&]() {
      gz::rendering::PixelBuffer buffer(
        o.elements, o.rows, gz::rendering::PF_R8G8B8, out, o.bytes());
      if (!s.camera->CopyTo(buffer)) {
        throw std::runtime_error("CopyTo failed");
      }
    };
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
        copy_camera();
        break;
      }
    case Kind::kRgbBoxesFromCamera: {
        copy_camera();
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

bool RosidlBufferSensors::always_wanted(const Sensor & s) const
{
  // Not the gpu mode's check of its outputs, which can take up to 300 frames of a scene
  // the same upside down: it is made on the frames published, once someone listens.
  return always_render_ || !s.rendered || s.intrinsics_pending;
}

bool RosidlBufferSensors::wanted(const Sensor & s) const
{
  return always_wanted(s) || (s.listened && s.listened());
}

RenderSchedule::Wanted RosidlBufferSensors::listened_to(const Sensor & s)
{
  std::vector<std::weak_ptr<rclcpp::PublisherBase>> pubs;
  std::vector<std::weak_ptr<compression::Channel>> channels;
  for (const auto & o : s.outputs) {
    if (o.pub) {
      pubs.push_back(o.pub);
    }
    if (o.compressed) {
      channels.push_back(o.compressed);
    }
  }
  const rclcpp::PublisherBase::SharedPtr others[] = {s.scan_pub, s.boxes_pub, s.info_pub};
  for (const auto & pub : others) {
    if (pub) {
      pubs.push_back(pub);
    }
  }
  return [pubs = std::move(pubs), channels = std::move(channels)]() {
           for (const auto & weak : pubs) {
             const auto pub = weak.lock();
             if (pub && pub->get_subscription_count() > 0) {
               return true;
             }
           }
           for (const auto & weak : channels) {
             const auto channel = weak.lock();
             if (channel && channel->wanted()) {
               return true;
             }
           }
           return false;
         };
}

}  // namespace gz_sensors_rosidl_buffer
