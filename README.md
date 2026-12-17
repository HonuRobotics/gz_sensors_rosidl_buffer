# gz_sensors_rosidl_buffer

Gazebo sensors that publish in ROS 2 with [`rosidl::Buffer`](https://github.com/ros2/rosidl_buffer_backends),
straight from Gazebo's render thread: no gz-transport, no `ros_gz_bridge`. In the `gpu`
mode the images and point clouds are converted into message bytes on the GPU and stay in
accelerator memory (`cuda_buffer` on NVIDIA, `qc_buffer` on Qualcomm): a subscriber on the
same accelerator, a neural network for instance, reads them in place, and no frame goes
through the CPU.

![Three paths of a sensor frame from Gazebo to a ROS 2 subscriber](docs/paths.svg)

| Package | What it is |
|---|---|
| `gz_sensors_rosidl_buffer` | The Gazebo system `gz_sensors_rosidl_buffer::RosidlBufferSensors` |
| `gz_sensors_rosidl_buffer_examples` | A world with a camera, an RGB-D and a depth camera and a lidar, and its launch file |
| `gz_sensors_rosidl_buffer_examples` | A world with a camera, an RGB-D camera, a 3D lidar and a 2D lidar, and its launch file |
| `gz_sensors_rosidl_buffer_examples` | A world with a camera, an RGB-D camera, a wide angle camera and a lidar, and its launch file |
| `gz_sensors_rosidl_buffer_examples` | A world with a camera, an RGB-D camera, a lidar and a thermal camera, and its launch file |
| `gz_sensors_rosidl_buffer_examples` | A world with a camera, an RGB-D camera, a segmentation camera and a lidar, and its launch file |
| `gz_sensors_rosidl_buffer_examples` | A world with a camera, an RGB-D camera, a bounding box camera and a lidar, and its launch file |
| `gz_sensors_rosidl_buffer_tools` | A probe for measuring sensor plugins: the simulation clock against the wall clock, and the cost of a render event subscriber |

Contents: [Sensors and messages](#sensors-and-messages) · [Modes](#modes) · [Build](#build) ·
[Run the example](#run-the-example) · [Use it in a world](#use-it-in-a-world) ·
[Measure](#measure) · [Troubleshooting](#troubleshooting)

## Sensors and messages

The data and layouts are those of Gazebo's own sensors and `ros_gz_bridge`, so a node that
uses them works unchanged:

| SDF element | Topics | Message |
|---|---|---|
| `<camera>` | `/<name>/image` | `sensor_msgs/Image`, `rgb8` |
| `<rgbd_camera>` | `/<name>/image`, `/<name>/depth` | `sensor_msgs/Image`, `rgb8` and `32FC1` |
| `<depth_camera>` | `/<name>/depth` | `sensor_msgs/Image`, `32FC1` |
| `<wide_angle_camera>` | `/<name>/image` | `sensor_msgs/Image`, `rgb8` |
| | `/<name>/points` | `sensor_msgs/PointCloud2`: x, y, z, rgb, organized (width x height) |
| `<segmentation_camera>` | `/<name>/colored_map`, `/<name>/labels_map` | `sensor_msgs/Image`, `rgb8` |
| `<bounding_box_camera>` | `/<name>/image`, `/<name>/boxes` | `sensor_msgs/Image`, `rgb8`, with the boxes drawn in green; `vision_msgs/Detection2DArray` (`<box_type>` `2d`, `full_2d`) or `Detection3DArray` (`3d`) |
| `<lidar>` | `/<name>/points` | `sensor_msgs/PointCloud2`: x, y, z, intensity, ring |
| `<lidar>` with `<laser_scan>true</laser_scan>` | also `/<name>/scan` (`<scan_topic>`) | `sensor_msgs/LaserScan` |

The LaserScan is the one `ros_gz_bridge` makes of a Gazebo `gpu_lidar`: the middle ring
(`vertical_samples / 2`, the only one of a 2D lidar), `range_min`/`range_max` from
`<near>`/`<far>`, ranges clamped as Gazebo does (into `[near, far]`; no return within
`<far>` stays `+inf`; NaN becomes `range_max`), `time_increment` and `scan_time` 0. Its
`ranges` and `intensities` are `float32[]`, not `rosidl::Buffer`s, so they are always in
CPU memory: in the `gpu` mode that ring alone is read back from the GPU (8 bytes a ray:
5.8 kB a frame for 720 rays), while the lidar's point cloud stays on the GPU.

A depth camera renders depth alone, skipping the color passes an RGB-D camera renders. It
publishes no point cloud: Gazebo's depth camera also has `<topic>/points`, but its color is the
depth as gray, scaled by each frame's farthest point, and making it turns the color passes on.

An RGB-D camera's point cloud is the one of Gazebo's RGB-D camera: 16-byte points, `x`, `y`,
`z` and `rgb` (`FLOAT32`; the color in bytes B, G, R, 0, as PCL and RViz read it), one
per pixel in image order; points beyond `<far>` (the sky) are `+inf`, nearer than `<near>`
`-inf`. It is 16 bytes a pixel (14.7 MB a frame at 1280 x 720), so, as in Gazebo, it is
converted and published only while it has subscribers; `<points>false</points>` in the
`<rgbd_camera>` removes the topic. `is_dense` is computed in the `cpu` mode, as Gazebo
does, and always `false` in the `gpu` mode (the points are never looked at on the CPU).
| `<thermal_camera>` | `/<name>/image` | `sensor_msgs/Image`, `mono16` (`<format>L8</format>`: `mono8`) |

A thermal camera's pixels are temperatures in Kelvin divided by `<resolution>`: with the
default `mono16` and 0.01, Kelvin x 100 (288.15 K is 28815); with `L8` the resolution is
at least 1 K (3 by default: 0 to 765 K). As in Gazebo, an object has a temperature when its
visual has gz-sim's Thermal system, and everything else is at the ambient temperature of
the world's `<atmosphere>` (288.15 K by default), varying with distance by the
atmosphere's gradient:

```xml
<visual name="v">
  <geometry>...</geometry>
  <plugin filename="gz-sim-thermal-system" name="gz::sim::systems::Thermal">
    <temperature>310</temperature>
  </plugin>
</visual>
```

Gazebo renders an object's temperature through an 8-bit color first, so it is quantized
to steps of 1/255 of the camera's range (about 2.6 K with `mono16` and 0.01: 310 K reads
as 310.97 K); the plugin publishes exactly what Gazebo's thermal sensor does.

A segmentation camera (`<segmentation_type>` `semantic` or `panoptic`) colors each item by
its label, from Gazebo's Label system (`gz-sim-label-system`, `<label>` 0 to 255, in a
model or a visual). In the labels map a semantic pixel is the label in R, G and B; a
panoptic pixel is the instance (R low byte, G high byte; the models of a label are its
instances) and the label (B). Unlabeled items and the background are 0.

A sensor with a `<parent>` link moves with it, and its pose is published in `/tf_static`
(from the link to the sensor, the `frame_id` of its messages).

A wide angle camera is Gazebo's `wide_angle_camera`: it renders the six faces of a cube map
(`<env_texture_size>` pixels each) and projects them through its `<lens>` (`type`
`gnomonical`, `stereographic` (the default), `equidistant`, `equisolid_angle`,
`orthographic`, or `custom` with `c1`, `c2`, `c3`, `f`, `fun`; `scale_to_hfov`,
`cutoff_angle`), so `<horizontal_fov>` can be over 180 degrees; beyond `cutoff_angle` from
the axis the image is black. It costs about six cameras' renders per frame. Unlike
gz-sensors, the plugin also applies `scale_to_hfov`, `cutoff_angle` and
`env_texture_size` (gz-sensors leaves gz-rendering's defaults: `true`, pi/2 and 512).
The bounding box camera is Gazebo's `boundingbox_camera` sensor: the boxes of the objects
that have a label, given by gz-sim's Label system
(`<plugin filename="gz-sim-label-system" name="gz::sim::systems::Label"><label>1</label></plugin>`
in the model). A detection has the label as `class_id`, with score 1, as `ros_gz_bridge`
gives them: 2D boxes in pixels; 3D boxes in the camera's view frame (x right, y up, z
backwards), as gz-rendering computes them. gz-rendering computes the boxes on the CPU, from a
read back of a labels image, so in both modes they are published from CPU memory; in the
`gpu` mode the image stays on the GPU, its boxes drawn by the conversion. It needs
`vision_msgs` when the plugin is built (rosdep installs it); a plugin built without it
logs an error for a `<bounding_box_camera>` and leaves it out.

## Modes

- `cpu`: each frame is read back to the CPU, as Gazebo's sensors do, and published in CPU
  `rosidl::Buffer`s.
- `gpu`: each frame is converted on the GPU into `cuda_buffer` or `qc_buffer` storage
  (`<storage>`). The first frame of each sensor is checked against a CPU read back. With
  `qc_buffer` each row of a message must be a multiple of 64 bytes (the storage is imported
  into GL as a dma-buf): camera widths that are multiples of 64 pixels (16 for a depth
  camera), lidars with a multiple of 8 samples.
  (`<storage>`); a LaserScan, which has no `rosidl::Buffer`, is read back (one ring). The
  first frame of each sensor is checked against a CPU read back. With `qc_buffer` each row
  of a message must be a multiple of 64 bytes (the storage is imported into GL as a
  dma-buf): camera widths that are multiples of 64 pixels, lidars with a multiple of 8
  samples.
  into GL as a dma-buf): camera widths that are multiples of 64 pixels (the point
  clouds of RGB-D cameras then fit too), lidars with a
  multiple of 8 samples.
  into GL as a dma-buf): camera widths that are multiples of 64 pixels (32 for a `mono16`
  thermal camera), lidars with a multiple of 8 samples.

  A segmentation camera renders twice in the `gpu` mode: gz-rendering makes the labels map
  from the colored map on the CPU, so a second camera renders the labels map for the GPU
  to convert. Both are drawn in flat colors, without lights.

What the `gpu` mode does with each frame, in Gazebo's render thread:

![The gpu mode, for each frame, in Gazebo's render thread](docs/gpu_mode.svg)

## Build

### Requirements

- ROS 2 Rolling (where `rosidl::Buffer` is), on Ubuntu, with its Gazebo vendor packages
  (`gz_sim_vendor`, `gz_rendering_vendor`, ...) and `vision_msgs` (for the bounding box
  camera; without it the plugin is built without that sensor). rosdep installs them.
- For the `gpu` mode, at least one accelerator storage from
  [rosidl_buffer_backends](https://github.com/ros2/rosidl_buffer_backends):
  - `cuda_buffer`, for NVIDIA GPUs: also the CUDA toolkit (`nvcc`, `cudart`);
  - `qc_buffer`, for Qualcomm platforms: see its README for what it needs.

  Without either, the plugin builds with the `cpu` mode only.

### With the cpu mode only

```bash
source /opt/ros/rolling/setup.bash
mkdir -p ~/ws/src && cd ~/ws/src
git clone https://github.com/HonuRobotics/gz_sensors_rosidl_buffer.git
cd ~/ws
rosdep update
rosdep install -y --from-paths src --ignore-src
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### With the gpu mode

Add the storage backends to the workspace before building (`vcs` is in
`python3-vcstool`), and say which storage to build with: then colcon builds it before the
plugin, and CMake stops if it is missing.

```bash
cd ~/ws/src
vcs import < gz_sensors_rosidl_buffer/gz_sensors_rosidl_buffer.repos
cd ~/ws
rosdep install -y --from-paths src --ignore-src
export GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA=1   # NVIDIA: cuda_buffer
# export GZ_SENSORS_ROSIDL_BUFFER_WITH_QC=1   # Qualcomm: qc_buffer (see below)
colcon build --packages-up-to gz_sensors_rosidl_buffer_examples \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

Without these variables colcon does not know that the plugin needs the storages, can
build it first, and the plugin is then built with the `cpu` mode only.

The configure step says what it found, in a line `gpu mode storages: cuda_buffer ...,
qc_buffer ...` of `colcon build --event-handlers console_direct+`.

**qc_buffer:** the `qc` storage needs qc_buffer's block mapping (`get_block_mapping`,
`get_block_identity`), which is not yet in `ros2/rosidl_buffer_backends` `main`
([ros2/rosidl_buffer_backends#50](https://github.com/ros2/rosidl_buffer_backends/pull/50)).
With `main` the plugin is built without the `qc` storage (and stops, if
`GZ_SENSORS_ROSIDL_BUFFER_WITH_QC=1`). To use it, check out that branch in the workspace:

```bash
cd ~/ws/src/rosidl_buffer_backends
git fetch origin ahcorde/rolling/executorch_conversions_qc
git checkout FETCH_HEAD
```

### Tests

```bash
colcon test --packages-select gz_sensors_rosidl_buffer
colcon test-result --verbose
```

The test loads the system and checks its interfaces; it needs no GPU.

## Run the example

Source the workspace first: it puts the plugin on `GZ_SIM_SYSTEM_PLUGIN_PATH`, where
Gazebo looks for systems.

```bash
source ~/ws/install/setup.bash
```

The example world has a camera (1280 x 720), an RGB-D camera and a depth camera (640 x 480)
and a lidar (1800 x 16) on a rig, looking at a few shapes, all at 30 Hz.
The example world has a camera (1280 x 720), an RGB-D camera (640 x 480), a lidar
(1800 x 16) and a 2D lidar with a LaserScan (720 rays over 270 degrees) on a rig, looking
The example world has a camera (1280 x 720), an RGB-D camera (640 x 480), a wide angle
camera (640 x 640, equidistant lens, 195 degrees) and a lidar (1800 x 16) on a rig, looking
at a few shapes, all at 30 Hz.
The example world has a camera (1280 x 720), an RGB-D camera (640 x 480), a lidar
(1800 x 16) and a thermal camera (320 x 240) on a rig, looking at a few warm shapes, all at
30 Hz.
The example world has a camera (1280 x 720), an RGB-D camera (640 x 480), a semantic
segmentation camera (640 x 480) and a lidar (1800 x 16) on a rig, looking at a few shapes
with labels 10, 20 and 30, all at 30 Hz.
The example world has a camera (1280 x 720), an RGB-D camera (640 x 480), a bounding box
camera (640 x 480, 2D boxes) and a lidar (1800 x 16) on a rig, looking at a few shapes with
labels, all at 30 Hz.

```bash
# cpu mode, with Gazebo's window
ros2 launch gz_sensors_rosidl_buffer_examples sensors.launch.py mode:=cpu

# gpu mode with cuda_buffer, and RViz showing the images and the point clouds
ros2 launch gz_sensors_rosidl_buffer_examples sensors.launch.py mode:=gpu storage:=cuda rviz:=true

# gpu mode with cuda_buffer, without a window (server only, headless rendering)
ros2 launch gz_sensors_rosidl_buffer_examples sensors.launch.py mode:=gpu storage:=cuda headless:=true

# gpu mode with qc_buffer
ros2 launch gz_sensors_rosidl_buffer_examples sensors.launch.py mode:=gpu storage:=qc headless:=true
```

| Argument | Values | Default |
|---|---|---|
| `mode` | `cpu`, `gpu` | `cpu` |
| `storage` | `cuda`, `qc` (gpu mode) | `cuda` |
| `headless` | `true`: only the server, rendering without a display | `false` |
| `rviz` | `true`: RViz with the four images and the point cloud (`rviz/sensors.rviz`) | `false` |
| `rviz` | `true`: RViz with the three images, the point cloud and the laser scan (`rviz/sensors.rviz`) | `false` |
| `rviz` | `true`: RViz with the three images and the two point clouds (`rviz/sensors.rviz`) | `false` |
| `rviz` | `true`: RViz with the images, the colored map and the point cloud (`rviz/sensors.rviz`) | `false` |

In another terminal (sourced the same way):

```bash
ros2 topic list                       # /camera/image /rgbd/image /rgbd/depth /depth/depth /lidar/points
ros2 topic list                       # /camera/image /rgbd/image /rgbd/depth /lidar/points
                                      # /laser/points /laser/scan
ros2 topic list                       # /camera/image /rgbd/image /rgbd/depth /fisheye/image /lidar/points
ros2 topic list                       # /camera/image /rgbd/image /rgbd/depth /rgbd/points /lidar/points
ros2 topic list    # /camera/image /rgbd/image /rgbd/depth /lidar/points /thermal/image
                                      # /segmentation/colored_map /segmentation/labels_map
ros2 topic list                       # /camera/image /rgbd/image /rgbd/depth /boxes/image /boxes/boxes /lidar/points
ros2 topic hz /camera/image           # about 30 Hz
ros2 topic echo --once /lidar/points --field fields
ros2 topic echo --once /boxes/boxes   # a detection per labelled shape in view
ros2 run tf2_ros tf2_echo link lidar  # the sensors' poses on /tf_static
rviz2 -d $(ros2 pkg prefix gz_sensors_rosidl_buffer_examples)/share/gz_sensors_rosidl_buffer_examples/rviz/sensors.rviz
```

![The example in RViz: the camera, the RGB-D camera's color and depth images, and the lidar's point cloud](docs/rviz.png)

In the `gpu` mode the messages stay in GPU memory: a subscriber that does not take that
storage, such as `ros2 topic` or RViz, gets a copy in CPU memory from the backend. A node
that takes it (for instance through `cuda_buffer`) reads the data where it is.

In the `gpu` mode Gazebo logs, for each sensor, whether its first message matches a CPU
read back of the same frame:

```
[gz_sensors_rosidl_buffer] camera kind 0: first message (cuda storage): 0 of 2764800 bytes differ from the CPU readback
```

The check compares the GPU conversion with a CPU read back of the same render, so it
cannot see a frame rendered wrong. One such case: Gazebo's own RGB-D camera has a black
first color frame, because it asks for the colors between the depth camera's PreRender and
Render (fixed by gz-rendering pull request 1492). This plugin asks for them when it creates
the camera, so its first image and point cloud have their colors without that fix.

## Use it in a world

Add the system to the world, after Gazebo's Sensors system (its sensors render in that
system's render event):

```xml
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
<plugin filename="gz_sensors_rosidl_buffer-system"
        name="gz_sensors_rosidl_buffer::RosidlBufferSensors">
  <mode>gpu</mode>
  <storage>cuda</storage>
  <rate>30</rate>
  <camera name="cam0">
    <parent>robot::base_link</parent>
    <pose>0 0 0.5 0 0.1 0</pose>
    <width>1280</width><height>720</height>
    <horizontal_fov>1.5</horizontal_fov><near>0.1</near><far>30</far>
  </camera>
</plugin>
```

All the elements are described at the top of
[`rosidl_buffer_sensors.cpp`](gz_sensors_rosidl_buffer/src/rosidl_buffer_sensors.cpp), and
[`sensors.sdf.in`](gz_sensors_rosidl_buffer_examples/worlds/sensors.sdf.in) uses each kind
of sensor. `<log_timing>true</log_timing>` logs the mean render and publish times every
300 frames.

If gz-sim can render on demand (gz-sim pull request 4405), the system asks for the frames
its sensors need and the scene is not rendered at every simulation step.

## Measure

`gz_sensors_rosidl_buffer_tools` has a system for measurements, kept out of the sensor
plugin:

```xml
<plugin filename="gz_sensors_rosidl_buffer_tools-probe" name="gz_sensors_rosidl_buffer_tools::Probe">
  <clock_csv>/tmp/clock.csv</clock_csv>   <!-- sim time -> wall time, at every step -->
  <hook_render>true</hook_render>         <!-- subscribe to the render event and do nothing -->
</plugin>
```

- `<clock_csv>` writes `sim_ns,wall_ns` at every step: with the `stamp` of a message
  (sim time) it gives the wall time the simulation reached it, and so the latency of a
  frame to its subscriber.
- `<hook_render>` subscribes to the render event, as `gz_sensors_rosidl_buffer` does,
  without publishing anything: the cost of the subscription alone (with it the Sensors
  system updates the scene at every step).

## Real time factor

How much each path slows the simulation down, with 1 to 16 sensors of a kind in an empty
world, and in a packing cell (a warehouse with a belt, an arm, products and 3 cameras).
The simulation steps at 1 ms and runs as fast as it can up to real time: a real time factor
of 1.00 means the sensors cost nothing to the simulation.

![What each column measures: the render thread over one camera period](docs/columns.svg)

| Column | Gazebo | Frames reach ROS 2 through | Render thread runs |
|---|---|---|---|
| **bridge** | stock | Gazebo sensors, gz-transport and `ros_gz_bridge` | when a sensor is due |
| **hook alone** | stock | the same, plus a system on the Render event that does nothing (`<hook_render>` of the probe) | at every physics step |
| **cpu** | stock | this plugin, `cpu` mode | at every physics step |
| **gpu** | stock | this plugin, `gpu` mode (`cuda_buffer`) | at every physics step |
| **cpu, on demand** | with gz-sim PR 4405 | this plugin, `cpu` mode | when a sensor is due |
| **gpu, on demand** | with gz-sim PR 4405 | this plugin, `gpu` mode (`cuda_buffer`) | when a sensor is due |

"hook alone" separates the two costs of stock Gazebo: it drops as the `cpu` mode does, so
that drop comes from the render thread running at every step, not from the frames. With on
demand rendering only the cost of the frames is left: reading them back to the CPU for
`cpu`, almost nothing for `gpu`.

Measured on a workstation (NVIDIA RTX 3080, Intel i7-12700K), gz-sim 11.0.0~pre3, Fast
DDS with shared memory. A ROS 2 node subscribes to every topic; all messages were
delivered in every run. Each sensor count is one run of 20 s (about ±0.05); the packing
cell is the mean of 3 runs of 30 s.

**Cameras, 1280x720 at 30 Hz**

| Cameras | bridge | hook alone | cpu | gpu | cpu, on demand | gpu, on demand |
|---|---|---|---|---|---|---|
| 1 | 0.99 | 0.92 | 0.89 | 0.99 | 1.00 | 1.00 |
| 2 | 0.99 | 0.81 | 0.79 | 0.97 | 1.00 | 1.00 |
| 4 | 0.99 | 0.65 | 0.64 | 0.88 | 1.00 | 1.00 |
| 8 | 0.92 | 0.50 | 0.48 | 0.77 | 0.98 | 1.00 |
| 16 | 0.48 | 0.34 | 0.32 | 0.63 | 0.59 | 1.00 |

**RGB-D cameras, 640x480 at 30 Hz** (image and depth)

| RGB-D cameras | bridge | cpu | gpu | cpu, on demand | gpu, on demand |
|---|---|---|---|---|---|
| 1 | 1.00 | 0.88 | 1.00 | 1.00 | 1.00 |
| 2 | 1.00 | 0.77 | 1.00 | 1.00 | 1.00 |
| 4 | 1.00 | 0.61 | 0.94 | 1.00 | 1.00 |
| 8 | 0.77 | 0.43 | 0.85 | 0.86 | 1.00 |
| 16 | 0.37 | 0.28 | 0.72 | 0.44 | 1.00 |

**Lidars, 16x1800 rays at 10 Hz**

| Lidars | bridge | cpu | gpu | cpu, on demand | gpu, on demand |
|---|---|---|---|---|---|
| 1 | 1.00 | 0.99 | 1.00 | 1.00 | 1.00 |
| 2 | 1.00 | 0.98 | 1.00 | 1.00 | 1.00 |
| 4 | 1.00 | 0.94 | 1.00 | 1.00 | 1.00 |
| 8 | 1.00 | 0.89 | 1.00 | 1.00 | 1.00 |
| 16 | 1.00 | 0.78 | 0.96 | 1.00 | 1.00 |

**Packing cell, 3 cameras 640x480 at 30 Hz**

| | bridge | cpu | gpu | cpu, on demand | gpu, on demand |
|---|---|---|---|---|---|
| Real time factor | 1.00 | 0.78 | 0.98 | 1.00 | 1.00 |
| CPU cores (Gazebo + bridge) | 0.94 | 0.73 | 0.69 | 0.86 | 0.63 |

CPU cores used by Gazebo (and the bridge, for bridge), at 16 sensors:

| 16 of | bridge | hook alone | cpu | gpu | cpu, on demand | gpu, on demand |
|---|---|---|---|---|---|---|
| Cameras | 1.76 | 1.20 | 0.79 | 0.62 | 1.13 | 0.89 |
| RGB-D cameras | 1.54 | | 0.83 | 0.69 | 1.10 | 0.81 |
| Lidars | 0.55 | | 0.43 | 0.35 | 0.49 | 0.29 |

## Troubleshooting

- **`Failed to load system plugin: ... gz_sensors_rosidl_buffer-system`**: the workspace is
  not sourced in that terminal (`source ~/ws/install/setup.bash`).
- **No topics**: the Sensors system is missing from the world, or comes after this
  system.
- **`storage '...' is not available for the gpu mode`** (nothing is published, RViz shows
  no images): this build has no such storage (the message lists the ones it has). Most
  often the plugin was built before the storage: set `GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA=1`
  (or `_WITH_QC=1`) and rebuild it with
  `colcon build --packages-select gz_sensors_rosidl_buffer --cmake-force-configure`. Or use
  the `cpu` mode.
- **`qc` storage, a sensor refused with "a row must be a multiple of 64 bytes"**: use a
  camera width that is a multiple of 64 pixels (16 for a depth camera), or a lidar with a
  multiple of 8 samples.
  camera width that is a multiple of 64 pixels (32 for a `mono16` thermal camera), or a
  lidar with a multiple of 8 samples.
- **A thermal image all at the ambient temperature**: the objects have no temperature: add
  gz-sim's Thermal system to their visuals (see [Sensors and messages](#sensors-and-messages)).

## Status

Experimental, as `rosidl::Buffer` and its storage backends are. The `gpu` mode is tested
with `cuda_buffer` and with `qc_buffer`, with Gazebo built from the Rolling vendor packages.

## License

[Apache 2.0](LICENSE).
