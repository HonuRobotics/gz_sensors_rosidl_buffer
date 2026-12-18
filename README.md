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
| `gz_sensors_rosidl_buffer_examples` | A world with every kind of sensor on a rig, one with them as SDF `<sensor>`s of a robot, a launch file and an RViz config |
| `gz_sensors_rosidl_buffer_tools` | A probe for measuring sensor plugins: the simulation clock against the wall clock, and the cost of a render event subscriber |

Contents: [Sensors and messages](#sensors-and-messages) · [Modes](#modes) · [Build](#build) ·
[Run the example](#run-the-example) · [Use it in a world](#use-it-in-a-world) ·
[Use the SDF sensors of a world/robot](#use-the-sdf-sensors-of-a-worldrobot) · [Measure](#measure) · [Real time factor](#real-time-factor) ·
[Troubleshooting](#troubleshooting)

## Sensors and messages

The data and layouts are those of Gazebo's own sensors and `ros_gz_bridge`, so a node that
uses them works unchanged. Each sensor is an element inside the plugin's `<plugin>`; its
name is the `frame_id` of its messages. The plugin can also take the standard SDF
`<sensor>`s of a world or a robot (`<sdf_sensors>`, the second column): see
[Use the SDF sensors of a world/robot](#use-the-sdf-sensors-of-a-worldrobot).

| Plugin element | SDF `<sensor type>` | Topics | Message | In the `gpu` mode | Compressed (`<compression>`) |
|---|---|---|---|---|---|
| `<camera>` | `camera` | `/<name>/image` | `sensor_msgs/Image` `rgb8` | stays on the GPU | `<topic>/compressed` (JPEG) |
| `<rgbd_camera>` | `rgbd_camera`, `rgbd` | `/<name>/image`, `/<name>/depth`, `/<name>/points` (while subscribed; `<points>`) | `sensor_msgs/Image` `rgb8` and `32FC1`; `sensor_msgs/PointCloud2` x, y, z, rgb | stays on the GPU | the image: `/<name>/image/compressed` (JPEG); not the depth |
| `<depth_camera>` | `depth_camera`, `depth` | `/<name>/depth`, `/<name>/points` (while subscribed; `<points>`) | `sensor_msgs/Image` `32FC1`; `sensor_msgs/PointCloud2` x, y, z, rgb (the depth as gray) | stays on the GPU | none (`32FC1`) |
| `<wide_angle_camera>` | `wideanglecamera` | `/<name>/image` | `sensor_msgs/Image` `rgb8` | stays on the GPU | `<topic>/compressed` (JPEG) |
| `<thermal_camera>` | `thermal_camera`, `thermal` | `/<name>/image` | `sensor_msgs/Image` `mono16` (`<format>L8</format>`: `mono8`) | stays on the GPU | `<topic>/compressed` (PNG; `mono8`: JPEG or PNG) |
| `<segmentation_camera>` | `segmentation_camera`, `segmentation` | `/<name>/colored_map`, `/<name>/labels_map` | `sensor_msgs/Image` `rgb8` | stays on the GPU (renders twice) | both, `/compressed` (the labels map always PNG) |
| `<bounding_box_camera>` | `boundingbox_camera` | `/<name>/image`, `/<name>/boxes` | `sensor_msgs/Image` `rgb8`, boxes drawn; `vision_msgs/Detection2DArray` or `Detection3DArray` | the image stays on the GPU; the boxes come from the CPU | the image: `/<name>/image/compressed` (JPEG) |
| `<lidar>` | `gpu_lidar`, `gpu_ray` | `/<name>/points` | `sensor_msgs/PointCloud2` x, y, z, intensity, ring | stays on the GPU | |
| `<lidar>` with `<laser_scan>true</laser_scan>` | `gpu_lidar` (2D or its middle ring) | also `/<name>/scan` | `sensor_msgs/LaserScan` | one ring read back (no `rosidl::Buffer` in the message) | |
| every camera (all but `<lidar>`) | its `camera_info` | also `/<name>/camera_info` (segmentation: `<topic>/camera_info`; `<camera_info_topic>`) | `sensor_msgs/CameraInfo` | from the CPU (no `rosidl::Buffer` in the message) | |

Only `uint8[]` fields are `rosidl::Buffer`s: those of `Image` and `PointCloud2` can stay in
GPU memory; `LaserScan` (`float32[]`), `CameraInfo` and the `vision_msgs` boxes are always
in CPU memory.

A sensor with a `<parent>` link moves with it, and its pose is published in `/tf_static`
(from the link to the sensor, the `frame_id` of its messages).

### RGB-D camera

Its point cloud is the one of Gazebo's RGB-D camera: 16-byte points, `x`, `y`, `z` and
`rgb` (`FLOAT32`; the color in bytes B, G, R, 0, as PCL and RViz read it), one per pixel in
image order; points beyond `<far>` (the sky) are `+inf`, nearer than `<near>` `-inf`. It is
16 bytes a pixel (14.7 MB a frame at 1280 x 720), so, as in Gazebo, it is converted and
published only while it has subscribers; `<points>false</points>` removes the topic.
`is_dense` is computed in the `cpu` mode, as Gazebo does, and always `false` in the `gpu`
mode (the points are never looked at on the CPU).

### Depth camera

It renders depth alone, skipping the color passes an RGB-D camera renders. Its point
cloud, `/<name>/points`, is the one of Gazebo's depth camera (`<topic>/points` there,
through `ros_gz_bridge`): the RGB-D camera's layout (16-byte points, `x`, `y`, `z`, `rgb` in bytes
B, G, R, 0), with the depth as a gray for color: `255 - depth * 255 / farthest`, where
`farthest` is the largest finite depth of that frame, so 255 at the camera, 0 at the
farthest point and for the sky (`+inf`). The points need no color pass (they are in the
depth texture). As in Gazebo it is converted and published only while it has subscribers;
`<points>false</points>` removes the topic.

In the `gpu` mode a compute pass (GL 4.3) finds `farthest` on the GPU (an atomic max over
the frame), then the conversion computes the gray in double precision, as Gazebo does on
the CPU (`GL_ARB_gpu_shader_fp64`; a GL without it uses single precision, and a gray can
then be one level off where `255 - depth * 255 / farthest` is within rounding of an
integer). Out of range (the `inf` depths), Gazebo's conversion to `unsigned char` is
undefined in C++: the gray is 0, as gcc's code gives on x86-64. `is_dense` is as for the
RGB-D camera: computed in the `cpu` mode, `false` in the `gpu` mode. On an RTX 3080, at
640 x 480, the reduction and the conversion take about 0.2 ms of GPU time a frame (the
depth image's 0.08 ms); in the `cpu` mode the points cost about 5 ms a frame of the render
thread (filling and publishing 4.9 MB).

### Camera info

Every camera publishes a `sensor_msgs/CameraInfo` with each frame, with the stamp and
`frame_id` of its images, as Gazebo's camera sensors and `ros_gz_bridge` do: on
`<camera_info_topic>`, by default next to the image, where gz-sensors puts it
(`/<name>/camera_info`; for a segmentation camera `<topic>/camera_info`). An RGB-D camera
has one for both images, which have the same intrinsics.

- `K` and `P` are those of the rendering camera, computed as gz-sensors does (from its
  projection matrix: `fx = fy = width / 2 / tan(hfov / 2)`, `cx`, `cy` the image center),
  `R` is the identity, `D` five zeros with `plumb_bob`. Checked against Gazebo's own
  cameras through `ros_gz_bridge`, for every kind of camera: the same `K`, `P`, `R`, `D`,
  bit for bit.
- An SDF-style `<lens>` with `<intrinsics>` (`fx`, `fy`, `cx`, `cy`, `s`) and/or
  `<projection>` (`p_fx`, `p_fy`, `p_cx`, `p_cy`, `tx`, `ty`) inside the camera's element
  sets `K` and `P` and the camera's projection, as in Gazebo (the images are the same as
  those of Gazebo's camera with that `<lens>`).
- `<distortion>` is not supported (the images are not distorted), so `D` is always zero.
- A wide angle camera's `K` and `P` use its lens's focal length at the image center (as
  gz-sensors since [gz-sensors#702](https://github.com/gazebosim/gz-sensors/pull/702));
  `D` is `equidistant` with four zeros for an `equidistant` lens, else `plumb_bob` zeros.
  Only the `gnomonical` and `equidistant` lenses match those models exactly.

### Wide angle camera

Gazebo's `wide_angle_camera`: it renders the six faces of a cube map
(`<env_texture_size>` pixels each) and projects them through its `<lens>` (`type`
`gnomonical`, `stereographic` (the default), `equidistant`, `equisolid_angle`,
`orthographic`, or `custom` with `c1`, `c2`, `c3`, `f`, `fun`; `scale_to_hfov`,
`cutoff_angle`), so `<horizontal_fov>` can be over 180 degrees; beyond `cutoff_angle` from
the axis the image is black. It costs about six cameras' renders per frame. Unlike
gz-sensors, the plugin also applies `scale_to_hfov`, `cutoff_angle` and
`env_texture_size` (gz-sensors leaves gz-rendering's defaults: `true`, pi/2 and 512).

### Thermal camera

Its pixels are temperatures in Kelvin divided by `<resolution>`: with the default `mono16`
and 0.01, Kelvin x 100 (288.15 K is 28815); with `L8` the resolution is at least 1 K (3 by
default: 0 to 765 K). As in Gazebo, an object has a temperature when its visual has
gz-sim's Thermal system, and everything else is at the ambient temperature of the world's
`<atmosphere>` (288.15 K by default), varying with distance by the atmosphere's gradient:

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

### Segmentation and bounding box cameras

Both take the labels of gz-sim's Label system (`<label>` 0 to 255, in a model or a visual):

```xml
<plugin filename="gz-sim-label-system" name="gz::sim::systems::Label">
  <label>10</label>
</plugin>
```

A segmentation camera (`<segmentation_type>` `semantic` or `panoptic`) colors each item by
its label. In the labels map a semantic pixel is the label in R, G and B; a panoptic pixel
is the instance (R low byte, G high byte; the models of a label are its instances) and the
label (B). Unlabeled items and the background are 0. gz-rendering makes the labels map
from the colored map on the CPU, so in the `gpu` mode a second camera renders the labels
map for the GPU to convert: a segmentation camera renders twice (both in flat colors,
without lights).

A bounding box camera (`<box_type>` `2d`, `full_2d` or `3d`) publishes the image of a camera
with the boxes drawn in green, as Gazebo's does, and a detection per labelled object, with
the label as `class_id` and score 1, as `ros_gz_bridge` gives them: 2D boxes in pixels; 3D
boxes in the camera's view frame (x right, y up, z backwards), as gz-rendering computes
them. gz-rendering computes the boxes on the CPU, from a read back of a labels image, so
in both modes they are published from CPU memory and the `gpu` mode gains little for this
sensor.

### LaserScan

The one `ros_gz_bridge` makes of a Gazebo `gpu_lidar`: the middle ring
(`vertical_samples / 2`, the only one of a 2D lidar), `range_min`/`range_max` from
`<near>`/`<far>`, ranges clamped as Gazebo does (into `[near, far]`; no return within
`<far>` stays `+inf`; NaN becomes `range_max`), `time_increment` and `scan_time` 0. Its
`ranges` and `intensities` are `float32[]`, not `rosidl::Buffer`s, so they are always in
CPU memory: in the `gpu` mode that ring alone is read back from the GPU (8 bytes a ray:
5.8 kB a frame for 720 rays), while the lidar's point cloud stays on the GPU.
`<scan_topic>` changes its topic.

### Noise

A sensor takes SDF's `<noise>`, Gaussian only, where Gazebo's sensors have one, and gets
it as they do:

```xml
<noise type="gaussian">
  <mean>0</mean>
  <stddev>0.01</stddev>
</noise>
```

| Sensor | Noise on | How (as in Gazebo) |
|---|---|---|
| `<camera>` | the image (color, 0 to 1) | gz-rendering's Gaussian noise render pass: a sample `z` per pixel, `sign(z) * abs(z)^2.1` added to R, G and B |
| `<rgbd_camera>`, `<depth_camera>` | the depth and the points (meters); an RGB-D camera's color gets `abs(z)^2.1` too | the depth camera's Gaussian noise render pass: a sample per pixel added to the point's x, y and z |
| `<lidar>` | the ranges (meters) of the point cloud and the LaserScan | gz-sensors' `Lidar::ApplyNoise`: range + bias + N(`mean`, `stddev`), rounded to `<precision>` if set, then clamped (NaN to `<far>`, finite ranges into `[near, far]`); `<bias_mean>`, `<bias_stddev>` (the bias is drawn once, with a random sign) |
| the others | no noise in Gazebo: `<noise>` is ignored, with a warning | |

The cameras' noise is gz-rendering's own render pass, in the texture both modes read, so
the `cpu` and `gpu` modes publish the same noisy frame. gz-sensors adds a lidar's noise on
the CPU, after the read back; here its samples are a hash of the ray and the frame,
computed with the same operations by the conversion shader in the `gpu` mode and on the CPU
in the `cpu` mode (`range_noise.hpp`), so the lidar's point cloud stays on the GPU. Like
Gazebo, a camera with a zero `mean` and `stddev` gets no noise pass.

### Compressed topics

With `<compression>` a sensor's images also go out compressed, on `<topic>/compressed`, as
`sensor_msgs/CompressedImage` in exactly the format of `compressed_image_transport` (the
same files, the same `format` strings): any `image_transport` subscriber with the
`compressed` transport decodes them unchanged (`image_transport republish`, RViz's `Image`
display on `<topic>/compressed`, `rqt_image_view`, a recorder of the small topic, ...).
Put it inside a sensor's element, or inside the plugin itself: there it is the default of
every sensor, the SDF sensors too, and a sensor's own `<compression>` replaces its elements
one by one.

![Where each output is compressed, in each mode](docs/compression.svg)

```xml
<compression>
  <enabled>true</enabled>           <!-- a <compression> element enables it by default -->
  <format>jpeg</format>             <!-- jpeg | png -->
  <jpeg_quality>95</jpeg_quality>   <!-- 1 to 100; the transport's default -->
  <png_level>3</png_level>          <!-- 0 to 9; the transport's default -->
  <encoder>auto</encoder>           <!-- auto | cpu | gpu: see "Encoders" below -->
</compression>
<compression_threads>4</compression_threads>  <!-- in <plugin>: the encoders' threads -->
```

| Image | `format` | `CompressedImage.format` |
|---|---|---|
| `rgb8` (cameras, RGB-D image, wide angle, segmentation colored map, bounding boxes) | JPEG | `rgb8; jpeg compressed bgr8` |
| | PNG | `rgb8; png compressed bgr8` |
| `mono8` (thermal `L8`) | JPEG | `mono8; jpeg compressed mono8` |
| | PNG | `mono8; png compressed ` |
| `mono16` (thermal) | always PNG (JPEG is 8-bit) | `mono16; png compressed ` |
| segmentation labels map (`rgb8` data) | always PNG (JPEG would change the labels) | `rgb8; png compressed bgr8` |
| depth `32FC1` | none: it needs `compressedDepth`, not supported | |

The files are standard JPEG (4:2:0, as OpenCV writes them) and PNG with the true colors, so
any JPEG/PNG reader (a browser, Foxglove) shows them right; `bgr8` in the `format` tells
the transport's decoder how to order the channels in memory.

#### Encoders

Two encoders write the same files with the same `format` strings, so a subscriber cannot
tell them apart:

- **CPU**: JPEG straight from the RGB rows with libturbojpeg (without it, with OpenCV as the
  transport does), PNG with OpenCV. Every mode and storage; in the `gpu` mode a worker first
  copies the frame from the GPU.
- **GPU, nvJPEG** (NVIDIA; built when the plugin has `cuda_buffer` and the CUDA toolkit's
  nvJPEG, `CUDA::nvjpeg`; `-DGZ_SENSORS_ROSIDL_BUFFER_WITH_NVJPEG=OFF` leaves it out): JPEG
  of `rgb8` and `mono8` from the frame where the `gpu` mode left it, in the `cuda_buffer`.
  Only the JPEG (tens of kB) comes back to the CPU, not the frame. On a GPU with a hardware JPEG
  engine (NVJPG) the color images go to it, which leaves the GPU to rendering; on
  desktop GPUs (no such engine) nvJPEG's CUDA backend encodes them. PNG and `mono16` have
  no GPU encoder.

| `<encoder>` | `mode` / `storage` | JPEG (`rgb8`, `mono8`) | PNG, `mono16`, labels map |
|---|---|---|---|
| `auto` (default) | `gpu` / `cuda` | nvJPEG (the CPU if this build or machine has none) | CPU |
| `auto` | `cpu`, or `gpu` / `qc` | CPU | CPU |
| `gpu` | `gpu` / `cuda`, or `cpu` (each frame uploaded) | nvJPEG; without it the CPU, with a warning | CPU |
| `gpu` | `gpu` / `qc` | CPU, with a warning (nvJPEG does not read qc buffers) | CPU |
| `cpu` | any | CPU | CPU |

The log says which one each topic got, e.g. `/camera/image/compressed (jpeg q95, nvJPEG
hardware backend, gpu)`. `GZ_SENSORS_ROSIDL_BUFFER_NVJPEG_BACKEND=gpu` (or `hardware`) in
the environment forces nvJPEG's backend, to compare them.

nvJPEG writes the same files (PSNR 52.7 to 52.9 dB on the example camera, as the CPU's
52.5) and takes the encoding off the CPU: for a 1280 x 720 frame a worker thread spends about
0.2 ms instead of 1.4 ms on the workstation, 0.2 to 0.4 ms instead of 8 ms on the embedded board,
and the frame (2.7 MB) is no longer copied to the CPU (see
[Compression: measurements](#compression-measurements)).
On the embedded board the NVJPG engine's latency is a little higher than the CUDA backend's, but it
leaves the GPU to rendering and inference; `GZ_SENSORS_ROSIDL_BUFFER_NVJPEG_BACKEND=gpu`
chooses the other.

How it runs:

- **Only while subscribed.** Without subscribers on `<topic>/compressed` nothing is
  encoded, queued or copied: one `get_subscription_count()` per output and frame. While
  only the compressed topic has subscribers, the raw message is not even published.
- **Off the render thread.** The render thread hands the message it published to a pool of
  worker threads (`<compression_threads>`, by default half the cores, at most 4) and goes
  on: per output one frame waits at most, and a newer frame replaces it (the older one is
  dropped and counted), so a slow encoder falls behind by whole frames and the messages of
  a topic stay in order. The workers encode and publish.
- **In the `gpu` mode** the frame stays on the GPU for the raw subscribers. With nvJPEG a
  worker encodes it there (its own CUDA stream, after the frame's event on the GPU) and
  brings back only the JPEG; for a CPU encoder a worker copies the frame to the CPU (a
  pinned buffer, its own CUDA stream, the same wait) and encodes it there.
- `<log_timing>` also logs, per compressed topic, the frames published and dropped, the
  encode and copy times, the worker's CPU time per frame (below the encode time when it
  waits on the GPU) with the KB read from the GPU, and the compression ratio.

The example world's images with a compressed subscriber each (`format` jpeg, the defaults;
encode time per frame in a worker; decoded by `compressed_image_transport` and compared
with the raw frame of the same stamp):

| Topic | Size | Encoded | Ratio | PSNR | i7-12700K | Embedded board |
|---|---|---|---|---|---|---|
| `/camera/image` | 1280 x 720 `rgb8` | JPEG, 35 kB | 1:77 | 52.5 dB | 1.4 ms | 8.0 ms |
| `/rgbd/image` | 640 x 480 `rgb8` | JPEG, 18 kB | 1:49 | 47.3 dB | 0.54 ms | 2.7 ms |
| `/fisheye/image` | 640 x 640 `rgb8` | JPEG, 25 kB | 1:47 | 51.7 dB | 0.66 ms | 3.5 ms |
| `/segmentation/colored_map` | 640 x 480 `rgb8` | JPEG, 14 kB | 1:66 | 41.3 dB | 0.48 ms | 2.6 ms |
| `/segmentation/labels_map` | 640 x 480 `rgb8` | PNG, 5.7 kB | 1:159 | exact | 4.3 ms | 13 ms |
| `/boxes/image` | 640 x 480 `rgb8` | JPEG, 22 kB | 1:42 | 30.5 dB | 0.53 ms | 2.7 ms |
| `/thermal/image` | 320 x 240 `mono16` | PNG, 1.9 kB | 1:77 | exact | 0.7 ms | 2.1 ms |

The boxes' one-pixel green lines are what JPEG's half-resolution color (4:2:0, as the
transport) loses most; use `<format>png</format>` where every pixel matters. In the `gpu`
mode each frame is first copied from the GPU, in the worker: 0.3 to 0.8 ms on the RTX 3080
(the 1280 x 720 frame 0.7 ms), 0.6 to 2.7 ms on the embedded board. In the render thread a frame costs
5 to 25 us (handing it to the pool); without compressed subscribers the real time factor is
that of the plugin without compression (the same within the run-to-run noise of +-0.03,
`cpu` and `gpu` modes, both machines). The encoding runs on the other cores: these 7 compressed
images at 30 Hz (thermal 5 Hz) take about a quarter of a core on the i7-12700K and one core
on the embedded board (at its default CPU clocks), at a real time factor of 1.

### Compressed point clouds (cloudini)

With `<compression>` (a sensor's, or the plugin's for every sensor and the SDF sensors),
each point cloud, `/lidar/points`, an RGB-D or depth camera's `/<name>/points`, gets a
twin on `<cloud>/cloudini`: `point_cloud_interfaces/CompressedPointCloud2` exactly as
`point_cloud_transport`'s `cloudini` plugin (`cloudini_ros`) publishes it, so any
`point_cloud_transport` subscriber with the `cloudini` transport, or `cloudini_ros`'s topic
converter, decodes it unchanged:

```xml
<compression>
  <enabled>true</enabled>
  <cloudini_resolution>0.001</cloudini_resolution>   <!-- m: x, y, z and other float fields -->
  <cloudini_compression>zstd</cloudini_compression>  <!-- zstd | lz4 -->
  <nonfinite>keep</nonfinite>                        <!-- keep | nan -->
</compression>
```

- Encoded with `cloudini_lib`, wire version 6, in the plugin's worker threads, only while
  the `/cloudini` topic has subscribers (the RGB-D and depth camera clouds, published only
  while subscribed, also render for a `/cloudini` subscriber alone). Without subscribers
  it costs nothing.
- Lossy on the float fields, as the official plugin: each value within half of
  `<cloudini_resolution>` (1 mm by default) of the original; Gazebo's integer intensities
  are found to be integers and kept exact. `rgb` and the integer fields (`ring`) are
  exact.
- `+inf` and `-inf` (the sky, no return; REP 117) are kept exact by default
  (`keep`): cloudini writes the 32768-point chunks that have them raw, which costs size.
  `<nonfinite>nan</nonfinite>` turns them into NaN before encoding: 5 to 9 times smaller,
  but a subscriber can no longer tell "no return" (`+inf`) from an invalid point (NaN).
  Versions 4 and 5 of the format would decode them as +-2147483.75 m: the plugin always
  writes version 6 (cloudini_lib 1.5, Rolling).
- In the `gpu` mode with the `cuda` storage the cloud is encoded on the GPU (below); with
  `<encoder>cpu</encoder>`, or the `qc` storage, it is copied to the CPU for the encoder,
  in the worker thread (the raw message stays on the GPU).

Sizes of the example's clouds (one encode on one core of an i7-12700K, ZSTD; LZ4 is about
1.5 times faster and 1.3 to 2 times larger):

| Cloud | Raw | `keep` | `nan` |
|---|---|---|---|
| `/lidar/points`, 1800 x 16 | 675 KB | 141 KB (1:4.8), 0.4 ms | 17 KB (1:39), 0.35 ms |
| `/rgbd/points`, 640 x 480 | 4800 KB | 372 KB (1:12.9), 3.1 ms | 75 KB (1:64), 3.2 ms |
| `/depth/points`, 640 x 480 | 4800 KB | 464 KB (1:10.3), 3.1 ms | 54 KB (1:90), 3.0 ms |

A node decodes it by subscribing to the raw topic through `point_cloud_transport` with the
`cloudini` transport (`point_cloud_transport::TransportHints("cloudini")`); it gets the
`sensor_msgs/PointCloud2`.

#### On the GPU

In the `gpu` mode with the `cuda` storage, `<encoder>auto</encoder>` (the default) or
`gpu` encodes the clouds' first stage on the GPU, straight from the message's `cuda_buffer`
(its read handle waits for the conversion on the GPU, nothing waits on the CPU): CUDA
kernels quantize every float field, mark the invalid points, write the `+-inf` chunks raw,
and turn the residuals against the previous point into zigzag varints (a scan per stream
for the predictions and the byte offsets). Only that output comes back to the CPU (15 to
65 % of the cloud), where the worker thread compresses it with ZSTD or LZ4 and adds
cloudini's header. The message is the same as the CPU encoder's, of the same size within a
few percent, and decodes to exactly the same values: the subscriber can't tell them apart.
`<encoder>cpu</encoder>` keeps the CPU encoder. It needs a build with `cuda_buffer` and a
CUDA compiler (see Build); clouds the GPU encoder does not take (a `FLOAT64` field, not
`x`, `y`, `z` first) go to the CPU encoder, logged once.

Per frame, in the example world with `/cloudini` subscribers only (gpu mode, `cuda`, ZSTD;
encoder's CPU time = its worker thread's, compression and publishing included; latency =
the frame handed to the worker to the compressed message published):

| Cloud | `nonfinite` | Encoder | i7-12700K + RTX 3080: CPU / latency | Embedded board: CPU / latency | Read back |
|---|---|---|---|---|---|
| `/rgbd/points` 640 x 480 | `keep` | cpu | 7.5 ms / 8.4 ms | 12.2 ms / 15.7 ms | 4800 KB |
| | | gpu | 2.7 ms / 3.7 ms | 5.9 ms / 9.7 ms | 2970 KB |
| | `nan` | cpu | 8.2 ms / 9.0 ms | 12.4 ms / 15.3 ms | 4800 KB |
| | | gpu | 1.4 ms / 2.3 ms | 3.1 ms / 6.2 ms | 1920 KB |
| `/depth/points` 640 x 480 | `keep` | cpu | 6.5 ms / 8.1 ms | 11.6 ms / 15.8 ms | 4800 KB |
| | | gpu | 2.9 ms / 5.4 ms | 6.0 ms / 14.1 ms | 3250 KB |
| | `nan` | cpu | 7.0 ms / 8.4 ms | 11.8 ms / 15.4 ms | 4800 KB |
| | | gpu | 1.3 ms / 3.3 ms | 2.5 ms / 9.6 ms | 1900 KB |
| `/lidar/points` 1800 x 16 | `keep` | cpu | 1.8 ms / 1.9 ms | 2.3 ms / 3.6 ms | 675 KB |
| | | gpu | 0.6 ms / 1.4 ms | 1.3 ms / 3.0 ms | 394 KB |
| | `nan` | cpu | 1.5 ms / 1.5 ms | 2.0 ms / 3.0 ms | 675 KB |
| | | gpu | 0.3 ms / 1.0 ms | 0.7 ms / 2.1 ms | 101 KB |

The CPU time left is mostly ZSTD and publishing (the `keep` clouds' raw chunks are the
slowest to compress). Real time factor with these subscribers, gpu mode: 0.676 (cpu) and
0.696 (gpu) on the workstation, 0.421 and 0.452 on the embedded board, with `keep`; 0.690 and
0.709, 0.430 and 0.452 with `nan` (0.718 and 0.447 without subscribers: the example is
bound by rendering). The GPU encoder's work is a few kernels per cloud (0.3 to 1.3 ms of
GPU time for a 640 x 480 cloud) and one wait; on an integrated GPU its output is written in mapped
host memory, nothing is copied (on a discrete GPU the chunks are copied back while the
first ones are being compressed). The depth camera's cloud waits for the RGB-D camera's on
the GPU (they are encoded at the same time), hence its longer latency.

### Compression: measurements

How much each way of publishing costs and what reaches the subscriber, with 1 to 16 sensors
of a kind and in the example world. One subscriber process takes either the raw topics
(`raw`) or the compressed ones (`compressed`: `/compressed` and `/cloudini`) of every sensor,
never both: with compressed subscribers only, the raw messages are not published. The
"Encoder" column is `<encoder>cpu</encoder>` (CPU: libturbojpeg, `cloudini_lib`) or the
default `auto` (GPU: nvJPEG and the clouds' first stage on the GPU; nvJPEG's CUDA backend on
the workstation, the NVJPG engine on the embedded board unless the row says otherwise); `nan` is
`<nonfinite>nan</nonfinite>` (the default is `keep`).

Each cell is **workstation / embedded board**: an i7-12700K with an RTX 3080, and an embedded ARM
board with an integrated NVIDIA GPU (its default clocks, the plugin in a container). Release builds, gz-sim
11.0.0~pre3, Fast DDS with its default configuration, server only with headless rendering,
the physics at 1 ms and as fast as it goes up to real time. Means of 2 runs of 25 s after
15 to 18 s of warm-up; the real time factor of the two runs is within 0.03, every subscriber
got at least 98 % of the frames the sensors produced in the window, and no worker dropped a
frame.

- **Real time factor**: from the probe's clock log over the window.
- **Gazebo CPU**: the CPU time of the Gazebo server process (all its threads: physics,
  rendering, the workers), in cores.
- **Worker CPU / frame**: the CPU time of a worker thread for one compressed message: the copy
  from the GPU when there is one, the encoding, the publishing (`<log_timing>`).
- **Latency**: from the simulation reaching the frame's stamp to the subscriber's callback
  (wall time): rendering, conversion, encoding and transport.
- **At the subscriber**: the message data received each second, all the topics together.

**Cameras, 1280 x 720 at 30 Hz**

| N | Mode | Topics | Encoder | Real time factor | Gazebo CPU (cores) | Worker CPU / frame (ms) | Latency (ms) | At the subscriber (MB/s) |
|---|---|---|---|---|---|---|---|---|
| 1 | gpu | raw | – | 1.00 / 0.92 | 0.31 / 0.58 |  | 1.9 / 5.2 | 82.9 / 75.9 |
| 1 | gpu | compressed | CPU | 1.00 / 0.91 | 0.36 / 0.78 | 1.38 / 8.16 | 3.9 / 15.2 | 1.2 / 1.1 |
| 1 | gpu | compressed | GPU | 1.00 / 0.92 | 0.32 / 0.57 | 0.24 / 0.39 | 2.5 / 10.0 | 1.2 / 1.1 |
| 1 | gpu | compressed | GPU, nvJPEG CUDA backend | – / 0.91 | – / 0.57 | – / 0.52 | – / 8.1 | – / 1.1 |
| 1 | cpu | raw | – | 0.93 / 0.85 | 0.38 / 0.59 |  | 19.5 / 11.8 | 77.1 / 70.7 |
| 1 | cpu | compressed | CPU | 0.95 / 0.88 | 0.40 / 0.78 | 1.26 / 7.97 | 5.2 / 14.6 | 1.1 / 1.0 |
| 4 | gpu | raw | – | 0.89 / 0.66 | 0.41 / 0.75 |  | 4.0 / 11.9 | 295.5 / 219.6 |
| 4 | gpu | compressed | CPU | 0.89 / 0.66 | 0.55 / 1.34 | 1.40 / 8.06 | 6.0 / 21.5 | 4.1 / 3.0 |
| 4 | gpu | compressed | GPU | 0.89 / 0.66 | 0.43 / 0.71 | 0.21 / 0.27 | 4.6 / 17.7 | 4.0 / 3.0 |
| 4 | gpu | compressed | GPU, nvJPEG CUDA backend | – / 0.65 | – / 0.72 | – / 0.36 | – / 17.4 | – / 2.9 |
| 4 | cpu | raw | – | 0.70 / 0.55 | 0.56 / 0.76 |  | 22.7 / 19.1 | 231.6 / 183.5 |
| 4 | cpu | compressed | CPU | 0.75 / 0.60 | 0.61 / 1.30 | 1.25 / 7.97 | 9.5 / 23.2 | 3.4 / 2.8 |
| 16 | gpu | raw | – | 0.62 / 0.37 | 0.63 / 0.96 |  | 12.0 / 34.7 | 826.7 / 489.4 |
| 16 | gpu | compressed | CPU | 0.62 / 0.37 | 1.02 / 2.26 | 1.37 / 7.86 | 13.9 / 42.6 | 11.6 / 7.0 |
| 16 | gpu | compressed | GPU | 0.63 / 0.36 | 0.69 / 0.89 | 0.19 / 0.23 | 12.5 / 38.0 | 11.4 / 6.6 |
| 16 | gpu | compressed | GPU, nvJPEG CUDA backend | – / 0.37 | – / 0.90 | – / 0.29 | – / 35.7 | – / 6.8 |
| 16 | cpu | raw | – | 0.36 / 0.30 | 0.82 / 0.88 |  | 44.6 / 50.8 | 479.0 / 394.1 |
| 16 | cpu | compressed | CPU | 0.44 / 0.32 | 0.98 / 2.04 | 1.23 / 7.62 | 24.9 / 49.4 | 8.2 / 6.0 |

**RGB-D cameras, 640 x 480 at 30 Hz: the image and the point cloud**

| N | Mode | Topics | Encoder | Real time factor | Gazebo CPU (cores) | Worker CPU / cloud (ms) | Latency: image, cloud (ms) | Cloud size (kB) | At the subscriber (MB/s) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | gpu | raw | – | 1.00 / 0.95 | 0.32 / 0.68 |  | 1.3, 1.4 / 3.3, 3.5 | 4800 / 4800 | 175.1 / 166.6 |
| 1 | gpu | compressed | CPU | 1.00 / 0.94 | 0.48 / 1.14 | 4.49 / 14.38 | 2.5, 12.9 / 9.1, 27.6 | 874 / 875 | 27.4 / 25.9 |
| 1 | gpu | compressed | GPU | 1.00 / 0.95 | 0.43 / 0.92 | 3.12 / 9.05 | 2.6, 10.5 / 11.1, 22.3 | 865 / 866 | 27.1 / 25.9 |
| 1 | gpu | compressed | GPU, nvJPEG CUDA backend | – / 0.95 | – / 0.92 | – / 9.07 | –, – / 11.9, 22.5 | – / 866 | – / 25.9 |
| 1 | gpu | compressed, `nan` | CPU | 1.00 / 0.95 | 0.45 / 1.11 | 4.07 / 13.26 | 2.5, 6.9 / 9.1, 23.0 | 97 / 97 | 3.5 / 3.4 |
| 1 | gpu | compressed, `nan` | GPU | 1.00 / 0.96 | 0.38 / 0.77 | 1.42 / 3.83 | 2.4, 3.7 / 11.7, 15.2 | 86 / 86 | 3.2 / 3.1 |
| 1 | cpu | raw | – | 0.87 / 0.79 | 0.43 / 0.63 |  | 14.7, 26.6 / 8.2, 11.7 | 4800 / 4800 | 151.8 / 138.8 |
| 1 | cpu | compressed | CPU | 0.91 / 0.84 | 0.52 / 1.04 | 4.35 / 14.32 | 5.1, 17.5 / 10.2, 28.6 | 874 / 875 | 24.8 / 23.0 |
| 4 | gpu | raw | – | 0.93 / 0.75 | 0.44 / 1.00 |  | 2.7, 2.8 / 7.9, 8.1 | 4800 / 4800 | 654.9 / 529.0 |
| 4 | gpu | compressed | CPU | 0.93 / 0.74 | 1.05 / 2.33 | 4.41 / 12.73 | 4.4, 12.0 / 14.2, 26.8 | 630 / 631 | 73.7 / 59.1 |
| 4 | gpu | compressed | GPU | 0.92 / 0.73 | 0.86 / 1.56 | 2.80 / 7.42 | 4.9, 9.6 / 14.9, 21.8 | 622 / 623 | 72.5 / 57.2 |
| 4 | gpu | compressed | GPU, nvJPEG CUDA backend | – / 0.71 | – / 1.46 | – / 7.38 | –, – / 16.6, 21.8 | – / 623 | – / 55.4 |
| 4 | gpu | compressed, `nan` | CPU | 0.93 / 0.74 | 1.05 / 2.30 | 4.46 / 12.44 | 4.4, 9.3 / 14.0, 26.1 | 81 / 81 | 11.2 / 8.9 |
| 4 | gpu | compressed, `nan` | GPU | 0.93 / 0.73 | 0.64 / 1.17 | 1.23 / 3.18 | 4.1, 5.2 / 14.9, 17.0 | 72 / 72 | 10.1 / 7.9 |
| 4 | cpu | raw | – | 0.54 / 0.46 | 0.69 / 0.80 |  | 24.9, 34.0 / 24.3, 27.1 | 4800 / 4800 | 379.9 / 325.4 |
| 4 | cpu | compressed | CPU | 0.63 / 0.52 | 0.95 / 1.74 | 4.15 / 12.75 | 13.0, 21.2 / 22.2, 33.8 | 630 / 631 | 50.4 / 41.4 |

**Lidars, 16 x 1800 rays at 10 Hz**

| N | Mode | Topics | Encoder | Real time factor | Gazebo CPU (cores) | Worker CPU / cloud (ms) | Latency (ms) | Cloud size (kB) | At the subscriber (MB/s) |
|---|---|---|---|---|---|---|---|---|---|
| 1 | gpu | raw | – | 1.00 / 1.00 | 0.27 / 0.49 |  | 0.9 / 2.0 | 675 / 675 | 6.9 / 6.9 |
| 1 | gpu | compressed | CPU | 1.00 / 1.00 | 0.27 / 0.50 | 0.75 / 2.43 | 2.2 / 6.7 | 154 / 153 | 1.6 / 1.6 |
| 1 | gpu | compressed | GPU | 1.00 / 1.00 | 0.27 / 0.49 | 0.55 / 1.46 | 2.1 / 7.1 | 154 / 153 | 1.6 / 1.6 |
| 1 | gpu | compressed, `nan` | CPU | 1.00 / 1.00 | 0.27 / 0.49 | 0.68 / 2.03 | 2.0 / 6.6 | 20 / 20 | 0.2 / 0.2 |
| 1 | gpu | compressed, `nan` | GPU | 1.00 / 1.00 | 0.27 / 0.48 | 0.35 / 0.84 | 1.8 / 6.0 | 21 / 21 | 0.2 / 0.2 |
| 1 | cpu | raw | – | 0.99 / 0.97 | 0.28 / 0.49 |  | 12.1 / 5.0 | 675 / 675 | 6.9 / 6.7 |
| 1 | cpu | compressed | CPU | 1.00 / 0.98 | 0.28 / 0.51 | 0.67 / 2.24 | 2.5 / 7.0 | 154 / 154 | 1.6 / 1.5 |
| 4 | gpu | raw | – | 1.00 / 0.96 | 0.28 / 0.56 |  | 1.4 / 3.7 | 675 / 675 | 27.5 / 26.6 |
| 4 | gpu | compressed | CPU | 1.00 / 0.97 | 0.30 / 0.59 | 0.73 / 2.37 | 2.8 / 9.1 | 154 / 154 | 6.3 / 6.1 |
| 4 | gpu | compressed | GPU | 1.00 / 0.96 | 0.30 / 0.55 | 0.49 / 1.41 | 2.7 / 10.5 | 153 / 154 | 6.2 / 6.1 |
| 4 | gpu | compressed, `nan` | CPU | 1.00 / 0.97 | 0.30 / 0.58 | 0.62 / 2.02 | 2.6 / 8.7 | 20 / 20 | 0.8 / 0.8 |
| 4 | gpu | compressed, `nan` | GPU | 1.00 / 0.97 | 0.28 / 0.53 | 0.27 / 0.77 | 2.3 / 9.4 | 20 / 20 | 0.8 / 0.8 |
| 4 | cpu | raw | – | 0.96 / 0.86 | 0.31 / 0.55 |  | 12.7 / 15.3 | 675 / 675 | 26.5 / 23.9 |
| 4 | cpu | compressed | CPU | 0.96 / 0.88 | 0.33 / 0.63 | 0.61 / 2.29 | 4.6 / 12.5 | 154 / 154 | 6.1 / 5.5 |
| 16 | gpu | raw | – | 0.96 / 0.83 | 0.35 / 0.69 |  | 3.3 / 11.6 | 675 / 675 | 106.8 / 92.2 |
| 16 | gpu | compressed | CPU | 0.96 / 0.84 | 0.43 / 0.89 | 0.71 / 2.31 | 5.1 / 15.3 | 154 / 154 | 24.2 / 21.1 |
| 16 | gpu | compressed | GPU | 0.95 / 0.84 | 0.40 / 0.75 | 0.44 / 1.27 | 5.8 / 14.1 | 153 / 154 | 23.8 / 21.2 |
| 16 | gpu | compressed, `nan` | CPU | 0.96 / 0.84 | 0.41 / 0.84 | 0.61 / 1.95 | 4.9 / 15.1 | 20 / 20 | 3.2 / 2.7 |
| 16 | gpu | compressed, `nan` | GPU | 0.95 / 0.85 | 0.35 / 0.67 | 0.22 / 0.68 | 5.1 / 13.3 | 20 / 20 | 3.2 / 2.8 |
| 16 | cpu | raw | – | 0.82 / 0.66 | 0.42 / 0.67 |  | 20.3 / 30.7 | 675 / 675 | 90.8 / 73.1 |
| 16 | cpu | compressed | CPU | 0.84 / 0.68 | 0.47 / 0.90 | 0.58 / 2.24 | 12.1 / 29.6 | 154 / 154 | 21.0 / 17.1 |

**The example world** (7 images and 3 point clouds)

| Mode | Topics | Encoder | Real time factor | Gazebo CPU (cores) | Worker CPU / frame: images, clouds (ms) | Latency: images, clouds (ms) | At the subscriber (MB/s) |
|---|---|---|---|---|---|---|---|
| gpu | raw | – | 0.75 / 0.45 | 0.50 / 0.91 |  | 7.2, 3.4 / 24.1, 10.9 | 400.5 / 238.3 |
| gpu | compressed | CPU | 0.74 / 0.44 | 0.90 / 1.75 | 1.33, 3.32 / 5.65, 10.41 | 9.3, 8.5 / 31.4, 27.7 | 22.9 / 13.6 |
| gpu | compressed | GPU | 0.75 / 0.43 | 0.78 / 1.32 | 0.93, 1.94 / 2.57, 5.25 | 8.8, 6.8 / 32.2, 22.7 | 22.4 / 13.0 |
| gpu | compressed | GPU, nvJPEG CUDA backend | – / 0.44 | – / 1.29 | –, – / 2.67, 5.24 | –, – / 30.9, 22.0 | – / 13.0 |
| gpu | compressed, `nan` | CPU | 0.74 / 0.44 | 0.91 / 1.75 | 1.32, 3.49 / 5.67, 10.51 | 9.2, 8.6 / 31.2, 27.6 | 5.8 / 3.5 |
| gpu | compressed, `nan` | GPU | 0.75 / 0.44 | 0.73 / 1.23 | 0.93, 0.94 / 2.56, 2.51 | 8.8, 5.7 / 31.9, 20.5 | 5.3 / 3.1 |
| cpu | raw | – | 0.53 / 0.37 | 0.65 / 0.76 |  | 28.8, 29.3 / 36.7, 25.0 | 283.4 / 198.9 |
| cpu | compressed | CPU | 0.57 / 0.40 | 0.87 / 1.57 | 1.20, 3.15 / 5.52, 10.25 | 18.0, 14.9 / 37.1, 29.2 | 17.7 / 12.3 |

Bags (`ros2 bag record`, MCAP, no compression of its own) of the same topics, 60 s each, in
the `gpu` mode:

| 60 s of | Raw | Compressed (`keep`) | Compressed (`nan`) |
|---|---|---|---|
| A camera, 1280 x 720 at 30 Hz | 4.84 GB / 4.30 GB | 69 MB / 65 MB |  |
| An RGB-D camera: image and cloud | 9.44 GB / 8.29 GB | 1.62 GB / 1.56 GB | 191 MB / 184 MB |
| A lidar, 16 x 1800 at 10 Hz | 415 MB / 407 MB | 95 MB / 94 MB | 13 MB / 13 MB |
| The example world | – / 11.17 GB | 1.34 GB / 785 MB | 316 MB / 186 MB |

What the numbers say:

- **Bandwidth.** A 1280 x 720 camera at 30 Hz is 83 MB/s raw (660 Mbit/s: two of them fill
  a gigabit link) and 1.2 MB/s as JPEG (38 kB a frame, 1:71). An RGB-D camera (image and
  cloud) goes from 175 MB/s to 27 MB/s with `keep` and to 3.2 MB/s with `nan`; a lidar from
  6.9 MB/s to 1.6 (`keep`) or 0.2 MB/s (`nan`); the whole example world from 400 MB/s to
  22 or 5.3 MB/s. The synthetic scenes see a lot of sky, which `keep` stores raw.
- **Real time factor.** In the `gpu` mode compressing does not change it (the same as with
  the raw topics within 0.02; with 4 RGB-D cameras on the embedded board the GPU encoders, which share
  the GPU with the rendering, cost 0.02 to 0.05): the encoders run in other threads, and with
  4 or more cameras the rendering is the limit (the raw topics alone are already at
  0.89 / 0.66 with 4 cameras, 0.62 / 0.37 with 16). In the `cpu` mode subscribing to the
  compressed topics only is *faster* than to the raw ones (0.44 against 0.36 with 16 cameras
  on the workstation, 0.63 against 0.54 with 4 RGB-D cameras): the render thread no longer
  publishes the raw messages through DDS, a worker publishes a small one.
- **CPU.** The CPU encoder of the images costs about 1.4 ms of a core per 720p frame on the
  workstation and 8 ms on the embedded board's ARM cores: with 16 cameras Gazebo uses 1.0 cores instead
  of 0.63 (workstation) and 2.3 instead of 0.96 (embedded board). With nvJPEG compressing costs about
  nothing (0.69 and 0.89 cores, 0.2 to 0.5 ms of a worker per frame). For the clouds the GPU
  first stage cuts a worker's time by a third with `keep` (ZSTD on the raw sky chunks is
  what is left) and by 2 to 3.5 times with `nan` (RGB-D cloud: 4.1 to 1.4 ms on the
  workstation, 13.3 to 3.8 ms on the embedded board). In the example world the images' worker time
  with the GPU encoders is mostly the PNGs (labels map, thermal), which stay on the CPU.
- **Latency.** Encoding adds its time to the frame's way: for a 720p camera the JPEG arrives
  0.6 ms (nvJPEG) or 2 ms (CPU) after the raw frame would on the workstation, 3 to 5 ms
  (nvJPEG, CUDA backend or NVJPG engine) or 10 ms (CPU) on the embedded board. A large cloud with
  `keep` takes longest (an RGB-D cloud: 10 to 13 ms instead of 1.4 ms on the workstation,
  22 to 28 ms instead of 3.5 ms on the embedded board); with `nan` about half of that or less. On the
  workstation in the `cpu` mode a raw 720p frame goes through Fast DDS's default transport
  more slowly (20 ms) than its JPEG (5 ms); the `gpu` mode's raw frames, which a subscriber
  takes on the GPU, arrive first.
- **Bags.** A minute of a 720p camera is 4.8 GB raw and 69 MB compressed; of an RGB-D camera
  9.4 GB raw and 1.6 GB (`keep`) or 0.19 GB (`nan`) compressed. The recorder kept every
  compressed message, but only 90 % (workstation) and 79 % (embedded board) of the RGB-D camera's raw
  ones; recording the example world's raw topics slowed the embedded board's simulation down (628
  frames a topic in the minute against 783 compressed). The sizes follow the frames the
  simulation produced in the minute: fewer on the embedded board, and in the example world (real time
  factor 0.75 / 0.44); 11 GB raw against 0.8 GB compressed there.

### Compression: recommendations

- **On the same machine, subscribe to the raw topics.** In the `gpu` mode a node that takes
  `cuda_buffer` gets the frame first and without a copy; compression only adds CPU, latency
  and (JPEG, cloudini's resolution) error. Compress what leaves the machine or goes to disk:
  a robot's network or Wi-Fi, a remote RViz or Foxglove, bags. A compressed topic is encoded
  only while subscribed, so it can stay enabled: it costs nothing until it is used.
- **Encoder: leave `auto`.** In the `gpu` mode with `cuda` it picks nvJPEG and the GPU
  cloudini stage, which never copy the frame to the CPU and leave the cores free. On an integrated
  GPU with NVJPG, the engine (the default) leaves the GPU to rendering and inference; the CUDA backend
  (`GZ_SENSORS_ROSIDL_BUFFER_NVJPEG_BACKEND=gpu`) is about 2 ms quicker with one camera, the
  same with more.
  In the `cpu` mode and with `qc` the CPU encoder is the only one: count about 1.5 ms (a
  desktop core) to 8 ms (an embedded ARM core) per 720p JPEG and 4 to 14 ms per 640 x 480
  cloud, and give `<compression_threads>` enough threads for the sensors' rate (a worker that
  falls behind drops the older frames, never the newer ones). PNG is for exact pixels (the
  labels map and `mono16` thermal images get it anyway): 4 to 13 ms per 640 x 480 frame.
- **cloudini resolution.** The default 1 mm keeps every coordinate within 0.5 mm, below what
  real lidars and depth cameras resolve; set it to a fraction of your sensor's noise. With
  `nan` a coarser one is smaller: 5 mm makes the clouds of these scenes 1.4 to 1.7 times
  smaller than 1 mm, 1 cm 1.7 to 2 times (lidar 20, 12, 10 kB; RGB-D cloud 86, 62, 51 kB),
  the error staying within half of it. With `keep` the chunks of 32768 points that have a
  `+-inf` are written raw whatever the resolution: on scenes with sky it hardly matters (the
  16 x 1800 lidar is a single chunk, 154 kB at 1 mm or 1 cm).
- **`keep` or `nan`.** `keep` (the default) is exact: a `+inf` (no return, REP 117) stays a
  `+inf`, as in the raw message. `nan` makes clouds with much sky or many misses 7 to 10
  times smaller and the GPU encoder 3 times cheaper, but a subscriber can no longer tell "no
  return" from "invalid". Use `nan` for links, bags and viewers when the consumers treat
  every non-finite point as missing (RViz, most filters); keep `keep` for consumers that
  use the misses, such as a mapper that clears free space along max-range rays.
- **`zstd` or `lz4`.** ZSTD (the default) is smaller; LZ4 is about 1.5 times faster and 1.3
  to 2 times larger: for a CPU encoder that is short of cores.

## Modes

- `cpu`: each frame is read back to the CPU, as Gazebo's sensors do, and published in CPU
  `rosidl::Buffer`s.
- `gpu`: each frame is converted on the GPU into `cuda_buffer` or `qc_buffer` storage
  (`<storage>`); what has no `rosidl::Buffer` (a LaserScan, the boxes) comes from the CPU.
  The first frame of each sensor is checked against a CPU read back. The conversion writes 4
  bytes of a row at a time, so a row of an image must be a multiple of 4 bytes: `rgb8` and
  `mono8` widths that are multiples of 4 pixels, even `mono16` widths (the `cpu` mode takes
  any width). With `qc_buffer` each
  row of a message must be a multiple of 64 bytes (the storage is imported into GL as a
  dma-buf): camera widths that are multiples of 64 pixels (16 for a depth camera, 32 for a
  `mono16` thermal camera), lidars with a multiple of 8 samples.

What the `gpu` mode does with each frame, in Gazebo's render thread:

![The gpu mode, for each frame, in Gazebo's render thread](docs/gpu_mode.svg)

## Build

### Requirements

- ROS 2 Rolling (where `rosidl::Buffer` is), on Ubuntu, with its Gazebo vendor packages
  (`gz_sim_vendor`, `gz_rendering_vendor`, ...) and `vision_msgs` (the bounding box
  camera's boxes), OpenCV and libturbojpeg (the compressed images), `point_cloud_interfaces`
  and `cloudini_lib` (the `/cloudini` point clouds). rosdep installs them.
- Optional, with `cuda_buffer`: nvJPEG (part of the CUDA toolkit), the GPU
  JPEG encoder of the compressed images.
- For the `gpu` mode, at least one accelerator storage from
  [rosidl_buffer_backends](https://github.com/ros2/rosidl_buffer_backends):
  - `cuda_buffer`, for NVIDIA GPUs: also the CUDA toolkit (`nvcc`, `cudart`), and
    `libzstd-dev` and `liblz4-dev` for the GPU cloudini encoder (built when CMake finds a
    CUDA compiler: the toolkit's `nvcc`, or `CUDACXX`; for every major GPU architecture of
    the toolkit, `sm_110` included, or the ones in
    `-DCMAKE_CUDA_ARCHITECTURES=...`, e.g. `86` to build faster for an RTX 30x0);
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

The tests load the system and check its interfaces, and encode images and decode them with
`compressed_image_transport`'s own subscriber (PSNR of at least 40 dB for JPEG quality 95,
PNG exact; skipped without that transport); they need no GPU (with `cuda_buffer` and a
CUDA device, one also copies a `cuda_buffer` image to the CPU as the encoders do, and with
nvJPEG its encoder's JPEGs, from `cuda_buffer` images written just before, are decoded and
compared with the CPU encoder's: same `format`, PSNR and size). The GPU cloudini encoder's
test (built with `cuda_buffer`) is skipped without a CUDA device.

The tests also run the ROS 2 linters (`ament_lint_common`: copyright, cpplint,
uncrustify, lint_cmake, xmllint, flake8, pep257) on the three packages, with 100-column
lines. To format the C++ code as uncrustify wants it:

```bash
ament_uncrustify --reformat gz_sensors_rosidl_buffer gz_sensors_rosidl_buffer_tools
```

## Run the example

Source the workspace first: it puts the plugin on `GZ_SIM_SYSTEM_PLUGIN_PATH`, where
Gazebo looks for systems.

```bash
source ~/ws/install/setup.bash
```

The example world has every kind of sensor on a rig, looking at a box, a cylinder and a
sphere with labels (10, 20, 30) and temperatures (310, 373.15 and 500 K), all at 30 Hz: a
camera (1280 x 720), an RGB-D camera and a depth camera with their point clouds, a semantic
segmentation camera, a bounding box camera (2D boxes; all 640 x 480), a wide angle camera
(640 x 640, equidistant lens, 195 degrees), a thermal camera (320 x 240), a lidar
(1800 x 16) and a 2D lidar with a LaserScan (720 rays over 270 degrees).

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
| `rviz` | `true`: RViz with the images, the point clouds and the laser scan (`rviz/sensors.rviz`) | `false` |
| `world` | `sensors`: the plugin's own elements; `sdf_sensors`: the same kinds of sensors as SDF `<sensor>`s of a robot (`worlds/sdf_sensors.sdf.in`, with Gazebo's topics: `/camera/image`, `/rgbd/depth_image`, `/lidar`, ...) | `sensors` |

In another terminal (sourced the same way):

```bash
ros2 topic list    # /camera/image /rgbd/image /rgbd/depth /rgbd/points /depth/depth
                   # /depth/points
                   # /fisheye/image /thermal/image /segmentation/colored_map
                   # /segmentation/labels_map /boxes/image /boxes/boxes
                   # /lidar/points /laser/points /laser/scan
                   # and each camera's camera_info: /camera/camera_info ...
                   # and each image's /compressed: /camera/image/compressed ...
ros2 topic echo --once /camera/camera_info --field k
ros2 topic hz /camera/image           # about 30 Hz
ros2 topic echo --once /lidar/points --field fields
ros2 topic echo --once /boxes/boxes   # a detection per labelled shape in view
ros2 run tf2_ros tf2_echo link lidar  # the sensors' poses on /tf_static
# The compressed camera, decoded by compressed_image_transport (encoded only from now on):
ros2 run image_transport republish --ros-args -p in_transport:=compressed \
  -p out_transport:=raw -r in/compressed:=/camera/image/compressed -r out:=/camera/decoded
ros2 topic hz /camera/image/compressed   # about 30 Hz too, about 35 kB a frame
rviz2 -d $(ros2 pkg prefix gz_sensors_rosidl_buffer_examples)/share/gz_sensors_rosidl_buffer_examples/rviz/sensors.rviz
```

![The example in RViz (gpu mode, cuda storage): the lidar's point cloud, the laser scan (magenta) and the RGB-D camera's colored point cloud in the 3D view; on the right the camera, wide angle, RGB-D color and depth, thermal, segmentation, depth camera and bounding box images](docs/rviz.png)

*The example in RViz (`mode:=gpu storage:=cuda`): the lidar's points, the laser scan (magenta) and the RGB-D points in the 3D view; the image of every camera on the right.*

The RViz configuration also has a "Camera (compressed)" display, off: enabled, it shows
`/camera/image/compressed` through the `compressed` transport (RViz takes the transport from
the topic's last part).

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
[`rosidl_buffer_sensors.cpp`](gz_sensors_rosidl_buffer/src/plugin/rosidl_buffer_sensors.cpp), and
[`sensors.sdf.in`](gz_sensors_rosidl_buffer_examples/worlds/sensors.sdf.in) uses each kind
of sensor. `<log_timing>true</log_timing>` logs the mean render and publish times every
300 frames.

`<rate>` is the rate of every sensor; a sensor's own `<update_rate>` (Hz, as in SDF's
`<sensor>`) overrides it, so a camera can run at 30 Hz, a lidar at 10 Hz and a thermal
camera at 5 Hz in one world. Each sensor renders and publishes at the first simulation step
of each of its periods, as Gazebo's sensors do: the periods start at sim time 0 (or at a
reset), messages are stamped with the step's sim time, and a rate that does not divide the
step (7 Hz with 1 ms steps) keeps its mean rate. `<update_rate>0</update_rate>` renders at
every step.

If gz-sim can render on demand (gz-sim pull request 4405), the system asks for a frame only
at the steps where some sensor's period starts (30 Hz and 10 Hz sensors: 30 frames per sim
second), and the scene is not rendered at every simulation step.

## Use the SDF sensors of a world/robot

The plugin can take the standard SDF `<sensor>`s of links, as worlds and robot models have
them (and URDFs, through `<gazebo>` tags), instead of sensors declared inside its
`<plugin>`: the robot's description stays as it is, and its sensors publish in ROS 2 with
`rosidl::Buffer`s, without `ros_gz_bridge`. The types are those of the table above:
`camera`, `rgbd_camera`, `depth_camera`, `wideanglecamera`, `thermal_camera`,
`segmentation_camera`, `boundingbox_camera` and `gpu_lidar` (and their aliases). Other types
(IMU, contact, ...) are left to Gazebo.

In a world, for every SDF sensor of the world, also of models spawned later:

```xml
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
  <render_engine>ogre2</render_engine>
</plugin>
<plugin filename="gz_sensors_rosidl_buffer-system"
        name="gz_sensors_rosidl_buffer::RosidlBufferSensors">
  <mode>gpu</mode>
  <storage>cuda</storage>
  <rate>30</rate>
  <sdf_sensors>true</sdf_sensors>
</plugin>
```

Or in a robot, for its own sensors only: a `<plugin>` of the model, or in a URDF (the world
still needs the Sensors system):

```xml
<gazebo>
  <plugin filename="gz_sensors_rosidl_buffer-system"
          name="gz_sensors_rosidl_buffer::RosidlBufferSensors">
    <mode>gpu</mode>
    <storage>cuda</storage>
  </plugin>
</gazebo>
```

In a model `<sdf_sensors>` is `true` by default; a world's plugin leaves the sensors of a
model with its own plugin to it (so a world can use one mode and a robot another, without
publishing twice). The model form fits a robot that is spawned into worlds you do not
write; the world form, a world whose sensors you want all at once. Both are the same
system, and the plugin's own elements still work alongside.

Each SDF sensor is made as Gazebo's Sensors system and gz-sensors make it, so its messages
are those `ros_gz_bridge` would give for Gazebo's sensor:

- **Properties**: `<camera>` image size, `<horizontal_fov>`, `<clip>`, `<anti_aliasing>`
  (a camera), `<lens>` (`<intrinsics>` and `<projection>`, which set the projection and the
  CameraInfo; a wide angle camera's mapping), `<noise>` (camera, RGB-D and depth cameras),
  `<segmentation_type>`, `<box_type>`, `<format>` `L8`/`L16` of a thermal camera and the
  `<resolution>`, `<min_temp>` and `<max_temp>` of gz-sim's ThermalSensor system in it;
  `<lidar>` `<scan>` samples and angles, `<range>` and `<noise>`. They are applied as for
  the plugin's own elements (see the sections above).
- **Pose**: the sensor's pose in its link, resolved by gz-sim (`relative_to` included); the
  sensor moves with the link.
- **Topics**: those of Gazebo's sensor, from `<topic>` (relative to the model's namespace) or,
  without it, Gazebo's default (`/world/<world>/model/<model>/link/<link>/sensor/<sensor>/image`, ...):

  | SDF type | Topics, from the base topic `T` | `CameraInfo` |
  |---|---|---|
  | `camera`, `wideanglecamera`, `thermal_camera` | `T` | `T` with its last part replaced by `camera_info` |
  | `depth_camera` | `T`, `T/points` (while subscribed) | the same |
  | `rgbd_camera` | `T/image`, `T/depth_image`, `T/points` (while subscribed) | `T/camera_info` |
  | `segmentation_camera` | `T/colored_map`, `T/labels_map` | `T/camera_info` |
  | `boundingbox_camera` | `T` (boxes), `T_image` | `T` with its last part replaced by `camera_info` |
  | `gpu_lidar` | `T` (`LaserScan`, the middle ring), `T/points` | |

  A camera's `<camera_info_topic>` (relative to the model's namespace) replaces the default
  `CameraInfo` topic. As in Gazebo, a camera that is not the first one of its link gets a
  stereo baseline, the Y distance to the first one, in its `CameraInfo` (`P`'s
  `tx = -fx * baseline`), for stereo pairs.
  Characters that ROS names do not allow (`-`, `.`, a digit starting a token) become `_`.
- **Frames**: the `frame_id` (of every message, `CameraInfo` too) is the sensor's
  `<frame_id>` (or `<gz_frame_id>`) if it has one, which the robot's TF tree (robot_state_publisher) is expected to have; else, as in
  Gazebo, its scoped name `<model>::<link>::<sensor>`, and the plugin publishes its pose in
  `/tf_static` from the link's frame (the link's name).
- **Rate**: its `<update_rate>`, as a plugin element's (see
  [Use it in a world](#use-it-in-a-world)); 0, SDF's default, renders at every simulation
  step, as in Gazebo. The plugin's `<rate>` does not apply to SDF sensors.

What the plugin does not do yet is logged for each sensor and left out: `<distortion>`,
`<triggered>`, `<depth_camera><clip>`, camera image formats other than `R8G8B8` (the image
is `rgb8`), and a lidar `<resolution>` other than 1. `<noise>` is applied where Gazebo's
sensor has it (see above), else ignored with a warning. As in the rest of the plugin, a wide angle camera applies `<cutoff_angle>` and
`<env_texture_size>`, which gz-sensors ignores.

Checked on the example robot (`world:=sdf_sensors`): with the same SDF, each message is
byte for byte the one of Gazebo's own sensor at the same sim time (camera, RGB-D image and
depth, depth camera, thermal camera, the LaserScan; the wide angle camera with gz-sensors'
cutoff angle), in both modes, and so are the `CameraInfo`s' K and P but the wide angle
camera's (Gazebo gives it SDF's default intrinsics; here they come from its lens).

**Gazebo's own sensors.** Gazebo's Sensors system also makes its own sensor of each SDF
sensor, but renders a sensor only while it has gz-transport subscribers: its
`RunOnce` turns off the sensors without connections before rendering. Without
`ros_gz_bridge` or `gz topic` on those topics, they cost no render time, only the memory of
their render targets. Measured with the plugin in the `gpu` mode and 4 sensors (camera
1280x720, RGB-D and depth cameras 640x480, lidar 1800x16, all at 30 Hz):

| The 4 sensors as | Real time factor | Plugin render, per sensor frame | GPU memory |
|---|---|---|---|
| plugin elements | 0.94, 0.93 | 0.76 to 0.85 ms | 527 MiB |
| SDF `<sensor>`s | 0.94, 0.94 | 0.73 to 0.80 ms | 705 MiB |
| SDF `<sensor>`s, with a gz-transport subscriber to each | 0.73, 0.75 | | 708 MiB |

So do not bridge the same sensors with `ros_gz_bridge` too: Gazebo would then render each of
them a second time.

Models can be spawned and removed while the simulation runs: the sensors of a spawned model
start once its links are in the render scene, and stop (publishers and render objects
destroyed) when it is removed; spawned again, they are made again. The `/tf_static` parent
frame is the link's name alone, as robot_state_publisher names a URDF's links: two robots
with the same link names need their own `<frame_id>`s.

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

## Source layout

```
gz_sensors_rosidl_buffer/
├── src/
│   ├── plugin/rosidl_buffer_sensors.cpp   the Gazebo system
│   ├── rendering/                         GPU conversion of the render textures
│   │   ├── gl_packer.{hpp,cpp}             (texture -> message bytes) and the lidar noise
│   │   └── range_noise.hpp
│   └── compression/                       the compressed outputs (own CMakeLists.txt)
│       ├── compression.{hpp,cpp}           settings, encoder interface, worker pool
│       ├── image/                          JPEG/PNG on the CPU, nvJPEG on the GPU
│       └── cloudini/                       cloudini on the CPU; gpu/: its first stage in CUDA
└── test/                                  the same folders as src/
```

Sources include each other relative to `src/` (`#include "compression/compression.hpp"`).
`src/compression/` uses Gazebo only for its log messages: its libraries (`-compression`,
`-cloudini`, `-cloudini-gpu`) take a ROS message and give the compressed one.

## Troubleshooting

- **`Failed to load system plugin: ... gz_sensors_rosidl_buffer-system`**: the workspace is
  not sourced in that terminal (`source ~/ws/install/setup.bash`).
- **No topics**: the Sensors system is missing from the world, or comes after this
  system.
- **A sensor refused with `[...] is not a ROS topic name`, or for its size or range**: a
  sensor that cannot be made is left out with an error, and the others go on. The topics of
  a plugin element come from its name (`/<name>/image`, ...): use a name that is a ROS name
  (letters, digits and `_`, not starting with a digit), or give its `<topic>`. Sizes and
  sample counts must be at least 1, and `0 < near < far` (a lidar's `near` can be 0).
- **`storage '...' is not available for the gpu mode`** (nothing is published, RViz shows
  no images): this build has no such storage (the message lists the ones it has). Most
  often the plugin was built before the storage: set `GZ_SENSORS_ROSIDL_BUFFER_WITH_CUDA=1`
  (or `_WITH_QC=1`) and rebuild it with
  `colcon build --packages-select gz_sensors_rosidl_buffer --cmake-force-configure`. Or use
  the `cpu` mode.
- **`qc` storage, a sensor refused with "a row must be a multiple of 64 bytes"**: use a
  camera width that is a multiple of 64 pixels (16 for a depth camera, 32 for a `mono16`
  thermal camera), or a lidar with a multiple of 8 samples.
- **A thermal image all at the ambient temperature**: the objects have no temperature: add
  gz-sim's Thermal system to their visuals (see [Thermal camera](#thermal-camera)).

## Status

Experimental, as `rosidl::Buffer` and its storage backends are. The `gpu` mode is tested
with `cuda_buffer` for every sensor, and with `qc_buffer` for the camera, the RGB-D camera
(image and depth) and the lidar's point cloud, with Gazebo built from the Rolling vendor
packages.

## License

[Apache 2.0](LICENSE).
