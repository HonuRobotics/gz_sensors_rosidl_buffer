# Measurements

What the plugin costs and what reaches a subscriber: [compression](#compression-measurements)
(raw against compressed topics, CPU against GPU encoders) and the
[real time factor](#real-time-factor) of each way of publishing sensors from Gazebo. The
plugin itself is described in the [README](../README.md).

## Compression: measurements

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

## Real time factor

How much each path slows the simulation down, with 1 to 16 sensors of a kind in an empty
world, and in a packing cell (a warehouse with a belt, an arm, products and 3 cameras).
The simulation steps at 1 ms and runs as fast as it can up to real time: a real time factor
of 1.00 means the sensors cost nothing to the simulation.

![What each column measures: the render thread over one camera period](columns.svg)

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

