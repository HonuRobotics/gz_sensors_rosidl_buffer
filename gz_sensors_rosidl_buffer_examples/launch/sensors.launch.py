# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Gazebo with the example world: every kind of sensor of gz_sensors_rosidl_buffer in ROS 2.

  ros2 launch gz_sensors_rosidl_buffer_examples sensors.launch.py [mode:=cpu|gpu]
      [storage:=cuda|qc|cpu] [headless:=true] [rviz:=true] [world:=sensors|sdf_sensors]

Topics:
  sensor_msgs/Image: /camera/image, /rgbd/image, /rgbd/depth, /depth/depth,
    /fisheye/image, /segmentation/colored_map, /segmentation/labels_map, /boxes/image,
    /thermal/image
  sensor_msgs/CompressedImage: <each image topic>/compressed (encoded while subscribed;
    not the depth images)
  sensor_msgs/PointCloud2: /rgbd/points, /depth/points (while subscribed), /lidar/points,
    /laser/points
  point_cloud_interfaces/CompressedPointCloud2 (point_cloud_transport's cloudini, while
    subscribed): /rgbd/points/cloudini, /depth/points/cloudini, /lidar/points/cloudini,
    /laser/points/cloudini
  sensor_msgs/LaserScan: /laser/scan
  sensor_msgs/CameraInfo: /camera/camera_info, /rgbd/camera_info, /depth/camera_info,
    /fisheye/camera_info, /segmentation/camera_info, /boxes/camera_info,
    /thermal/camera_info
  vision_msgs/Detection2DArray: /boxes/boxes
  /tf_static, from rig's link to each sensor.

world:=sdf_sensors: the same kinds of sensors as standard SDF <sensor>s of a robot, with the
topics of Gazebo's sensors (see worlds/sdf_sensors.sdf.in; rviz/sensors.rviz does not show
them).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def gazebo(context):
    mode = LaunchConfiguration('mode').perform(context)
    storage = LaunchConfiguration('storage').perform(context)
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    name = LaunchConfiguration('world').perform(context)
    share = get_package_share_directory('gz_sensors_rosidl_buffer_examples')
    with open(os.path.join(share, 'worlds', name + '.sdf.in')) as f:
        world = f.read().replace('@MODE@', mode).replace('@STORAGE@', storage)
    path = os.path.join(tempfile.mkdtemp(prefix='gz_sensors_rosidl_buffer_'), name + '.sdf')
    with open(path, 'w') as f:
        f.write(world)
    cmd = ['gz', 'sim', '-r', path]
    if headless:
        cmd[2:2] = ['-s', '--headless-rendering']
    return [ExecuteProcess(cmd=cmd, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='cpu',
                              description='cpu: CPU rosidl::Buffers; gpu: accelerator storage'),
        DeclareLaunchArgument('storage', default_value='cuda',
                              description='storage of the gpu mode: cuda, qc or cpu'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='only the server, rendering without a display'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='RViz with the images and the point cloud'),
        DeclareLaunchArgument('world', default_value='sensors',
                              description='sensors: the elements of the plugin; sdf_sensors: '
                              'the SDF <sensor>s of a robot'),
        OpaqueFunction(function=gazebo),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(get_package_share_directory(
                 'gz_sensors_rosidl_buffer_examples'), 'rviz', 'sensors.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
