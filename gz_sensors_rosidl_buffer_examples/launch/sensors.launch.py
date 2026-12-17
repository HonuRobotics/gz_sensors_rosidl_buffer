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
"""Gazebo with the example world: a camera, an RGB-D camera, a depth camera and a lidar.
"""Gazebo with the example world: a camera, an RGB-D camera and two lidars in ROS 2.
"""Gazebo with the example world: cameras (pinhole, RGB-D, wide angle) and a lidar in ROS 2.
"""Gazebo with the example world: a camera, an RGB-D camera, a lidar, a thermal camera.
"""Gazebo with the example world: a camera, an RGB-D camera, a segmentation camera and a lidar.
"""Gazebo with the example world: cameras and a lidar in ROS 2.

  ros2 launch gz_sensors_rosidl_buffer_examples sensors.launch.py [mode:=cpu|gpu]
      [storage:=cuda|qc] [headless:=true] [rviz:=true]

Topics: /camera/image, /rgbd/image, /rgbd/depth, /depth/depth (sensor_msgs/Image) and
/lidar/points (sensor_msgs/PointCloud2); /tf_static, from rig's link to each sensor.
Topics: /camera/image, /rgbd/image, /rgbd/depth (sensor_msgs/Image), /lidar/points and
/laser/points (sensor_msgs/PointCloud2), /laser/scan (sensor_msgs/LaserScan); /tf_static,
from rig's link to each sensor.
Topics: /camera/image, /rgbd/image, /rgbd/depth, /fisheye/image (sensor_msgs/Image) and
Topics: /camera/image, /rgbd/image, /rgbd/depth (sensor_msgs/Image), /rgbd/points and
Topics: /camera/image, /rgbd/image, /rgbd/depth, /thermal/image (sensor_msgs/Image) and
/lidar/points (sensor_msgs/PointCloud2); /tf_static, from rig's link to each sensor.
Topics: /camera/image, /rgbd/image, /rgbd/depth, /segmentation/colored_map,
/segmentation/labels_map (sensor_msgs/Image) and /lidar/points (sensor_msgs/PointCloud2);
Topics: /camera/image, /rgbd/image, /rgbd/depth, /boxes/image (sensor_msgs/Image),
/boxes/boxes (vision_msgs/Detection2DArray) and /lidar/points (sensor_msgs/PointCloud2);
/tf_static, from rig's link to each sensor.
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
    share = get_package_share_directory('gz_sensors_rosidl_buffer_examples')
    with open(os.path.join(share, 'worlds', 'sensors.sdf.in')) as f:
        world = f.read().replace('@MODE@', mode).replace('@STORAGE@', storage)
    path = os.path.join(tempfile.mkdtemp(prefix='gz_sensors_rosidl_buffer_'), 'sensors.sdf')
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
                              description='storage of the gpu mode: cuda or qc'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='only the server, rendering without a display'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='RViz with the images and the point cloud'),
        OpaqueFunction(function=gazebo),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', os.path.join(get_package_share_directory(
                 'gz_sensors_rosidl_buffer_examples'), 'rviz', 'sensors.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
