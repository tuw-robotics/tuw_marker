# Copyright 2026 TU Wien Robotics
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the TU Wien Robotics nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


"""
Detect ArUco markers with OpenCV and publish them as marker_msgs/MarkerDetection.

Reads <namespace>/<image> and <namespace>/<camera_info>, publishes
<namespace>/marker/detection.

Usage:
ros2 launch marker_aruco_opencv aruco_detector.launch.py
ros2 launch marker_aruco_opencv aruco_detector.launch.py namespace:=p1a image_compressed:=true
ros2 launch marker_aruco_opencv aruco_detector.launch.py publish_debug_image:=true
ros2 launch marker_aruco_opencv aruco_detector.launch.py open_debug_image:=true
ros2 launch marker_aruco_opencv aruco_detector.launch.py dictionary:=5X5_100 marker_size:=0.1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='namespace of the node and its topics'),
        DeclareLaunchArgument(
            'image', default_value='camera/image_raw',
            description='camera image topic (without /compressed)'),
        DeclareLaunchArgument(
            'camera_info', default_value='camera/camera_info',
            description='camera_info topic'),
        DeclareLaunchArgument(
            'image_compressed', default_value='false',
            description='subscribe <image>/compressed'),
        DeclareLaunchArgument(
            'detection_topic', default_value='marker/detection',
            description='topic of the published marker_msgs/MarkerDetection'),
        DeclareLaunchArgument(
            'dictionary', default_value='4X4_50',
            description='ArUco dictionary, e.g. 4X4_50, 5X5_100, APRILTAG_36h11'),
        DeclareLaunchArgument(
            'marker_size', default_value='0.0742',
            description='[m] side length of the black square'),
        DeclareLaunchArgument(
            'publish_debug_image', default_value='false',
            description='publish the image with the detections drawn on marker/image'),
        DeclareLaunchArgument(
            'open_debug_image', default_value='false',
            description='show the image with the detections drawn in an OpenCV window'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='use the simulation / bag time'),
        Node(
            package='marker_aruco_opencv',
            executable='aruco_detector',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            remappings=[
                ('image_raw', LaunchConfiguration('image')),
                ('image_raw/compressed', [LaunchConfiguration('image'), '/compressed']),
                ('camera_info', LaunchConfiguration('camera_info')),
                ('marker/detection', LaunchConfiguration('detection_topic')),
            ],
            parameters=[{
                'dictionary': LaunchConfiguration('dictionary'),
                'marker_size': ParameterValue(
                    LaunchConfiguration('marker_size'), value_type=float),
                'image_compressed': ParameterValue(
                    LaunchConfiguration('image_compressed'), value_type=bool),
                'publish_debug_image': ParameterValue(
                    LaunchConfiguration('publish_debug_image'), value_type=bool),
                'open_debug_image': ParameterValue(
                    LaunchConfiguration('open_debug_image'), value_type=bool),
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            }]),
    ])
