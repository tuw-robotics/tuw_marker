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
Demo: publish a marker map with marker_server and show it in RViz2.

Includes marker_map.launch.py of marker_server with config/marker_server/playground-180x300.yml
(copy in tuw_marker)
and starts rviz (config/rviz/server.rviz of tuw_marker). No bag is needed.

Usage:
ros2 launch tuw_marker server.launch.py
ros2 launch tuw_marker server.launch.py markers_file:=/path/to/markers.yml
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_path('marker_server')
    demo_share = get_package_share_path('tuw_marker')
    default_markers = os.path.join(
        demo_share, 'config', 'marker_server', 'playground-180x300.yml')
    default_rviz = os.path.join(demo_share, 'config', 'rviz', 'server.rviz')
    return LaunchDescription([
        DeclareLaunchArgument(
            'markers_file', default_value=default_markers,
            description='yaml file with the marker poses'),
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz,
            description='rviz2 config file'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'marker_map.launch.py')),
            launch_arguments={'markers_file': LaunchConfiguration('markers_file')}.items()),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            output='screen'),
    ])
