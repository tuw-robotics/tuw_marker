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
EKF self-localization with its marker map: starts ekf2D and the marker map server.

marker_server (package marker_server) publishes the known markers of markers_file on
<namespace>/marker/map, ekf2D reads them there and the detections on <namespace>/marker/detection
(see detection_topic).

Usage:
ros2 launch marker_ekf2d ekf_and_map.launch.py
ros2 launch marker_ekf2d ekf_and_map.launch.py namespace:=p1a use_sim_time:=true
ros2 launch marker_ekf2d ekf_and_map.launch.py namespace:=p1a detection_topic:=marker \
    initial_x:=-1.0

tf and tf_static are relative topics in the namespace (<namespace>/tf, <namespace>/tf_static).
Used by ekf2d.launch.py of tuw_marker.
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'marker_ekf2d'

# /tf and /tf_static into the namespace: <namespace>/tf, <namespace>/tf_static
TF_REMAPPINGS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

SHARE = get_package_share_path(PACKAGE)

# launch arguments
namespace_arg = DeclareLaunchArgument(
    'namespace', default_value='', description='namespace of ekf2D and marker_server'
)
use_sim_time_arg = DeclareLaunchArgument(
    'use_sim_time',
    default_value='false',
    choices=['true', 'false'],
    description='use the /clock topic (simulation or bag playback)',
)
markers_file_arg = DeclareLaunchArgument(
    'markers_file',
    default_value=os.path.join(SHARE, 'config', 'marker_server', 'playground-180x300.yml'),
    description='markers file published by marker_server on marker/map',
)
params_file_arg = DeclareLaunchArgument(
    'params_file',
    default_value=os.path.join(SHARE, 'config', 'marker_ekf2d', 'ekf2d.yml'),
    description='parameter file of ekf2D',
)
detection_topic_arg = DeclareLaunchArgument(
    'detection_topic',
    default_value='marker/detection',
    description='topic of the marker detections read by ekf2D (e.g. marker for aruco_tracker)',
)
initial_x_arg = DeclareLaunchArgument(
    'initial_x',
    default_value='',
    description='[m] initial pose of the filter, empty = value of params_file',
)
initial_y_arg = DeclareLaunchArgument(
    'initial_y',
    default_value='',
    description='[m] initial pose of the filter, empty = value of params_file',
)
initial_yaw_arg = DeclareLaunchArgument(
    'initial_yaw',
    default_value='',
    description='[rad] initial pose of the filter, empty = value of params_file',
)


def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    markers_file = LaunchConfiguration('markers_file').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)
    detection_topic = LaunchConfiguration('detection_topic').perform(context)

    # initial pose launch arguments override the params file, empty = value of the params file
    overrides = {'use_sim_time': use_sim_time}
    for name in ('initial_x', 'initial_y', 'initial_yaw'):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = float(value)

    # known markers on <namespace>/marker/map, read by ekf2D
    marker_server = Node(
        package='marker_server',
        executable='marker_server',
        name='marker_server',
        namespace=namespace,
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'markers_file': markers_file}],
    )

    remappings = list(TF_REMAPPINGS)
    if detection_topic != 'marker/detection':
        remappings.append(('marker/detection', detection_topic))
    ekf2d = Node(
        package=PACKAGE,
        executable='ekf2D',
        name='ekf2d',
        namespace=namespace,
        output='screen',
        remappings=remappings,
        parameters=[params_file, overrides],
    )

    return [marker_server, ekf2d]


def generate_launch_description():
    return LaunchDescription(
        [
            namespace_arg,
            use_sim_time_arg,
            markers_file_arg,
            params_file_arg,
            detection_topic_arg,
            initial_x_arg,
            initial_y_arg,
            initial_yaw_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )
