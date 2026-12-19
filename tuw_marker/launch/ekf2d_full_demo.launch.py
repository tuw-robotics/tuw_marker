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
Full EKF demo on a recorded bag of the real robot p1a: marker detection, map and self-localization.

The config files are the copies in tuw_marker/config.

Plays only the topics /clock, camera image and camera_info, robot_description, tf and tf_static of
the bag p1a_2026-12-11_16-12-37_zstd (raw camera image, the recorded detections are not played)
and starts, all in the namespace p1a and on the bag time (use_sim_time):
  - aruco_detector of marker_aruco_opencv (config/marker_aruco_opencv/playground-180x300.yml)
    on camera/image_raw, publishes marker/detection and the debug image marker/image
  - marker_server and ekf2D, included with ekf_and_map.launch.py of marker_ekf2d
    (config/marker_server/playground-180x300.yml, config/marker_ekf2d/playground-180x300.yml)
  - rviz (config/rviz/ekf2d_full.rviz of tuw_marker)

Usage:
ros2 launch tuw_marker ekf2d_full_demo.launch.py
ros2 launch tuw_marker ekf2d_full_demo.launch.py rate:=0.5
ros2 launch tuw_marker ekf2d_full_demo.launch.py aruco_params_file:=/path/to/aruco_detector.yml
ros2 launch tuw_marker ekf2d_full_demo.launch.py bag_url:=none   # no download

If the bag is missing, <bag name>.tar is downloaded from the shared Google Drive folder bag_url
and extracted next to the bag path, by default into rosbag/ of the tuw_marker source package
(see tuw_marker/rosbag_download.py).
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tuw_marker.rosbag_download import BAG_FOLDER_URL, default_bag_dir, ensure_bag

DEFAULT_BAG = 'p1a_2026-12-11_16-12-37_zstd'

# bag topics that are played, relative to the namespace p1a of the bag
BAG_TOPICS = [
    'camera/camera_info',
    'camera/image_raw',
    'robot_description',
    'tf',
    'tf_static',
]

# /tf and /tf_static into the namespace: <namespace>/tf, <namespace>/tf_static
TF_REMAPPINGS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

EKF_SHARE = get_package_share_path('marker_ekf2d')
DEMO_SHARE = get_package_share_path('tuw_marker')


def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    rate = LaunchConfiguration('rate').perform(context)

    # downloads the bag if it is missing
    bag = ensure_bag(LaunchConfiguration('bag').perform(context),
                     LaunchConfiguration('bag_url').perform(context))

    # detects the markers in camera/image_raw, publishes marker/detection (read by ekf2D)
    detector = Node(
        package='marker_aruco_opencv',
        executable='aruco_detector',
        namespace=namespace,
        output='screen',
        remappings=TF_REMAPPINGS + [
            ('image_raw', 'camera/image_raw'),
            ('image_raw/compressed', 'camera/image_raw/compressed'),
            ('camera_info', 'camera/camera_info')],
        parameters=[LaunchConfiguration('aruco_params_file'), {'use_sim_time': True}])

    # ekf2D and marker_server
    ekf_and_map = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(EKF_SHARE, 'launch', 'ekf_and_map.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': 'true',
            'markers_file': LaunchConfiguration('markers_file'),
            'params_file': LaunchConfiguration('ekf_params_file'),
        }.items())

    # same remappings as imr_bringup rviz.launch.py, so the rviz tools (2D Pose Estimate, ...)
    # stay in the namespace
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        namespace=namespace,
        arguments=['-d', LaunchConfiguration('rviz_config'),
                   '-t', '{NAMESPACE} - {CONFIG_PATH}/{CONFIG_FILENAME} - RViz2'],
        output='screen',
        remappings=TF_REMAPPINGS + [
            ('/camera_info', 'camera_info'),
            ('/camera/camera_info', 'camera/camera_info'),
            ('/goal_pose', 'goal_pose'),
            ('/clicked_point', 'clicked_point'),
            ('/initialpose', 'initialpose')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    # Only the selected topics are played, the recorded detections (marker, aruco_detections)
    # are not. The bag of the real robot has no /clock, so the player publishes it from the bag
    # time (--clock). The bag topics are recorded with the namespace p1a, for another namespace
    # they are remapped.
    play = ['ros2', 'bag', 'play', bag, '--rate', rate, '--clock',
            '--topics', '/clock'] + [f'/p1a/{t}' for t in BAG_TOPICS]
    if namespace != 'p1a':
        play += ['--remap'] + [f'/p1a/{t}:=/{namespace}/{t}' for t in BAG_TOPICS]
    player = ExecuteProcess(cmd=play, output='screen')

    return [
        detector,
        ekf_and_map,
        rviz,
        # give the nodes and rviz time to subscribe, so tf_static is not missed
        TimerAction(
            period=float(LaunchConfiguration('delay').perform(context)), actions=[player]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='p1a',
            description='namespace of the nodes, rviz and the bag topics'),
        DeclareLaunchArgument(
            'bag', default_value=os.path.join(default_bag_dir(), DEFAULT_BAG),
            description='bag to play (folder with metadata.yaml)'),
        DeclareLaunchArgument(
            'bag_url', default_value=BAG_FOLDER_URL,
            description='shared Google Drive folder with <bag name>.tar, downloaded if the bag '
                        'is missing, none = no download'),
        DeclareLaunchArgument(
            'rate', default_value='1.0',
            description='playback speed of the bag'),
        DeclareLaunchArgument(
            'delay', default_value='2.0',
            description='[s] wait before the bag is played, so the nodes and rviz are up'),
        DeclareLaunchArgument(
            'aruco_params_file',
            default_value=os.path.join(
                DEMO_SHARE, 'config', 'marker_aruco_opencv', 'playground-180x300.yml'),
            description='parameter file of the aruco_detector'),
        DeclareLaunchArgument(
            'markers_file',
            default_value=os.path.join(
                DEMO_SHARE, 'config', 'marker_server', 'playground-180x300.yml'),
            description='markers file published by marker_server on marker/map'),
        DeclareLaunchArgument(
            'ekf_params_file',
            default_value=os.path.join(
                DEMO_SHARE, 'config', 'marker_ekf2d', 'playground-180x300.yml'),
            description='parameter file of ekf2D'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='start rviz'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(DEMO_SHARE, 'config', 'rviz', 'ekf2d_full.rviz'),
            description='rviz config file'),
        OpaqueFunction(function=launch_setup),
    ])
