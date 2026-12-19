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
Demo: ArUco marker detection on a recorded bag of the real robot p1a, shown in RViz2.

Plays the bag 2026-12-11_16-12-37_camera_10s_zstd (first 10 s, camera image, camera_info,
tf of p1a, topics without namespace: /camera/image_raw, /camera/camera_info, /tf, /tf_static),
starts the aruco_detector of marker_aruco_opencv with
config/marker_aruco_opencv/playground-180x300.yml (copy in tuw_marker)
and rviz (config/rviz/aruco_opencv.rviz of tuw_marker), all on the bag time
(use_sim_time).

Usage:
ros2 launch tuw_marker aruco_opencv.launch.py
ros2 launch tuw_marker aruco_opencv.launch.py rate:=0.5
ros2 launch tuw_marker aruco_opencv.launch.py bag:=/path/to/other_bag
ros2 launch tuw_marker aruco_opencv.launch.py params_file:=/path/to/aruco_detector.yml
ros2 launch tuw_marker aruco_opencv.launch.py bag_url:=none   # no download

If the bag is missing, <bag name>.tar is downloaded from the shared Google Drive folder bag_url
and extracted next to the bag path, by default into rosbag/ of the tuw_marker source package
(see tuw_marker/rosbag_download.py).
"""

import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from tuw_marker.rosbag_download import BAG_FOLDER_URL, default_bag_dir, ensure_bag

PACKAGE = 'marker_aruco_opencv'  # the detector
DEFAULT_BAG = '2026-12-11_16-12-37_camera_10s_zstd'

DEMO_SHARE = get_package_share_path('tuw_marker')


def launch_setup(context):
    # downloads the bag if it is missing
    bag = ensure_bag(LaunchConfiguration('bag').perform(context),
                     LaunchConfiguration('bag_url').perform(context))

    # parameters from params_file, the topics of the bag: camera/image_raw, camera/camera_info
    detector = Node(
        package=PACKAGE,
        executable='aruco_detector',
        output='screen',
        remappings=[
            ('image_raw', 'camera/image_raw'),
            ('image_raw/compressed', 'camera/image_raw/compressed'),
            ('camera_info', 'camera/camera_info')],
        parameters=[LaunchConfiguration('params_file'), {'use_sim_time': True}])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    # the real robot publishes no /clock, so the player publishes it from the bag time
    rate = LaunchConfiguration('rate').perform(context)
    player = ExecuteProcess(
        cmd=['ros2', 'bag', 'play', bag, '--rate', rate, '--clock'],
        output='screen')

    return [
        detector,
        rviz,
        # give the detector and rviz time to subscribe, so tf_static is not missed
        TimerAction(
            period=float(LaunchConfiguration('delay').perform(context)), actions=[player]),
    ]


def generate_launch_description():
    return LaunchDescription([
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
            description='[s] wait before the bag is played, so the detector and rviz are up'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                DEMO_SHARE, 'config', PACKAGE, 'playground-180x300.yml'),
            description='parameter file of the aruco_detector'),
        DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false'],
            description='start rviz'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(DEMO_SHARE, 'config', 'rviz', 'aruco_opencv.rviz'),
            description='rviz config file'),
        OpaqueFunction(function=launch_setup),
    ])
