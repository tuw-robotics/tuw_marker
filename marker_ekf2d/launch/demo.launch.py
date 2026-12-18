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
Demo of the EKF self-localization on a recorded bag of the real robot p1a.

Plays config/rosbag/p1a_2026-12-11_16-12-37_jpeg90, includes ekf_and_map.launch.py (ekf2D with
config/selfloc/ekf2d.yml and the marker map server with
config/marker_server/playground-180x300.yml) and starts rviz (config/rviz/default.rviz),
all in the namespace p1a and on the bag time (use_sim_time).

Usage:
ros2 launch marker_ekf2d demo.launch.py
ros2 launch marker_ekf2d demo.launch.py rate:=0.5
ros2 launch marker_ekf2d demo.launch.py bag:=/path/to/other_bag
ros2 launch marker_ekf2d demo.launch.py params_file:=/path/to/ekf2d.yml initial_x:=0.5
ros2 launch marker_ekf2d demo.launch.py bag_url:=none   # no download

If the bag is missing, <bag name>.tar is downloaded from the shared Google Drive folder bag_url
and extracted next to the bag path, e.g. into config/rosbag (in the install folder a link to the
source folder, so it is kept).

The bag holds the detected markers (p1a/marker, played on p1a/marker/detection), odometry and
the camera transform (p1a/tf, p1a/tf_static) and the camera image as jpeg
(p1a/camera/image_raw/compressed); no aruco tracker is needed.
tf and tf_static are relative topics in the namespace (p1a/tf, p1a/tf_static), as in the bag.
"""

from html import unescape
import os
import re
import tarfile
import urllib.request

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

PACKAGE = 'marker_ekf2d'
DEFAULT_BAG = 'p1a_2026-12-11_16-12-37_jpeg90'

# /tf and /tf_static into the namespace: <namespace>/tf, <namespace>/tf_static
TF_REMAPPINGS = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

SHARE = get_package_share_path(PACKAGE)

# shared Google Drive folder ("anyone with the link") with the bags as <bag name>.tar
BAG_FOLDER_URL = 'https://drive.google.com/drive/folders/1WO_m5T_iMdLxNYM4qXDlnpnwY6goz-9W'
USER_AGENT = {'User-Agent': 'Mozilla/5.0'}


def gdrive_folder_files(folder_url):
    """Name -> file id of the files in a shared Google Drive folder (link or id)."""
    match = re.search(r'folders/([\w-]+)', folder_url) or re.search(r'id=([\w-]+)', folder_url)
    folder_id = match.group(1) if match else folder_url
    # the embedded folder view is a plain html list of the files, no login or API key needed
    request = urllib.request.Request(
        f'https://drive.google.com/embeddedfolderview?id={folder_id}', headers=USER_AGENT
    )
    with urllib.request.urlopen(request, timeout=30) as response:
        page = response.read().decode('utf-8', errors='replace')
    entries = re.findall(r'id="entry-([\w-]+)".*?class="flip-entry-title">(.*?)</div>', page, re.S)
    return {unescape(name): file_id for file_id, name in entries}


def gdrive_download(file_id, path):
    """Download a shared Google Drive file, confirm=t skips the virus scan page of large files."""
    url = f'https://drive.usercontent.google.com/download?id={file_id}&export=download&confirm=t'
    request = urllib.request.Request(url, headers=USER_AGENT)
    with urllib.request.urlopen(request, timeout=60) as response, open(path + '.part', 'wb') as f:
        if 'text/html' in response.headers.get('Content-Type', ''):
            raise RuntimeError(
                f'Google Drive sent a web page instead of the file {file_id}, is it shared?'
            )
        size = int(response.headers.get('Content-Length', 0))
        done, next_report = 0, 0.0
        while chunk := response.read(1 << 20):
            f.write(chunk)
            done += len(chunk)
            if size and done / size >= next_report:
                print(
                    f'  {os.path.basename(path)}: {done / 1e6:.0f} / {size / 1e6:.0f} MB',
                    flush=True,
                )
                next_report += 0.1
    os.replace(path + '.part', path)


def fetch_bag(bag, folder_url):
    """Download <bag name>.tar from the shared folder and extract it next to the bag path."""
    bag_dir, bag_name = os.path.split(os.path.normpath(bag))
    tar_name = bag_name + '.tar'
    files = gdrive_folder_files(folder_url)
    if tar_name not in files:
        raise RuntimeError(
            f'{tar_name} is not in {folder_url}, there are: {", ".join(sorted(files))}'
        )
    os.makedirs(bag_dir, exist_ok=True)
    tar_path = os.path.join(bag_dir, tar_name)
    print(f'downloading {tar_name} from {folder_url} into {bag_dir}', flush=True)
    gdrive_download(files[tar_name], tar_path)
    print(f'extracting {tar_name}', flush=True)
    with tarfile.open(tar_path) as tar:
        tar.extractall(
            bag_dir, filter='data'
        )  # 'data': no absolute paths, no links out of bag_dir
    os.remove(tar_path)


# launch arguments
namespace_arg = DeclareLaunchArgument(
    'namespace', default_value='p1a', description='namespace of ekf2D, rviz and the bag topics'
)
bag_arg = DeclareLaunchArgument(
    'bag',
    default_value=os.path.join(SHARE, 'config', 'rosbag', DEFAULT_BAG),
    description='bag to play (folder with metadata.yaml)',
)
bag_url_arg = DeclareLaunchArgument(
    'bag_url',
    default_value=BAG_FOLDER_URL,
    description='shared Google Drive folder with <bag name>.tar, downloaded if the bag is '
    'missing, none = no download',
)
rate_arg = DeclareLaunchArgument(
    'rate', default_value='1.0', description='playback speed of the bag'
)
delay_arg = DeclareLaunchArgument(
    'delay',
    default_value='2.0',
    description='[s] wait before the bag is played, so ekf2D and rviz are up',
)
markers_file_arg = DeclareLaunchArgument(
    'markers_file',
    default_value=os.path.join(SHARE, 'config', 'marker_server', 'playground-180x300.yml'),
    description='markers file published by marker_server on marker/map',
)
params_file_arg = DeclareLaunchArgument(
    'params_file',
    default_value=os.path.join(SHARE, 'config', 'selfloc', 'ekf2d.yml'),
    description='parameter file of ekf2D',
)
rviz_arg = DeclareLaunchArgument(
    'rviz', default_value='true', choices=['true', 'false'], description='start rviz'
)
rviz_config_arg = DeclareLaunchArgument(
    'rviz_config',
    default_value=os.path.join(SHARE, 'config', 'rviz', 'default.rviz'),
    description='rviz config file',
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
    bag = LaunchConfiguration('bag').perform(context)
    rate = LaunchConfiguration('rate').perform(context)
    rviz_config = LaunchConfiguration('rviz_config').perform(context)

    bag_url = LaunchConfiguration('bag_url').perform(context)
    if bag_url.lower() in ('', 'none', 'false'):
        bag_url = ''
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')) and bag_url:
        fetch_bag(bag, bag_url)
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f'no bag (folder with metadata.yaml) at {bag}')

    # ekf2D and marker_server, the launch arguments are passed on unchanged
    ekf_and_map = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(SHARE, 'launch', 'ekf_and_map.launch.py')),
        launch_arguments={
            'namespace': namespace,
            'use_sim_time': 'true',
            'markers_file': LaunchConfiguration('markers_file'),
            'params_file': LaunchConfiguration('params_file'),
            'initial_x': LaunchConfiguration('initial_x'),
            'initial_y': LaunchConfiguration('initial_y'),
            'initial_yaw': LaunchConfiguration('initial_yaw'),
        }.items(),
    )

    # same remappings as imr_bringup rviz.launch.py, so the rviz tools (2D Pose Estimate, ...)
    # stay in the namespace
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        namespace=namespace,
        arguments=[
            '-d',
            rviz_config,
            '-t',
            '{NAMESPACE} - {CONFIG_PATH}/{CONFIG_FILENAME} - RViz2',
        ],
        output='screen',
        remappings=TF_REMAPPINGS
        + [
            ('/camera_info', 'camera_info'),
            ('/camera/camera_info', 'camera/camera_info'),
            ('/goal_pose', 'goal_pose'),
            ('/clicked_point', 'clicked_point'),
            ('/initialpose', 'initialpose'),
        ],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    # The bag topics are recorded with the namespace p1a (/p1a/tf, /p1a/marker, ...). For another
    # namespace they are remapped. The detections were recorded on marker, ekf2D reads them on
    # marker/detection.
    # The real robot publishes no /clock, so the player publishes it from the bag time.
    play = [
        'ros2',
        'bag',
        'play',
        bag,
        '--rate',
        rate,
        '--clock',
        '--remap',
        f'/p1a/marker:=/{namespace}/marker/detection',
    ]
    if namespace != 'p1a':
        play += [
            f'/p1a/{t}:=/{namespace}/{t}'
            for t in (
                'tf',
                'tf_static',
                'aruco_detections',
                'robot_description',
                'camera/camera_info',
                'camera/image_raw/compressed',
            )
        ]
    player = ExecuteProcess(cmd=play, output='screen')

    return [
        ekf_and_map,
        rviz,
        # give ekf2D and rviz time to subscribe, so the first markers and tf_static are not missed
        TimerAction(period=float(LaunchConfiguration('delay').perform(context)), actions=[player]),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            namespace_arg,
            bag_arg,
            bag_url_arg,
            rate_arg,
            delay_arg,
            markers_file_arg,
            params_file_arg,
            rviz_arg,
            rviz_config_arg,
            initial_x_arg,
            initial_y_arg,
            initial_yaw_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )
