"""
Demo of the marker_rviz displays: starts the demo node send_demo_msgs.py and rviz2.

send_demo_msgs.py publishes marker_msgs on marker_detection, marker_with_cov and marker_cov_array
and the tf map -> base_link, rviz2 shows them with the config config/rviz/demo.rviz.

Usage:
ros2 launch marker_rviz demo.launch.py
ros2 launch marker_rviz demo.launch.py rviz:=false   # only the demo node
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory('marker_rviz'), 'config', 'rviz', 'demo.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='start rviz2'),
        DeclareLaunchArgument('rviz_config', default_value=rviz_config,
                              description='rviz2 config file'),
        Node(
            package='marker_rviz',
            executable='send_demo_msgs.py',
            name='send_demo_msgs',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            condition=IfCondition(LaunchConfiguration('rviz')),
            output='screen',
        ),
    ])
