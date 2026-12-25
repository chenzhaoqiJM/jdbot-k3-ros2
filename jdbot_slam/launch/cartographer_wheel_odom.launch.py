"""Run the existing Cartographer mapping pipeline with chassis odometry."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    share = get_package_share_directory('jdbot_slam')
    mapping = os.path.join(share, 'launch', 'cartographer.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument(
            'odom_topic', default_value='/odom_base',
            description='Wheel odometry topic (nav_msgs/Odometry)'),
        GroupAction(actions=[
            SetRemap(src='odom', dst=LaunchConfiguration('odom_topic')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(mapping),
                launch_arguments={'configuration_basename': 'wheel_odom.lua'}.items()),
        ]),
    ])
