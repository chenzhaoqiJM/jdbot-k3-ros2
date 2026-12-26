"""Run the existing Cartographer mapping pipeline with chassis odometry."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    share = get_package_share_directory('jdbot_slam')
    mapping = os.path.join(share, 'launch', 'cartographer.launch.py')
    config = IfElseSubstitution(
        LaunchConfiguration('loop_closure'), 'wheel_odom_loop.lua', 'wheel_odom.lua')
    return LaunchDescription([
        DeclareLaunchArgument(
            'odom_topic', default_value='/odom_base',
            description='Wheel odometry topic (nav_msgs/Odometry)'),
        DeclareLaunchArgument(
            'loop_closure', default_value='false', choices=['true', 'false'],
            description='Enable loop closure constraints and periodic pose graph optimization'),
        GroupAction(actions=[
            SetRemap(src='odom', dst=LaunchConfiguration('odom_topic')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(mapping),
                launch_arguments={'configuration_basename': config}.items()),
        ]),
    ])
