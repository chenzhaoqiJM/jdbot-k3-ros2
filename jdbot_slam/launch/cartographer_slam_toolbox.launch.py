"""Feed wheel-assisted Cartographer odometry to asynchronous SLAM Toolbox."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    odom_share = get_package_share_directory('cartographer_lidar_odometry')
    slam_share = get_package_share_directory('jdbot_slam')
    use_sim_time = LaunchConfiguration('use_sim_time')
    scan_topic = LaunchConfiguration('scan_topic')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('wheel_odom_topic', default_value='/odom_base'),
        # Only the local Cartographer front end publishes odom -> base_footprint.
        Node(
            package='cartographer_lidar_odometry',
            executable='lidar_odometry_node',
            name='cartographer_lidar_odometry',
            output='screen',
            parameters=[{
                'configuration_directory': os.path.join(odom_share, 'config'),
                'use_sim_time': use_sim_time,
                'scan_topic': scan_topic,
                'use_odometry': True,
                'wheel_odom_topic': LaunchConfiguration('wheel_odom_topic'),
                'publish_tf': True,
            }],
            on_exit=Shutdown(reason='Cartographer odometry stopped'),
        ),
        # SLAM Toolbox reads that TF at scan time and owns map -> odom and /map.
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                os.path.join(slam_share, 'config', 'mapper_params_online_async.yaml'),
                {
                    'use_sim_time': use_sim_time,
                    'scan_topic': scan_topic,
                    'base_frame': 'base_footprint',
                    'min_laser_range': 0.1,
                },
            ],
            on_exit=Shutdown(reason='SLAM Toolbox stopped'),
        ),
    ])
