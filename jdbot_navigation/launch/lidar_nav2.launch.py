import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
    SetEnvironmentVariable, Shutdown,
)
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('jdbot_navigation')
    nav2 = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    config = os.path.join(share, 'config')
    map_file = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    autostart = LaunchConfiguration('autostart', default='true')
    common = {
        'use_sim_time': use_sim_time,
        'autostart': autostart,
        'params_file': LaunchConfiguration('params'),
    }

    return LaunchDescription([
        SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE',
            EnvironmentVariable(
                'FASTRTPS_DEFAULT_PROFILES_FILE',
                default_value=os.path.join(config, 'fastdds-nav2.xml'))),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'map', 'my_map.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(
            config, 'jdbot_diff_mppi_theta.yaml')),
        DeclareLaunchArgument('localization', default_value='amcl', choices=['amcl', 'ofl']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'bringup_launch.py')),
            condition=LaunchConfigurationEquals('localization', 'amcl'),
            launch_arguments={**common, 'map': map_file}.items()),
        # Start only the map server from Nav2 localization. OFL owns map -> odom.
        GroupAction(condition=LaunchConfigurationEquals('localization', 'ofl'), actions=[
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 parameters=[{'yaml_filename': map_file, 'use_sim_time': use_sim_time}],
                 output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_localization', output='screen',
                 parameters=[{'autostart': autostart, 'use_sim_time': use_sim_time,
                              'node_names': ['map_server']}]),
            Node(package='jdbot_ofl', executable='ofl_localizer', output='screen',
                 parameters=[{'use_sim_time': use_sim_time}],
                 on_exit=Shutdown(reason='OFL localizer exited')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(nav2, 'navigation_launch.py')),
                launch_arguments={**common, 'use_composition': 'False'}.items()),
        ]),
    ])
