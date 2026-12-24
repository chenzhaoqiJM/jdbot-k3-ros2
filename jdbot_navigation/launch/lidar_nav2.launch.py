"""K3 激光导航入口."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    """选择定位节点，按需启动 Nav2 组件容器."""
    share = get_package_share_directory('jdbot_navigation')
    config = os.path.join(share, 'config')
    nav2 = get_package_share_directory('nav2_bringup')
    container = 'nav2_container'
    common = {'container_name': container, 'params_file': LaunchConfiguration('params')}
    dds_profile = 'FASTRTPS_DEFAULT_PROFILES_FILE'

    # 容器也要接收完整 YAML，控制器内部创建的代价地图才能读到足迹和插件配置。
    params = ParameterFile(RewrittenYaml(
        source_file=common['params_file'],
        param_rewrites={'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'yaml_filename': LaunchConfiguration('map')},
        convert_types=True), allow_substs=True)

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'map', 'my_map.yaml')),
        DeclareLaunchArgument('params', default_value=os.path.join(
            config, 'jdbot_diff_mppi_theta.yaml')),
        DeclareLaunchArgument('localization', default_value='ofl',
                              choices=['ofl', 'amcl', 'ofl_prism']),
        DeclareLaunchArgument('use_composition', default_value='True', choices=['True', 'False']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),

        # 优先使用 Web 或终端指定的 DDS 配置，独立启动时才回退到 K3 配置。
        SetEnvironmentVariable(dds_profile, EnvironmentVariable(
            dds_profile, default_value=os.path.join(config, 'fastdds-nav2.xml'))),
        Node(condition=IfCondition(LaunchConfiguration('use_composition')),
             package='rclcpp_components', executable='component_container_isolated',
             name=container, parameters=[params, {'autostart': LaunchConfiguration('autostart')}],
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')], output='screen'),

        # 子启动文件继承同名参数。只替换 Humble 中固定使用 AMCL 的定位部分。
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization_launch.py')),
            launch_arguments=common.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'navigation_launch.py')),
            launch_arguments=common.items()),
    ])
