"""由 lidar_nav2.launch.py 传入地图、定位方式和容器参数."""
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode


# 两种定位节点都会发布 map → odom，同一时间只能启动一个。
# 每项依次为 ROS 包名、独立进程可执行文件、组件类名。
LOCALIZERS = {
    'ofl': ('jdbot_ofl', 'ofl_localizer', 'jdbot_ofl::Localizer'),
    'amcl': ('nav2_amcl', 'amcl', 'nav2_amcl::AmclNode'),
}


def launch_localization(context):
    """先激活地图服务，再激活所选定位节点，确保定位时已有地图."""
    method = LaunchConfiguration('localization').perform(context)
    composed = IfCondition(LaunchConfiguration('use_composition')).evaluate(context)
    params = LaunchConfiguration('params_file')
    clock = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    def node(name, package, executable, plugin, parameters):
        options = dict(name=name, package=package, parameters=parameters,
                       remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
        if composed:
            return ComposableNode(plugin=plugin, **options)
        return Node(executable=executable, output='screen', **options)

    nodes = [
        node('map_server', 'nav2_map_server', 'map_server', 'nav2_map_server::MapServer',
             [params, {**clock, 'yaml_filename': LaunchConfiguration('map')}]),
        node(method, *LOCALIZERS[method], [params, clock]),
        node('lifecycle_manager_localization', 'nav2_lifecycle_manager', 'lifecycle_manager',
             'nav2_lifecycle_manager::LifecycleManager',
             [{**clock, 'autostart': LaunchConfiguration('autostart'),
               'node_names': ['map_server', method]}]),
    ]
    if not composed:
        return nodes
    return [LoadComposableNodes(target_container=LaunchConfiguration('container_name'),
                                composable_node_descriptions=nodes)]


def generate_launch_description():
    """等入口参数解析完成后再选择定位节点和运行方式."""
    return LaunchDescription([OpaqueFunction(function=launch_localization)])
