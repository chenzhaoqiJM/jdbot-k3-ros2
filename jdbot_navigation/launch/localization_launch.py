"""由 lidar_nav2.launch.py 传入地图、定位方式和容器参数."""
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode


# 只有跟踪节点可以发布 map → odom。
# 每项依次为 ROS 包名、独立进程可执行文件、组件类名。
LOCALIZERS = {
    'ofl': ('jdbot_ofl', 'ofl_localizer', 'jdbot_ofl::Localizer'),
    'amcl': ('nav2_amcl', 'amcl', 'nav2_amcl::AmclNode'),
}


def launch_localization(context):
    """共用地图服务，只管理支持生命周期的定位节点."""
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

    nodes = [node('map_server', 'nav2_map_server', 'map_server', 'nav2_map_server::MapServer',
                  [params, {**clock, 'yaml_filename': LaunchConfiguration('map')}])]
    managed = ['map_server']
    actions = []
    hybrid = method == 'ofl_prism'
    if hybrid:
        # PRISM 没有生命周期接口，独立进程订阅同一份 /map，不能再启动地图服务。
        config = get_package_share_path('jdbot_navigation') / 'config' / 'prism_loc.yaml'
        actions.append(Node(
            package='prism_loc', executable='prism_loc_node_main', name='prism_loc',
            parameters=[config, clock], output='screen',
            on_exit=lambda event, ctx: [] if ctx.is_shutdown else [
                Shutdown(reason='PRISM-Loc exited')]))
    name = 'ofl' if hybrid else method
    settings = [params, clock]
    if hybrid:
        settings.append({'seed_only': True})
    nodes.append(node(name, *LOCALIZERS[name], settings))
    managed.append(name)
    nodes.append(node(
        'lifecycle_manager_localization', 'nav2_lifecycle_manager', 'lifecycle_manager',
        'nav2_lifecycle_manager::LifecycleManager',
        [{**clock, 'autostart': LaunchConfiguration('autostart'), 'node_names': managed}]))
    if composed:
        nodes = [LoadComposableNodes(target_container=LaunchConfiguration('container_name'),
                                     composable_node_descriptions=nodes)]
    return actions + nodes


def generate_launch_description():
    """等入口参数解析完成后再选择定位节点和运行方式."""
    return LaunchDescription([OpaqueFunction(function=launch_localization)])
