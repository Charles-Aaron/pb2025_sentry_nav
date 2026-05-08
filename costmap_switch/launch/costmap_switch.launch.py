import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # 获取包共享目录和参数文件路径/red_standard_robot1
    pkg_share = get_package_share_directory('costmap_switch')
    config_path = os.path.join(pkg_share, 'config', 'costmap_switch.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    namespace = LaunchConfiguration('namespace', default='red_standard_robot1')

    # 用 RewrittenYaml 将 yaml 的 root_key 动态替换为带有 namespace 的完全限定名，
    # 这样 ROS2 才能正确匹配节点名并加载参数（否则会回退到 C++ 默认值）
    configured_params = RewrittenYaml(
        source_file=config_path,
        root_key=namespace,
        param_rewrites={'use_sim_time': use_sim_time},
        convert_types=True)

    costmap_switch_node = Node(
        package='costmap_switch',
        executable='costmap_switch',
        name='costmap_switch',
        namespace=namespace,
        output='screen',
        remappings=[
            ('/tf', 'tf'),
            ('/tf_static', 'tf_static'),
        ],
        parameters=[configured_params],
    )

    return LaunchDescription([costmap_switch_node])
