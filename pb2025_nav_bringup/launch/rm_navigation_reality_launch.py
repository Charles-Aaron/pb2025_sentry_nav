# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


import os

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    use_web_adapter = LaunchConfiguration("use_web_adapter")
    use_rosbridge = LaunchConfiguration("use_rosbridge")
    rosbridge_port = LaunchConfiguration("rosbridge_port")
    lio_backend = LaunchConfiguration("lio_backend")
    use_small_gicp_relocalization = LaunchConfiguration("use_small_gicp_relocalization")
    small_point_lio_auto_initial_registration = LaunchConfiguration(
        "small_point_lio_auto_initial_registration"
    )
    initial_pose_x = LaunchConfiguration("initial_pose_x")
    initial_pose_y = LaunchConfiguration("initial_pose_y")
    initial_pose_z = LaunchConfiguration("initial_pose_z")
    initial_pose_roll = LaunchConfiguration("initial_pose_roll")
    initial_pose_pitch = LaunchConfiguration("initial_pose_pitch")
    initial_pose_yaw = LaunchConfiguration("initial_pose_yaw")
    use_pointcloud_filter = LaunchConfiguration("use_pointcloud_filter")
    terrain_registered_scan_topic = LaunchConfiguration("terrain_registered_scan_topic")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and run slam_toolbox-based mapping/localization",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmul_2024",
        description="Select world: 'rmul_2024' or 'rmuc_2024' (map file share the same name as the this parameter)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "reality", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",#False
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(
            bringup_dir, "config", "reality", "nav2_params_mppi.yaml"
        ),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        default_value="False",
        description="Whether to start the robot state publisher",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
    )

    declare_use_web_adapter_cmd = DeclareLaunchArgument(
        "use_web_adapter",
        default_value="True",
        description="Whether to start web_adapter node",
    )

    declare_use_rosbridge_cmd = DeclareLaunchArgument(
        "use_rosbridge",
        default_value="True",
        description="Whether to start rosbridge websocket server",
    )

    declare_lio_backend_cmd = DeclareLaunchArgument(
        "lio_backend",
        default_value="small_point_lio",
        description="LIO backend: point_lio, small_point_lio, plain_slam_ros2, fast_lio, or faster_lio",
    )

    declare_use_small_gicp_relocalization_cmd = DeclareLaunchArgument(
        "use_small_gicp_relocalization",
        default_value="False",
        description="Whether to enable small_gicp_relocalization in map-based localization mode",
    )

    declare_small_point_lio_auto_initial_registration_cmd = DeclareLaunchArgument(
        "small_point_lio_auto_initial_registration",
        default_value="True",
        description="Whether small_point_lio should run ICP relocalization automatically at startup",
    )

    declare_initial_pose_x_cmd = DeclareLaunchArgument(
        "initial_pose_x",
        default_value="0.0",
        description="Initial pose x in map/odom frame",
    )

    declare_initial_pose_y_cmd = DeclareLaunchArgument(
        "initial_pose_y",
        default_value="0.0",
        description="Initial pose y in map/odom frame",
    )

    declare_initial_pose_z_cmd = DeclareLaunchArgument(
        "initial_pose_z",
        default_value="0.0",
        description="Initial pose z in map/odom frame",
    )

    declare_initial_pose_roll_cmd = DeclareLaunchArgument(
        "initial_pose_roll",
        default_value="0.0",
        description="Initial pose roll in radians",
    )

    declare_initial_pose_pitch_cmd = DeclareLaunchArgument(
        "initial_pose_pitch",
        default_value="0.0",
        description="Initial pose pitch in radians",
    )

    declare_initial_pose_yaw_cmd = DeclareLaunchArgument(
        "initial_pose_yaw",
        default_value="0.0",
        description="Initial pose yaw in radians",
    )

    declare_rosbridge_port_cmd = DeclareLaunchArgument(
        "rosbridge_port",
        default_value="9090",
        description="Port for rosbridge websocket server",
    )

    declare_use_pointcloud_filter_cmd = DeclareLaunchArgument(
        "use_pointcloud_filter",
        default_value="True",
        description="Whether to run plc_pointcloud_filter before terrain_analysis",
    )

    declare_terrain_registered_scan_topic_cmd = DeclareLaunchArgument(
        "terrain_registered_scan_topic",
        default_value="filter_cloud",
        description="Topic remapped to terrain_analysis registered_scan input",
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={},
            convert_types=True,
        ),
        allow_substs=True,
    )

    # start_robot_state_publisher_cmd = IncludeLaunchDescription(
    #     PythonLaunchDescriptionSource(
    #         os.path.join(launch_dir, "robot_state_publisher_launch.py")
    #     ),
    #     # NOTE: This startup file is only used when the navigation module is standalone
    #     condition=IfCondition(use_robot_state_pub),
    #     launch_arguments={
    #         "namespace": namespace,
    #         "use_sim_time": use_sim_time,
    #     }.items(),
    # )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "rviz_launch.py")),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "bringup_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "use_sim_time": use_sim_time,
            "params_file": params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
            "lio_backend": lio_backend,
            "use_small_gicp_relocalization": use_small_gicp_relocalization,
            "small_point_lio_auto_initial_registration": small_point_lio_auto_initial_registration,
            "initial_pose_x": initial_pose_x,
            "initial_pose_y": initial_pose_y,
            "initial_pose_z": initial_pose_z,
            "initial_pose_roll": initial_pose_roll,
            "initial_pose_pitch": initial_pose_pitch,
            "initial_pose_yaw": initial_pose_yaw,
            "use_pointcloud_filter": use_pointcloud_filter,
            "terrain_registered_scan_topic": terrain_registered_scan_topic,
        }.items(),
    )

    joy_teleop_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, "joy_teleop_launch.py")),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "joy_config_file": params_file,
        }.items(),
    )

    web_adapter_cmd = Node(
        package="web_adapter",
        executable="web_adapter_node",
        name="web_adapter",
        output="screen",
        namespace=namespace,
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(use_web_adapter),
    )

    try:
        get_package_prefix("rosbridge_server")
        rosbridge_pkg_available = True
    except PackageNotFoundError:
        rosbridge_pkg_available = False

    if rosbridge_pkg_available:
        rosbridge_cmd = Node(
            package="rosbridge_server",
            executable="rosbridge_websocket",
            name="rosbridge_websocket",
            output="screen",
            parameters=[{"port": ParameterValue(rosbridge_port, value_type=int)}],
            condition=IfCondition(use_rosbridge),
        )
    else:
        rosbridge_cmd = LogInfo(
            condition=IfCondition(use_rosbridge),
            msg=(
                "[rm_navigation_reality_launch] rosbridge_server is not installed; "
                "skip rosbridge websocket. Install 'ros-humble-rosbridge-suite' "
                "or launch with use_rosbridge:=False."
            )
        )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_use_web_adapter_cmd)
    ld.add_action(declare_use_rosbridge_cmd)
    ld.add_action(declare_rosbridge_port_cmd)
    ld.add_action(declare_lio_backend_cmd)
    ld.add_action(declare_use_small_gicp_relocalization_cmd)
    ld.add_action(declare_small_point_lio_auto_initial_registration_cmd)
    ld.add_action(declare_initial_pose_x_cmd)
    ld.add_action(declare_initial_pose_y_cmd)
    ld.add_action(declare_initial_pose_z_cmd)
    ld.add_action(declare_initial_pose_roll_cmd)
    ld.add_action(declare_initial_pose_pitch_cmd)
    ld.add_action(declare_initial_pose_yaw_cmd)
    ld.add_action(declare_use_pointcloud_filter_cmd)
    ld.add_action(declare_terrain_registered_scan_topic_cmd)

    # Add the actions to launch all of the navigation nodes
    # ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(joy_teleop_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(web_adapter_cmd)
    ld.add_action(rosbridge_cmd)

    return ld
