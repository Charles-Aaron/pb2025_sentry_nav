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

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")

    namespace = LaunchConfiguration("namespace")
    map_yaml_file = LaunchConfiguration("map")
    use_sim_time = LaunchConfiguration("use_sim_time")
    autostart = LaunchConfiguration("autostart")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    params_file = LaunchConfiguration("params_file")
    use_composition = LaunchConfiguration("use_composition")
    container_name = LaunchConfiguration("container_name")
    container_name_full = (namespace, "/", container_name)
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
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
    plain_slam_config_dir = PathJoinSubstitution(
        [FindPackageShare("plain_slam_ros2"), "config"]
    )
    use_small_gicp_non_plain_condition = IfCondition(
        PythonExpression(
            [use_small_gicp_relocalization, " and '", lio_backend, "' != 'plain_slam_ros2'"]
        )
    )
    use_small_gicp_plain_condition = IfCondition(
        PythonExpression(
            [use_small_gicp_relocalization, " and '", lio_backend, "' == 'plain_slam_ros2'"]
        )
    )
    use_static_map_to_odom_condition = IfCondition(
        PythonExpression(["not ", use_small_gicp_relocalization])
    )

    lifecycle_nodes = ["map_server"]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file}

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map", description="Full path to map yaml file to load"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value="",
        description="Full path to prior PCD file to load",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "params", "nav2_params.yaml"),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="False",
        description="Use composed bringup if True",
    )

    declare_container_name_cmd = DeclareLaunchArgument(
        "container_name",
        default_value="nav2_container",
        description="the name of container that nodes will load in if use composition",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    declare_lio_backend_cmd = DeclareLaunchArgument(
        "lio_backend",
        default_value="small_point_lio",
        description="LIO backend: point_lio, small_point_lio, plain_slam_ros2, fast_lio, or faster_lio",
    )

    declare_use_small_gicp_relocalization_cmd = DeclareLaunchArgument(
        "use_small_gicp_relocalization",
        default_value="False",
        description="Whether to start small_gicp_relocalization for map-based localization",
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

    start_point_lio_node = Node(
        condition=LaunchConfigurationEquals("lio_backend", "point_lio"),
        package="point_lio",
        executable="pointlio_mapping",
        name="point_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[
            configured_params,
            {"prior_pcd.prior_pcd_map_path": prior_pcd_file},
        ],
        arguments=["--ros-args", "--log-level", log_level],
    )

    start_small_point_lio_node = Node(
        condition=LaunchConfigurationEquals("lio_backend", "small_point_lio"),
        package="small_point_lio",
        executable="small_point_lio_node",
        name="small_point_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[
            configured_params,
            {
                "prior_pcd_file": prior_pcd_file,
                "auto_initial_registration": small_point_lio_auto_initial_registration,
                "init_pose": ParameterValue(
                    [
                        [initial_pose_x],
                        [initial_pose_y],
                        [initial_pose_z],
                        [initial_pose_roll],
                        [initial_pose_pitch],
                        [initial_pose_yaw],
                    ],
                    value_type=list[float],
                ),
            },
        ],
        arguments=["--ros-args", "--log-level", log_level],
    )

    start_plain_slam_ros2_node = Node(
        condition=LaunchConfigurationEquals("lio_backend", "plain_slam_ros2"),
        package="plain_slam_ros2",
        executable="lio_3d_node",
        name="plain_slam_ros2",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        parameters=[configured_params, {"param_files_dir": plain_slam_config_dir}],
        arguments=["--ros-args", "--log-level", log_level],
    )

    start_fast_lio_node = Node(
        condition=LaunchConfigurationEquals("lio_backend", "fast_lio"),
        package="fast_lio",
        executable="fastlio_mapping",
        name="fast_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        remappings=[
            ("/Odometry", "aft_mapped_to_init"),
            ("/cloud_registered", "cloud_registered"),
            ("/cloud_effected", "cloud_effected"),
            ("/cloud_registered_body", "cloud_registered_body"),
            ("/path", "path"),
            ("/location_map", "location_map"),
            ("/Laser_map", "Laser_map"),
        ],
        parameters=[configured_params],
        arguments=["--ros-args", "--log-level", log_level],
    )

    start_faster_lio_node = Node(
        condition=LaunchConfigurationEquals("lio_backend", "faster_lio"),
        package="faster_lio",
        executable="run_mapping_online",
        name="faster_lio",
        output="screen",
        respawn=use_respawn,
        respawn_delay=2.0,
        remappings=[
            ("Odometry", "aft_mapped_to_init"),
            ("cloud_registered_effect_world", "cloud_effected"),
        ],
        parameters=[configured_params],
        arguments=["--ros-args", "--log-level", log_level],
    )

    load_nodes = GroupAction(
        condition=IfCondition(PythonExpression(["not ", use_composition])),
        actions=[
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                package="small_gicp_relocalization",
                executable="small_gicp_relocalization_node",
                name="small_gicp_relocalization",
                condition=use_small_gicp_non_plain_condition,
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[configured_params, {"prior_pcd_file": prior_pcd_file}],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                package="small_gicp_relocalization",
                executable="small_gicp_relocalization_node",
                name="small_gicp_relocalization",
                condition=use_small_gicp_plain_condition,
                output="screen",
                respawn=use_respawn,
                respawn_delay=2.0,
                parameters=[
                    configured_params,
                    {
                        "prior_pcd_file": prior_pcd_file,
                        "auto_initial_registration": False,
                    },
                ],
                arguments=["--ros-args", "--log-level", log_level],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="map_to_odom_static_tf",
                condition=use_static_map_to_odom_condition,
                output="screen",
                arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
            ),
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                arguments=["--ros-args", "--log-level", log_level],
                parameters=[
                    {"use_sim_time": use_sim_time},
                    {"autostart": autostart},
                    {"bond_timeout": 20.0},
                    {"node_names": lifecycle_nodes},
                ],
            ),
        ],
    )

    load_composable_nodes = LoadComposableNodes(
        condition=IfCondition(use_composition),
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package="nav2_map_server",
                plugin="nav2_map_server::MapServer",
                name="map_server",
                parameters=[configured_params],
            ),
            ComposableNode(
                package="nav2_lifecycle_manager",
                plugin="nav2_lifecycle_manager::LifecycleManager",
                name="lifecycle_manager_localization",
                parameters=[
                    {
                        "use_sim_time": use_sim_time,
                        "autostart": autostart,
                        "bond_timeout": 20.0,
                        "node_names": lifecycle_nodes,
                    }
                ],
            ),
        ],
    )

    load_composable_small_gicp_node = LoadComposableNodes(
        condition=IfCondition(
            PythonExpression(
                [
                    "(",
                    use_composition,
                    ") and (",
                    use_small_gicp_relocalization,
                    ") and ('",
                    lio_backend,
                    "' != 'plain_slam_ros2')",
                ]
            )
        ),
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package="small_gicp_relocalization",
                plugin="small_gicp_relocalization::SmallGicpRelocalizationNode",
                name="small_gicp_relocalization",
                parameters=[configured_params, {"prior_pcd_file": prior_pcd_file}],
            ),
        ],
    )

    load_composable_small_gicp_plain_slam_node = LoadComposableNodes(
        condition=IfCondition(
            PythonExpression(
                [
                    "(",
                    use_composition,
                    ") and (",
                    use_small_gicp_relocalization,
                    ") and ('",
                    lio_backend,
                    "' == 'plain_slam_ros2')",
                ]
            )
        ),
        target_container=container_name_full,
        composable_node_descriptions=[
            ComposableNode(
                package="small_gicp_relocalization",
                plugin="small_gicp_relocalization::SmallGicpRelocalizationNode",
                name="small_gicp_relocalization",
                parameters=[
                    configured_params,
                    {
                        "prior_pcd_file": prior_pcd_file,
                        "auto_initial_registration": False,
                    },
                ],
            ),
        ],
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_container_name_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_lio_backend_cmd)
    ld.add_action(declare_use_small_gicp_relocalization_cmd)
    ld.add_action(declare_small_point_lio_auto_initial_registration_cmd)
    ld.add_action(declare_initial_pose_x_cmd)
    ld.add_action(declare_initial_pose_y_cmd)
    ld.add_action(declare_initial_pose_z_cmd)
    ld.add_action(declare_initial_pose_roll_cmd)
    ld.add_action(declare_initial_pose_pitch_cmd)
    ld.add_action(declare_initial_pose_yaw_cmd)

    # Add the actions to launch all of the localiztion nodes
    ld.add_action(start_point_lio_node)
    ld.add_action(start_small_point_lio_node)
    ld.add_action(start_plain_slam_ros2_node)
    ld.add_action(start_fast_lio_node)
    ld.add_action(start_faster_lio_node)
    ld.add_action(load_nodes)
    ld.add_action(load_composable_nodes)
    ld.add_action(load_composable_small_gicp_node)
    ld.add_action(load_composable_small_gicp_plain_slam_node)

    return ld
