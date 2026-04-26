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

"""
一键启动：Gazebo 仿真世界 + 机器人 spawn + 导航栈。

等价于先执行：
  ros2 launch rmu_gazebo_simulator bringup_sim.launch.py
再执行：
  ros2 launch pb2025_nav_bringup rm_navigation_simulation_launch.py world:=<world> slam:=<slam> ...

注意：Gazebo 使用的世界由 rmu_gazebo_simulator/config/gz_world.yaml 中的 world 决定，
请保证与本 launch 的 world 参数一致（例如均为 rmuc_2025）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    bringup_launch_dir = os.path.join(bringup_dir, "launch")
    sim_pkg_dir = get_package_share_directory("rmu_gazebo_simulator")
    sim_launch_dir = os.path.join(sim_pkg_dir, "launch")

    world = LaunchConfiguration("world", default="rmuc_2025")
    slam = LaunchConfiguration("slam", default="False")
    namespace = LaunchConfiguration("namespace", default="red_standard_robot1")
    use_rviz = LaunchConfiguration("use_rviz", default="True")
    use_light_rviz = LaunchConfiguration("use_light_rviz", default="False")
    use_gui = LaunchConfiguration("use_gui", default="True")
    gui_delay = LaunchConfiguration("gui_delay", default="15.0")

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="rmuc_2025",
        description="World name (e.g. rmuc_2025, rmul_2025). Should match rmu_gazebo_simulator config/gz_world.yaml.",
    )
    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="If True, run SLAM (mapping); if False, run localization with prior map.",
    )
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="red_standard_robot1",
        description="Top-level namespace.",
    )
    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz",
        default_value="True",
        description="Whether to start RViz.",
    )
    declare_use_light_rviz_cmd = DeclareLaunchArgument(
        "use_light_rviz",
        default_value="False",
        description="Use lightweight RViz config to reduce lag (fewer displays, 10Hz).",
    )
    declare_use_gui_cmd = DeclareLaunchArgument(
        "use_gui",
        default_value="True",
        description="Whether to start Gazebo GUI window",
    )
    declare_gui_delay_cmd = DeclareLaunchArgument(
        "gui_delay",
        default_value="15.0",
        description="Delay (seconds) before starting Gazebo GUI",
    )

    # 1) Gazebo 仿真世界 + 机器人 spawn + 裁判系统
    bringup_sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(sim_launch_dir, "bringup_sim.launch.py")),
        launch_arguments={
            "use_gui": use_gui,
            "gui_delay": gui_delay,
        }.items(),
    )

    # 2) 导航栈 + RViz + 手柄
    nav_sim_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_launch_dir, "rm_navigation_simulation_launch.py")),
        launch_arguments={
            "world": world,
            "slam": slam,
            "namespace": namespace,
            "use_rviz": use_rviz,
            "use_light_rviz": use_light_rviz,
        }.items(),
    )

    ld = LaunchDescription()
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_light_rviz_cmd)
    ld.add_action(declare_use_gui_cmd)
    ld.add_action(declare_gui_delay_cmd)
    ld.add_action(bringup_sim_cmd)
    ld.add_action(nav_sim_cmd)
    return ld
