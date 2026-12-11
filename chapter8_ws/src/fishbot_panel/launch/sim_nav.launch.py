"""Gazebo + Nav2 + RViz（终端 TUI 的标准配套启动）。

    # 终端 1
    ros2 launch fishbot_panel sim_nav.launch.py
    # 终端 2
    ros2 run fishbot_panel tui

注意：Gazebo 的差速控制器被重映射为订阅 /cmd_vel_governed，
由 TUI/面板内置的限速器接管速度；这样速度、角速度、急停能立即生效。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    desc_pkg = get_package_share_directory("fishbot_description")
    nav_pkg = get_package_share_directory("fishbot_navigation2")

    use_sim_time = LaunchConfiguration("use_sim_time")
    cmd_vel_output = LaunchConfiguration("cmd_vel_output")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_pkg, "launch", "gazebo_sim.launch.py")
        ),
        launch_arguments={"cmd_vel_topic": cmd_vel_output}.items(),
        condition=IfCondition(LaunchConfiguration("start_sim")),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_pkg, "launch", "navigation2.launch.py")
        ),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "use_sim_time": use_sim_time,
            "start_rviz": LaunchConfiguration("start_rviz"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("start_nav")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_sim", default_value="true"),
            DeclareLaunchArgument("start_nav", default_value="true"),
            DeclareLaunchArgument("start_rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "cmd_vel_output", default_value="/cmd_vel_governed",
                description="Gazebo 差速控制器订阅的速度话题",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(nav_pkg, "maps", "room.yaml"),
                description="地图 yaml 路径",
            ),
            gazebo,
            nav2,
        ]
    )
