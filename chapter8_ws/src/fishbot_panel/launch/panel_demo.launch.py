"""一键演示：Gazebo + Nav2 + RViz + 参数面板。

    ros2 launch fishbot_panel panel_demo.launch.py

Gazebo 的差速控制器会被重映射为订阅 /cmd_vel_governed，
这样面板的限速/急停/手动遥控才能真正作用到仿真机器人上。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory("fishbot_description")
    nav_pkg = get_package_share_directory("fishbot_navigation2")
    panel_pkg = get_package_share_directory("fishbot_panel")

    use_sim_time = LaunchConfiguration("use_sim_time")
    cmd_vel_output = LaunchConfiguration("cmd_vel_output")
    port = LaunchConfiguration("port")
    panel_url = PythonExpression(
        ["'http://127.0.0.1:' + '", port, "'"]
    )

    start_sim = IfCondition(LaunchConfiguration("start_sim"))
    start_nav = IfCondition(LaunchConfiguration("start_nav"))
    start_panel = IfCondition(LaunchConfiguration("start_panel"))
    open_browser = IfCondition(LaunchConfiguration("open_browser"))

    # 用 GroupAction(scoped=True) 隔离作用域，避免 gzserver.launch.py 声明的
    # params_file='' 泄漏到 navigation2.launch.py
    gazebo = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(desc_pkg, "launch", "gazebo_sim.launch.py")
                ),
                launch_arguments={"cmd_vel_topic": cmd_vel_output}.items(),
                condition=start_sim,
            )
        ],
    )

    nav2 = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_pkg, "launch", "navigation2.launch.py")
                ),
                launch_arguments={
                    "map": LaunchConfiguration("map"),
                    "params_file": LaunchConfiguration("nav2_params_file"),
                    "use_sim_time": use_sim_time,
                    "start_rviz": LaunchConfiguration("start_rviz"),
                }.items(),
                condition=start_nav,
            )
        ],
    )

    panel = Node(
        package="fishbot_panel",
        executable="panel",
        name="fishbot_panel",
        output="screen",
        emulate_tty=True,
        parameters=[
            os.path.join(panel_pkg, "config", "panel.yaml"),
            {
                "host": LaunchConfiguration("host"),
                "port": ParameterValue(port, value_type=int),
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "cmd_vel_input": LaunchConfiguration("cmd_vel_input"),
                "cmd_vel_output": cmd_vel_output,
            },
        ],
        condition=start_panel,
    )

    # 等 Gazebo / Nav2 把节点拉起来后再开浏览器，用户体验更好
    browser = TimerAction(
        period=3.0,
        actions=[
            ExecuteProcess(cmd=["xdg-open", panel_url], output="screen")
        ],
        condition=open_browser,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("start_sim", default_value="true",
                                  description="是否启动 Gazebo 仿真"),
            DeclareLaunchArgument("start_nav", default_value="true",
                                  description="是否启动 Nav2 + RViz"),
            DeclareLaunchArgument("start_panel", default_value="true",
                                  description="是否启动参数面板"),
            DeclareLaunchArgument("start_rviz", default_value="true",
                                  description="Nav2 启动时是否同时打开 RViz"),
            DeclareLaunchArgument("open_browser", default_value="true",
                                  description="3 秒后自动用 xdg-open 打开面板"),
            DeclareLaunchArgument("host", default_value="127.0.0.1"),
            DeclareLaunchArgument("port", default_value="8088"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "cmd_vel_input", default_value="/cmd_vel_nav",
                description="Nav2 控制器输出话题",
            ),
            DeclareLaunchArgument(
                "cmd_vel_output", default_value="/cmd_vel_governed",
                description="限速后发给 Gazebo 的话题",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=os.path.join(nav_pkg, "maps", "room.yaml"),
                description="地图 yaml 路径",
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=os.path.join(nav_pkg, "config", "nav2_params.yaml"),
                description="Nav2 参数 yaml 路径",
            ),
            gazebo,
            nav2,
            panel,
            browser,
        ]
    )
