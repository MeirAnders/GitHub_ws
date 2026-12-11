"""只启动参数面板（不启动 Gazebo / Nav2）。

适合已经用别的终端跑着仿真和导航的场景：
    ros2 launch fishbot_panel panel.launch.py
然后浏览器打开 http://127.0.0.1:8088
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_dir = get_package_share_directory("fishbot_panel")
    default_params = os.path.join(package_dir, "config", "panel.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "host", default_value="127.0.0.1",
                description="HTTP 监听地址；0.0.0.0 允许局域网访问",
            ),
            DeclareLaunchArgument(
                "port", default_value="8088", description="HTTP 端口"
            ),
            DeclareLaunchArgument(
                "use_sim_time", default_value="true",
                description="与 Gazebo 仿真时间保持一致",
            ),
            DeclareLaunchArgument(
                "params_file", default_value=default_params,
                description="面板节点参数文件",
            ),
            DeclareLaunchArgument(
                "cmd_vel_input", default_value="/cmd_vel_nav",
                description="Nav2 控制器输出话题（Humble 默认 /cmd_vel_nav）",
            ),
            DeclareLaunchArgument(
                "cmd_vel_output", default_value="/cmd_vel_governed",
                description="限速后发给 Gazebo 的话题",
            ),
            DeclareLaunchArgument(
                "autoload", default_value="true",
                description="启动时自动读取上次保存的参数",
            ),
            Node(
                package="fishbot_panel",
                executable="panel",
                name="fishbot_panel",
                output="screen",
                emulate_tty=True,
                parameters=[
                    LaunchConfiguration("params_file"),
                    {
                        "host": LaunchConfiguration("host"),
                        "port": ParameterValue(
                            LaunchConfiguration("port"), value_type=int
                        ),
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "cmd_vel_input": LaunchConfiguration("cmd_vel_input"),
                        "cmd_vel_output": LaunchConfiguration("cmd_vel_output"),
                        "autoload": ParameterValue(
                            LaunchConfiguration("autoload"), value_type=bool
                        ),
                    },
                ],
            ),
        ]
    )
