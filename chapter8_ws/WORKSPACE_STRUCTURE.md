# chap8_ws 工作空间目录与文件功能说明

> ROS 2 Humble 导航章节（第 8 章）练习工作空间：仿真机器人建模 → Gazebo 仿真 → Nav2 建图/导航 → 自定义全局规划插件 → 自动巡逻应用。

## 一、顶层结构

```
chap8_ws/
├── pyproject.toml          # uv 初始化的 Python 工程元数据（与 ROS 无关，仅本地 Python 工具用）
├── .venv/                  # uv 创建的 Python 3.12 虚拟环境（非 ROS 环境）
├── .vscode/                # VSCode 配置（ROS 发行版、Python/C++ 头文件路径）
├── .idea/                  # JetBrains/PyCharm 工程配置
└── src/                    # ROS 2 源码空间（7 个功能包）
```

说明：该目录不是 git 仓库；没有 `build/`、`install/`、`log/`，说明尚未在此机器（Windows）上编译，实际构建运行在 Linux/WSL 上的 `/home/scurry/chap8_ws`。

## 二、src 下各功能包

### 1. autopatrol_interfaces —— 自定义服务接口包（ament_cmake + rosidl）

```
autopatrol_interfaces/
├── CMakeLists.txt          # 用 rosidl_generate_interfaces 生成 SpeachText 服务
├── package.xml             # 声明 rosidl_interface_packages 成员组
└── srv/SpeachText.srv      # 自定义服务：请求 string text → 响应 bool result
```

### 2. autopatrol_robot —— 自动巡逻应用包（ament_python）

```
autopatrol_robot/
├── setup.py                # 注册可执行入口 patrol_node / speaker；安装 config、launch
├── setup.cfg               # ament_python 脚本安装路径
├── package.xml             # 依赖 rclpy、nav2_simple_commander
├── resource/autopatrol_robot   # 空的资源标记文件（ament 索引要求）
├── autopatrol_robot/
│   ├── __init__.py         # 包标记
│   ├── patrol_node.py      # 巡逻主节点：继承 BasicNavigator；读参数初始化位姿、遍历目标点导航、
│   │                       #   通过 TF 获取当前位姿、订阅 /camera_sensor/image_raw 到达后存图、
│   │                       #   调用 speech_text 服务播报
│   └── speaker.py          # 语音合成服务节点：提供 speech_text 服务，用 espeakng 朗读中文
├── config/patrol_config.yaml   # patrol_node 参数：initial_point(1 点) + target_points(N 个 x,y,yaw 三元组)
├── launch/autopatrol.launch.py # 同时启动 patrol_node（加载 yaml 参数）与 speaker
├── result/*.png            # 巡逻过程中按坐标命名保存的场景图片（运行产物）
└── test/test_*.py          # ament_copyright / flake8 / pep257 代码风格测试
```

### 3. fishbot_application —— Nav2 基础 API 练习包（ament_python）

```
fishbot_application/
├── setup.py                # 注册 4 个可执行入口
├── setup.cfg               # ament_python 脚本安装路径
├── package.xml             # 依赖 rclpy、geometry_msgs、nav2_simple_commander、tf2_ros
├── resource/fishbot_application
├── fishbot_application/
│   ├── __init__.py
│   ├── init_robot_pose.py  # 用 BasicNavigator.setInitialPose 给 AMCL 设定初始位姿并等待导航激活
│   ├── get_robot_pose.py   # TF2 监听，查询 map→base_footprint，打印平移/四元数/欧拉角
│   ├── nav_to_pose.py      # 单点导航：goToPose + 剩余时间反馈 + 600s 超时取消 + 结果判断
│   └── waypoint_follower.py# 多点导航：followWaypoints，打印当前路点编号与最终结果
└── test/test_*.py          # 代码风格测试
```

### 4. fishbot_description —— 机器人模型与仿真描述包（ament_cmake）

```
fishbot_description/
├── CMakeLists.txt          # 安装 launch / urdf / config / world 到 share
├── package.xml             # 依赖 urdf、xacro、robot_state_publisher、joint_state_publisher、rviz2
├── launch/
│   ├── display_robot.launch.py  # xacro 展开 → robot_state_publisher + joint_state_publisher + RViz 模型显示
│   └── gazebo_sim.launch.py     # 启动 Gazebo、world、spawn_entity 生成机器人，并依次加载
│                                #   fishbot_joint_state_broadcaster 与 fishbot_diff_drive_controller
├── config/
│   ├── fishbot_ros2_controller.yaml  # controller_manager：joint_state_broadcaster、effort、diff_drive
│   │                                 #   （轮距 0.20、轮半径 0.032、odom/base_footprint 帧）
│   └── rviz/display_model.rviz、rviz.rviz   # 两套 RViz 布局文件
├── urdf/
│   ├── first_robot.urdf / first_robot.urdf.xacro  # 入门示例：圆柱车体 + 上下两个 IMU 方块
│   ├── fishbot.gv / fishbot.pdf                  # 由 URDF 生成的关节树（graphviz 图 / PDF）
│   └── fishbot/
│       ├── fishbot.urdf.xacro        # 总装入口：include 各子模块并调用宏，拼出完整 fishbot
│       ├── base.urdf.xacro           # base_footprint → base_link 圆柱底盘（含碰撞/视觉/惯性）
│       ├── common_inertia.xacro      # 长方体/圆柱/球体惯性张量宏
│       ├── fishbot.ros2_control.xacro# ros2_control 声明（gazebo_ros2_control 硬件、左右轮 velocity/effort
│       │                             #   接口）+ 控制器 yaml 引用与 cmd_vel、odom 话题重映射
│       ├── actuator/
│       │   ├── wheel.urdf.xacro      # 左右驱动轮（continuous 关节，绕 y 轴，高摩擦）
│       │   └── caster.urdf.xacro     # 前后支撑万向球（fixed 关节，零摩擦）
│       ├── sensor/
│       │   ├── laser.urdf.xacro      # 雷达支撑杆 + 雷达本体（laser_link）
│       │   ├── imu.urdf.xacro        # IMU 小方块
│       │   └── camera.urdf.xacro     # 相机外形 + camera_optical_link（光学坐标系旋转）
│       └── plugins/
│           ├── gazebo_control_plugin.xacro  # 旧版 libgazebo_ros_diff_drive 驱动插件（已注释停用）
│           └── gazebo_sensor_plugin.xacro   # 雷达 ray 传感器、IMU 传感器、深度相机插件配置
└── world/
    ├── custom_room.world     # Gazebo 仿真世界（光照、场景）
    └── room/model.config + model.sdf   # 房间模型（四壁/障碍物）定义
```

### 5. fishbot_navigation2 —— 导航配置与建图结果包（ament_cmake）

```
fishbot_navigation2/
├── CMakeLists.txt          # 安装 launch / maps / config
├── package.xml
├── launch/navigation2.launch.py  # 复用 nav2_bringup/bringup_launch.py，传入 map、params、use_sim_time，并启动 RViz
├── config/nav2_params.yaml # Nav2 全量参数：amcl、bt_navigator、controller_server(DWB) 与局部代价地图、
│                           #   全局代价地图、map_server、planner_server（指向自定义插件）、smoother、
│                           #   behavior_server、waypoint_follower、velocity_smoother
└── maps/
    ├── room.pgm            # 建图得到的栅格地图图像
    └── room.yaml           # 地图元数据：分辨率 0.05 m/px，原点 [-8.95, -5.86, 0]，trinary 模式
```

### 6. nav2_custom_planner —— 自定义全局规划器插件（ament_cmake，C++）

```
nav2_custom_planner/
├── CMakeLists.txt          # 编译共享库 nav2_custom_planner_plugin，并用 pluginlib 导出插件描述
├── package.xml             # 依赖 nav2_core、pluginlib、rcl_interfaces；export 中登记插件 xml
├── custom_planner_plugin.xml    # 插件描述：类名 nav2_custom_planner/CustomPlanner，基类 nav2_core::GlobalPlanner
├── include/nav2_custom_planner/nav2_custom_planner.hpp
│                           # CustomPlanner 类声明：configure/cleanup/activate/deactivate/createPlan，
│                           #   TuningParams（插值/启发/代价/未知区/拉直/最大迭代）与参数回调句柄
└── src/nav2_custom_planner.cpp
                            # 实现：代价感知 8 邻域加权 A* + Amanatides-Woo 视线拉直 + 插值；
                            #   configure() 注册 add_on_set_parameters_callback，
                            #   面板/ros2 param set 改参后无需重启 planner_server 即刻生效
```

### 7. fishbot_panel —— 终端/浏览器参数调优面板（ament_python）

```
fishbot_panel/
├── setup.py / setup.cfg / package.xml
├── resource/fishbot_panel
├── config/panel.yaml              # 节点默认参数：端口、cmd_vel 输入/输出、坐标系、限速器频率
├── launch/
│   ├── sim_nav.launch.py          # Gazebo + Nav2 + RViz（Gazebo 重映射到 /cmd_vel_governed）
│   ├── panel.launch.py            # 只启动 Web 面板（配合已在跑的仿真/导航）
│   └── panel_demo.launch.py       # Gazebo + Nav2 + RViz + Web 面板 + 自动开浏览器
├── fishbot_panel/
│   ├── params.py                  # 参数 schema、默认值/范围/步长、clamp、ROS 参数名映射（无 ROS 依赖）
│   ├── panel_node.py              # rclpy 节点：参数服务客户端、Nav2 Action 客户端、TF、地图/路径订阅、
│   │                              #   30Hz cmd_vel 限速器、急停/遥控、标准库 HTTP API
│   ├── tui.py                     # curses 终端面板（主入口）：参数编辑、ASCII 地图、状态、日志、导航/遥控
│   └── __init__.py
└── web/                           # 可选浏览器前端：index.html / app.js / style.css / favicon.svg
```

## 三、包之间的依赖与调用关系

```
fishbot_description ──(URDF/Gazebo)──> Gazebo 仿真 ──(/scan /odom /tf /camera)──┐
                                                                                ▼
fishbot_navigation2 ──(nav2_params.yaml 指定 planner)──> nav2_custom_planner
        │                                               （自定义全局规划器）
        └── nav2_bringup（AMCL + 代价地图 + DWB 控制器 + 行为树）

fishbot_application   ──> 直接用 nav2_simple_commander 练习：定位初始化 / 单点 / 多点导航
autopatrol_robot      ──> 巡逻应用，调用 autopatrol_interfaces/SpeachText 服务（由 speaker 节点实现）

fishbot_panel ──/cmd_vel_nav──> 限速器 ──/cmd_vel_governed──> Gazebo 差速控制器
      │  └──(set_parameters)──> planner_server / controller_server / velocity_smoother
      └──(ComputePathToPose / NavigateToPose)──> Nav2；路径经 /plan 显示在 RViz
```

## 四、需要注意的点

1. `autopatrol_robot/autopatrol_robot/patrol_node.py` 里图片保存路径被硬编码为
   `~/chap7_ws/src/autopatrol_robot/result`，与当前工作空间名 `chap8_ws` 不一致，换环境运行前需修改
   （或改用已声明的 `image_save_path` 参数）。
2. `package.xml` / `setup.py` 中的 description、license、maintainer 多处仍是模板默认值。
3. `fishbot_description` 与 `fishbot_navigation2` 的 package.xml 没有完整写出 xacro、gazebo_ros 等运行依赖，
   依赖实际上是从系统已安装的 ROS 包中解析的。
4. `.venv` 与 `pyproject.toml` 只是主机上 uv 建的 Python 环境，ROS 2 的构建与运行仍走 Linux/WSL。
