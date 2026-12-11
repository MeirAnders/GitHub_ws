# chap8_ws 从零搭建步骤

环境前提：Ubuntu 22.04 + ROS 2 Humble + Nav2 + Gazebo（`ros-humble-desktop`、`ros-humble-nav2-bringup`、`ros-humble-slam-toolbox`、`ros-humble-gazebo-ros2-control` 等已安装）。

---

## 第 0 步：创建并初始化工作空间

```bash
mkdir -p ~/chap8_ws/src
cd ~/chap8_ws
colcon build          # 空工作空间也先编一次，确认环境正常
source install/setup.bash
```

建议把 `source ~/chap8_ws/install/setup.bash` 写进 `~/.bashrc`，每次开终端自动生效。

---

## 第 1 步：fishbot_description（机器人模型 + Gazebo 仿真）

### 1.1 创建包

```bash
cd ~/chap8_ws/src
ros2 pkg create fishbot_description --build-type ament_cmake \
    --dependencies urdf xacro robot_state_publisher joint_state_publisher \
                   joint_state_publisher_gui rviz2
```

### 1.2 写 URDF

**目录拆分原则**：一个部件一个 xacro 文件，用宏暴露参数，最外层文件只负责"拼装"。

```
urdf/
├── fishbot.urdf.xacro          # 只有 include + 宏调用，参数在这里传
├── first_robot.urdf.xacro      # 入门练习：单个车体 + 两个 IMU
└── fishbot/
    ├── base.urdf.xacro         # base_footprint -> base_link
    ├── common_inertia.xacro    # 三种惯性张量宏
    ├── fishbot.ros2_control.xacro
    ├── actuator/{wheel,caster}.urdf.xacro
    ├── sensor/{laser,imu,camera}.urdf.xacro
    └── plugins/{gazebo_control_plugin,gazebo_sensor_plugin}.xacro
```

编写顺序（每一步都能单独验证）：

1. **`common_inertia.xacro`** —— 先写 `box_inertia` / `cylinder_inertia` / `sphere_inertia` 三个宏，后面所有 link 复用。
2. **`base.urdf.xacro`** —— `base_footprint`（无几何）→ fixed 关节 → `base_link`（圆柱，带 visual/collision/inertial），宏参数 `length radius`。
3. **`wheel.urdf.xacro`** —— 左右驱动轮，`continuous` 关节、`axis xyz="0 1 0"`，圆柱绕 x 转 90° 变成轮子；Gazebo 里把 `mu1/mu2` 调大保证不打滑。
4. **`caster.urdf.xacro`** —— 前后支撑球，`fixed` 关节，摩擦系数设 0。
5. **`sensor/*.xacro`** —— 激光（支撑杆 + 本体）、IMU 小方块、相机（含 `camera_optical_link`，rpy = `-pi/2 0 -pi/2` 做光学坐标系转换）。
6. **`fishbot.urdf.xacro`** —— 把所有 include 进来，在末尾用实际尺寸调用宏：
   ```xml
   <xacro:base_xacro length="0.12" radius="0.1" />
   <xacro:imu_xacro xyz="0 0 0.02" />
   <xacro:laser_xacro xyz="0 0 0.10" />
   <xacro:camera_xacro xyz="0.10 0 0.075" />
   <xacro:wheel_xacro wheel_name="left"  xyz="0 0.10 -0.06" />
   <xacro:wheel_xacro wheel_name="right" xyz="0 -0.10 -0.06" />
   <xacro:caster_xacro caster_name="front" xyz="0.08 0.0 -0.076" />
   <xacro:caster_xacro caster_name="back"  xyz="-0.08 0.0 -0.076" />
   ```

**验证模型**（不启动 Gazebo 也能查错）：

```bash
xacro src/fishbot_description/urdf/fishbot/fishbot.urdf.xacro > /tmp/fishbot.urdf
check_urdf /tmp/fishbot.urdf
# 生成关节树图
urdf_to_graphiz /tmp/fishbot.urdf      # 得到 fishbot.gv / fishbot.pdf
```

### 1.3 写 RViz 显示 launch

`launch/display_robot.launch.py` 的套路固定：

1. `get_package_share_directory` 拿包路径；
2. `DeclareLaunchArgument('model', ...)` 允许替换模型；
3. 用 `Command(['xacro ', LaunchConfiguration('model')])` 展开，塞进 `robot_description` 参数；
4. 起 `robot_state_publisher` + `joint_state_publisher` + `rviz2`。

```bash
colcon build --packages-select fishbot_description
source install/setup.bash
ros2 launch fishbot_description display_robot.launch.py
```

此时 RViz 里能看到模型、能拖 joint_state_publisher 滑块（轮子是 continuous，滑块不会动是正常的）。

### 1.4 接 ros2_control + Gazebo 仿真

1. **`fishbot.ros2_control.xacro`**：声明 `<ros2_control name="FishBotGazeboSystem" type="system">`，硬件插件 `gazebo_ros2_control/GazeboSystem`，左右轮给 `velocity`（还有 `effort`）命令接口和 position/velocity/effort 状态接口；再加 `<gazebo>` 里的 `libgazebo_ros2_control.so`，用 `<parameters>` 指向控制器 yaml，并用 `<remapping>` 把控制器话题统一成 `/cmd_vel`、`/odom`。
2. **`config/fishbot_ros2_controller.yaml`**：
   - `controller_manager.update_rate: 100`
   - `fishbot_joint_state_broadcaster: joint_state_broadcaster/JointStateBroadcaster`
   - `fishbot_diff_drive_controller: diff_drive_controller/DiffDriveController`
     - `wheel_separation: 0.20`、`wheel_radius: 0.032`（必须与 URDF 里轮子位置/半径一致）
     - `odom_frame_id: odom`、`base_frame_id: base_footprint`
     - `use_stamped_vel: false`
3. **`plugins/gazebo_sensor_plugin.xacro`**：
   - `laser_link` 上挂 `ray` 传感器 → `libgazebo_ros_ray_sensor.so` → 输出 `/scan`
   - `imu_link` 上挂 `imu` 传感器 → `libgazebo_ros_imu_sensor.so` → 输出 `/imu`，噪声参数可照抄
   - `camera_link` 上挂 `depth` 相机 → `libgazebo_ros_camera.so`，帧名 `camera_optical_link`，800×600
4. **`launch/gazebo_sim.launch.py`**：Gazebo 必须在 spawn 完成后才能加载控制器，所以用 `RegisterEventHandler` + `OnProcessExit` 串起来：
   ```
   spawn_entity 退出 → load joint_state_broadcaster
   退出 → load diff_drive_controller
   ```
   这条链是本包最容易出错的地方：如果直接并行启动，`load_controller` 会因为 controller_manager 还没起来而失败。

验证：

```bash
ros2 launch fishbot_description gazebo_sim.launch.py
ros2 topic list        # 应看到 /scan /imu /odom /cmd_vel /camera_sensor/image_raw
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # 键盘开车
```

---

## 第 2 步：建图（生成 room.pgm / room.yaml）

```bash
ros2 launch fishbot_description gazebo_sim.launch.py
# 另一个终端
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # 走遍整个房间
# 建图完成后保存
ros2 run nav2_map_server map_saver_cli -f ~/chap8_ws/src/fishbot_navigation2/maps/room
```

得到 `room.pgm`（栅格图）和 `room.yaml`（分辨率 0.05、原点、阈值）。地图的 origin 决定了后续目标点坐标是否合理。

---

## 第 3 步：fishbot_navigation2（Nav2 参数与启动）

### 3.1 创建包

```bash
ros2 pkg create fishbot_navigation2 --build-type ament_cmake
```

CMakeLists 里加：
```cmake
install(DIRECTORY launch maps config DESTINATION share/${PROJECT_NAME})
```

### 3.2 配置 nav2_params.yaml

最省事的做法是从官方模板复制再改：

```bash
cp /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml \
   src/fishbot_navigation2/config/nav2_params.yaml
```

必改项：

| 节点 | 参数 | 说明 |
|---|---|---|
| 全局 | `use_sim_time: True` | Gazebo 仿真必须开 |
| amcl | `base_frame_id / odom_frame_id / global_frame_id` | `base_footprint / odom / map` |
| amcl | `robot_model_type` | `nav2_amcl::DifferentialMotionModel`（差速） |
| controller_server | `FollowPath.plugin` | `dwb_core::DWBLocalPlanner`，配 `max_vel_x: 0.26` 等 |
| planner_server | `planner_plugins: ["GridBased"]` | 第 4 步改自定义插件 |
| bt_navigator | 保持默认行为树 | |
| waypoint_follower | `WaitAtWaypoint` | 多点导航用 |

### 3.3 写 navigation2.launch.py

不要自己重写 Nav2，用 `IncludeLaunchDescription` 包含 `nav2_bringup/bringup_launch.py`，传 `map`、`params_file`、`use_sim_time` 三个参数，再单独起一个 rviz2 加载 `nav2_bringup` 自带的 `nav2_default_view.rviz`。

```bash
colcon build --packages-select fishbot_navigation2
ros2 launch fishbot_navigation2 navigation2.launch.py
```

RViz 中用 "2D Pose Estimate" 给初始位姿，"2D Goal Pose" 发目标点，验证能走。

---

## 第 4 步：nav2_custom_planner（C++ 全局规划器插件）

### 4.1 创建包

```bash
ros2 pkg create nav2_custom_planner --build-type ament_cmake \
    --dependencies nav2_core nav2_costmap_2d nav2_util pluginlib \
                   rclcpp geometry_msgs nav_msgs tf2_ros
```

### 4.2 头文件

`include/nav2_custom_planner/nav2_custom_planner.hpp`：继承 `nav2_core::GlobalPlanner`，必须实现 5 个虚函数：

```cpp
void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
               std::string name,
               std::shared_ptr<tf2_ros::Buffer> tf,
               std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
void cleanup() override;
void activate() override;
void deactivate() override;
nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped &start,
                               const geometry_msgs::msg::PoseStamped &goal) override;
```

### 4.3 实现要点

`configure()` 里保存 tf、node、costmap，并声明参数 `interpolation_resolution`。
`createPlan()` 固定套路：

1. 检查 start/goal 的 `frame_id` 是否等于 `global_frame_`；
2. 用直线距离 / `interpolation_resolution_` 算出循环次数和 x、y 步长；
3. 循环生成 PoseStamped 塞进 path；
4. 逐点 `costmap_->worldToMap()` + `getCost()`，遇 `LETHAL_OBSTACLE` 抛 `nav2_core::PlannerException`；
5. 补上终点并返回。

文件末尾必须有：
```cpp
#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_custom_planner::CustomPlanner, nav2_core::GlobalPlanner)
```

### 4.4 插件注册（三处缺一不可）

1. `custom_planner_plugin.xml`：
   ```xml
   <library path="nav2_custom_planner_plugin">
     <class name="nav2_custom_planner/CustomPlanner"
            type="nav2_custom_planner::CustomPlanner"
            base_class_type="nav2_core::GlobalPlanner"/>
   </library>
   ```
2. `package.xml` 的 `<export>`：
   ```xml
   <nav2_core plugin="${prefix}/custom_planner_plugin.xml" />
   ```
3. `CMakeLists.txt`：
   ```cmake
   add_library(${PROJECT_NAME}_plugin SHARED src/nav2_custom_planner.cpp)
   ament_target_dependencies(${PROJECT_NAME}_plugin nav2_core pluginlib ...)
   install(TARGETS ${PROJECT_NAME}_plugin LIBRARY DESTINATION lib)
   install(DIRECTORY include/ DESTINATION include/)
   pluginlib_export_plugin_description_file(nav2_core custom_planner_plugin.xml)
   ```

### 4.5 在导航中使用

改 `nav2_params.yaml`：
```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_custom_planner/CustomPlanner"
      interpolation_resolution: 0.1
```

验证插件是否被识别：
```bash
colcon build --packages-select nav2_custom_planner
source install/setup.bash
ros2 param get /planner_server GridBased.plugin        # 启动 nav2 后确认插件类名已加载
```

---

## 第 5 步：fishbot_application（Nav2 Simple Commander 练习）

```bash
ros2 pkg create fishbot_application --build-type ament_python \
    --dependencies rclpy geometry_msgs nav2_simple_commander tf2_ros
```

四个节点由浅入深：

1. **`get_robot_pose.py`** —— 纯 TF2：`Buffer` + `TransformListener`，定时器里 `lookup_transform('map','base_footprint', ...)`，用 `tf_transformations.euler_from_quaternion` 转欧拉角。
2. **`init_robot_pose.py`** —— `BasicNavigator()` → `setInitialPose(PoseStamped)` → `waitUntilNav2Active()`。省掉 RViz 手动点 2D Pose Estimate。
3. **`nav_to_pose.py`** —— `goToPose()` 后 `while not navigator.isTaskComplete()` 读 `getFeedback()`，用 `Duration.from_msg` 打印剩余时间，超时 `cancelTask()`，最后 `getResult()` 判断 SUCCEEDED/CANCELED/FAILED。
4. **`waypoint_follower.py`** —— 构造列表后 `followWaypoints(poses)`，反馈字段是 `current_waypoint`。

`setup.py` 里注册入口：
```python
entry_points={'console_scripts': [
    'init_robot_pose = fishbot_application.init_robot_pose:main',
    ...
]}
```

运行前提是 Nav2 已起来：
```bash
ros2 launch fishbot_navigation2 navigation2.launch.py
ros2 run fishbot_application init_robot_pose
ros2 run fishbot_application nav_to_pose
```

---

## 第 6 步：autopatrol_interfaces（自定义服务）

```bash
ros2 pkg create autopatrol_interfaces --build-type ament_cmake
# 可选：ros2 interface ... 也可手动写
mkdir -p src/autopatrol_interfaces/srv
```

`srv/SpeachText.srv`：
```
string text    # 合成文字
---
bool result    # 合成结果
```

`CMakeLists.txt`：
```cmake
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "srv/SpeachText.srv")
```

`package.xml` 必须加：
```xml
<depend>rosidl_default_generators</depend>
<member_of_group>rosidl_interface_packages</member_of_group>
```

编完验证：
```bash
ros2 interface show autopatrol_interfaces/srv/SpeachText
```

---

## 第 7 步：autopatrol_robot（自动巡逻综合应用）

```bash
ros2 pkg create autopatrol_robot --build-type ament_python \
    --dependencies rclpy nav2_simple_commander
```

### 7.1 speaker.py —— 语音服务端

```python
class Speaker(Node):
    def __init__(self, node_name):
        super().__init__(node_name)
        self.speech_service = self.create_service(
            SpeachText, 'speech_text', self.speak_text_callback)
        self.speaker = espeakng.Speaker()
        self.speaker.voice = 'zh'
```

依赖 `espeakng`（`pip install espeakng`，Ubuntu 需 `sudo apt install espeak`）。

### 7.2 patrol_node.py —— 巡逻客户端

核心思路：**继承 `BasicNavigator`**，直接获得导航能力，再叠加"读参数 → 导航 → 拍照 → 播报"。

```python
class PatrolNode(BasicNavigator):
    def __init__(self, node_name='patrol_node'):
        super().__init__(node_name)
        self.declare_parameter('initial_point', [0.0, 0.0, 0.0])
        self.declare_parameter('target_points', [...])
        self.buffer_ = Buffer()
        self.listener_ = TransformListener(self.buffer_, self)
        self.speach_client_ = self.create_client(SpeachText, 'speech_text')
        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera_sensor/image_raw',
                                 self.image_callback, 10)
```

方法清单：

| 方法 | 作用 |
|---|---|
| `image_callback` | 只缓存 `latest_image`，避免存图时取到旧帧 |
| `get_pose_by_xyyaw(x,y,yaw)` | `quaternion_from_euler` 合成 PoseStamped |
| `init_robot_pose()` | 用参数里的初始点 `setInitialPose` + `waitUntilNav2Active` |
| `get_target_points()` | 把扁平的 `[x,y,yaw, x,y,yaw, ...]` 每 3 个切一组 |
| `nav_to_pose(pose)` | `goToPose` + 循环反馈 + 结果判断（复制自 nav_to_pose.py） |
| `get_current_pose()` | TF 查 `map→base_footprint`，带 `while rclpy.ok()` 重试 |
| `record_image()` | `imgmsg_to_cv2` + `cv2.imwrite`，文件名用当前坐标 |
| `speach_text(text)` | `wait_for_service` → `call_async` → `spin_until_future_complete` 同步调用服务 |

`main()` 串起整个流程：
```python
patrol = PatrolNode()
patrol.speach_text('正在初始化位置')
patrol.init_robot_pose()
while rclpy.ok():
    for point in patrol.get_target_points():
        patrol.nav_to_pose(...)
        patrol.record_image()
```

### 7.3 config/patrol_config.yaml

```yaml
patrol_node:
    ros__parameters:
        initial_point: [0.0, 0.0, 0.0]
        target_points: [
            0.0,0.0,0.0,  1.0,2.0,3.14,  -4.5,1.5,1.57,
            -8.0,-5.0,1.57,  1.0,-5.0,3.14,
        ]
```

### 7.4 launch + 安装

`launch/autopatrol.launch.py` 起两个节点，`patrol_node` 通过 `parameters=[yaml路径]` 加载配置。
`setup.py` 的 `data_files` 必须把 `config/` 和 `launch/` 安装到 `share/autopatrol_robot`，否则 launch 里 `get_package_share_directory` 找不到文件。

### 7.5 修正已知问题

`patrol_node.py` 中保存路径被写死成 `~/chap7_ws/...`，与本章工作空间 `chap8_ws` 不符。运行前改成：

```python
self.image_save_path = os.path.join(
    os.path.expanduser('~'), 'chap8_ws', 'src', 'autopatrol_robot', 'result')
```

或直接使用已声明的参数 `image_save_path`（删掉后面那段硬编码覆盖）。

---

## 第 8 步：编译与完整运行

```bash
cd ~/chap8_ws
colcon build
source install/setup.bash
```

三个终端（或一个 launch + 两个 run）：

```bash
# 终端 1：仿真
ros2 launch fishbot_description gazebo_sim.launch.py

# 终端 2：导航（含 RViz）
ros2 launch fishbot_navigation2 navigation2.launch.py

# 终端 3：巡逻
ros2 launch autopatrol_robot autopatrol.launch.py
```

预期：机器人先播报"正在初始化位置"→ 在 RViz 里看到机器人被定位到 map 原点 → 依次前往配置中的 5 个点 → 每到一个点拍照存到 `src/autopatrol_robot/result/` → 全程语音播报。

---

## 第 9 步：fishbot_panel（终端参数调优面板）

目标：在终端里调「插值分辨率、启发权重、代价权重、允许未知区、视线拉直、
最大迭代次数」，以及速度/角速度/加速度，并让改动直接作用到 RViz 路径和
Gazebo 机器人。

### 9.1 新增包

```bash
cd ~/chap8_ws/src
ros2 pkg create fishbot_panel --build-type ament_python \
    --dependencies rclpy geometry_msgs nav_msgs nav2_msgs tf2_ros rcl_interfaces action_msgs
```

实际提供的入口：

| 入口 | 作用 |
|---|---|
| `ros2 run fishbot_panel tui` | 终端 curses 面板（推荐） |
| `ros2 run fishbot_panel panel` | 浏览器面板后端（8088 端口，可选） |

### 9.2 三处关键改造

1. **规划器参数运行时生效**
   `nav2_custom_planner.cpp` 的 `configure()` 里注册
   `add_on_set_parameters_callback`，把六个参数写进 `TuningParams`；
   `createPlan()` 开头拷贝一份快照。这样 `ros2 param set` / 面板改参后
   不需要重启 `planner_server`。
2. **速度链路插入限速器**
   Nav2 Humble 的 `controller_server` 输出被重映射为 `/cmd_vel_nav`；
   `fishbot_panel` 订阅它，按面板上限裁剪、按加速度斜坡后发布
   `/cmd_vel_governed`；Gazebo 差速控制器改订阅后者。
   `fishbot_description` 的 xacro 新增 `cmd_vel_topic` 参数（默认 `/cmd_vel`，向后兼容）。
3. **路径显示**
   面板调用 `ComputePathToPose` 只规划不移动，`planner_server` 发布 `/plan`，
   RViz 的 Path 显示同步更新；TUI 里用 ASCII 小地图叠加路径、机器人、目标点。

### 9.3 编译与运行

```bash
cd ~/chap8_ws
colcon build --packages-select \
    nav2_custom_planner fishbot_description fishbot_navigation2 fishbot_panel
source install/setup.bash

# 终端 1
ros2 launch fishbot_panel sim_nav.launch.py

# 终端 2
ros2 run fishbot_panel tui
```

TUI 按键：`↑↓` 选择，`←→` 调整，`Enter` 输入，`a` 应用，`r` 默认，
`g` 设置目标，`v` 预览路径，`n` 导航，`i/k/j/l` 遥控，`e` 急停，`?` 帮助。
改动 0.25s 后自动写入；Nav2 未启动时先缓存，节点出现后自动补写。

> 详细说明、参数含义、Web 面板和排障见
> `src/fishbot_panel/README.md`。

---

## 常见坑

| 现象 | 原因 / 处理 |
|---|---|
| `load_controller` 报 controller_manager 未就绪 | launch 里控制器加载没串在 spawn_entity 之后 |
| 机器人不动 / 原地抖 | `wheel_separation`、`wheel_radius` 与 URDF 不一致；或 `cmd_vel` 重映射不对 |
| TF 报 "map 不存在" | AMCL 未初始化，先 `init_robot_pose` 或 RViz 2D Pose Estimate |
| 自定义规划器不生效 | 三处注册（xml / package.xml export / CMake pluginlib_export）缺一；或忘了 `source install/setup.bash` |
| 服务调用一直等 | `speech_text` 服务名两端口径不一致，或 speaker 节点没启动 |
| launch 找不到 yaml/urdf | `setup.py` 的 `data_files` 或 CMake 的 `install(DIRECTORY ...)` 漏了 |
| 图片存到了奇怪的位置 | `patrol_node.py` 里的 `chap7_ws` 硬编码路径 |
| 面板显示「限速链路 未连接」 | Gazebo 仍订阅 `/cmd_vel`；用 `sim_nav.launch.py`，或给 `gazebo_sim.launch.py` 加 `cmd_vel_topic:=/cmd_vel_governed` |
| 改了规划参数，已有路径没变 | 路径不会自动重算；在 TUI 里按 `v` 重新规划，或重新发目标 |
| 面板改参报 `parameter not declared` | 没重新编译 `nav2_custom_planner`，旧插件没有运行时参数回调 |
| TUI 中文字符/边框错位 | 终端不是 UTF-8 或窗口小于 76×22；`export LANG=C.UTF-8` 后放大窗口 |
