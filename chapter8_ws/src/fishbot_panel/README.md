# fishbot_panel —— FishBot 终端参数调优面板

在 **Ubuntu 22.04 + ROS 2 Humble + Nav2 + Gazebo** 上直接运行的参数面板：

- **终端 TUI（推荐，零第三方依赖）**：`ros2 run fishbot_panel tui`
- 浏览器面板（可选）：`ros2 run fishbot_panel panel`，访问 `http://127.0.0.1:8088`

它把 `chapter8_ws` 里自定义规划器的 6 个可调参数、DWB 的速度/角速度参数，
以及一份内置的 `cmd_vel` 限速器集中到一个界面里。改完立即写入 Nav2：

- **规划器参数** → 通过 C++ 插件的运行时参数回调原地生效，**不需要重启 Nav2**；
- **速度/角速度** → 内置限速器立即生效，同时同步给 `controller_server` 与 `velocity_smoother`；
- **路径** → `/plan` 同步显示在 RViz，TUI 里还有一张 ASCII 小地图；
- **遥控/急停** → 直接作用到 Gazebo 的差速控制器；
- **参数持久化** → 保存到 `~/.config/fishbot_panel/panel_state.json`，下次自动载入。

---

## 1. 编译

```bash
cd ~/chap8_ws

# 第一次编译前装依赖（已装过可跳过）
rosdep install --from-paths src --ignore-src -r -y

# 需要重新编译这四个包：
#   nav2_custom_planner  —— 新增运行时参数回调
#   fishbot_description  —— cmd_vel_topic 可配置
#   fishbot_navigation2  —— 新增 start_rviz 参数 / max_iterations
#   fishbot_panel        —— 新面板
colcon build --packages-select \
    nav2_custom_planner fishbot_description fishbot_navigation2 fishbot_panel

source install/setup.bash
```

> 如果之前已经 `source` 过旧环境，编译后请重新 `source install/setup.bash`，
> 否则 `ros2 run fishbot_panel tui` 会找不到新入口。

---

## 2. 运行（终端面板，推荐）

### 2.1 两个终端

```bash
# 终端 1：Gazebo + Nav2 + RViz
ros2 launch fishbot_panel sim_nav.launch.py

# 终端 2：终端参数面板
ros2 run fishbot_panel tui
```

`sim_nav.launch.py` 会把 Gazebo 差速控制器的 `cmd_vel` 重映射到
`/cmd_vel_governed`，这样面板的限速器、急停、手动遥控才能真正作用到仿真机器人。

不想开 RViz（纯终端/远程 SSH）时：

```bash
ros2 launch fishbot_panel sim_nav.launch.py start_rviz:=false
```

### 2.2 如果仿真和导航已经用原来的命令跑着

```bash
# 终端 1：必须让 Gazebo 订阅限速后的话题
ros2 launch fishbot_description gazebo_sim.launch.py \
    cmd_vel_topic:=/cmd_vel_governed

# 终端 2
ros2 launch fishbot_navigation2 navigation2.launch.py

# 终端 3
ros2 run fishbot_panel tui
```

如果 Gazebo 仍用默认的 `/cmd_vel`，面板顶部会显示
`限速链路 未连接`，并提示如何修正；此时规划器参数仍然有效，
但速度限幅不会作用到仿真。

### 2.3 按键

| 按键 | 作用 |
|---|---|
| `↑` / `↓` | 选择参数 |
| `←` / `→` | 按步长减小/增大（0.25s 后自动写入） |
| `Enter` | 输入精确数值；布尔参数直接切换 |
| `Space` | 布尔开关；遥控时停车 |
| `a` | 立即应用当前组全部参数（离线时重试） |
| `r` | 当前组恢复默认 |
| `1` / `2` | 跳到规划器 / 速度组 |
| `g` | 输入目标 `x / y / 朝向(deg)` |
| `v` | 只规划并显示预览路径（RViz 的 `/plan` 同步） |
| `n` | 发送 `NavigateToPose` 开始导航 |
| `c` | 取消导航 |
| `i` / `k` / `j` / `l` | 前 / 后 / 左 / 右 0.6s 脉冲遥控 |
| `e` | 急停开/关（取消导航并清零速度） |
| `m` | 自动（Nav2）/ 手动（面板）模式 |
| `s` | 保存参数 |
| `L` | 读取存档并应用 |
| `x` | 清空事件显示 |
| `?` | 帮助 |
| `q` | 退出 |

建议终端至少 **76 × 22**，推荐 **110 × 34**。TUI 在小于该尺寸时会提示调整窗口。

### 2.4 常用参数覆盖

```bash
# Nav2 版本较老 / controller 输出仍是 /cmd_vel 时
ros2 run fishbot_panel tui --ros-args -p cmd_vel_input:=/cmd_vel

# 改用别的限速输出话题（同时要改 Gazebo 的 cmd_vel_topic）
ros2 run fishbot_panel tui --ros-args -p cmd_vel_output:=/cmd_vel_governed

# 使用地图以外的坐标系（一般不用改）
ros2 run fishbot_panel tui --ros-args -p global_frame:=map -p base_frame:=base_footprint
```

运行日志写在 `~/.ros/fishbot_panel_tui.log`（TUI 会接管 stderr，避免刷屏破坏界面）。

---

## 3. 浏览器面板（可选）

终端够用；如果桌面环境里想用鼠标滑杆，也保留了同一套 Web 前端：

```bash
# 终端 1
ros2 launch fishbot_panel sim_nav.launch.py

# 终端 2
ros2 run fishbot_panel panel
# 或 ros2 launch fishbot_panel panel.launch.py

# 浏览器打开 http://127.0.0.1:8088
```

一键全启动（Gazebo + Nav2 + RViz + Web 面板 + 自动开浏览器）：

```bash
ros2 launch fishbot_panel panel_demo.launch.py
# 局域网/平板访问：
ros2 launch fishbot_panel panel_demo.launch.py host:=0.0.0.0 open_browser:=false
```

Web 面板和 TUI 是同一个 ROS 节点类，**不要同时运行两个**（会抢
`/cmd_vel_governed`）；二选一即可。两者都写同一份参数存档。

---

## 4. 参数说明

### 4.1 全局规划器（`/planner_server` → `GridBased.*`）

| 参数 | 默认 | 范围 | 说明 |
|---|---:|---:|---|
| `interpolation_resolution` | 0.05 m | 0.01–0.50 | 路径点插值间距；越小越平滑、越慢 |
| `heuristic_weight` | 1.0 | 0–3.0 | 0=Dijkstra，1=标准 A*，>1=加权 A* |
| `cost_weight` | 2.0 | 0–10 | 膨胀层代价权重；越大越远离墙 |
| `allow_unknown` | true | 开/关 | 是否允许穿过 255 未知区 |
| `use_los_shortcut` | true | 开/关 | Amanatides-Woo 视线拉直（Theta* 思路） |
| `max_iterations` | 500000 | 1e4–2e6 | A* 最大扩展次数，防死循环 |

`cost_weight` 依赖全局代价地图的膨胀层；如果觉得机器人贴墙，
优先把它调到 3–5，同时确认 `nav2_params.yaml` 里
`global_costmap.inflation_layer.inflation_radius` 足够大。

### 4.2 速度与角速度（DWB `FollowPath.*`）

| 参数 | 默认 | 范围 | 对应 ROS 参数 |
|---|---:|---:|---|
| `max_vel_x` | 0.26 m/s | 0.02–0.60 | `FollowPath.max_vel_x` / `max_speed_xy` |
| `max_vel_theta` | 1.0 rad/s | 0.10–3.00 | `FollowPath.max_vel_theta` |
| `acc_lim_x` | 2.5 m/s² | 0.10–5.00 | `acc_lim_x` / `decel_lim_x` |
| `acc_lim_theta` | 3.2 rad/s² | 0.20–10.0 | `acc_lim_theta` / `decel_lim_theta` |
| `speed_scale` | 100% | 10–100% | **只作用于面板限速器**，不写参数服务器 |

`max_vel_x` 上限是 0.60 m/s，这是面板的安全范围；真车/仿真实际能跑多快
还受 `fishbot_ros2_controller.yaml` 里轮速限制与 DWB 采样影响。

---

## 5. 生效链路

### 5.1 规划器：C++ 运行时参数回调

`nav2_custom_planner/src/nav2_custom_planner.cpp` 的 `configure()` 里注册了：

```cpp
on_set_params_cb_ = node_->add_on_set_parameters_callback(...);
```

面板通过 `/planner_server/set_parameters` 写入 `GridBased.heuristic_weight`
等参数时，回调会原地更新内部 `TuningParams`，`createPlan()` 每次取一份
参数快照。因此：

- 不需要重启 `planner_server`；
- 下一次「预览路径」或「开始导航」立即使用新参数；
- 已经生成但尚未执行的旧路径不会自动重算——改完按 `v` 重新规划即可。

### 5.2 速度：内置限速器

```
controller_server ──/cmd_vel_nav──> fishbot_panel(限速器) ──/cmd_vel_governed──> Gazebo 差速控制器
                                              │
velocity_smoother ──/cmd_vel──> (不再被 Gazebo 订阅)
```

限速器以 30 Hz 运行，做四件事：

1. 裁剪线速度/角速度到面板上限（含 `speed_scale`）；
2. 按加速度上限做斜坡，避免速度突变；
3. 自动/手动模式仲裁：手动遥控时忽略 Nav2 指令；
4. 急停时立即清零。

同时面板仍会把 `max_vel_x` 等写回 `controller_server` 和
`velocity_smoother`，保证 Nav2 重启后参数不丢。

### 5.3 RViz

- 路径：`planner_server` 发布 `/plan`，RViz 的 Path 显示同步更新；
- 机器人位姿：面板通过 TF `map → base_footprint` 获取；
- 地图：订阅 `/map`（transient_local），TUI 里用 ASCII 绘制。

TUI 不依赖 RViz；RViz 只是可选的图形化观察窗口。

---

## 6. 目录结构

```
fishbot_panel/
├── package.xml / setup.py / setup.cfg
├── resource/fishbot_panel
├── config/panel.yaml              # 节点默认参数（话题、端口、坐标系）
├── launch/
│   ├── sim_nav.launch.py          # Gazebo + Nav2 + RViz（TUI 配套，推荐）
│   ├── panel.launch.py            # 只启动 Web 面板
│   └── panel_demo.launch.py       # Gazebo + Nav2 + RViz + Web 面板 + 浏览器
├── fishbot_panel/
│   ├── params.py                  # 参数 schema、clamp、ROS 参数名映射（纯 Python）
│   ├── panel_node.py              # rclpy 节点 + 限速器 + HTTP API（Web 面板后端）
│   └── tui.py                     # curses 终端面板（主入口）
└── web/                           # 可选浏览器前端（index.html / app.js / style.css）
```

---

## 7. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| `ros2 run fishbot_panel tui` 找不到可执行文件 | 没编译或没 source：`colcon build --packages-select fishbot_panel && source install/setup.bash` |
| 顶部 `NAV2 离线`，参数显示“缓存中” | Nav2 还没启动；先跑 `sim_nav.launch.py`，参数会自动补写 |
| 顶部 `限速链路 未连接`，速度限幅无效 | Gazebo 没订阅 `/cmd_vel_governed`；用 `sim_nav.launch.py`，或给 `gazebo_sim.launch.py` 加 `cmd_vel_topic:=/cmd_vel_governed` |
| 机器人不动，但 TUI 显示速度输出正常 | 检查 `/cmd_vel_governed` 是否有订阅者；检查 Gazebo 是否加载了 `fishbot_diff_drive_controller`；`ros2 topic echo /cmd_vel_governed` |
| 用 `teleop_twist_keyboard` 遥控不动 | 它默认发 `/cmd_vel`，而 Gazebo 已改订阅 `/cmd_vel_governed`；加 `-r cmd_vel:=/cmd_vel_governed`，或直接用 TUI 的 `i/k/j/l` |
| TUI 顶部显示“系统时钟”而不是仿真秒数 | TUI 默认 `use_sim_time:=false`（避免没开 Gazebo 时定时器停摆）；TF 取最新变换、目标用零时间戳，功能不受影响。想显示仿真时钟：`ros2 run fishbot_panel tui --ros-args -p use_sim_time:=true` |
| 改了规划参数，路径没变 | 已经规划好的路径不会自动重算；按 `v` 预览或重新发目标 |
| 写参数报 `parameter not declared` | `nav2_custom_planner` 没重新编译，旧插件没有参数回调；重新 `colcon build --packages-select nav2_custom_planner` 并重启 Nav2 |
| 控制台输出把 TUI 画面冲乱 | TUI 已把 stderr 重定向到 `~/.ros/fishbot_panel_tui.log`；如仍异常，检查是否在 `ros2 launch` 里直接跑 TUI（不建议） |
| 中文/边框乱码 | 终端需 UTF-8（Ubuntu 默认 `C.UTF-8`）；窗口至少 76×22 |
| Web 面板打不开 | 默认只监听 `127.0.0.1`；远程访问用 `host:=0.0.0.0`，并放行防火墙 8088 |
| `xdg-open` 报错 | 无桌面环境；用 `open_browser:=false`，手动开浏览器 |
| 想恢复出厂参数 | TUI 按 `r`；或删除 `~/.config/fishbot_panel/panel_state.json` 后重启 |

---

## 8. 接口速查

| 类型 | 名称 | 用途 |
|---|---|---|
| 订阅 | `/cmd_vel_nav` | Nav2 控制器原始速度（可用 `cmd_vel_input` 改） |
| 发布 | `/cmd_vel_governed` | 限速后的速度，Gazebo 差速控制器订阅 |
| 订阅 | `/odom`、`/plan`、`/map` | 状态、路径、地图 |
| 服务 | `/planner_server/set_parameters` | 写规划器参数 |
| 服务 | `/controller_server/set_parameters` | 写 DWB 参数 |
| 服务 | `/velocity_smoother/set_parameters` | 写平滑器限幅 |
| Action | `compute_path_to_pose` | 只规划预览路径 |
| Action | `navigate_to_pose` | 导航 |
| 参数文件 | `~/.config/fishbot_panel/panel_state.json` | 面板参数持久化 |
