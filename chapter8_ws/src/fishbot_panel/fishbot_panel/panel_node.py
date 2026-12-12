#!/usr/bin/env python3
"""FishBot 参数调优面板 —— ROS 2 Humble 后端。

一个进程里做三件事：
1. rclpy 节点：桥接 Nav2 / Gazebo / RViz 所需的话题、服务和 Action；
2. cmd_vel 限速器：把 Nav2 的原始速度裁剪到面板设定值，支持手动遥控与急停；
3. 标准库 HTTP 服务器：给浏览器提供零依赖的深色前端面板。

设计原则：
- 不依赖 rosbridge、Flask、aiohttp 等额外组件，Ubuntu 22.04 + ros-humble 开箱即用；
- 所有参数先本地缓存并 clamp，再写参数服务器，Nav2 没起来也不会丢设置；
- 规划器参数通过 C++ 插件的运行时参数回调立即生效，无需重启 Nav2。
"""

from __future__ import annotations

import base64
import json
import math
import os
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from rcl_interfaces.msg import Parameter as RosParameter
from rcl_interfaces.msg import ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from .params import (
    GROUPS,
    coerce_group,
    coerce_value,
    controller_ros_params,
    default_values,
    effective_limits,
    planner_ros_params,
    schema_payload,
    smoother_ros_params,
)

# rcl_interfaces/msg/ParameterType 的常量值（避免额外消息依赖）
PARAM_BOOL = 1
PARAM_INTEGER = 2
PARAM_DOUBLE = 3
PARAM_STRING = 4
PARAM_BOOL_ARRAY = 6
PARAM_INTEGER_ARRAY = 7
PARAM_DOUBLE_ARRAY = 8

GOAL_SUCCEEDED = GoalStatus.STATUS_SUCCEEDED
GOAL_CANCELED = GoalStatus.STATUS_CANCELED


def _yaw_from_quaternion(q) -> float:
    """四元数 -> 偏航角（rad）。"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _quaternion_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _fmt_age(stamp: float) -> str:
    if stamp <= 0.0:
        return "从未"
    age = max(0.0, time.monotonic() - stamp)
    if age < 1.0:
        return f"{age * 1000:.0f} ms 前"
    return f"{age:.1f} s 前"


def _as_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in {"1", "true", "yes", "on"}
    return bool(value)


def _finite(value, default: float = 0.0) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    return number if math.isfinite(number) else default


class FishbotPanel(Node):
    """面板核心节点。"""

    def __init__(self) -> None:
        super().__init__("fishbot_panel")

        # ---------------- ROS 参数 ----------------
        self.declare_parameter("host", "127.0.0.1")
        self.declare_parameter("port", 8088)
        # rclpy 一般会预声明 use_sim_time，但 ros2 run 直接启动时保险起见兜底一次
        try:
            self.declare_parameter("use_sim_time", False)
        except Exception:  # ParameterAlreadyDeclaredException
            pass
        self.declare_parameter("global_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")
        self.declare_parameter("cmd_vel_input", "/cmd_vel_nav")
        self.declare_parameter("cmd_vel_output", "/cmd_vel_governed")
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("plan_topic", "/plan")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("planner_id", "GridBased")
        self.declare_parameter("governor_rate", 30.0)
        self.declare_parameter("autoload", True)
        self.declare_parameter(
            "state_file", "~/.config/fishbot_panel/panel_state.json"
        )

        self._global_frame = str(self.get_parameter("global_frame").value)
        self._base_frame = str(self.get_parameter("base_frame").value)
        self._input_topic = str(self.get_parameter("cmd_vel_input").value)
        self._output_topic = str(self.get_parameter("cmd_vel_output").value)
        self._planner_id = str(self.get_parameter("planner_id").value)
        self._state_file = os.path.expanduser(
            str(self.get_parameter("state_file").value)
        )

        # ---------------- 共享状态 ----------------
        self._lock = threading.RLock()
        self._svc_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._planner_values = default_values("planner")
        self._speed_values = default_values("speed")
        self._planner_touched = False
        self._speed_touched = False
        self._planner_synced = False
        self._speed_synced = False
        self._planner_pending = False
        self._speed_pending = False
        self._smoother_pending = False

        self._odom = {"x": 0.0, "y": 0.0, "vx": 0.0, "wz": 0.0, "stamp": 0.0}
        self._map_payload = None
        self._map_meta = None
        self._map_version = 0
        self._path = []
        self._path_frame = self._global_frame
        self._path_version = 0
        self._path_stamp = 0.0

        self._mode = "auto"  # auto | manual
        self._estop = False
        self._manual_vx = 0.0
        self._manual_wz = 0.0
        self._manual_until = 0.0
        self._nav_cmd = (0.0, 0.0, 0.0)  # vx, wz, monotonic stamp
        self._gov_vx = 0.0
        self._gov_wz = 0.0
        self._last_topic_warn = 0.0

        self._nav = {
            "state": "idle",
            "message": "等待目标",
            "goal": None,
            "distance_remaining": None,
            "recoveries": 0,
            "path_poses": 0,
            "planning_time": None,
        }
        self._nav_goal_handle = None

        self._logs = deque(maxlen=200)
        self._log_seq = 0

        # ---------------- TF ----------------
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        # ---------------- 话题 ----------------
        self._cmd_pub = self.create_publisher(Twist, self._output_topic, 10)
        self.create_subscription(Twist, self._input_topic, self._on_nav_cmd, 10)
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self._on_odom, 10
        )
        self.create_subscription(
            RosPath, str(self.get_parameter("plan_topic").value), self._on_plan, 10
        )
        map_qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            OccupancyGrid,
            str(self.get_parameter("map_topic").value),
            self._on_map,
            map_qos,
        )

        # ---------------- Action ----------------
        self._compute_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose")

        # ---------------- 参数服务客户端 ----------------
        self._set_clients = {}
        self._get_clients = {}
        for node_name in ("planner_server", "controller_server", "velocity_smoother"):
            self._set_clients[node_name] = self.create_client(
                SetParameters, f"/{node_name}/set_parameters"
            )
            self._get_clients[node_name] = self.create_client(
                GetParameters, f"/{node_name}/get_parameters"
            )

        # ---------------- Web 根目录 ----------------
        try:
            share = get_package_share_directory("fishbot_panel")
        except Exception:
            share = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        self.web_root = os.path.join(share, "web")

        self._log(
            "info",
            "面板已启动：输出限速话题 "
            f"{self._output_topic}，Nav2 输入 {self._input_topic}",
        )

        if bool(self.get_parameter("autoload").value):
            loaded = self._load_state_file(log=False)
            if loaded:
                self._planner_touched = True
                self._speed_touched = True
                self._planner_pending = True
                self._speed_pending = True
                self._smoother_pending = True
                self._log("info", f"已载入上次保存的参数：{self._state_file}")

    # ------------------------------------------------------------------
    # 小工具
    # ------------------------------------------------------------------
    @property
    def state_file(self) -> str:
        return self._state_file

    def _log(self, level: str, message: str) -> None:
        with self._lock:
            self._log_seq += 1
            self._logs.append(
                {
                    "id": self._log_seq,
                    "t": time.time(),
                    "level": level,
                    "msg": message,
                }
            )
        try:
            if level == "error":
                self.get_logger().error(message)
            elif level == "warn":
                self.get_logger().warn(message)
            else:
                self.get_logger().info(message)
        except Exception:
            pass

    def _wait_future(self, future, timeout: float):
        """在 HTTP 线程里等待 executor 中的 future 完成。"""
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            raise TimeoutError(f"等待 ROS 响应超时（{timeout:.1f}s）")
        return future.result()

    # ------------------------------------------------------------------
    # 话题回调
    # ------------------------------------------------------------------
    def _on_nav_cmd(self, msg: Twist) -> None:
        with self._lock:
            self._nav_cmd = (
                float(msg.linear.x),
                float(msg.angular.z),
                time.monotonic(),
            )

    def _on_odom(self, msg: Odometry) -> None:
        pose = msg.pose.pose
        with self._lock:
            self._odom = {
                "x": _finite(pose.position.x),
                "y": _finite(pose.position.y),
                "vx": _finite(msg.twist.twist.linear.x),
                "wz": _finite(msg.twist.twist.angular.z),
                "stamp": time.time(),
            }

    def _on_plan(self, msg: RosPath) -> None:
        points = [
            (float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses
        ]
        with self._lock:
            self._path = points
            self._path_frame = msg.header.frame_id or self._global_frame
            self._path_version += 1
            self._path_stamp = time.time()
            self._nav["path_poses"] = len(points)

    def _on_map(self, msg: OccupancyGrid) -> None:
        expected = int(msg.info.width) * int(msg.info.height)
        raw = bytes((int(v) & 0xFF) for v in msg.data)
        if len(raw) != expected:
            self._log(
                "warn",
                f"地图数据长度异常：{len(raw)} != {expected}，已忽略该帧",
            )
            return
        info = msg.info
        meta = {
            "width": int(info.width),
            "height": int(info.height),
            "resolution": float(info.resolution),
            "origin": {
                "x": float(info.origin.position.x),
                "y": float(info.origin.position.y),
            },
            "origin_yaw": _yaw_from_quaternion(info.origin.orientation),
            "frame": msg.header.frame_id or self._global_frame,
            "version": 0,
        }
        with self._lock:
            self._map_version += 1
            meta["version"] = self._map_version
            self._map_meta = meta
            self._map_payload = {
                **meta,
                "data": base64.b64encode(raw).decode("ascii"),
            }
            self._log(
                "info",
                f"收到地图：{meta['width']}×{meta['height']} @ "
                f"{meta['resolution']:.3f} m/cell",
            )

    # ------------------------------------------------------------------
    # 位姿
    # ------------------------------------------------------------------
    def _lookup_pose(self):
        for source in (self._base_frame, "base_link"):
            try:
                if not self._tf_buffer.can_transform(
                    self._global_frame, source, Time()
                ):
                    continue
                tf = self._tf_buffer.lookup_transform(
                    self._global_frame, source, Time()
                )
            except Exception:
                continue
            tr = tf.transform
            return {
                "x": float(tr.translation.x),
                "y": float(tr.translation.y),
                "yaw": _yaw_from_quaternion(tr.rotation),
                "frame": self._global_frame,
                "source": "tf",
            }
        with self._lock:
            odom = dict(self._odom)
        return {
            "x": odom["x"],
            "y": odom["y"],
            "yaw": 0.0,
            "frame": "odom",
            "source": "odom",
        }

    # ------------------------------------------------------------------
    # 参数服务
    # ------------------------------------------------------------------
    def _service_ready(self, node_name: str) -> bool:
        return self._set_clients[node_name].service_is_ready()

    def _to_ros_parameter(self, name: str, value) -> RosParameter:
        msg = RosParameter()
        msg.name = name
        pv = ParameterValue()
        if isinstance(value, bool):
            pv.type = PARAM_BOOL
            pv.bool_value = value
        elif isinstance(value, int):
            pv.type = PARAM_INTEGER
            pv.integer_value = value
        elif isinstance(value, float):
            pv.type = PARAM_DOUBLE
            pv.double_value = value
        elif isinstance(value, str):
            pv.type = PARAM_STRING
            pv.string_value = value
        elif isinstance(value, (list, tuple)):
            values = list(value)
            if all(isinstance(v, bool) for v in values):
                pv.type = PARAM_BOOL_ARRAY
                pv.bool_array_value = values
            elif all(isinstance(v, int) and not isinstance(v, bool) for v in values):
                pv.type = PARAM_INTEGER_ARRAY
                pv.integer_array_value = values
            else:
                pv.type = PARAM_DOUBLE_ARRAY
                pv.double_array_value = [float(v) for v in values]
        else:
            raise ValueError(f"无法序列化参数 {name}: {value!r}")
        msg.value = pv
        return msg

    def _from_ros_parameter(self, pv: ParameterValue):
        if pv.type == PARAM_BOOL:
            return bool(pv.bool_value)
        if pv.type == PARAM_INTEGER:
            return int(pv.integer_value)
        if pv.type == PARAM_DOUBLE:
            return float(pv.double_value)
        if pv.type == PARAM_STRING:
            return str(pv.string_value)
        if pv.type == PARAM_BOOL_ARRAY:
            return list(pv.bool_array_value)
        if pv.type == PARAM_INTEGER_ARRAY:
            return list(pv.integer_array_value)
        if pv.type == PARAM_DOUBLE_ARRAY:
            return list(pv.double_array_value)
        return None

    def _set_remote(self, node_name: str, params: dict) -> tuple[bool, list[str]]:
        client = self._set_clients[node_name]
        with self._svc_lock:
            if not client.wait_for_service(timeout_sec=0.25):
                return False, [f"/{node_name} 未运行"]
            request = SetParameters.Request()
            request.parameters = [
                self._to_ros_parameter(name, value) for name, value in params.items()
            ]
            try:
                response = self._wait_future(client.call_async(request), 2.0)
            except Exception as exc:  # noqa: BLE001 - 统一转成面板告警
                return False, [f"调用 /{node_name}/set_parameters 失败：{exc}"]
        reasons = [r.reason for r in response.results if not r.successful]
        if reasons:
            return False, reasons
        return True, []

    def _get_remote(self, node_name: str, names: list[str]):
        client = self._get_clients[node_name]
        with self._svc_lock:
            if not client.wait_for_service(timeout_sec=0.2):
                return False, {}
            request = GetParameters.Request()
            request.names = names
            try:
                response = self._wait_future(client.call_async(request), 2.0)
            except Exception:
                return False, {}
        values = {}
        for name, pv in zip(names, response.values):
            if pv.type == 0:  # PARAMETER_NOT_SET
                continue
            values[name] = self._from_ros_parameter(pv)
        return True, values

    def _set_planner_remote(self, values: dict) -> tuple[bool, list[str]]:
        return self._set_remote("planner_server", planner_ros_params(values))

    def _sync_planner_apply(self) -> None:
        if not self._service_ready("planner_server"):
            return
        with self._lock:
            values = dict(self._planner_values)
        ok, reasons = self._set_planner_remote(values)
        if ok:
            with self._lock:
                self._planner_pending = False
                self._planner_synced = True
            self._log("success", "已自动写入 planner_server（延迟同步成功）")
        elif reasons:
            self.get_logger().debug(f"延迟同步 planner 参数失败：{reasons}")

    def _sync_planner_read(self) -> None:
        if not self._service_ready("planner_server"):
            return
        names = [f"GridBased.{key}" for key in GROUPS["planner"]]
        ok, remote = self._get_remote("planner_server", names)
        if not ok or not any(name in remote for name in names):
            return
        with self._lock:
            for key in GROUPS["planner"]:
                if f"GridBased.{key}" in remote:
                    try:
                        self._planner_values[key] = coerce_value(
                            "planner", key, remote[f"GridBased.{key}"]
                        )
                    except ValueError:
                        pass
            self._planner_synced = True
        self._log("info", "已从 planner_server 读取当前参数")

    def _sync_speed_apply(self) -> None:
        if not self._service_ready("controller_server"):
            return
        with self._lock:
            values = dict(self._speed_values)
        ok, _ = self._set_remote("controller_server", controller_ros_params(values))
        if ok:
            with self._lock:
                self._speed_pending = False
                self._speed_synced = True
            self._log("success", "速度参数已自动同步到 controller_server")

    def _sync_smoother_apply(self) -> None:
        if not self._service_ready("velocity_smoother"):
            return
        with self._lock:
            values = dict(self._speed_values)
        ok, _ = self._set_remote("velocity_smoother", smoother_ros_params(values))
        if ok:
            with self._lock:
                self._smoother_pending = False
            self._log("success", "速度参数已自动同步到 velocity_smoother")

    def _sync_speed_read(self) -> None:
        if not self._service_ready("controller_server"):
            return
        names = [
            "FollowPath.max_vel_x",
            "FollowPath.max_vel_theta",
            "FollowPath.acc_lim_x",
            "FollowPath.acc_lim_theta",
        ]
        ok, remote = self._get_remote("controller_server", names)
        if not ok or not any(name in remote for name in names):
            return
        mapping = {
            "FollowPath.max_vel_x": "max_vel_x",
            "FollowPath.max_vel_theta": "max_vel_theta",
            "FollowPath.acc_lim_x": "acc_lim_x",
            "FollowPath.acc_lim_theta": "acc_lim_theta",
        }
        with self._lock:
            for ros_name, key in mapping.items():
                if ros_name in remote:
                    try:
                        self._speed_values[key] = coerce_value(
                            "speed", key, remote[ros_name]
                        )
                    except ValueError:
                        pass
            self._speed_synced = True
        self._log("info", "已从 controller_server 读取速度参数")

    # ------------------------------------------------------------------
    # 对外操作（HTTP 层调用）
    # ------------------------------------------------------------------
    def apply_params(self, group: str, values: dict) -> dict:
        clean = coerce_group(group, values)
        if group == "planner":
            with self._lock:
                self._planner_values.update(clean)
                self._planner_touched = True
            ok, reasons = self._set_planner_remote(clean)
            if ok:
                with self._lock:
                    self._planner_pending = False
                    self._planner_synced = True
                self._log(
                    "success",
                    "规划器参数已实时生效：" + "，".join(
                        f"{k}={v}" for k, v in clean.items()
                    ),
                )
                message = "已写入 planner_server，下一次规划立即使用新参数"
                warnings = []
            else:
                with self._lock:
                    self._planner_pending = True
                warnings = [
                    "planner_server 暂不可用，参数已缓存，Nav2 启动后自动写入"
                ]
                self._log("warn", f"规划器参数暂存：{'; '.join(reasons)}")
                message = "参数已缓存，等待 planner_server"
            return {
                "ok": True,
                "applied": ok,
                "pending": not ok,
                "message": message,
                "warnings": warnings,
                "values": clean,
            }

        # speed：ROS 参数需要完整的四项速度，允许 UI 只改其中一项（如只改缩放）
        with self._lock:
            self._speed_values.update(clean)
            merged = dict(self._speed_values)
            self._speed_touched = True
        ok_ctrl, ctrl_reasons = self._set_remote(
            "controller_server", controller_ros_params(merged)
        )
        ok_smooth, smooth_reasons = self._set_remote(
            "velocity_smoother", smoother_ros_params(merged)
        )
        with self._lock:
            self._speed_pending = not ok_ctrl
            self._smoother_pending = not ok_smooth

        warnings = []
        if not ok_ctrl:
            warnings.append(
                "controller_server 暂不可用；限速器已按新速度生效"
            )
        if not ok_smooth:
            warnings.append("velocity_smoother 暂不可用；将在启动后自动同步")
        if warnings:
            self._log("warn", "速度参数部分暂存：" + "；".join(warnings))
        else:
            self._log("success", "速度参数已写入 Nav2，限速器已更新")
        return {
            "ok": True,
            "applied": True,  # 限速器始终立即生效
            "pending": bool(warnings),
            "message": "限速器已立即生效"
            + ("" if ok_ctrl else "；Nav2 参数等待同步"),
            "warnings": warnings,
            "values": clean,
        }

    def reset_params(self, group: str) -> dict:
        if group not in GROUPS:
            raise ValueError(f"未知参数组: {group}")
        return self.apply_params(group, default_values(group))

    def sync_from_nodes(self) -> dict:
        summary = {}
        self._sync_planner_read()
        self._sync_speed_read()
        with self._lock:
            summary["planner"] = dict(self._planner_values)
            summary["speed"] = dict(self._speed_values)
            self._planner_pending = not self._planner_synced
            self._speed_pending = not self._speed_synced
        self._log("info", "已尝试从运行中的 Nav2 节点同步参数")
        return {"ok": True, "values": summary}

    def set_mode(self, mode: str) -> dict:
        if mode not in ("auto", "manual"):
            raise ValueError("mode 只能是 auto 或 manual")
        if mode == "manual":
            self._cancel_navigation_async(reason="切换到手动模式")
        with self._lock:
            self._mode = mode
            if mode == "manual":
                self._manual_vx = 0.0
                self._manual_wz = 0.0
                self._manual_until = 0.0
        self._log("info", "控制模式：" + ("自动（Nav2）" if mode == "auto" else "手动（面板）"))
        return {"ok": True, "mode": mode}

    def set_estop(self, active: bool) -> dict:
        active = _as_bool(active)
        if active:
            self._cancel_navigation_async(reason="急停")
        with self._lock:
            self._estop = active
            self._manual_vx = 0.0
            self._manual_wz = 0.0
            self._manual_until = 0.0
            if active:
                self._mode = "manual"
            self._gov_vx = 0.0
            self._gov_wz = 0.0
        self._publish_stop()
        self._log(
            "error" if active else "info",
            "急停已触发，速度已清零" if active else "急停已解除",
        )
        return {"ok": True, "estop": active}

    def teleop(self, vx: float, wz: float) -> dict:
        try:
            vx = float(vx)
            wz = float(wz)
        except (TypeError, ValueError) as exc:
            raise ValueError("teleop 需要数值 vx / wz") from exc
        if not (math.isfinite(vx) and math.isfinite(wz)):
            raise ValueError("teleop 数值非法")
        with self._lock:
            if self._estop:
                raise RuntimeError("急停激活中，先解除急停")
            previous_mode = self._mode
            limits = effective_limits(self._speed_values)
            vx = max(-limits["max_vel_x"], min(limits["max_vel_x"], vx))
            wz = max(-limits["max_vel_theta"], min(limits["max_vel_theta"], wz))
            self._mode = "manual"
            self._manual_vx = vx
            self._manual_wz = wz
            self._manual_until = time.monotonic() + 0.6
        if previous_mode != "manual":
            self._cancel_navigation_async(reason="手动遥控接管")
            self._log("info", "手动遥控接管，已请求取消 Nav2 导航")
        return {"ok": True, "vx": vx, "wz": wz, "mode": "manual"}

    def _publish_stop(self) -> None:
        try:
            self._cmd_pub.publish(Twist())
        except Exception:
            pass

    def _make_pose(self, x: float, y: float, yaw: float) -> PoseStamped:
        try:
            x, y, yaw = float(x), float(y), float(yaw)
        except (TypeError, ValueError) as exc:
            raise ValueError("目标点坐标必须是数值") from exc
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError("目标点坐标非法")
        pose = PoseStamped()
        pose.header.frame_id = self._global_frame
        clock = self.get_clock().now()
        # 仿真时间才用当前时刻；否则用零时间戳，让 tf2 取最新变换，
        # 避免 TUI 以系统时间发目标、Nav2 却按 Gazebo 仿真时间查 TF。
        use_sim_time = bool(self.get_parameter("use_sim_time").value)
        if use_sim_time and clock.nanoseconds > 0:
            pose.header.stamp = clock.to_msg()
        else:
            pose.header.stamp = Time().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        qx, qy, qz, qw = _quaternion_from_yaw(yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose

    def preview_path(self, x: float, y: float, yaw: float) -> dict:
        pose = self._make_pose(x, y, yaw)
        if not self._compute_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError(
                "compute_path_to_pose 不可用：请先启动 Nav2（navigation2.launch.py）"
            )
        goal = ComputePathToPose.Goal()
        goal.goal = pose
        if hasattr(goal, "planner_id"):
            goal.planner_id = self._planner_id
        # Humble 的 ComputePathToPose 支持 use_start；false 表示由服务端按 TF 取当前位姿
        if hasattr(goal, "use_start"):
            goal.use_start = False
        with self._lock:
            self._nav.update(
                state="planning",
                message="正在计算预览路径…",
                goal={"x": x, "y": y, "yaw": yaw},
            )
        start = time.monotonic()
        try:
            goal_handle = self._wait_future(
                self._compute_client.send_goal_async(goal), 4.0
            )
            if not goal_handle.accepted:
                raise RuntimeError("规划请求被 Nav2 拒绝")
            response = self._wait_future(goal_handle.get_result_async(), 20.0)
            if response.status != GOAL_SUCCEEDED:
                # Humble 的 ComputePathToPose.Result 没有 error_code（Iron 起才有）
                error_code = getattr(response.result, "error_code", "n/a")
                raise RuntimeError(
                    f"规划失败（status={response.status}, "
                    f"error_code={error_code}）"
                )
            result_path = response.result.path
            points = [
                (float(p.pose.position.x), float(p.pose.position.y))
                for p in result_path.poses
            ]
            duration = response.result.planning_time
            planning_ms = duration.sec * 1000.0 + duration.nanosec / 1e6
            with self._lock:
                self._path = points
                self._path_frame = result_path.header.frame_id or self._global_frame
                self._path_version += 1
                self._path_stamp = time.time()
                # 导航进行中做预览，不要把导航状态改回 idle
                next_state = (
                    "navigating"
                    if self._nav.get("state") == "navigating"
                    else "idle"
                )
                self._nav.update(
                    state=next_state,
                    message=f"预览路径已生成：{len(points)} 个点",
                    path_poses=len(points),
                    planning_time=planning_ms,
                )
            self._log(
                "success",
                f"预览路径 {len(points)} 个点，规划耗时 {planning_ms:.1f} ms"
                f"（总响应 {(time.monotonic() - start) * 1000:.0f} ms）",
            )
            return {
                "ok": True,
                "poses": len(points),
                "planning_time_ms": planning_ms,
            }
        except Exception as exc:
            with self._lock:
                self._nav.update(state="failed", message=str(exc))
            self._log("error", f"预览路径失败：{exc}")
            raise

    def navigate(self, x: float, y: float, yaw: float) -> dict:
        pose = self._make_pose(x, y, yaw)
        with self._lock:
            if self._estop:
                raise RuntimeError("急停激活中，先解除急停")
            self._mode = "auto"
        if not self._nav_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError(
                "navigate_to_pose 不可用：请先启动 Nav2（navigation2.launch.py）"
            )
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal_handle = self._wait_future(
            self._nav_client.send_goal_async(
                goal, feedback_callback=self._on_nav_feedback
            ),
            4.0,
        )
        if not goal_handle.accepted:
            raise RuntimeError("导航目标被 Nav2 拒绝")
        with self._lock:
            self._nav_goal_handle = goal_handle
            self._nav.update(
                state="navigating",
                message="Nav2 正在执行导航…",
                goal={"x": x, "y": y, "yaw": yaw},
                distance_remaining=None,
                recoveries=0,
                planning_time=None,
            )
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future, handle=goal_handle: self._on_nav_result(future, handle)
        )
        self._log("info", f"已发送导航目标：x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}")
        return {"ok": True, "message": "导航已启动"}

    def _on_nav_feedback(self, feedback_msg) -> None:
        feedback = feedback_msg.feedback
        with self._lock:
            self._nav["distance_remaining"] = float(feedback.distance_remaining)
            self._nav["recoveries"] = int(feedback.number_of_recoveries)

    def _on_nav_result(self, future, goal_handle=None) -> None:
        try:
            response = future.result()
            status = response.status
            # Humble 的 NavigateToPose.Result 只有 std_msgs/Empty，没有 error_code，
            # 直接访问会抛 AttributeError，导致成功的导航也被标成失败
            error_code = getattr(response.result, "error_code", "n/a")
        except Exception as exc:  # noqa: BLE001
            with self._lock:
                if goal_handle is not None and self._nav_goal_handle is not goal_handle:
                    return
                self._nav.update(state="failed", message=f"导航结果异常：{exc}")
                self._nav_goal_handle = None
            self._log("error", f"导航结果异常：{exc}")
            return
        with self._lock:
            # 已经发了新的导航目标时，旧目标的结果不再覆盖新状态
            if goal_handle is not None and self._nav_goal_handle is not goal_handle:
                return
            self._nav_goal_handle = None
            if status == GOAL_SUCCEEDED:
                self._nav.update(state="succeeded", message="导航完成，已到达目标点")
                self._log("success", "导航完成：已到达目标点")
            elif status == GOAL_CANCELED:
                self._nav.update(state="canceled", message="导航已取消")
                self._log("warn", "导航已取消")
            else:
                self._nav.update(
                    state="failed",
                    message=f"导航失败（status={status}, error_code={error_code}）",
                )
                self._log(
                    "error",
                    f"导航失败：status={status}, error_code={error_code}",
                )

    def cancel_navigation(self) -> dict:
        with self._lock:
            handle = self._nav_goal_handle
        if handle is None:
            self._log("info", "当前没有进行中的导航")
            return {"ok": True, "message": "当前没有进行中的导航"}
        handle.cancel_goal_async()
        with self._lock:
            self._nav.update(state="canceled", message="正在取消导航…")
        self._log("warn", "已发送取消导航请求")
        return {"ok": True, "message": "取消请求已发送"}

    def _cancel_navigation_async(self, reason: str = "") -> None:
        with self._lock:
            handle = self._nav_goal_handle
        if handle is None:
            return
        try:
            handle.cancel_goal_async()
        except Exception:
            return
        self._log("warn", f"已请求取消导航（{reason}）")

    # ------------------------------------------------------------------
    # 保存 / 读取
    # ------------------------------------------------------------------
    def _load_state_file(self, log: bool = True) -> bool:
        if not os.path.isfile(self._state_file):
            return False
        try:
            with open(self._state_file, "r", encoding="utf-8") as stream:
                data = json.load(stream)
            with self._lock:
                for key, value in (data.get("planner") or {}).items():
                    if key in GROUPS["planner"]:
                        try:
                            self._planner_values[key] = coerce_value(
                                "planner", key, value
                            )
                        except ValueError:
                            pass
                for key, value in (data.get("speed") or {}).items():
                    if key in GROUPS["speed"]:
                        try:
                            self._speed_values[key] = coerce_value(
                                "speed", key, value
                            )
                        except ValueError:
                            pass
            if log:
                self._log("info", f"已读取参数文件：{self._state_file}")
            return True
        except Exception as exc:  # noqa: BLE001
            self._log("warn", f"读取参数文件失败：{exc}")
            return False

    def save_state(self) -> dict:
        with self._lock:
            data = {
                "saved_at": time.time(),
                "planner": dict(self._planner_values),
                "speed": dict(self._speed_values),
            }
        directory = os.path.dirname(self._state_file)
        try:
            os.makedirs(directory, exist_ok=True)
            tmp = self._state_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as stream:
                json.dump(data, stream, ensure_ascii=False, indent=2)
            os.replace(tmp, self._state_file)
            self._log("success", f"参数已保存：{self._state_file}")
            return {"ok": True, "path": self._state_file}
        except Exception as exc:  # noqa: BLE001
            self._log("error", f"保存参数失败：{exc}")
            raise RuntimeError(f"保存参数失败：{exc}") from exc

    def load_state(self) -> dict:
        if not self._load_state_file():
            raise RuntimeError(f"没有找到参数文件：{self._state_file}")
        with self._lock:
            planner = dict(self._planner_values)
            speed = dict(self._speed_values)
            self._planner_touched = True
            self._speed_touched = True
            self._planner_pending = True
            self._speed_pending = True
        result_planner = self.apply_params("planner", planner)
        result_speed = self.apply_params("speed", speed)
        return {
            "ok": True,
            "message": "已读取并应用保存的参数",
            "planner": result_planner,
            "speed": result_speed,
        }

    # ------------------------------------------------------------------
    # 状态快照
    # ------------------------------------------------------------------
    def get_state(self) -> dict:
        pose = self._lookup_pose()
        with self._lock:
            nav = dict(self._nav)
            values = {
                "planner": dict(self._planner_values),
                "speed": dict(self._speed_values),
            }
            logs = list(self._logs)[-40:]
            odom = dict(self._odom)
            path_info = {
                "poses": len(self._path),
                "frame": self._path_frame,
                "version": self._path_version,
                "stamp": self._path_stamp,
            }
            mode = self._mode
            estop = self._estop
            governor = {"vx": self._gov_vx, "wz": self._gov_wz}
            nav_cmd_age = _fmt_age(self._nav_cmd[2]) if self._nav_cmd[2] else "从未"
            map_meta = self._map_meta
            synced = {
                "planner": self._planner_synced,
                "speed": self._speed_synced,
                "smoother": not self._smoother_pending,
                "planner_pending": self._planner_pending,
                "speed_pending": self._speed_pending,
            }
        clock_ns = self.get_clock().now().nanoseconds
        use_sim_time = bool(self.get_parameter("use_sim_time").value)
        clock_publishers = self.count_publishers("/clock")
        limits = effective_limits(values["speed"])
        governed_subscribers = self.count_subscribers(self._output_topic)
        return {
            "ok": True,
            "server_time": time.time(),
            "sim": {
                "use_sim_time": use_sim_time,
                "clock": clock_ns / 1e9 if clock_ns > 0 else 0.0,
                "detected": clock_publishers > 0,
                "ready": clock_ns > 0 and (use_sim_time or clock_publishers > 0),
            },
            "nodes": {
                "planner_server": self._service_ready("planner_server"),
                "controller_server": self._service_ready("controller_server"),
                "velocity_smoother": self._service_ready("velocity_smoother"),
                "nav2": self._service_ready("planner_server"),
                "gazebo": self.count_publishers("/scan") > 0,
                "governed_subscribers": governed_subscribers,
                "governed_connected": governed_subscribers > 0,
            },
            "topics": {
                "input": self._input_topic,
                "output": self._output_topic,
                "nav_cmd_age": nav_cmd_age,
            },
            "mode": mode,
            "estop": estop,
            "robot": {
                **pose,
                "odom": odom,
                "velocity": {
                    "vx": odom.get("vx", 0.0),
                    "wz": odom.get("wz", 0.0),
                },
                "cmd": governor,
            },
            "nav": nav,
            "path": path_info,
            "map": map_meta,
            "values": values,
            "limits": limits,
            "synced": synced,
            "logs": logs,
            "state_file": self._state_file,
        }

    def get_map(self) -> dict:
        with self._lock:
            payload = self._map_payload
        if payload is None:
            return {"ok": False, "error": "尚未收到 /map，请确认 map_server 已启动"}
        return {"ok": True, **payload}

    def get_path(self) -> dict:
        with self._lock:
            return {
                "ok": True,
                "frame": self._path_frame,
                "version": self._path_version,
                "stamp": self._path_stamp,
                "poses": [[x, y] for x, y in self._path],
            }

    def get_schema(self) -> dict:
        return {"ok": True, **schema_payload()}

    # ------------------------------------------------------------------
    # 限速器线程
    # ------------------------------------------------------------------
    def start_threads(self) -> None:
        threading.Thread(
            target=self._governor_loop, name="cmd-vel-governor", daemon=True
        ).start()
        threading.Thread(target=self._sync_loop, name="nav2-param-sync", daemon=True).start()

    def _governor_loop(self) -> None:
        rate = float(self.get_parameter("governor_rate").value)
        rate = max(10.0, min(100.0, rate))
        period = 1.0 / rate
        last = time.monotonic()
        last_topic_check = 0.0
        while not self._stop_event.is_set() and rclpy.ok():
            now = time.monotonic()
            dt = max(1e-3, min(0.1, now - last))
            last = now
            with self._lock:
                estop = self._estop
                mode = self._mode
                manual_vx, manual_wz = self._manual_vx, self._manual_wz
                manual_active = now < self._manual_until
                nav_vx, nav_wz, nav_stamp = self._nav_cmd
                speed = dict(self._speed_values)
                gov_vx, gov_wz = self._gov_vx, self._gov_wz
            limits = effective_limits(speed)

            nav_fresh = (now - nav_stamp) < 0.5
            if estop:
                target_vx = target_wz = 0.0
            elif mode == "manual":
                if manual_active:
                    target_vx, target_wz = manual_vx, manual_wz
                else:
                    target_vx = target_wz = 0.0
            elif nav_fresh:
                target_vx, target_wz = nav_vx, nav_wz
            else:
                target_vx = target_wz = 0.0

            target_vx = max(-limits["max_vel_x"], min(limits["max_vel_x"], target_vx))
            target_wz = max(
                -limits["max_vel_theta"], min(limits["max_vel_theta"], target_wz)
            )

            if estop:
                gov_vx = gov_wz = 0.0
            else:
                max_dv = limits["acc_lim_x"] * dt
                max_dw = limits["acc_lim_theta"] * dt
                gov_vx += max(-max_dv, min(max_dv, target_vx - gov_vx))
                gov_wz += max(-max_dw, min(max_dw, target_wz - gov_wz))

            msg = Twist()
            msg.linear.x = float(gov_vx)
            msg.angular.z = float(gov_wz)
            try:
                self._cmd_pub.publish(msg)
            except Exception:
                pass
            with self._lock:
                self._gov_vx = gov_vx
                self._gov_wz = gov_wz

            if now - last_topic_check > 2.0:
                last_topic_check = now
                if self.count_subscribers(self._output_topic) == 0 and (
                    now - self._last_topic_warn > 20.0
                ):
                    self._last_topic_warn = now
                    self._log(
                        "warn",
                        f"没有节点订阅 {self._output_topic}：请用 "
                        f"sim_nav.launch.py，或给 gazebo_sim.launch.py 传 "
                        f"cmd_vel_topic:={self._output_topic}",
                    )
            self._stop_event.wait(period)

    def _sync_loop(self) -> None:
        while not self._stop_event.is_set() and rclpy.ok():
            try:
                if self._planner_pending:
                    self._sync_planner_apply()
                elif not self._planner_synced:
                    self._sync_planner_read()
                if self._speed_pending:
                    self._sync_speed_apply()
                elif not self._speed_synced:
                    self._sync_speed_read()
                if self._smoother_pending:
                    self._sync_smoother_apply()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().debug(f"参数同步循环异常：{exc}")
            self._stop_event.wait(1.5)

    def stop(self) -> None:
        self._stop_event.set()
        self._cancel_navigation_async(reason="面板退出")
        self._publish_stop()


# ----------------------------------------------------------------------
# HTTP 层
# ----------------------------------------------------------------------
class PanelHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, handler, panel: FishbotPanel):
        self.panel = panel
        super().__init__(address, handler)


class PanelRequestHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    server_version = "FishbotPanel/1.0"

    # ---- 基础响应 ----
    def _send_bytes(self, body: bytes, content_type: str, status: int = 200) -> None:
        try:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _send_json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self._send_bytes(body, "application/json; charset=utf-8", status)

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        if length > 1_000_000:
            raise ValueError("请求体过大")
        raw = self.rfile.read(length) if length else b""
        if not raw:
            return {}
        try:
            data = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ValueError(f"JSON 解析失败：{exc}") from exc
        if not isinstance(data, dict):
            raise ValueError("请求体必须是 JSON 对象")
        return data

    # ---- 路由 ----
    def do_GET(self) -> None:  # noqa: N802
        route = urlparse(self.path).path
        panel: FishbotPanel = self.server.panel
        try:
            if route == "/api/state":
                self._send_json(panel.get_state())
            elif route == "/api/schema":
                self._send_json(panel.get_schema())
            elif route == "/api/map":
                self._send_json(panel.get_map())
            elif route == "/api/path":
                self._send_json(panel.get_path())
            elif route == "/api/health":
                self._send_json({"ok": True})
            else:
                self._serve_static(route)
        except Exception as exc:  # noqa: BLE001
            panel.get_logger().error(f"GET {route} 失败：{exc}")
            self._send_json({"ok": False, "error": str(exc)}, 500)

    def do_POST(self) -> None:  # noqa: N802
        route = urlparse(self.path).path
        panel: FishbotPanel = self.server.panel
        try:
            body = self._read_json()
            if route == "/api/params/planner":
                result = panel.apply_params("planner", body.get("values", body))
            elif route == "/api/params/speed":
                result = panel.apply_params("speed", body.get("values", body))
            elif route == "/api/params/reset":
                result = panel.reset_params(str(body.get("group", "planner")))
            elif route == "/api/preview":
                result = panel.preview_path(
                    body.get("x", 0.0), body.get("y", 0.0), body.get("yaw", 0.0)
                )
            elif route == "/api/navigate":
                result = panel.navigate(
                    body.get("x", 0.0), body.get("y", 0.0), body.get("yaw", 0.0)
                )
            elif route == "/api/cancel":
                result = panel.cancel_navigation()
            elif route == "/api/mode":
                result = panel.set_mode(str(body.get("mode", "auto")))
            elif route == "/api/estop":
                result = panel.set_estop(bool(body.get("active", False)))
            elif route == "/api/teleop":
                result = panel.teleop(body.get("vx", 0.0), body.get("wz", 0.0))
            elif route == "/api/save":
                result = panel.save_state()
            elif route == "/api/load":
                result = panel.load_state()
            elif route == "/api/sync":
                result = panel.sync_from_nodes()
            else:
                self._send_json({"ok": False, "error": "未知接口"}, 404)
                return
            self._send_json(result)
        except ValueError as exc:
            self._send_json({"ok": False, "error": str(exc)}, 400)
        except TimeoutError as exc:
            self._send_json({"ok": False, "error": str(exc)}, 504)
        except RuntimeError as exc:
            self._send_json({"ok": False, "error": str(exc)}, 503)
        except Exception as exc:  # noqa: BLE001
            panel.get_logger().error(f"POST {route} 失败：{exc}")
            self._send_json({"ok": False, "error": str(exc)}, 500)

    # ---- 静态文件 ----
    def _serve_static(self, route: str) -> None:
        panel: FishbotPanel = self.server.panel
        files = {
            "/": ("index.html", "text/html; charset=utf-8"),
            "/index.html": ("index.html", "text/html; charset=utf-8"),
            "/app.js": ("app.js", "application/javascript; charset=utf-8"),
            "/style.css": ("style.css", "text/css; charset=utf-8"),
            "/favicon.svg": ("favicon.svg", "image/svg+xml"),
        }
        entry = files.get(route)
        if entry is None:
            self._send_json({"ok": False, "error": "Not Found"}, 404)
            return
        filename, content_type = entry
        path = os.path.join(panel.web_root, filename)
        try:
            with open(path, "rb") as stream:
                body = stream.read()
        except OSError as exc:
            self._send_json(
                {"ok": False, "error": f"前端资源缺失：{path}（{exc}）"}, 500
            )
            return
        self._send_bytes(body, content_type)

    # 轮询很频繁，不打印每条请求
    def log_message(self, fmt: str, *args) -> None:  # noqa: A003
        return


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FishbotPanel()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def spin() -> None:
        try:
            executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        except Exception as exc:  # noqa: BLE001
            try:
                node.get_logger().error(f"executor 退出：{exc}")
            except Exception:
                pass

    spin_thread = threading.Thread(target=spin, name="ros-executor", daemon=True)
    spin_thread.start()
    node.start_threads()

    host = str(node.get_parameter("host").value)
    port = int(node.get_parameter("port").value)
    try:
        server = PanelHTTPServer((host, port), PanelRequestHandler, node)
    except OSError as exc:
        node.get_logger().error(f"无法监听 {host}:{port}：{exc}")
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)

    node.get_logger().info(
        f"参数调优面板已就绪： http://{host if host != '0.0.0.0' else '127.0.0.1'}:{port}"
    )
    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        server.shutdown()
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
