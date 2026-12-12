#!/usr/bin/env python3
"""FishBot 终端参数面板（curses TUI，零第三方依赖）。

用法（Ubuntu 22.04）：
    # 终端 1：Gazebo + Nav2 + RViz
    ros2 launch fishbot_panel sim_nav.launch.py
    # 终端 2：本面板
    ros2 run fishbot_panel tui

按键说明见面板底部 / 按 ? 查看。所有改动会在 0.25s 内自动写入 Nav2；
Nav2 未启动时先缓存，节点出现后自动补写。
"""

from __future__ import annotations

import base64
import math
import os
import queue
import threading
import time
import unicodedata

try:
    import curses
except ImportError:  # Windows 上仅用于语法检查
    curses = None

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

from .panel_node import FishbotPanel
from .params import GROUPS, effective_limits

# 颜色对
C_ACCENT = 1
C_GREEN = 2
C_YELLOW = 3
C_RED = 4
C_DIM = 5
C_BLUE = 6
C_MAGENTA = 7

GROUP_TITLES = {"planner": "全局规划器", "speed": "速度与角速度"}


# ----------------------------------------------------------------------
# 宽字符工具：中文占 2 列，终端对齐全靠它们
# ----------------------------------------------------------------------
def dlen(text: str) -> int:
    total = 0
    for char in text:
        if unicodedata.combining(char):
            continue
        total += 2 if unicodedata.east_asian_width(char) in ("W", "F") else 1
    return total


def truncate(text: str, width: int) -> str:
    if width <= 0:
        return ""
    if dlen(text) <= width:
        return text
    out = []
    used = 0
    for char in text:
        char_width = 2 if unicodedata.east_asian_width(char) in ("W", "F") else 1
        if used + char_width > max(0, width - 2):
            break
        out.append(char)
        used += char_width
    return "".join(out) + ".."


def fit(text: str, width: int, align: str = "left") -> str:
    text = truncate(str(text), width)
    pad = max(0, width - dlen(text))
    if align == "right":
        return " " * pad + text
    if align == "center":
        left = pad // 2
        return " " * left + text + " " * (pad - left)
    return text + " " * pad


def wrap_text(text: str, width: int, limit: int = 2) -> list[str]:
    if not text or width <= 0:
        return []
    lines = []
    current = ""
    used = 0
    for char in text:
        char_width = 2 if unicodedata.east_asian_width(char) in ("W", "F") else 1
        if used + char_width > width:
            lines.append(current)
            current = ""
            used = 0
            if len(lines) >= limit:
                return lines
        current += char
        used += char_width
    if current:
        lines.append(current)
    return lines[:limit]


def fmt_value(spec: dict, value) -> str:
    if spec["type"] == "bool":
        return "开启" if value else "关闭"
    if spec.get("percent"):
        return f"{float(value) * 100:.0f}%"
    decimals = int(spec.get("decimals", 2))
    return f"{float(value):.{decimals}f}"


def step_value(spec: dict, current, direction: int):
    step = float(spec.get("step", 0.01))
    value = float(current) + direction * step
    value = round(value / step) * step
    value = max(float(spec["min"]), min(float(spec["max"]), value))
    return round(value, int(spec.get("decimals", 2)))


# ----------------------------------------------------------------------
# TUI
# ----------------------------------------------------------------------
class TuiApp:
    def __init__(self, screen, node: FishbotPanel):
        self.screen = screen
        self.node = node
        self.running = True
        self.sel = 0
        self.scroll = 0
        self.values = {
            "planner": dict(node.get_state()["values"]["planner"]),
            "speed": dict(node.get_state()["values"]["speed"]),
        }
        self.dirty: set[tuple[str, str]] = set()
        self.jog_active = False
        self.last_change = 0.0
        self.applying = False
        self.applying_group = None
        self.retry_after = 0.0
        self.apply_results: queue.Queue = queue.Queue()
        self.busy = None
        self.message = ("终端面板已启动。↑↓ 选择参数，←→ 调整；按 ? 查看全部按键。", "info")
        self.state = None
        self.last_refresh = 0.0
        self.map = None
        self.map_version = -1
        self._map_cache = None
        self._map_cache_key = None
        self.path = []
        self.goal = None
        self.logs: list[dict] = []
        self.log_seen: set[int] = set()
        self.show_help = False
        self.clock = ""
        self.start_time = time.monotonic()
        self.params_flat = [
            (group, key, spec)
            for group in ("planner", "speed")
            for key, spec in GROUPS[group].items()
        ]
        self.param_index = {
            (group, key): index
            for index, (group, key, _) in enumerate(self.params_flat)
        }

    # ---------------------------------------------------------------- curses
    def run(self):
        if curses is None:
            raise RuntimeError("curses 不可用")
        try:
            curses.curs_set(0)
        except curses.error:
            pass
        self.screen.keypad(True)
        self.screen.timeout(110)
        self._init_colors()
        try:
            while self.running:
                now = time.monotonic()
                if now - self.last_refresh >= 0.30:
                    self.refresh_state()
                    self.last_refresh = now
                self.maybe_apply()
                self.drain_results()
                try:
                    self.draw()
                except curses.error:
                    pass
                key = self.screen.getch()
                if key == -1:
                    continue
                if self.show_help:
                    self.show_help = False
                    continue
                self.handle_key(key)
        finally:
            try:
                curses.curs_set(1)
            except curses.error:
                pass

    def _init_colors(self):
        if not curses.has_colors():
            return
        curses.start_color()
        try:
            curses.use_default_colors()
            background = -1
        except curses.error:
            background = curses.COLOR_BLACK
        curses.init_pair(C_ACCENT, curses.COLOR_CYAN, background)
        curses.init_pair(C_GREEN, curses.COLOR_GREEN, background)
        curses.init_pair(C_YELLOW, curses.COLOR_YELLOW, background)
        curses.init_pair(C_RED, curses.COLOR_RED, background)
        curses.init_pair(C_DIM, curses.COLOR_WHITE, background)
        curses.init_pair(C_BLUE, curses.COLOR_BLUE, background)
        curses.init_pair(C_MAGENTA, curses.COLOR_MAGENTA, background)

    def attr(self, pair: int, bold: bool = False) -> int:
        result = curses.color_pair(pair) if curses.has_colors() else 0
        if bold:
            result |= curses.A_BOLD
        return result

    def put(self, y: int, x: int, text: str, attr: int = 0):
        if not text:
            return
        height, width = self.screen.getmaxyx()
        if y < 0 or y >= height or x >= width:
            return
        text = truncate(text, width - x)
        try:
            self.screen.addstr(y, x, text, attr)
        except curses.error:
            pass

    def box(self, y: int, x: int, height: int, width: int, title: str = "", color: int = C_DIM):
        if height < 2 or width < 4:
            return
        attr = self.attr(color, True)
        self.put(y, x, "┌" + "─" * (width - 2) + "┐", attr)
        for row in range(1, height - 1):
            self.put(y + row, x, "│", attr)
            self.put(y + row, x + width - 1, "│", attr)
        self.put(y + height - 1, x, "└" + "─" * (width - 2) + "┘", attr)
        if title:
            label = fit(f" {title} ", width - 4)
            self.put(y, x + 2, label, attr)

    # ---------------------------------------------------------------- 数据
    def refresh_state(self):
        try:
            state = self.node.get_state()
        except Exception as exc:  # noqa: BLE001
            self.message = (f"读取 ROS 状态失败：{exc}", "error")
            return
        self.state = state
        for group in ("planner", "speed"):
            for key in GROUPS[group]:
                if (group, key) in self.dirty:
                    continue
                remote = state["values"][group].get(key)
                if remote is not None:
                    self.values[group][key] = remote
        try:
            path = self.node.get_path()
            self.path = path.get("poses", []) if path.get("ok") else []
        except Exception:
            self.path = []
        map_meta = state.get("map")
        if map_meta and map_meta.get("version") != self.map_version:
            try:
                payload = self.node.get_map()
                if payload.get("ok"):
                    grid = base64.b64decode(payload["data"])
                    self.map = {
                        "width": payload["width"],
                        "height": payload["height"],
                        "resolution": payload["resolution"],
                        "origin": payload["origin"],
                        "origin_yaw": payload.get("origin_yaw", 0.0),
                        "grid": grid,
                    }
                    self.map_version = map_meta["version"]
            except Exception as exc:  # noqa: BLE001
                self.message = (f"读取地图失败：{exc}", "warn")
        for entry in state.get("logs", []):
            if entry["id"] in self.log_seen:
                continue
            self.log_seen.add(entry["id"])
            self.logs.append(entry)
        if len(self.logs) > 200:
            self.logs = self.logs[-200:]
        self.clock = time.strftime("%H:%M:%S")

    # ---------------------------------------------------------------- 应用参数
    def maybe_apply(self):
        if self.applying or not self.dirty:
            return
        now = time.monotonic()
        if now < self.retry_after or now - self.last_change < 0.25:
            return
        self.start_apply()

    def start_apply(self):
        if self.applying or not self.dirty:
            return
        group = "planner" if any(item[0] == "planner" for item in self.dirty) else "speed"
        values = {key: self.values[group][key] for key in GROUPS[group]}
        self.applying = True
        self.applying_group = group
        threading.Thread(
            target=self._apply_worker, args=(group, values), daemon=True
        ).start()

    def _apply_worker(self, group: str, values: dict):
        try:
            result = self.node.apply_params(group, values)
            self.apply_results.put(("apply", group, values, result, None))
        except Exception as exc:  # noqa: BLE001
            self.apply_results.put(("apply", group, values, None, str(exc)))

    def drain_results(self):
        while True:
            try:
                kind, group, values, result, error = self.apply_results.get_nowait()
            except queue.Empty:
                break
            if kind == "action":
                self.busy = None
                if error:
                    self.message = (str(error), "error")
                else:
                    self.message = (result.get("text", "完成"), "success")
                continue
            self.applying = False
            self.applying_group = None
            if error:
                self.retry_after = time.monotonic() + 3.0
                self.message = (f"写入失败：{error}（界面值已保留，按 a 重试）", "error")
                continue
            self.retry_after = 0.0
            for key, value in (result.get("values") or {}).items():
                # 写入期间用户又改了同一项时，不要用旧快照覆盖新编辑
                if (group, key) in self.dirty and self.values[group].get(key) != values.get(key):
                    continue
                self.values[group][key] = value
            for item in list(self.dirty):
                if item[0] != group:
                    continue
                key = item[1]
                if key not in values or self.values[group].get(key) == values[key]:
                    self.dirty.discard(item)
            warnings = result.get("warnings") or []
            if warnings:
                self.message = (warnings[0], "warn")
            else:
                self.message = (result.get("message") or "参数已写入", "success")

    # ---------------------------------------------------------------- 异步动作
    def run_async(self, label: str, func, success_text):
        if self.busy:
            self.message = (f"正在{self.busy}，请稍候…", "warn")
            return
        self.busy = label

        def worker():
            try:
                result = func()
                text = success_text(result) if callable(success_text) else success_text
                self.apply_results.put(("action", None, None, {"text": text}, None))
            except Exception as exc:  # noqa: BLE001
                self.apply_results.put(("action", None, None, None, str(exc)))

        threading.Thread(target=worker, daemon=True).start()

    # ---------------------------------------------------------------- 输入
    def prompt(self, label: str, initial: str = "") -> str:
        height, width = self.screen.getmaxyx()
        self.screen.timeout(-1)
        try:
            curses.echo()
            curses.curs_set(1)
            y = height - 1
            self.put(y, 0, " " * width)
            prefix = f" {label}: "
            self.put(y, 0, prefix, self.attr(C_YELLOW, True))
            x = min(dlen(prefix), width - 1)
            self.screen.move(y, x)
            try:
                raw = self.screen.getstr(y, x, max(1, width - x - 1))
            except curses.error:
                raw = b""
            return raw.decode("utf-8", errors="replace").strip()
        finally:
            curses.noecho()
            curses.curs_set(0)
            self.screen.timeout(110)

    def handle_key(self, key):
        if key in (ord("q"), ord("Q")):
            self.running = False
            return
        if key == ord("?"):
            self.show_help = True
            return
        if key == curses.KEY_UP:
            self.sel = (self.sel - 1) % len(self.params_flat)
            return
        if key == curses.KEY_DOWN:
            self.sel = (self.sel + 1) % len(self.params_flat)
            return
        if key == curses.KEY_LEFT:
            self.adjust(-1)
            return
        if key == curses.KEY_RIGHT:
            self.adjust(1)
            return
        if key in (10, 13, curses.KEY_ENTER):
            self.edit_selected()
            return
        if key == ord(" "):
            group, param_key, spec = self.params_flat[self.sel]
            if spec["type"] == "bool":
                self.toggle_bool(group, param_key)
            else:
                self.stop_jog()
            return
        if key == ord("a"):
            group, _, _ = self.params_flat[self.sel]
            for key_name in GROUPS[group]:
                self.dirty.add((group, key_name))
            self.last_change = 0.0
            self.retry_after = 0.0
            self.start_apply()
            return
        if key == ord("r"):
            group, _, _ = self.params_flat[self.sel]
            self.reset_group(group)
            return
        if key == ord("g"):
            self.set_goal_dialog()
            return
        if key == ord("v"):
            self.preview()
            return
        if key == ord("n"):
            self.navigate()
            return
        if key == ord("c"):
            try:
                self.node.cancel_navigation()
                self.message = ("已发送取消导航请求", "warn")
            except Exception as exc:  # noqa: BLE001
                self.message = (f"取消失败：{exc}", "error")
            return
        if key == ord("e"):
            self.toggle_estop()
            return
        if key == ord("m"):
            self.toggle_mode()
            return
        if key in (ord("i"), ord("k"), ord("j"), ord("l")):
            self.jog({"i": "forward", "k": "back", "j": "left", "l": "right"}[chr(key)])
            return
        if key == ord("s"):
            self.save_params()
            return
        if key == ord("L"):
            self.load_params()
            return
        if key == ord("x"):
            self.logs.clear()
            self.message = ("日志显示已清空", "info")
            return
        if key == ord("1"):
            self.sel = self.param_index[("planner", next(iter(GROUPS["planner"])))]
            return
        if key == ord("2"):
            self.sel = self.param_index[("speed", next(iter(GROUPS["speed"])))]
            return

    def adjust(self, direction: int):
        group, key, spec = self.params_flat[self.sel]
        if spec["type"] == "bool":
            self.toggle_bool(group, key)
            return
        current = self.values[group][key]
        value = step_value(spec, current, direction)
        if value == current:
            return
        self.values[group][key] = value
        self.dirty.add((group, key))
        self.last_change = time.monotonic()
        self.message = (
            f"{spec['label']} = {fmt_value(spec, value)} {spec.get('unit', '')} · 待写入",
            "info",
        )

    def edit_selected(self):
        group, key, spec = self.params_flat[self.sel]
        if spec["type"] == "bool":
            self.toggle_bool(group, key)
            return
        current = self.values[group][key]
        raw = self.prompt(f"{spec['label']} ({spec.get('unit') or key})",
                          fmt_value(spec, current))
        if not raw:
            return
        try:
            parsed = float(raw.replace("%", ""))
        except ValueError:
            self.message = ("输入不是数字", "error")
            return
        if spec.get("percent"):
            parsed /= 100.0
        parsed = max(float(spec["min"]), min(float(spec["max"]), parsed))
        parsed = round(parsed, int(spec.get("decimals", 2)))
        self.values[group][key] = parsed
        self.dirty.add((group, key))
        self.last_change = 0.0
        self.start_apply()

    def toggle_bool(self, group: str, key: str):
        spec = GROUPS[group][key]
        self.values[group][key] = not bool(self.values[group][key])
        self.dirty.add((group, key))
        self.last_change = time.monotonic()
        self.message = (
            f"{spec['label']} = {'开启' if self.values[group][key] else '关闭'} · 待写入",
            "info",
        )

    def reset_group(self, group: str):
        if self.applying:
            self.message = ("正在写入参数，稍后再恢复默认", "warn")
            return
        try:
            result = self.node.reset_params(group)
            self.values[group].update(result.get("values") or {})
            for item in list(self.dirty):
                if item[0] == group:
                    self.dirty.discard(item)
            self.message = (f"{GROUP_TITLES[group]}已恢复默认值", "success")
        except Exception as exc:  # noqa: BLE001
            self.message = (f"恢复默认失败：{exc}", "error")

    # ---------------------------------------------------------------- 导航/遥控
    def set_goal_dialog(self):
        robot = (self.state or {}).get("robot") or {}
        default_x = f"{robot.get('x', 0.0):.2f}" if robot.get("frame") == "map" else "0.00"
        default_y = f"{robot.get('y', 0.0):.2f}" if robot.get("frame") == "map" else "0.00"
        default_yaw = f"{math.degrees(robot.get('yaw', 0.0)):.0f}" if robot.get("frame") == "map" else "0"
        x_text = self.prompt("目标 X (m)", default_x)
        if not x_text:
            return
        y_text = self.prompt("目标 Y (m)", default_y)
        if not y_text:
            return
        yaw_text = self.prompt("朝向 (deg)", default_yaw)
        try:
            x = float(x_text)
            y = float(y_text)
            yaw_deg = float(yaw_text or 0.0)
        except ValueError:
            self.message = ("目标点格式错误，应为数字", "error")
            return
        self.goal = {"x": x, "y": y, "yaw": math.radians(yaw_deg)}
        self.message = (
            f"目标已设置：x={x:.2f}, y={y:.2f}, yaw={yaw_deg:.0f}deg · 按 v 预览 / n 导航",
            "info",
        )

    def preview(self):
        if not self.goal:
            self.message = ("先按 g 设置目标点", "warn")
            return
        goal = dict(self.goal)

        def success(result):
            return (f"预览路径：{result.get('poses', 0)} 点 · "
                    f"{float(result.get('planning_time_ms', 0)):.1f} ms")

        self.run_async("规划预览路径…", lambda: self.node.preview_path(**goal), success)

    def navigate(self):
        if not self.goal:
            self.message = ("先按 g 设置目标点", "warn")
            return
        goal = dict(self.goal)

        def success(result):
            return result.get("message", "导航已启动")

        self.run_async("发送导航目标…", lambda: self.node.navigate(**goal), success)

    def jog(self, direction: str):
        if self.state and self.state.get("estop"):
            self.message = ("急停激活中，先按 e 解除", "warn")
            return
        limits = effective_limits(self.values["speed"])
        base = min(0.20, max(0.05, limits["max_vel_x"] * 0.7))
        turn = min(1.4, max(0.25, base * 5.0))
        mapping = {
            "forward": (base, 0.0, "前进"),
            "back": (-base * 0.7, 0.0, "后退"),
            "left": (0.0, turn, "左转"),
            "right": (0.0, -turn, "右转"),
        }
        vx, wz, label = mapping[direction]
        try:
            self.node.teleop(vx, wz)
            self.jog_active = True
            self.message = (
                f"遥控：{label} {abs(vx):.2f} m/s / {abs(wz):.2f} rad/s（0.6s 脉冲，空格停止）",
                "info",
            )
        except Exception as exc:  # noqa: BLE001
            self.message = (f"遥控失败：{exc}", "error")

    def stop_jog(self):
        if not self.jog_active:
            self.message = ("当前没有遥控指令（i/k/j/l 启动）", "info")
            return
        try:
            self.node.teleop(0.0, 0.0)
            self.jog_active = False
            self.message = ("遥控已停止", "info")
        except Exception as exc:  # noqa: BLE001
            self.message = (f"停止失败：{exc}", "error")

    def toggle_estop(self):
        active = not bool(self.state and self.state.get("estop"))
        try:
            self.node.set_estop(active)
            if active:
                self.jog_active = False
            self.message = ("急停已触发" if active else "急停已解除",
                            "error" if active else "success")
        except Exception as exc:  # noqa: BLE001
            self.message = (f"急停操作失败：{exc}", "error")

    def toggle_mode(self):
        if self.state and self.state.get("estop"):
            self.message = ("急停激活中，先按 e 解除", "warn")
            return
        mode = "manual" if (self.state or {}).get("mode") == "auto" else "auto"
        try:
            self.node.set_mode(mode)
            self.jog_active = False
            self.message = ("已切换手动模式" if mode == "manual" else "已切换自动模式", "info")
        except Exception as exc:  # noqa: BLE001
            self.message = (f"切换模式失败：{exc}", "error")

    def save_params(self):
        if self.dirty:
            self.message = ("还有参数未写入，等 0.25s 自动写入后再保存", "warn")
            return
        try:
            result = self.node.save_state()
            self.message = (f"参数已保存：{result.get('path')}", "success")
        except Exception as exc:  # noqa: BLE001
            self.message = (f"保存失败：{exc}", "error")

    def load_params(self):
        def success(result):
            return result.get("message", "已读取存档")

        self.run_async("读取参数存档…", self.node.load_state, success)

    # ---------------------------------------------------------------- 绘制
    def draw(self):
        self.screen.erase()
        height, width = self.screen.getmaxyx()
        if height < 22 or width < 76:
            self.put(0, 0, "终端太小", self.attr(C_RED, True))
            self.put(1, 0, "请调整到至少 76 × 22（推荐 110 × 34）", self.attr(C_DIM))
            self.screen.refresh()
            return
        if self.show_help:
            self.draw_help(height, width)
            self.screen.refresh()
            return

        self.draw_header(width)
        body_y = 2
        body_h = height - 4
        footer_y = height - 2
        left_w = max(40, min(58, int(width * 0.37)))
        right_x = left_w + 1
        right_w = width - right_x
        self.draw_params(body_y, 0, body_h, left_w)
        self.draw_right(body_y, right_x, body_h, right_w)
        self.draw_footer(footer_y, width)
        self.screen.refresh()

    def draw_header(self, width: int):
        title = " FISHBOT 参数调优终端 "
        self.put(0, 0, title, self.attr(C_ACCENT, True))
        self.put(0, dlen(title), "· ROS 2 Humble · 实时写入 Nav2 / Gazebo ", self.attr(C_DIM))
        self.put(0, max(0, width - len(self.clock) - 2), self.clock, self.attr(C_DIM))

        x = 0
        state = self.state or {}
        nodes = state.get("nodes") or {}
        sim = state.get("sim") or {}

        def add(text, color, bold=False):
            nonlocal x
            self.put(1, x, text, self.attr(color, bold))
            x += dlen(text)

        add(" SIM ", C_DIM)
        if sim.get("use_sim_time") and sim.get("ready"):
            add(f"{float(sim.get('clock', 0)):.1f}s ", C_GREEN, True)
        elif sim.get("detected"):
            add("系统时钟 ", C_DIM, True)
        else:
            add("未检测 ", C_DIM, True)
        add("│ NAV2 ", C_DIM)
        add("在线 " if nodes.get("nav2") else "离线 ",
            C_GREEN if nodes.get("nav2") else C_RED, True)
        add("│ GAZEBO ", C_DIM)
        add("运行 " if nodes.get("gazebo") else "离线 ",
            C_GREEN if nodes.get("gazebo") else C_DIM, True)
        add("│ 限速链路 ", C_DIM)
        add("已连接 " if nodes.get("governed_connected") else "未连接 ",
            C_GREEN if nodes.get("governed_connected") else C_RED, True)
        add("│ 控制 ", C_DIM)
        add("自动 " if state.get("mode") != "manual" else "手动 ",
            C_ACCENT if state.get("mode") != "manual" else C_YELLOW, True)
        if state.get("estop"):
            add("│ 急停 ", C_DIM)
            add("激活 ", C_RED, True)
        if self.busy:
            spinner = "|/-\\"[int(time.monotonic() * 8) % 4]
            text = f" │ {self.busy} {spinner} "
            self.put(1, max(0, width - dlen(text) - 1), text, self.attr(C_YELLOW, True))

    def draw_params(self, y: int, x: int, height: int, width: int):
        self.box(y, x, height, width, "参数面板", C_ACCENT)
        inner_x = x + 2
        inner_w = width - 4
        inner_y = y + 1
        hint_h = 3
        content_h = height - 2 - hint_h
        if content_h < 3:
            return

        rows = []
        for group in ("planner", "speed"):
            rows.append(("group", group))
            for key, spec in GROUPS[group].items():
                rows.append(("param", group, key, spec))
            rows.append(("blank",))

        selected = self.params_flat[self.sel]
        selected_row = next(
            index for index, row in enumerate(rows)
            if row[0] == "param" and row[1] == selected[0] and row[2] == selected[1]
        )
        if selected_row < self.scroll:
            self.scroll = selected_row
        elif selected_row >= self.scroll + content_h:
            self.scroll = selected_row - content_h + 1

        for offset in range(content_h):
            row_index = self.scroll + offset
            if row_index >= len(rows):
                break
            row = rows[row_index]
            line_y = inner_y + offset
            if row[0] == "group":
                group = row[1]
                synced = (self.state or {}).get("synced") or {}
                is_synced = synced.get(group, False)
                pending = synced.get(f"{group}_pending", False)
                badge = "已同步" if is_synced and not pending else ("缓存中" if pending else "离线")
                color = C_GREEN if is_synced and not pending else (C_YELLOW if pending else C_DIM)
                title = f"{GROUP_TITLES[group]}"
                self.put(line_y, inner_x, fit(title, inner_w - 10), self.attr(C_BLUE, True))
                self.put(line_y, inner_x + inner_w - 8, fit(badge, 8, "right"), self.attr(color))
            elif row[0] == "param":
                group, key, spec = row[1], row[2], row[3]
                is_selected = (group, key) == (selected[0], selected[1])
                is_dirty = (group, key) in self.dirty
                value = self.values[group].get(key, spec["default"])
                value_text = fmt_value(spec, value)
                unit = "" if spec.get("percent") else spec.get("unit", "")
                marker = ">" if is_selected else ("*" if is_dirty else " ")
                label_w = max(8, inner_w - 17)
                line = (
                    marker + " "
                    + fit(spec["label"], label_w)
                    + fit(value_text, 8, "right")
                    + " "
                    + fit(unit, 6)
                )
                attr = self.attr(C_ACCENT, True) if is_selected else 0
                if is_dirty and not is_selected:
                    attr |= self.attr(C_YELLOW)
                if is_selected:
                    attr |= curses.A_REVERSE
                self.put(line_y, inner_x, fit(line, inner_w), attr)
            else:
                self.put(line_y, inner_x, "", 0)

        # 底部提示
        hint_y = y + height - 1 - hint_h
        self.put(hint_y, inner_x, "─" * inner_w, self.attr(C_DIM))
        group, key, spec = selected
        value = self.values[group].get(key, spec["default"])
        if spec["type"] == "bool":
            range_text = "开关"
        else:
            range_text = f"{spec['min']}~{spec['max']}"
        info = f"{key}  [{range_text}]"
        self.put(hint_y + 1, inner_x, fit(info, inner_w), self.attr(C_DIM, True))
        for index, line in enumerate(wrap_text(spec.get("hint", ""), inner_w, 1)):
            self.put(hint_y + 2 + index, inner_x, fit(line, inner_w), self.attr(C_DIM))

    def draw_right(self, y: int, x: int, height: int, width: int):
        status_h = 6
        map_h = max(8, int((height - status_h) * 0.62))
        log_h = height - status_h - map_h
        self.draw_map(y, x, map_h, width)
        self.draw_status(y + map_h, x, status_h, width)
        self.draw_logs(y + map_h + status_h, x, log_h, width)

    def draw_map(self, y: int, x: int, height: int, width: int):
        meta = self.map
        title = "地图 /map"
        if meta:
            title += f" · {meta['width']}x{meta['height']} @ {meta['resolution']:.2f}m"
        self.box(y, x, height, width, title, C_ACCENT)
        inner_x = x + 1
        inner_y = y + 1
        inner_w = width - 2
        inner_h = height - 2
        if inner_w <= 0 or inner_h <= 0:
            return
        if not meta:
            message = "等待地图 /map …（Nav2 启动后自动加载）"
            self.put(inner_y + inner_h // 2, inner_x + max(0, (inner_w - dlen(message)) // 2),
                     message, self.attr(C_DIM))
            return

        width_cells = meta["width"]
        height_cells = meta["height"]
        resolution = float(meta["resolution"])
        ox = float(meta["origin"]["x"])
        oy = float(meta["origin"]["y"])
        yaw = float(meta.get("origin_yaw", 0.0))
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        span_x = width_cells * resolution
        span_y = height_cells * resolution

        # 以“字符高≈2 倍宽”为约束做等比例缩放，避免地图被拉扁
        scale = min(inner_w / span_x, (2.0 * inner_h) / span_y)
        map_w = max(1, int(span_x * scale))
        map_h = max(1, int(span_y * scale / 2.0))
        map_w = min(map_w, inner_w)
        map_h = min(map_h, inner_h)
        offset_x = inner_x + max(0, (inner_w - map_w) // 2)
        offset_y = inner_y + max(0, (inner_h - map_h) // 2)

        grid = meta["grid"]

        def char_at(col: int, row: int):
            # 每个字符格对应地图上十几×十几的栅格，必须做块采样，
            # 否则 1~2 格厚的墙会被直接漏掉（终端里看起来房间没有边）。
            occupied = False
            unknown = False
            for fx in (0.2, 0.5, 0.8):
                for fy in (0.2, 0.5, 0.8):
                    wx = ox + (col + fx) / map_w * span_x
                    wy = oy + (1.0 - (row + fy) / map_h) * span_y
                    dx = wx - ox
                    dy = wy - oy
                    mx = cos_yaw * dx + sin_yaw * dy
                    my = -sin_yaw * dx + cos_yaw * dy
                    cx = int(mx / resolution)
                    cy = int(my / resolution)
                    if cx < 0 or cy < 0 or cx >= width_cells or cy >= height_cells:
                        unknown = True
                        continue
                    value = grid[cy * width_cells + cx]
                    if value >= 65:
                        occupied = True
                    elif value == 255:
                        unknown = True
            if occupied:
                return "#", self.attr(C_DIM, True)
            if unknown:
                return ".", self.attr(C_DIM)
            return " ", 0

        # 背景（墙/未知/空地）只依赖地图与画布尺寸，缓存起来避免每帧重采样
        cache_key = (self.map_version, map_w, map_h)
        if self._map_cache_key != cache_key:
            self._map_cache = [
                [char_at(col, row) for col in range(map_w)] for row in range(map_h)
            ]
            self._map_cache_key = cache_key
        cells = [list(row) for row in self._map_cache]

        def world_to_cell(wx: float, wy: float):
            # 世界 -> map 坐标（含 origin 旋转）
            dx = wx - ox
            dy = wy - oy
            mx = cos_yaw * dx + sin_yaw * dy
            my = -sin_yaw * dx + cos_yaw * dy
            col = int(mx / span_x * map_w)
            row = int((1.0 - my / span_y) * map_h)
            return col, row

        for px, py in self.path:
            col, row = world_to_cell(px, py)
            if 0 <= col < map_w and 0 <= row < map_h:
                cells[row][col] = ("*", self.attr(C_ACCENT, True))

        goal = self.goal or ((self.state or {}).get("nav") or {}).get("goal")
        if goal:
            col, row = world_to_cell(float(goal["x"]), float(goal["y"]))
            if 0 <= col < map_w and 0 <= row < map_h:
                cells[row][col] = ("X", self.attr(C_RED, True))

        robot = (self.state or {}).get("robot") or {}
        if robot.get("frame") == "map":
            col, row = world_to_cell(float(robot.get("x", 0.0)), float(robot.get("y", 0.0)))
            if 0 <= col < map_w and 0 <= row < map_h:
                heading = float(robot.get("yaw", 0.0))
                dx = math.cos(heading)
                dy = -math.sin(heading)
                if abs(dx) > abs(dy):
                    glyph = ">" if dx >= 0 else "<"
                else:
                    glyph = "^" if dy >= 0 else "v"
                cells[row][col] = (glyph, self.attr(C_GREEN, True))

        for row in range(map_h):
            line_y = offset_y + row
            col = 0
            while col < map_w:
                char, attr = cells[row][col]
                run = char
                col += 1
                while col < map_w and cells[row][col][1] == attr:
                    run += cells[row][col][0]
                    col += 1
                self.put(line_y, offset_x + col - len(run), run, attr)

    def draw_status(self, y: int, x: int, height: int, width: int):
        self.box(y, x, height, width, "实时状态", C_ACCENT)
        inner_x = x + 2
        inner_w = width - 4
        state = self.state or {}
        robot = state.get("robot") or {}
        velocity = robot.get("velocity") or {}
        cmd = robot.get("cmd") or {}
        nav = state.get("nav") or {}
        frame = robot.get("frame", "--")
        distance = nav.get("distance_remaining")
        distance_text = f"{float(distance):.2f}" if distance is not None else "--"
        planning = nav.get("planning_time")
        planning_text = f"{float(planning):.1f}" if planning is not None else "--"
        lines = [
            ("位姿 ", f"x {robot.get('x', 0.0):.2f}  y {robot.get('y', 0.0):.2f}  "
                     f"yaw {math.degrees(robot.get('yaw', 0.0)):.1f}deg  ({frame})", C_DIM),
            ("速度 ", f"vx {velocity.get('vx', 0.0):.2f} m/s   wz {velocity.get('wz', 0.0):.2f} rad/s   "
                     f"限速输出 {cmd.get('vx', 0.0):.2f}/{cmd.get('wz', 0.0):.2f}", C_DIM),
            ("导航 ", f"{str(nav.get('state', 'idle')).upper()}  剩余 {distance_text} m  "
                     f"路径 {nav.get('path_poses', 0)} 点", C_DIM),
            ("模式 ", ("自动" if state.get("mode") != "manual" else "手动")
                     + ("   急停 激活" if state.get("estop") else "   急停 关闭")
                     + f"   规划 {planning_text} ms", C_DIM),
        ]
        nav_state = str(nav.get("state", "idle"))
        nav_color = C_GREEN if nav_state == "succeeded" else (
            C_RED if nav_state == "failed" else (C_ACCENT if nav_state in ("navigating", "planning") else C_DIM)
        )
        for index, (label, text, color) in enumerate(lines[: height - 2]):
            line_y = y + 1 + index
            self.put(line_y, inner_x, fit(label, 6), self.attr(C_DIM))
            attr = self.attr(nav_color if index == 2 else C_DIM)
            self.put(line_y, inner_x + 6, fit(text, inner_w - 6), attr)

    def draw_logs(self, y: int, x: int, height: int, width: int):
        if height < 3:
            return
        self.box(y, x, height, width, "事件", C_ACCENT)
        inner_x = x + 2
        inner_y = y + 1
        inner_w = width - 4
        inner_h = height - 2
        if not self.logs:
            self.put(inner_y, inner_x, "暂无事件", self.attr(C_DIM))
            return
        for offset, entry in enumerate(self.logs[-inner_h:]):
            level = entry.get("level", "info")
            color = {"success": C_GREEN, "warn": C_YELLOW, "error": C_RED}.get(level, C_DIM)
            stamp = time.strftime("%H:%M:%S", time.localtime(entry.get("t", time.time())))
            text = f"{stamp} {entry.get('msg', '')}"
            self.put(inner_y + offset, inner_x, fit(text, inner_w), self.attr(color))

    def draw_footer(self, y: int, width: int):
        text, level = self.message
        color = {"success": C_GREEN, "warn": C_YELLOW, "error": C_RED}.get(level, C_DIM)
        self.put(y, 0, fit(text, width), self.attr(color))
        keys = (" ↑↓ 选择   ←→ 调整   Enter 输入   a 应用   g 目标   v 预览   n 导航   "
                "i/k/j/l 遥控   e 急停   m 模式   s 保存   ? 帮助   q 退出 ")
        self.put(y + 1, 0, fit(keys, width), self.attr(C_DIM))

    def draw_help(self, height: int, width: int):
        help_lines = [
            ("参数操作", C_ACCENT),
            ("  ↑ / ↓         选择参数          ← / →  按步长调整（自动写入 Nav2）", C_DIM),
            ("  Enter         输入精确数值      Space  布尔开关 / 遥控停车", C_DIM),
            ("  a             立即应用当前组    r      当前组恢复默认", C_DIM),
            ("  1 / 2         跳到规划器 / 速度组", C_DIM),
            ("", C_DIM),
            ("导航与遥控", C_ACCENT),
            ("  g             输入目标 X / Y / 朝向(deg)", C_DIM),
            ("  v             只规划预览（RViz 的 /plan 同步）    n  开始导航    c  取消", C_DIM),
            ("  i / k / j / l 前 / 后 / 左 / 右 0.6s 脉冲遥控", C_DIM),
            ("  e             急停开/关（取消导航并清零速度）      m  自动 / 手动模式", C_DIM),
            ("", C_DIM),
            ("文件与退出", C_ACCENT),
            ("  s  保存参数      L  读取存档      x  清空事件      q  退出面板", C_DIM),
            ("", C_DIM),
            ("提示：改动后 0.25s 自动写入；Nav2 未启动时先缓存，节点出现后自动补写。", C_YELLOW),
            ("      规划器参数由 C++ 插件运行时回调原地生效，不需要重启 Nav2。", C_YELLOW),
        ]
        box_h = min(height - 3, len(help_lines) + 4)
        box_w = min(width - 4, 108)
        top = 1
        left = max(0, (width - box_w) // 2)
        self.box(top, left, box_h, box_w, "帮助 · 按任意键返回", C_ACCENT)
        for index, (line, color) in enumerate(help_lines[: box_h - 2]):
            self.put(top + 1 + index, left + 2, fit(line, box_w - 4), self.attr(color))


# ----------------------------------------------------------------------
# 入口
# ----------------------------------------------------------------------
def _redirect_stderr():
    path = os.path.expanduser("~/.ros/fishbot_panel_tui.log")
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        saved = os.dup(2)
        stream = open(path, "a", buffering=1, encoding="utf-8")
        os.dup2(stream.fileno(), 2)
        return saved, stream, path
    except Exception:
        return None, None, path


def _restore_stderr(saved, stream):
    if saved is not None:
        try:
            os.dup2(saved, 2)
            os.close(saved)
        except Exception:
            pass
    if stream is not None:
        try:
            stream.close()
        except Exception:
            pass


def main(args=None) -> None:
    if curses is None:
        raise SystemExit("当前平台没有 curses；请在 Ubuntu 22.04 的终端中运行。")

    saved_stderr, log_stream, log_path = _redirect_stderr()
    try:
        rclpy.init(args=args)
        node = FishbotPanel()
    except BaseException:
        # 初始化失败时先恢复 stderr，否则报错只会写进日志文件，终端里看起来“闪退”
        _restore_stderr(saved_stderr, log_stream)
        if rclpy.ok():
            rclpy.shutdown()
        print(f"面板初始化失败，详细日志：{log_path}")
        raise
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def spin():
        try:
            executor.spin()
        except (ExternalShutdownException, KeyboardInterrupt):
            pass
        except Exception:
            pass

    threading.Thread(target=spin, name="ros-executor", daemon=True).start()
    node.start_threads()

    try:
        app = TuiApp(None, node)
        try:
            curses.wrapper(lambda screen: _run_app(screen, app))
        except KeyboardInterrupt:
            pass
    finally:
        node.stop()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _restore_stderr(saved_stderr, log_stream)
        print(f"\n面板已退出。ROS 日志：{log_path}")


def _run_app(screen, app: TuiApp):
    app.screen = screen
    app.run()


if __name__ == "__main__":
    main()
