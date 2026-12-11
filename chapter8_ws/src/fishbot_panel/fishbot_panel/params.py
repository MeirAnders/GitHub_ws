"""参数元数据与校验（纯 Python，不依赖 ROS，方便单测）。

面板 UI 的滑杆范围、默认值、单位、提示文案全部来自这里；
后端在写参数前再做一次 clamp，避免非法值把规划器/控制器打挂。
"""

from __future__ import annotations

import math
from collections import OrderedDict
from typing import Any

# ---------------------------------------------------------------------------
# 全局规划器：对应 nav2_params.yaml -> planner_server.GridBased.*
# ---------------------------------------------------------------------------
PLANNER_PARAMS: "OrderedDict[str, dict[str, Any]]" = OrderedDict(
    [
        (
            "interpolation_resolution",
            {
                "label": "插值分辨率",
                "unit": "m",
                "type": "double",
                "min": 0.01,
                "max": 0.50,
                "step": 0.005,
                "default": 0.05,
                "decimals": 3,
                "hint": "相邻路径点的间距。越小路径越平滑，A* 后处理耗时越高。",
            },
        ),
        (
            "heuristic_weight",
            {
                "label": "启发权重",
                "unit": "",
                "type": "double",
                "min": 0.0,
                "max": 3.0,
                "step": 0.05,
                "default": 1.0,
                "decimals": 2,
                "hint": "0.0 = Dijkstra（最短路）；1.0 = 标准 A*；>1.0 = 加权 A*（更快但次优）。",
            },
        ),
        (
            "cost_weight",
            {
                "label": "代价权重",
                "unit": "",
                "type": "double",
                "min": 0.0,
                "max": 10.0,
                "step": 0.1,
                "default": 2.0,
                "decimals": 1,
                "hint": "膨胀层代价权重。越大越远离墙体；设为 0 可观察贴墙现象。",
            },
        ),
        (
            "allow_unknown",
            {
                "label": "允许未知区",
                "unit": "",
                "type": "bool",
                "default": True,
                "hint": "允许路径穿过代价 255 的未知区域（建图未覆盖的地方）。",
            },
        ),
        (
            "use_los_shortcut",
            {
                "label": "视线拉直",
                "unit": "",
                "type": "bool",
                "default": True,
                "hint": "Amanatides-Woo 视线检查（Theta* 思路）。关闭后保留纯 A* 折线路径。",
            },
        ),
        (
            "max_iterations",
            {
                "label": "最大扩展次数",
                "unit": "",
                "type": "int",
                "min": 10000,
                "max": 2000000,
                "step": 10000,
                "default": 500000,
                "decimals": 0,
                "hint": "A* 最多扩展多少个栅格，防止极端地图死循环。",
            },
        ),
    ]
)

# ---------------------------------------------------------------------------
# 速度 / 角速度：写入 controller_server.FollowPath.* 与 velocity_smoother.*，
# 同时作为面板内置“限速器”的硬上限（即使 Nav2 未启动也立即生效）。
# ---------------------------------------------------------------------------
SPEED_PARAMS: "OrderedDict[str, dict[str, Any]]" = OrderedDict(
    [
        (
            "max_vel_x",
            {
                "label": "最大线速度",
                "unit": "m/s",
                "type": "double",
                "min": 0.02,
                "max": 0.60,
                "step": 0.01,
                "default": 0.26,
                "decimals": 2,
                "hint": "前进方向速度上限，对应 DWB 的 max_vel_x / max_speed_xy。",
            },
        ),
        (
            "max_vel_theta",
            {
                "label": "最大角速度",
                "unit": "rad/s",
                "type": "double",
                "min": 0.10,
                "max": 3.00,
                "step": 0.05,
                "default": 1.00,
                "decimals": 2,
                "hint": "原地/行进转向的角速度上限，对应 DWB 的 max_vel_theta。",
            },
        ),
        (
            "acc_lim_x",
            {
                "label": "线加速度",
                "unit": "m/s²",
                "type": "double",
                "min": 0.10,
                "max": 5.00,
                "step": 0.10,
                "default": 2.50,
                "decimals": 2,
                "hint": "线加速度/减速度上限，同时用于限速器斜坡，避免速度突变。",
            },
        ),
        (
            "acc_lim_theta",
            {
                "label": "角加速度",
                "unit": "rad/s²",
                "type": "double",
                "min": 0.20,
                "max": 10.00,
                "step": 0.20,
                "default": 3.20,
                "decimals": 2,
                "hint": "角加速度/减速度上限，对应 DWB 的 acc_lim_theta。",
            },
        ),
        (
            "speed_scale",
            {
                "label": "全局速度缩放",
                "unit": "%",
                "type": "double",
                "min": 0.10,
                "max": 1.00,
                "step": 0.01,
                "default": 1.00,
                "decimals": 0,
                "percent": True,
                "hint": "对线速度与角速度同时乘系数，适合演示时快速降速；不写入参数服务器。",
            },
        ),
    ]
)

GROUPS = OrderedDict(
    [
        ("planner", PLANNER_PARAMS),
        ("speed", SPEED_PARAMS),
    ]
)

GROUP_META = {
    "planner": {
        "title": "全局规划器",
        "badge": "CustomPlanner",
        "subtitle": "写入 /planner_server 的 GridBased.* 参数，下一次规划立即生效。",
    },
    "speed": {
        "title": "速度与角速度",
        "badge": "DWB + Governor",
        "subtitle": "限速器立即生效，同时同步给 controller_server / velocity_smoother。",
    },
}

PLANNER_PRESETS = [
    {
        "id": "astar",
        "label": "标准 A*",
        "title": "启发 1.0，代价 2.0，开启视线拉直",
        "values": {
            "interpolation_resolution": 0.05,
            "heuristic_weight": 1.0,
            "cost_weight": 2.0,
            "allow_unknown": True,
            "use_los_shortcut": True,
            "max_iterations": 500000,
        },
    },
    {
        "id": "dijkstra",
        "label": "Dijkstra",
        "title": "启发 0.0，退化为最短路搜索",
        "values": {"heuristic_weight": 0.0},
    },
    {
        "id": "weighted",
        "label": "加权 A*",
        "title": "启发 1.8，规划更快、路径次优",
        "values": {"heuristic_weight": 1.8},
    },
    {
        "id": "safe",
        "label": "贴墙抑制",
        "title": "代价权重 4.0，路径更靠中间",
        "values": {"cost_weight": 4.0, "use_los_shortcut": True},
    },
]

SPEED_PRESETS = [
    {
        "id": "slow",
        "label": "慢速",
        "title": "0.12 m/s · 0.6 rad/s",
        "values": {
            "max_vel_x": 0.12,
            "max_vel_theta": 0.6,
            "acc_lim_x": 1.2,
            "acc_lim_theta": 2.0,
            "speed_scale": 1.0,
        },
    },
    {
        "id": "normal",
        "label": "标准",
        "title": "0.26 m/s · 1.0 rad/s",
        "values": {
            "max_vel_x": 0.26,
            "max_vel_theta": 1.0,
            "acc_lim_x": 2.5,
            "acc_lim_theta": 3.2,
            "speed_scale": 1.0,
        },
    },
    {
        "id": "fast",
        "label": "快速",
        "title": "0.45 m/s · 1.6 rad/s",
        "values": {
            "max_vel_x": 0.45,
            "max_vel_theta": 1.6,
            "acc_lim_x": 3.0,
            "acc_lim_theta": 4.0,
            "speed_scale": 1.0,
        },
    },
]

PRESETS = {"planner": PLANNER_PRESETS, "speed": SPEED_PRESETS}


def default_values(group: str) -> dict[str, Any]:
    """返回某组参数的全量默认值。"""
    return {key: spec["default"] for key, spec in GROUPS[group].items()}


def schema_payload() -> dict[str, Any]:
    """给前端渲染表单用的完整 schema（含分组、预设）。"""
    groups = []
    for group_id, specs in GROUPS.items():
        meta = GROUP_META[group_id]
        groups.append(
            {
                "id": group_id,
                "title": meta["title"],
                "badge": meta["badge"],
                "subtitle": meta["subtitle"],
                "params": [
                    {"key": key, **spec} for key, spec in specs.items()
                ],
                "presets": PRESETS[group_id],
            }
        )
    return {"groups": groups}


def _is_nan(value: float) -> bool:
    return math.isnan(value) or math.isinf(value)


def coerce_value(group: str, key: str, value: Any) -> Any:
    """把任意输入转成该参数合法的类型，并 clamp 到允许范围。

    非法输入（NaN、空串、错误类型）抛 ValueError，由 HTTP 层转成 400。
    """
    if group not in GROUPS:
        raise ValueError(f"未知参数组: {group}")
    if key not in GROUPS[group]:
        raise ValueError(f"未知参数: {key}")
    spec = GROUPS[group][key]
    kind = spec["type"]

    if kind == "bool":
        if isinstance(value, bool):
            return value
        if isinstance(value, (int, float)) and value in (0, 1):
            return bool(value)
        if isinstance(value, str):
            lowered = value.strip().lower()
            if lowered in {"true", "1", "yes", "on", "是"}:
                return True
            if lowered in {"false", "0", "no", "off", "否"}:
                return False
        raise ValueError(f"{spec['label']} 需要布尔值")

    if isinstance(value, bool):
        raise ValueError(f"{spec['label']} 需要数值")
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{spec['label']} 需要数值") from exc

    if _is_nan(number):
        raise ValueError(f"{spec['label']} 不能是 NaN / Inf")

    number = max(float(spec["min"]), min(float(spec["max"]), number))

    if kind == "int":
        return int(round(number))

    # 按步长对齐，避免滑杆产生 0.30000000000000004 这类脏值
    step = float(spec.get("step", 0.0))
    if step > 0:
        number = round(number / step) * step
        decimals = int(spec.get("decimals", 2))
        number = round(number, decimals)
    return number


def coerce_group(group: str, values: dict[str, Any]) -> dict[str, Any]:
    """校验并补齐一组参数：只接受已知 key，缺省项不返回。"""
    if not isinstance(values, dict):
        raise ValueError("values 必须是对象")
    clean: dict[str, Any] = {}
    for key, value in values.items():
        clean[key] = coerce_value(group, key, value)
    if not clean:
        raise ValueError("没有需要应用的参数")
    return clean


# ---------------------------------------------------------------------------
# ROS 参数名映射
# ---------------------------------------------------------------------------
def planner_ros_params(values: dict[str, Any]) -> dict[str, Any]:
    """planner_server 的插件参数命名空间固定为 GridBased。"""
    return {f"GridBased.{key}": value for key, value in values.items()}


def controller_ros_params(values: dict[str, Any]) -> dict[str, Any]:
    """速度 -> DWB FollowPath 参数（Humble 参数名）。"""
    vx = float(values["max_vel_x"])
    wz = float(values["max_vel_theta"])
    ax = float(values["acc_lim_x"])
    aw = float(values["acc_lim_theta"])
    return {
        "FollowPath.max_vel_x": vx,
        "FollowPath.max_speed_xy": vx,
        "FollowPath.max_vel_theta": wz,
        "FollowPath.acc_lim_x": ax,
        "FollowPath.decel_lim_x": -ax,
        "FollowPath.acc_lim_theta": aw,
        "FollowPath.decel_lim_theta": -aw,
    }


def smoother_ros_params(values: dict[str, Any]) -> dict[str, Any]:
    """速度 -> velocity_smoother 参数，保证 Nav2 重启后仍与面板一致。"""
    vx = float(values["max_vel_x"])
    wz = float(values["max_vel_theta"])
    ax = float(values["acc_lim_x"])
    aw = float(values["acc_lim_theta"])
    return {
        "max_velocity": [vx, 0.0, wz],
        "min_velocity": [-vx, 0.0, -wz],
        "max_accel": [ax, 0.0, aw],
        "max_decel": [-ax, 0.0, -aw],
    }


def effective_limits(values: dict[str, Any]) -> dict[str, float]:
    """限速器最终使用的上限（乘上全局缩放）。"""
    scale = float(values.get("speed_scale", 1.0))
    return {
        "max_vel_x": float(values["max_vel_x"]) * scale,
        "max_vel_theta": float(values["max_vel_theta"]) * scale,
        "acc_lim_x": float(values["acc_lim_x"]) * scale,
        "acc_lim_theta": float(values["acc_lim_theta"]) * scale,
        "scale": scale,
    }
