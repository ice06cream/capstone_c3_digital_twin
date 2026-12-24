#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— P1/R1 工厂布局生成器（T3）

功能：
1. 生成 1:1（单位 mm）的工厂布局 DXF：CAD_Models/factory_layout.dxf
   - 车间 7000 x 6000 mm
   - 7 台机器：CNC_01~04、CMM_01、RAW_BUFFER、FINISHED_CONVEYOR
   - 7 个装载口（每个机台 1 个）
   - 21 个传感器（每台机器 status / temperature / vibration）
   - 7 个障碍（含 keep_out_mm 安全距离）
   - 13 个任务点 T01~T13（带 prerequisites 工艺先后约束）
   - 3 条主通道中心线 + 安全区边界
   - GB/T 风格图层、A4 横向布局（Layout1 已配置页面与视口）、标题栏
2. 所有业务实体写入 XDATA（AppID: C3_FACTORY），供 P2/R2 的 dxf_extractor.py 读取。
   XDATA 内容为 JSON，按 200 字符拆成多个 1000 组码字符串（前缀 "J|"）。
3. 重新读取保存后的 DXF 做完整审计，输出：
   Output_Data/logs/cad_update_audit.json
4. 同步生成一张 SVG 预览图（可选，默认开启）：
   Documentation/evidence/layout_preview.svg

运行：
    py -3.12 Python_Scripts/layout_generator.py
    py -3.12 Python_Scripts/layout_generator.py --no-preview

说明：本脚本独立可运行，只依赖 ezdxf 与 Python 标准库。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from collections import deque
from datetime import date, datetime, timezone
from pathlib import Path
from typing import Any, Iterable

import ezdxf
from ezdxf.enums import TextEntityAlignment

# ---------------------------------------------------------------------------
# 常量与口径
# ---------------------------------------------------------------------------

SCHEMA_VERSION = "v1.0"
APP_ID = "C3_FACTORY"
XDATA_PREFIX = "J|"
XDATA_CHUNK_SIZE = 200

GROUP_NAME = "人人人人人组"
PROJECT_OBJECT = "box"
PROJECT_NAME = "数字孪生车间：箱体加工产线"
PROJECT_NAME_EN = "Digital Twin Workshop for Box Machining"
DRAWN_BY = "P1/R1 郭"

SENSOR_MARKER_RADIUS = 45.0
PORT_MARKER_RADIUS = 60.0
TASK_MARKER_RADIUS = 90.0

# 参考口径（T2 待确认；如需修改，只改这里，重新运行即自动更新审计）
FLOOR: dict[str, Any] = {
    "x_min": 0.0,
    "y_min": 0.0,
    "x_max": 7000.0,
    "y_max": 6000.0,
    "width_mm": 7000.0,
    "height_mm": 6000.0,
    "unit": "mm",
}

SAFETY_ZONE: dict[str, Any] = {
    "id": "SAFETY_ZONE",
    "x_min": 100.0,
    "y_min": 100.0,
    "x_max": 6900.0,
    "y_max": 5900.0,
    "margin_mm": 100.0,
}

MACHINES: list[dict[str, Any]] = [
    {
        "id": "RAW_BUFFER",
        "type": "raw_buffer",
        "name": "毛坯缓冲区",
        "x_min": 700.0,
        "y_min": 500.0,
        "x_max": 1700.0,
        "y_max": 1200.0,
        "port": {"id": "PORT_RAW_BUFFER", "x_mm": 1200.0, "y_mm": 1200.0, "side": "north"},
    },
    {
        "id": "CNC_01",
        "type": "cnc",
        "name": "CNC 加工中心 01",
        "x_min": 1900.0,
        "y_min": 4200.0,
        "x_max": 2700.0,
        "y_max": 5000.0,
        "port": {"id": "PORT_CNC_01", "x_mm": 2300.0, "y_mm": 4200.0, "side": "south"},
    },
    {
        "id": "CNC_02",
        "type": "cnc",
        "name": "CNC 加工中心 02",
        "x_min": 3300.0,
        "y_min": 4200.0,
        "x_max": 4100.0,
        "y_max": 5000.0,
        "port": {"id": "PORT_CNC_02", "x_mm": 3700.0, "y_mm": 4200.0, "side": "south"},
    },
    {
        "id": "CNC_03",
        "type": "cnc",
        "name": "CNC 加工中心 03",
        "x_min": 1900.0,
        "y_min": 2600.0,
        "x_max": 2700.0,
        "y_max": 3400.0,
        "port": {"id": "PORT_CNC_03", "x_mm": 2300.0, "y_mm": 3400.0, "side": "north"},
    },
    {
        "id": "CNC_04",
        "type": "cnc",
        "name": "CNC 加工中心 04",
        "x_min": 3300.0,
        "y_min": 2600.0,
        "x_max": 4100.0,
        "y_max": 3400.0,
        "port": {"id": "PORT_CNC_04", "x_mm": 3700.0, "y_mm": 3400.0, "side": "north"},
    },
    {
        "id": "CMM_01",
        "type": "cmm",
        "name": "三坐标检测机 CMM_01",
        "x_min": 5100.0,
        "y_min": 3200.0,
        "x_max": 5900.0,
        "y_max": 4000.0,
        "port": {"id": "PORT_CMM_01", "x_mm": 5100.0, "y_mm": 3600.0, "side": "west"},
    },
    {
        "id": "FINISHED_CONVEYOR",
        "type": "finished_conveyor",
        "name": "成品输送线",
        "x_min": 5500.0,
        "y_min": 700.0,
        "x_max": 6600.0,
        "y_max": 1300.0,
        "port": {"id": "PORT_FINISHED_CONVEYOR", "x_mm": 6050.0, "y_mm": 1300.0, "side": "north"},
    },
]

SENSOR_SPECS: list[dict[str, Any]] = [
    {"type": "status", "unit": "state", "warning_threshold": None, "alarm_threshold": None, "rel_x": 0.20},
    {"type": "temperature", "unit": "deg_c", "warning_threshold": 70.0, "alarm_threshold": 80.0, "rel_x": 0.50},
    {"type": "vibration", "unit": "mm/s", "warning_threshold": 4.5, "alarm_threshold": 7.0, "rel_x": 0.80},
]

THRESHOLDS: dict[str, Any] = {
    "temperature": {"unit": "deg_c", "warning": 70.0, "alarm": 80.0},
    "vibration": {"unit": "mm/s", "warning": 4.5, "alarm": 7.0},
    "status": {"states": ["idle", "running", "fault"], "warning": None, "alarm": None},
}

OBSTACLES: list[dict[str, Any]] = [
    {"id": "OBST_01", "name": "结构柱 C1", "x_min": 120.0, "y_min": 120.0, "x_max": 420.0, "y_max": 420.0, "keep_out_mm": 200.0},
    {"id": "OBST_02", "name": "结构柱 C2", "x_min": 120.0, "y_min": 5580.0, "x_max": 420.0, "y_max": 5880.0, "keep_out_mm": 200.0},
    {"id": "OBST_03", "name": "结构柱 C3", "x_min": 6580.0, "y_min": 5580.0, "x_max": 6880.0, "y_max": 5880.0, "keep_out_mm": 200.0},
    {"id": "OBST_04", "name": "结构柱 C4", "x_min": 6580.0, "y_min": 120.0, "x_max": 6880.0, "y_max": 420.0, "keep_out_mm": 200.0},
    {"id": "OBST_05", "name": "靠墙料架 R1", "x_min": 120.0, "y_min": 2400.0, "x_max": 360.0, "y_max": 3600.0, "keep_out_mm": 200.0},
    {"id": "OBST_06", "name": "底部立柱 P1", "x_min": 3350.0, "y_min": 120.0, "x_max": 3650.0, "y_max": 420.0, "keep_out_mm": 200.0},
    {"id": "OBST_07", "name": "顶部工具柜 R2", "x_min": 2500.0, "y_min": 5620.0, "x_max": 4500.0, "y_max": 5880.0, "keep_out_mm": 150.0},
]

AISLES: list[dict[str, Any]] = [
    {"id": "AISLE_H1", "name": "主通道（中区横）", "points": [(1700.0, 3800.0), (4700.0, 3800.0)], "width_mm": 800.0},
    {"id": "AISLE_V1", "name": "主通道（中区纵）", "points": [(4600.0, 1600.0), (4600.0, 5400.0)], "width_mm": 800.0},
    {"id": "AISLE_H2", "name": "底部通道", "points": [(1700.0, 1800.0), (5400.0, 1800.0)], "width_mm": 700.0},
]

# 13 条任务：参考口径 A（CNC 可直接去成品输送；箱体若要求全检 CMM，改 prerequisites 与任务定义）
TASKS: list[dict[str, Any]] = [
    {"task_id": "T01", "name": "raw_to_cnc_01", "source": "RAW_BUFFER", "target": "CNC_01", "prerequisites": [], "process_step": "raw_to_cnc"},
    {"task_id": "T02", "name": "raw_to_cnc_02", "source": "RAW_BUFFER", "target": "CNC_02", "prerequisites": [], "process_step": "raw_to_cnc"},
    {"task_id": "T03", "name": "raw_to_cnc_03", "source": "RAW_BUFFER", "target": "CNC_03", "prerequisites": [], "process_step": "raw_to_cnc"},
    {"task_id": "T04", "name": "raw_to_cnc_04", "source": "RAW_BUFFER", "target": "CNC_04", "prerequisites": [], "process_step": "raw_to_cnc"},
    {"task_id": "T05", "name": "cnc_01_to_cmm", "source": "CNC_01", "target": "CMM_01", "prerequisites": ["T01"], "process_step": "cnc_to_cmm"},
    {"task_id": "T06", "name": "cnc_02_to_cmm", "source": "CNC_02", "target": "CMM_01", "prerequisites": ["T02"], "process_step": "cnc_to_cmm"},
    {"task_id": "T07", "name": "cnc_03_to_cmm", "source": "CNC_03", "target": "CMM_01", "prerequisites": ["T03"], "process_step": "cnc_to_cmm"},
    {"task_id": "T08", "name": "cnc_04_to_cmm", "source": "CNC_04", "target": "CMM_01", "prerequisites": ["T04"], "process_step": "cnc_to_cmm"},
    {"task_id": "T09", "name": "cmm_to_finished", "source": "CMM_01", "target": "FINISHED_CONVEYOR", "prerequisites": ["T05", "T06", "T07", "T08"], "process_step": "cmm_to_finished"},
    {"task_id": "T10", "name": "cnc_01_to_finished", "source": "CNC_01", "target": "FINISHED_CONVEYOR", "prerequisites": ["T01"], "process_step": "cnc_to_finished"},
    {"task_id": "T11", "name": "cnc_02_to_finished", "source": "CNC_02", "target": "FINISHED_CONVEYOR", "prerequisites": ["T02"], "process_step": "cnc_to_finished"},
    {"task_id": "T12", "name": "cnc_03_to_finished", "source": "CNC_03", "target": "FINISHED_CONVEYOR", "prerequisites": ["T03"], "process_step": "cnc_to_finished"},
    {"task_id": "T13", "name": "cnc_04_to_finished", "source": "CNC_04", "target": "FINISHED_CONVEYOR", "prerequisites": ["T04"], "process_step": "cnc_to_finished"},
]

# 图层：名称 lower_snake_case；颜色/线型/线宽按 GB/T 制图习惯设置（粗实线 0.50、细线 0.18~0.35）
LAYER_SPECS: list[dict[str, Any]] = [
    {"name": "floor_boundary", "color": 7, "linetype": "Continuous", "lineweight": 50},
    {"name": "safety_zone", "color": 8, "linetype": "DASHED", "lineweight": 25},
    {"name": "aisle", "color": 8, "linetype": "DASHED", "lineweight": 18},
    {"name": "machine", "color": 5, "linetype": "Continuous", "lineweight": 50},
    {"name": "port", "color": 3, "linetype": "Continuous", "lineweight": 35},
    {"name": "sensor", "color": 6, "linetype": "Continuous", "lineweight": 18},
    {"name": "obstacle", "color": 1, "linetype": "Continuous", "lineweight": 50},
    {"name": "task", "color": 4, "linetype": "Continuous", "lineweight": 25},
    {"name": "label", "color": 7, "linetype": "Continuous", "lineweight": 18},
    {"name": "drawing_frame", "color": 7, "linetype": "Continuous", "lineweight": 35},
    {"name": "title_block", "color": 7, "linetype": "Continuous", "lineweight": 25},
]

# 图框 / 标题栏（模型空间 1:1，单位 mm）
FRAME = {"x_min": -600.0, "y_min": -2000.0, "x_max": 7600.0, "y_max": 6600.0}
FRAME_INNER_MARGIN = 60.0
TITLE_BLOCK = {"x_min": 4340.0, "y_min": -1940.0, "x_max": 7540.0, "y_max": -840.0}

# 绘图样式
TEXT_STYLE = "c3_text"
LTSCALE = 20.0


# ---------------------------------------------------------------------------
# 几何 / 文本小工具
# ---------------------------------------------------------------------------


def rect_from_machine(machine: dict[str, Any]) -> dict[str, float]:
    return {
        "x_min": float(machine["x_min"]),
        "y_min": float(machine["y_min"]),
        "x_max": float(machine["x_max"]),
        "y_max": float(machine["y_max"]),
    }


def rect_from_obstacle(obstacle: dict[str, Any]) -> dict[str, float]:
    return {
        "x_min": float(obstacle["x_min"]),
        "y_min": float(obstacle["y_min"]),
        "x_max": float(obstacle["x_max"]),
        "y_max": float(obstacle["y_max"]),
    }


def rect_distance(a: dict[str, float], b: dict[str, float]) -> float:
    """两个轴对齐矩形的最短欧氏距离（相交/相切时为 0）。"""
    dx = max(0.0, a["x_min"] - b["x_max"], b["x_min"] - a["x_max"])
    dy = max(0.0, a["y_min"] - b["y_max"], b["y_min"] - a["y_max"])
    return math.hypot(dx, dy)


def rects_overlap_strict(a: dict[str, float], b: dict[str, float], eps: float = 1e-6) -> bool:
    """严格相交（仅接触边界不算重叠）。"""
    return (
        a["x_min"] < b["x_max"] - eps
        and b["x_min"] < a["x_max"] - eps
        and a["y_min"] < b["y_max"] - eps
        and b["y_min"] < a["y_max"] - eps
    )


def rect_expand(rect: dict[str, float], margin: float) -> dict[str, float]:
    return {
        "x_min": rect["x_min"] - margin,
        "y_min": rect["y_min"] - margin,
        "x_max": rect["x_max"] + margin,
        "y_max": rect["y_max"] + margin,
    }


def point_to_rect_distance(px: float, py: float, rect: dict[str, float]) -> float:
    dx = max(rect["x_min"] - px, 0.0, px - rect["x_max"])
    dy = max(rect["y_min"] - py, 0.0, py - rect["y_max"])
    return math.hypot(dx, dy)


def rect_inside_rect(inner: dict[str, float], outer: dict[str, float], eps: float = 1e-6) -> bool:
    return (
        inner["x_min"] >= outer["x_min"] - eps
        and inner["y_min"] >= outer["y_min"] - eps
        and inner["x_max"] <= outer["x_max"] + eps
        and inner["y_max"] <= outer["y_max"] + eps
    )


def text_units(text: str, cjk_factor: float = 1.0, ascii_factor: float = 0.62) -> float:
    """估算文字宽度（以字高为 1 单位）：中文按 1.0 字高，ASCII 按 0.62 字高。"""
    return sum(cjk_factor if ord(ch) > 127 else ascii_factor for ch in text)


def text_width_mm(text: str, height: float) -> float:
    return text_units(text) * height


def fit_text_height(text: str, max_width_mm: float, max_height: float = 220.0, min_height: float = 70.0, fill_ratio: float = 0.70) -> float:
    units = max(text_units(text), 1e-6)
    return max(min_height, min(max_height, max_width_mm * fill_ratio / units))


def rect_box_from_center(cx: float, cy: float, width: float, height: float) -> dict[str, float]:
    return {
        "x_min": cx - width / 2.0,
        "y_min": cy - height / 2.0,
        "x_max": cx + width / 2.0,
        "y_max": cy + height / 2.0,
    }


# ---------------------------------------------------------------------------
# XDATA 编码 / 解码
# ---------------------------------------------------------------------------


def encode_xdata(payload: dict[str, Any]) -> list[tuple[int, str]]:
    """把 JSON 转成多个 (1000, 'J|chunk') 组码，避免单个 XDATA 字符串超长。"""
    raw = json.dumps(payload, ensure_ascii=True, sort_keys=True, separators=(",", ":"))
    chunks = [raw[i : i + XDATA_CHUNK_SIZE] for i in range(0, len(raw), XDATA_CHUNK_SIZE)]
    return [(1000, XDATA_PREFIX + chunk) for chunk in chunks]


def attach_xdata(entity: Any, payload: dict[str, Any]) -> None:
    entity.set_xdata(APP_ID, encode_xdata(payload))


def read_xdata_payload(entity: Any, app_id: str = APP_ID) -> dict[str, Any] | None:
    """读取并还原 XDATA JSON；没有该 AppID 或解析失败返回 None。"""
    try:
        tags = entity.get_xdata(app_id)
    except Exception:
        return None
    chunks: list[str] = []
    for tag in tags:
        # ezdxf 1.4+ 返回 DXFTag(code, value)；旧版本可能是 (code, value) 元组
        if hasattr(tag, "code"):
            code, value = tag.code, tag.value
        else:
            code, value = tag[0], tag[1]
        if code == 1000 and isinstance(value, str) and value.startswith(XDATA_PREFIX):
            chunks.append(value[len(XDATA_PREFIX) :])
    if not chunks:
        return None
    try:
        return json.loads("".join(chunks))
    except Exception:
        return None


def has_app_xdata(entity: Any, app_id: str = APP_ID) -> bool:
    try:
        entity.get_xdata(app_id)
        return True
    except Exception:
        return False


# ---------------------------------------------------------------------------
# 数据派生
# ---------------------------------------------------------------------------


def build_sensors() -> list[dict[str, Any]]:
    sensors: list[dict[str, Any]] = []
    for machine in MACHINES:
        width = machine["x_max"] - machine["x_min"]
        height = machine["y_max"] - machine["y_min"]
        for spec in SENSOR_SPECS:
            # 3 个传感器沿机台内侧底边排列，避开居中机台标签；
            # 装载口在底边中间的机台（CNC_01/02），中间温度传感器略上移避开装载口标记。
            cx = machine["x_min"] + spec["rel_x"] * width
            if machine["port"]["side"] == "south" and spec["type"] == "temperature":
                cy = machine["y_min"] + 0.28 * height
            else:
                cy = machine["y_min"] + 0.105 * height
            sensors.append(
                {
                    "sensor_id": f"{machine['id'].lower()}_{spec['type']}",
                    "machine_id": machine["id"],
                    "type": spec["type"],
                    "unit": spec["unit"],
                    "warning_threshold": spec["warning_threshold"],
                    "alarm_threshold": spec["alarm_threshold"],
                    "x_mm": round(cx, 3),
                    "y_mm": round(cy, 3),
                    "radius_mm": SENSOR_MARKER_RADIUS,
                }
            )
    return sensors


def build_ports() -> list[dict[str, Any]]:
    ports: list[dict[str, Any]] = []
    for machine in MACHINES:
        port = machine["port"]
        ports.append(
            {
                "id": port["id"],
                "machine_id": machine["id"],
                "x_mm": float(port["x_mm"]),
                "y_mm": float(port["y_mm"]),
                "side": port["side"],
                "radius_mm": PORT_MARKER_RADIUS,
            }
        )
    return ports


def choose_task_markers() -> dict[str, tuple[float, float]]:
    """给 13 个任务点选一个不压机台/障碍/其他任务点的标记位置（优先取起终点中点）。"""
    ports_by_machine = {m["id"]: m["port"] for m in MACHINES}
    blockers = [rect_from_machine(m) for m in MACHINES] + [rect_from_obstacle(o) for o in OBSTACLES]
    offsets = [
        (0.0, 0.0),
        (250.0, 0.0),
        (-250.0, 0.0),
        (0.0, 250.0),
        (0.0, -250.0),
        (250.0, 250.0),
        (250.0, -250.0),
        (-250.0, 250.0),
        (-250.0, -250.0),
        (400.0, 0.0),
        (-400.0, 0.0),
        (0.0, 400.0),
        (0.0, -400.0),
    ]
    placed: dict[str, tuple[float, float]] = {}
    for task in TASKS:
        sp = ports_by_machine[task["source"]]
        tp = ports_by_machine[task["target"]]
        base_x = (float(sp["x_mm"]) + float(tp["x_mm"])) / 2.0
        base_y = (float(sp["y_mm"]) + float(tp["y_mm"])) / 2.0
        chosen: tuple[float, float] | None = None
        for dx, dy in offsets:
            px, py = base_x + dx, base_y + dy
            if not (
                TASK_MARKER_RADIUS + 20.0 <= px <= FLOOR["x_max"] - TASK_MARKER_RADIUS - 20.0
                and TASK_MARKER_RADIUS + 20.0 <= py <= FLOOR["y_max"] - TASK_MARKER_RADIUS - 20.0
            ):
                continue
            if any(point_to_rect_distance(px, py, blocker) < TASK_MARKER_RADIUS + 20.0 for blocker in blockers):
                continue
            if any(math.hypot(px - ox, py - oy) < 2.0 * TASK_MARKER_RADIUS + 80.0 for ox, oy in placed.values()):
                continue
            chosen = (round(px, 3), round(py, 3))
            break
        if chosen is None:
            chosen = (round(base_x, 3), round(base_y, 3))
        placed[task["task_id"]] = chosen
    return placed


# ---------------------------------------------------------------------------
# DXF 构建
# ---------------------------------------------------------------------------


def _add_rect(
    msp: Any,
    x_min: float,
    y_min: float,
    x_max: float,
    y_max: float,
    layer: str,
    payload: dict[str, Any] | None = None,
) -> Any:
    entity = msp.add_lwpolyline(
        [(x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max)],
        close=True,
        dxfattribs={"layer": layer},
    )
    if payload is not None:
        attach_xdata(entity, payload)
    return entity


def _add_text(
    msp: Any,
    text: str,
    x: float,
    y: float,
    height: float,
    layer: str,
    align: TextEntityAlignment = TextEntityAlignment.MIDDLE_CENTER,
    payload: dict[str, Any] | None = None,
) -> Any:
    entity = msp.add_text(
        text,
        dxfattribs={"layer": layer, "style": TEXT_STYLE, "height": float(height)},
    )
    entity.set_placement((float(x), float(y)), align=align)
    if payload is not None:
        attach_xdata(entity, payload)
    return entity


def _draw_frame_and_title_block(doc: Any, msp: Any, drawing_date: str) -> None:
    # 外框 / 内框
    _add_rect(msp, FRAME["x_min"], FRAME["y_min"], FRAME["x_max"], FRAME["y_max"], "drawing_frame")
    ix0 = FRAME["x_min"] + FRAME_INNER_MARGIN
    iy0 = FRAME["y_min"] + FRAME_INNER_MARGIN
    ix1 = FRAME["x_max"] - FRAME_INNER_MARGIN
    iy1 = FRAME["y_max"] - FRAME_INNER_MARGIN
    _add_rect(msp, ix0, iy0, ix1, iy1, "drawing_frame")

    # 标题栏：外框 + 分格线
    tb = TITLE_BLOCK
    _add_rect(msp, tb["x_min"], tb["y_min"], tb["x_max"], tb["y_max"], "title_block")
    # 横向分行：上 440 / 中 340 / 下 320
    y_row_top = tb["y_max"] - 440.0
    y_row_mid = y_row_top - 340.0
    msp.add_line((tb["x_min"], y_row_top), (tb["x_max"], y_row_top), dxfattribs={"layer": "title_block"})
    msp.add_line((tb["x_min"], y_row_mid), (tb["x_max"], y_row_mid), dxfattribs={"layer": "title_block"})
    # 中行左右分格
    x_mid_split = tb["x_min"] + 1800.0
    msp.add_line((x_mid_split, y_row_top), (x_mid_split, y_row_mid), dxfattribs={"layer": "title_block"})
    # 下行三格
    x_bot_split_1 = tb["x_min"] + 1200.0
    x_bot_split_2 = tb["x_min"] + 2200.0
    msp.add_line((x_bot_split_1, y_row_mid), (x_bot_split_1, tb["y_min"]), dxfattribs={"layer": "title_block"})
    msp.add_line((x_bot_split_2, y_row_mid), (x_bot_split_2, tb["y_min"]), dxfattribs={"layer": "title_block"})

    center_x = (tb["x_min"] + tb["x_max"]) / 2.0
    # 上行：双语标题
    _add_text(msp, PROJECT_NAME, center_x, y_row_top + 310.0, 170.0, "title_block")
    _add_text(msp, PROJECT_NAME_EN, center_x, y_row_top + 95.0, 105.0, "title_block")
    # 中行：图名 / 比例单位
    _add_text(msp, "图名: factory_layout.dxf", (tb["x_min"] + x_mid_split) / 2.0, (y_row_top + y_row_mid) / 2.0, 95.0, "title_block")
    _add_text(msp, "比例 1:1  单位 mm", (x_mid_split + tb["x_max"]) / 2.0, (y_row_top + y_row_mid) / 2.0, 95.0, "title_block")
    # 下行：图号 / 绘制 / 日期
    _add_text(msp, "图号: c3-layout-01", (tb["x_min"] + x_bot_split_1) / 2.0, (y_row_mid + tb["y_min"]) / 2.0, 85.0, "title_block")
    _add_text(msp, f"绘制: {DRAWN_BY}", (x_bot_split_1 + x_bot_split_2) / 2.0, (y_row_mid + tb["y_min"]) / 2.0, 85.0, "title_block")
    _add_text(msp, f"日期: {drawing_date}", (x_bot_split_2 + tb["x_max"]) / 2.0, (y_row_mid + tb["y_min"]) / 2.0, 85.0, "title_block")

    # 左下方说明文字
    note_x = -420.0
    note_lines = [
        ("说明 / Notes:", 120.0),
        ("1. 模型空间 1:1，单位 mm；A4 横向图框见 Layout1。", 105.0),
        ("2. 机台 / 传感器 / 障碍 / 任务 / 装载口均带 XDATA（AppID: C3_FACTORY）。", 105.0),
        ("3. 图层颜色/线型 ByLayer；虚线为安全区与主通道中心线；未注尺寸以 mm 计。", 105.0),
    ]
    y_cursor = -1000.0
    for text, height in note_lines:
        _add_text(msp, text, note_x, y_cursor, height, "title_block", align=TextEntityAlignment.MIDDLE_LEFT)
        y_cursor -= 200.0


def build_dxf(dxf_path: Path) -> None:
    """生成 DXF 文件并保存到 dxf_path。"""
    drawing_date = date.today().isoformat()
    doc = ezdxf.new("R2018", setup=True)
    doc.header["$INSUNITS"] = 4  # mm
    doc.header["$MEASUREMENT"] = 1  # metric
    doc.header["$LTSCALE"] = LTSCALE

    # AppID 与文字样式
    if APP_ID not in doc.appids:
        doc.appids.add(APP_ID)
    if TEXT_STYLE not in doc.styles:
        doc.styles.add(TEXT_STYLE, font="simsun.ttc")

    # 图层
    for spec in LAYER_SPECS:
        if spec["name"] in doc.layers:
            layer = doc.layers.get(spec["name"])
            layer.color = spec["color"]
            layer.dxf.linetype = spec["linetype"]
            layer.dxf.lineweight = spec["lineweight"]
        else:
            doc.layers.add(
                spec["name"],
                color=spec["color"],
                linetype=spec["linetype"],
                lineweight=spec["lineweight"],
            )

    msp = doc.modelspace()

    # 1) 车间地面边界
    floor_payload = {
        "kind": "floor",
        "id": "FLOOR",
        "x_min": FLOOR["x_min"],
        "y_min": FLOOR["y_min"],
        "x_max": FLOOR["x_max"],
        "y_max": FLOOR["y_max"],
        "width_mm": FLOOR["width_mm"],
        "height_mm": FLOOR["height_mm"],
        "unit": FLOOR["unit"],
    }
    _add_rect(msp, FLOOR["x_min"], FLOOR["y_min"], FLOOR["x_max"], FLOOR["y_max"], "floor_boundary", floor_payload)

    # 2) 安全区
    safety_payload = {
        "kind": "safety_zone",
        "id": SAFETY_ZONE["id"],
        "x_min": SAFETY_ZONE["x_min"],
        "y_min": SAFETY_ZONE["y_min"],
        "x_max": SAFETY_ZONE["x_max"],
        "y_max": SAFETY_ZONE["y_max"],
        "margin_mm": SAFETY_ZONE["margin_mm"],
    }
    _add_rect(msp, SAFETY_ZONE["x_min"], SAFETY_ZONE["y_min"], SAFETY_ZONE["x_max"], SAFETY_ZONE["y_max"], "safety_zone", safety_payload)

    # 3) 主通道中心线
    for aisle in AISLES:
        (x1, y1), (x2, y2) = aisle["points"]
        line = msp.add_line((x1, y1), (x2, y2), dxfattribs={"layer": "aisle"})
        attach_xdata(
            line,
            {
                "kind": "aisle",
                "id": aisle["id"],
                "name": aisle["name"],
                "x1_mm": float(x1),
                "y1_mm": float(y1),
                "x2_mm": float(x2),
                "y2_mm": float(y2),
                "width_mm": float(aisle["width_mm"]),
            },
        )

    # 4) 机器（矩形 + 标签）
    for machine in MACHINES:
        x0, y0, x1, y1 = machine["x_min"], machine["y_min"], machine["x_max"], machine["y_max"]
        width = x1 - x0
        height = y1 - y0
        cx = (x0 + x1) / 2.0
        cy = (y0 + y1) / 2.0
        port = machine["port"]
        machine_payload = {
            "kind": "machine",
            "id": machine["id"],
            "type": machine["type"],
            "name": machine["name"],
            "x_min": float(x0),
            "y_min": float(y0),
            "x_max": float(x1),
            "y_max": float(y1),
            "width_mm": float(width),
            "height_mm": float(height),
            "center_x_mm": float(cx),
            "center_y_mm": float(cy),
            "port_id": port["id"],
            "port_x_mm": float(port["x_mm"]),
            "port_y_mm": float(port["y_mm"]),
            "port_side": port["side"],
        }
        _add_rect(msp, x0, y0, x1, y1, "machine", machine_payload)

        label_height = fit_text_height(machine["id"], width)
        label_payload = {
            "kind": "label",
            "label_id": f"label_machine_{machine['id'].lower()}",
            "target_type": "machine",
            "target_id": machine["id"],
            "text": machine["id"],
            "x_mm": float(cx),
            "y_mm": float(cy),
            "height_mm": float(round(label_height, 3)),
        }
        _add_text(msp, machine["id"], cx, cy, label_height, "label", TextEntityAlignment.MIDDLE_CENTER, label_payload)

    # 5) 装载口
    for port in build_ports():
        circle = msp.add_circle(
            (port["x_mm"], port["y_mm"]),
            radius=port["radius_mm"],
            dxfattribs={"layer": "port"},
        )
        attach_xdata(
            circle,
            {
                "kind": "port",
                "id": port["id"],
                "machine_id": port["machine_id"],
                "x_mm": port["x_mm"],
                "y_mm": port["y_mm"],
                "side": port["side"],
                "radius_mm": port["radius_mm"],
            },
        )

    # 6) 传感器
    for sensor in build_sensors():
        circle = msp.add_circle(
            (sensor["x_mm"], sensor["y_mm"]),
            radius=sensor["radius_mm"],
            dxfattribs={"layer": "sensor"},
        )
        payload = {"kind": "sensor"}
        payload.update(sensor)
        attach_xdata(circle, payload)

    # 7) 障碍
    for obstacle in OBSTACLES:
        obstacle_payload = {
            "kind": "obstacle",
            "id": obstacle["id"],
            "name": obstacle["name"],
            "shape": "rectangle",
            "x_min": float(obstacle["x_min"]),
            "y_min": float(obstacle["y_min"]),
            "x_max": float(obstacle["x_max"]),
            "y_max": float(obstacle["y_max"]),
            "keep_out_mm": float(obstacle["keep_out_mm"]),
        }
        _add_rect(
            msp,
            obstacle["x_min"],
            obstacle["y_min"],
            obstacle["x_max"],
            obstacle["y_max"],
            "obstacle",
            obstacle_payload,
        )

    # 8) 任务点（圆形标记 + 编号标签 + 完整 XDATA）
    ports_by_machine = {m["id"]: m["port"] for m in MACHINES}
    markers = choose_task_markers()
    for task in TASKS:
        sp = ports_by_machine[task["source"]]
        tp = ports_by_machine[task["target"]]
        mx, my = markers[task["task_id"]]
        task_payload = {
            "kind": "task",
            "task_id": task["task_id"],
            "name": task["name"],
            "source": task["source"],
            "target": task["target"],
            "source_port": sp["id"],
            "target_port": tp["id"],
            "source_x_mm": float(sp["x_mm"]),
            "source_y_mm": float(sp["y_mm"]),
            "target_x_mm": float(tp["x_mm"]),
            "target_y_mm": float(tp["y_mm"]),
            "marker_x_mm": float(mx),
            "marker_y_mm": float(my),
            "marker_radius_mm": TASK_MARKER_RADIUS,
            "prerequisites": list(task["prerequisites"]),
            "process_step": task["process_step"],
        }
        circle = msp.add_circle((mx, my), radius=TASK_MARKER_RADIUS, dxfattribs={"layer": "task"})
        attach_xdata(circle, task_payload)

        label_payload = {
            "kind": "label",
            "label_id": f"label_task_{task['task_id'].lower()}",
            "target_type": "task",
            "target_id": task["task_id"],
            "text": task["task_id"],
            "x_mm": float(mx),
            "y_mm": float(my),
            "height_mm": 80.0,
        }
        _add_text(msp, task["task_id"], mx, my, 80.0, "label", TextEntityAlignment.MIDDLE_CENTER, label_payload)

    # 9) 图框与标题栏
    _draw_frame_and_title_block(doc, msp, drawing_date)

    # 10) A4 横向布局（Layout1）：页面 297 x 210 mm + 视口显示整个模型空间
    layout = doc.layouts.get("Layout1")
    if layout is not None:
        layout.page_setup(size=(297.0, 210.0), margins=(0.0, 0.0, 0.0, 0.0), units="mm")
        # 视口中心对准图框中心，视口高度覆盖整个图框（含边距）
        view_height = 9600.0
        layout.add_viewport(
            center=(148.5, 105.0),
            size=(277.0, 190.0),
            view_center_point=(3500.0, 2300.0),
            view_height=view_height,
        )

    dxf_path.parent.mkdir(parents=True, exist_ok=True)
    doc.saveas(dxf_path)


# ---------------------------------------------------------------------------
# 审计（重新读取保存后的 DXF 做检查）
# ---------------------------------------------------------------------------


def _entity_bbox(entity: Any) -> dict[str, float]:
    points = [(float(p[0]), float(p[1])) for p in entity.get_points("xy")]
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    return {"x_min": min(xs), "y_min": min(ys), "x_max": max(xs), "y_max": max(ys)}


def _bbox_matches(box: dict[str, float], rect: dict[str, float], eps: float = 1e-6) -> bool:
    return all(abs(box[k] - float(rect[k])) <= eps for k in ("x_min", "y_min", "x_max", "y_max"))


def audit_dxf(dxf_path: Path, audit_path: Path | None = None, repo_root: Path | None = None) -> dict[str, Any]:
    checks: list[dict[str, Any]] = []

    def add(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    dxf_path = Path(dxf_path)
    if repo_root is None:
        repo_root = dxf_path.resolve().parent.parent
    generated_at = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")

    if not dxf_path.exists():
        add("dxf_file_exists", False, f"missing: {dxf_path}")
        audit = _finalize_audit(dxf_path, audit_path, repo_root, generated_at, checks, {}, {})
        return audit

    raw_bytes = dxf_path.read_bytes()
    sha256 = hashlib.sha256(raw_bytes).hexdigest()
    add("dxf_file_exists", True, f"{len(raw_bytes)} bytes, sha256={sha256[:16]}...")

    doc = ezdxf.readfile(dxf_path)
    auditor = doc.audit()
    audit_errors = len(list(auditor.errors))
    audit_fixes = len(list(auditor.fixes))
    add("dxf_audit_zero_errors", audit_errors == 0, f"{audit_errors} errors, {audit_fixes} fixes")

    # 读取所有带 C3_FACTORY XDATA 的实体
    by_kind: dict[str, list[tuple[Any, dict[str, Any]]]] = {
        "floor": [],
        "machine": [],
        "port": [],
        "sensor": [],
        "obstacle": [],
        "task": [],
        "aisle": [],
        "safety_zone": [],
        "label": [],
    }
    invalid_json = 0
    unknown_kind = 0
    total_tagged = 0
    for entity in doc.modelspace():
        if not has_app_xdata(entity):
            continue
        payload = read_xdata_payload(entity)
        if payload is None:
            invalid_json += 1
            continue
        total_tagged += 1
        kind = payload.get("kind")
        if kind in by_kind:
            by_kind[kind].append((entity, payload))
        else:
            unknown_kind += 1

    floors = by_kind["floor"]
    machines = by_kind["machine"]
    ports = by_kind["port"]
    sensors = by_kind["sensor"]
    obstacles = by_kind["obstacle"]
    tasks = by_kind["task"]
    aisles = by_kind["aisle"]
    safety_zones = by_kind["safety_zone"]
    labels = by_kind["label"]

    machine_by_id = {p["id"]: (e, p) for e, p in machines if "id" in p}
    port_by_id = {p["id"]: (e, p) for e, p in ports if "id" in p}
    task_by_id = {p["task_id"]: (e, p) for e, p in tasks if "task_id" in p}
    expected_machine_ids = {m["id"] for m in MACHINES}

    # --- 地面 / 安全区 ---
    floor_ok = False
    floor_detail = "no floor entity"
    if len(floors) == 1:
        e, p = floors[0]
        box = _entity_bbox(e)
        floor_ok = (
            e.dxftype() == "LWPOLYLINE"
            and bool(e.closed)
            and p.get("width_mm") == 7000.0
            and p.get("height_mm") == 6000.0
            and p.get("unit") == "mm"
            and _bbox_matches(box, p)
            and _bbox_matches(box, FLOOR)
        )
        floor_detail = f"bbox=({box['x_min']:.0f},{box['y_min']:.0f})-({box['x_max']:.0f},{box['y_max']:.0f}) mm"
    add("floor_dimensions_7000x6000_mm", floor_ok, floor_detail)

    safety_ok = False
    safety_detail = "no safety_zone entity"
    if len(safety_zones) == 1:
        e, p = safety_zones[0]
        box = _entity_bbox(e)
        safety_ok = (
            _bbox_matches(box, p)
            and _bbox_matches(box, SAFETY_ZONE)
            and rect_inside_rect(box, FLOOR)
        )
        safety_detail = f"bbox=({box['x_min']:.0f},{box['y_min']:.0f})-({box['x_max']:.0f},{box['y_max']:.0f}) mm"
    add("safety_zone_inside_floor", safety_ok, safety_detail)

    # --- 机器 ---
    add(
        "machine_count_is_7",
        len(machines) == 7 and len(machine_by_id) == 7,
        f"{len(machines)} machine entities, {len(machine_by_id)} unique ids",
    )
    add(
        "machine_ids_complete",
        set(machine_by_id) == expected_machine_ids,
        f"ids={sorted(machine_by_id)}",
    )

    geom_ok = 0
    inside_floor_ok = 0
    for e, p in machines:
        try:
            box = _entity_bbox(e)
        except Exception:
            continue
        expected_rect = {
            "x_min": p.get("x_min"),
            "y_min": p.get("y_min"),
            "x_max": p.get("x_max"),
            "y_max": p.get("y_max"),
        }
        if all(v is not None for v in expected_rect.values()) and _bbox_matches(box, expected_rect):
            geom_ok += 1
        if rect_inside_rect(box, FLOOR):
            inside_floor_ok += 1
    add("machine_geometry_matches_xdata_7_of_7", geom_ok == 7, f"{geom_ok}/7")
    add("machines_inside_floor_7_of_7", inside_floor_ok == 7, f"{inside_floor_ok}/7")

    # --- 装载口 ---
    add(
        "port_count_is_7",
        len(ports) == 7 and len(port_by_id) == 7,
        f"{len(ports)} port entities, {len(port_by_id)} unique ids",
    )
    port_ok = 0
    for e, p in ports:
        mid = p.get("machine_id")
        machine_entry = machine_by_id.get(mid)
        if machine_entry is None or e.dxftype() != "CIRCLE":
            continue
        _, mp = machine_entry
        cx, cy = float(e.dxf.center.x), float(e.dxf.center.y)
        on_boundary = (
            (
                abs(cx - mp.get("x_min", -1e9)) <= 1e-6
                or abs(cx - mp.get("x_max", -1e9)) <= 1e-6
                or abs(cy - mp.get("y_min", -1e9)) <= 1e-6
                or abs(cy - mp.get("y_max", -1e9)) <= 1e-6
            )
            and mp.get("x_min", -1e9) - 1e-6 <= cx <= mp.get("x_max", -1e9) + 1e-6
            and mp.get("y_min", -1e9) - 1e-6 <= cy <= mp.get("y_max", -1e9) + 1e-6
        )
        payload_consistent = (
            abs(float(p.get("x_mm", -1e9)) - cx) <= 1e-6
            and abs(float(p.get("y_mm", -1e9)) - cy) <= 1e-6
            and abs(float(mp.get("port_x_mm", -1e9)) - cx) <= 1e-6
            and abs(float(mp.get("port_y_mm", -1e9)) - cy) <= 1e-6
            and mp.get("port_id") == p.get("id")
            and abs(float(e.dxf.radius) - float(p.get("radius_mm", -1e9))) <= 1e-6
        )
        if on_boundary and payload_consistent:
            port_ok += 1
    port_machines = {p.get("machine_id") for _, p in ports}
    add(
        "port_machine_association_7_of_7",
        port_ok == 7 and port_machines == expected_machine_ids,
        f"{port_ok}/7 on machine boundary and payload consistent",
    )

    # --- 传感器 ---
    add("sensor_count_is_21", len(sensors) == 21, f"{len(sensors)} sensor entities")
    sensor_ids = [p.get("sensor_id") for _, p in sensors]
    add(
        "sensor_ids_unique",
        len(set(sensor_ids)) == len(sensor_ids) == 21 and all(bool(s) for s in sensor_ids),
        f"{len(set(sensor_ids))} unique ids",
    )
    sensor_ok = 0
    per_machine_types: dict[str, set[str]] = {mid: set() for mid in expected_machine_ids}
    for e, p in sensors:
        mid = p.get("machine_id")
        machine_entry = machine_by_id.get(mid)
        if machine_entry is None or e.dxftype() != "CIRCLE":
            continue
        _, mp = machine_entry
        cx, cy = float(e.dxf.center.x), float(e.dxf.center.y)
        inside = mp["x_min"] <= cx <= mp["x_max"] and mp["y_min"] <= cy <= mp["y_max"]
        payload_consistent = (
            abs(float(p.get("x_mm", -1e9)) - cx) <= 1e-6
            and abs(float(p.get("y_mm", -1e9)) - cy) <= 1e-6
            and abs(float(e.dxf.radius) - float(p.get("radius_mm", -1e9))) <= 1e-6
            and p.get("type") in ("status", "temperature", "vibration")
        )
        if inside and payload_consistent:
            sensor_ok += 1
            per_machine_types[mid].add(str(p.get("type")))
    each_machine_full = all(per_machine_types[mid] == {"status", "temperature", "vibration"} for mid in expected_machine_ids)
    add(
        "sensor_machine_association_21_of_21",
        sensor_ok == 21 and len(sensors) == 21 and each_machine_full,
        f"{sensor_ok}/21 markers inside correct machine; each machine has 3 types={each_machine_full}",
    )

    spec_by_type = {s["type"]: s for s in SENSOR_SPECS}
    threshold_ok = 0
    for _, p in sensors:
        spec = spec_by_type.get(p.get("type"))
        if spec is None:
            continue
        if (
            p.get("unit") == spec["unit"]
            and p.get("warning_threshold") == spec["warning_threshold"]
            and p.get("alarm_threshold") == spec["alarm_threshold"]
        ):
            threshold_ok += 1
    add(
        "sensor_thresholds_match_spec",
        threshold_ok == 21,
        f"{threshold_ok}/21 (temperature 70/80 deg_c; vibration 4.5/7.0 mm/s; status no threshold)",
    )

    # --- 障碍 ---
    add("obstacle_count_is_7", len(obstacles) == 7, f"{len(obstacles)} obstacle entities")
    expected_obstacle_ids = {o["id"] for o in OBSTACLES}
    obstacle_ids = {p.get("id") for _, p in obstacles}
    add("obstacle_ids_complete", obstacle_ids == expected_obstacle_ids, f"ids={sorted(str(i) for i in obstacle_ids)}")

    obstacle_geom_ok = 0
    obstacle_inside_ok = 0
    for e, p in obstacles:
        try:
            box = _entity_bbox(e)
        except Exception:
            continue
        payload_rect = {
            "x_min": p.get("x_min"),
            "y_min": p.get("y_min"),
            "x_max": p.get("x_max"),
            "y_max": p.get("y_max"),
        }
        if all(v is not None for v in payload_rect.values()) and _bbox_matches(box, payload_rect):
            obstacle_geom_ok += 1
        if rect_inside_rect(box, FLOOR):
            obstacle_inside_ok += 1
    add("obstacle_geometry_matches_xdata_7_of_7", obstacle_geom_ok == 7, f"{obstacle_geom_ok}/7")
    add("obstacles_inside_floor_7_of_7", obstacle_inside_ok == 7, f"{obstacle_inside_ok}/7")

    # --- 几何关系：重叠 / 安全间隙 ---
    machine_rects = {}
    for mid, (e, p) in machine_by_id.items():
        try:
            machine_rects[mid] = _entity_bbox(e)
        except Exception:
            continue
    machine_pairs = list(machine_rects.items())
    overlapping_machine_pairs = []
    min_machine_gap = float("inf")
    for i in range(len(machine_pairs)):
        for j in range(i + 1, len(machine_pairs)):
            id_a, rect_a = machine_pairs[i]
            id_b, rect_b = machine_pairs[j]
            if rects_overlap_strict(rect_a, rect_b):
                overlapping_machine_pairs.append((id_a, id_b))
            min_machine_gap = min(min_machine_gap, rect_distance(rect_a, rect_b))
    add(
        "no_machine_overlap_0_pairs",
        len(overlapping_machine_pairs) == 0 and len(machine_pairs) == 7,
        f"{len(overlapping_machine_pairs)} overlapping machine pairs",
    )
    add(
        "machine_min_gap_ge_400_mm",
        len(machine_pairs) == 7 and min_machine_gap >= 400.0 - 1e-6,
        f"min clear gap = {min_machine_gap:.1f} mm (threshold 400 mm)",
    )

    obstacle_rects = {}
    for e, p in obstacles:
        if "id" in p:
            try:
                obstacle_rects[p["id"]] = _entity_bbox(e)
            except Exception:
                continue
    obstacle_machine_overlaps = []
    keep_out_overlaps = []
    for oid, orect in obstacle_rects.items():
        obstacle_entry = next((p for _, p in obstacles if p.get("id") == oid), {})
        keep_out = float(obstacle_entry.get("keep_out_mm", 0.0))
        expanded = rect_expand(orect, keep_out)
        for mid, mrect in machine_rects.items():
            if rects_overlap_strict(orect, mrect):
                obstacle_machine_overlaps.append((oid, mid))
            if rects_overlap_strict(expanded, mrect):
                keep_out_overlaps.append((oid, mid))
    add(
        "no_obstacle_machine_overlap_0_pairs",
        len(obstacle_machine_overlaps) == 0 and len(obstacle_rects) == 7,
        f"{len(obstacle_machine_overlaps)} overlapping obstacle-machine pairs",
    )
    add(
        "obstacle_keep_out_no_machine_overlap_0_pairs",
        len(keep_out_overlaps) == 0 and len(obstacle_rects) == 7,
        f"{len(keep_out_overlaps)} keep-out zone-machine overlaps",
    )

    obstacle_pairs = list(obstacle_rects.items())
    overlapping_obstacle_pairs = []
    for i in range(len(obstacle_pairs)):
        for j in range(i + 1, len(obstacle_pairs)):
            if rects_overlap_strict(obstacle_pairs[i][1], obstacle_pairs[j][1]):
                overlapping_obstacle_pairs.append((obstacle_pairs[i][0], obstacle_pairs[j][0]))
    add(
        "no_obstacle_overlap_0_pairs",
        len(overlapping_obstacle_pairs) == 0 and len(obstacle_pairs) == 7,
        f"{len(overlapping_obstacle_pairs)} overlapping obstacle pairs",
    )

    # --- 任务 ---
    add("task_count_is_13", len(tasks) == 13 and len(task_by_id) == 13, f"{len(tasks)} task entities, {len(task_by_id)} unique ids")
    expected_task_ids = {t["task_id"] for t in TASKS}
    add("task_ids_complete", set(task_by_id) == expected_task_ids, f"ids={sorted(task_by_id)}")

    task_ref_ok = 0
    for e, p in tasks:
        if e.dxftype() != "CIRCLE":
            continue
        source_port_entry = port_by_id.get(p.get("source_port"))
        target_port_entry = port_by_id.get(p.get("target_port"))
        source_machine_entry = machine_by_id.get(p.get("source"))
        target_machine_entry = machine_by_id.get(p.get("target"))
        if not all([source_port_entry, target_port_entry, source_machine_entry, target_machine_entry]):
            continue
        _, sp = source_port_entry
        _, tp = target_port_entry
        cx, cy = float(e.dxf.center.x), float(e.dxf.center.y)
        consistent = (
            p.get("source") == sp.get("machine_id")
            and p.get("target") == tp.get("machine_id")
            and abs(float(p.get("source_x_mm", -1e9)) - float(sp.get("x_mm", -1e8))) <= 1e-6
            and abs(float(p.get("source_y_mm", -1e9)) - float(sp.get("y_mm", -1e8))) <= 1e-6
            and abs(float(p.get("target_x_mm", -1e9)) - float(tp.get("x_mm", -1e8))) <= 1e-6
            and abs(float(p.get("target_y_mm", -1e9)) - float(tp.get("y_mm", -1e8))) <= 1e-6
            and abs(float(p.get("marker_x_mm", -1e9)) - cx) <= 1e-6
            and abs(float(p.get("marker_y_mm", -1e9)) - cy) <= 1e-6
            and abs(float(e.dxf.radius) - float(p.get("marker_radius_mm", -1e9))) <= 1e-6
            and isinstance(p.get("prerequisites"), list)
        )
        if consistent:
            task_ref_ok += 1
    add("task_port_references_13_of_13", task_ref_ok == 13 and len(tasks) == 13, f"{task_ref_ok}/13 consistent port/source/target references")

    prereq_refs_ok = 0
    edges: dict[str, list[str]] = {tid: [] for tid in task_by_id}
    for _, p in tasks:
        tid = p.get("task_id")
        reqs = p.get("prerequisites")
        if tid not in task_by_id or not isinstance(reqs, list):
            continue
        if len(set(reqs)) != len(reqs):
            continue
        if all(r in task_by_id and r != tid for r in reqs):
            prereq_refs_ok += 1
            edges[tid] = list(reqs)
    indegree = {tid: len(edges[tid]) for tid in task_by_id}
    adjacency: dict[str, list[str]] = {tid: [] for tid in task_by_id}
    for tid, reqs in edges.items():
        for r in reqs:
            adjacency[r].append(tid)
    queue = deque([tid for tid in task_by_id if indegree[tid] == 0])
    visited = 0
    while queue:
        node = queue.popleft()
        visited += 1
        for nxt in adjacency[node]:
            indegree[nxt] -= 1
            if indegree[nxt] == 0:
                queue.append(nxt)
    acyclic = visited == len(task_by_id)
    add(
        "task_prerequisites_valid_and_acyclic",
        prereq_refs_ok == 13 and acyclic,
        f"{prereq_refs_ok}/13 valid prerequisite lists; acyclic={acyclic}",
    )

    expected_prereq = {t["task_id"]: sorted(t["prerequisites"]) for t in TASKS}
    prereq_match = True
    for tid, (_, p) in task_by_id.items():
        reqs = p.get("prerequisites")
        if not isinstance(reqs, list) or sorted(reqs) != expected_prereq.get(tid):
            prereq_match = False
    add(
        "task_prerequisites_match_reference",
        prereq_match and len(task_by_id) == 13,
        "reference direct-to-finished variant (T05-T08 <- T01-T04; T09 <- T05-T08; T10-T13 <- T01-T04)",
    )

    task_clear_ok = 0
    all_rects = list(machine_rects.values()) + list(obstacle_rects.values())
    for e, p in tasks:
        if e.dxftype() != "CIRCLE":
            continue
        cx, cy = float(e.dxf.center.x), float(e.dxf.center.y)
        radius = float(e.dxf.radius)
        inside_floor = (
            radius <= cx <= FLOOR["x_max"] - radius and radius <= cy <= FLOOR["y_max"] - radius
        )
        clear = all(point_to_rect_distance(cx, cy, rect) >= radius + 5.0 - 1e-6 for rect in all_rects)
        if inside_floor and clear:
            task_clear_ok += 1
    add(
        "task_markers_clear_of_machines_and_obstacles_13_of_13",
        task_clear_ok == 13,
        f"{task_clear_ok}/13 markers clear by >=5 mm",
    )

    # --- 标签 ---
    label_boxes: list[dict[str, Any]] = []
    labels_inside_ok = 0
    for e, p in labels:
        if e.dxftype() != "TEXT":
            continue
        text = str(e.dxf.text)
        height = float(e.dxf.height)
        anchor = e.dxf.align_point if e.dxf.hasattr("align_point") else e.dxf.insert
        cx, cy = float(anchor.x), float(anchor.y)
        width = text_width_mm(text, height)
        box = rect_box_from_center(cx, cy, width, height)
        label_boxes.append({"label_id": p.get("label_id"), "text": text, "box": box})
        if rect_inside_rect(box, FLOOR):
            labels_inside_ok += 1
    overlapping_labels = []
    for i in range(len(label_boxes)):
        for j in range(i + 1, len(label_boxes)):
            if rects_overlap_strict(label_boxes[i]["box"], label_boxes[j]["box"]):
                overlapping_labels.append((label_boxes[i]["text"], label_boxes[j]["text"]))
    add("label_count_is_20", len(label_boxes) == 20, f"{len(label_boxes)} labels (7 machine + 13 task)")
    add(
        "labels_inside_floor_20_of_20",
        labels_inside_ok == 20 and len(label_boxes) == 20,
        f"{labels_inside_ok}/20 label boxes inside floor",
    )
    add(
        "labels_no_overlap_20_of_20",
        len(overlapping_labels) == 0 and len(label_boxes) == 20,
        f"{len(overlapping_labels)} overlapping label pairs: {overlapping_labels[:5]}",
    )

    # --- 通道 / XDATA / 图层 / 单位 / A4 布局 ---
    add("aisle_count_is_3", len(aisles) == 3, f"{len(aisles)} aisle centerlines")

    core_count = sum(len(by_kind[k]) for k in ("floor", "machine", "port", "sensor", "obstacle", "task", "aisle", "safety_zone"))
    expected_core = 1 + 7 + 7 + 21 + 7 + 13 + len(AISLES) + 1
    add(
        "xdata_json_roundtrip_60_of_60",
        core_count == expected_core and invalid_json == 0 and unknown_kind == 0,
        f"{core_count}/{expected_core} core entities decoded; invalid_json={invalid_json}; unknown_kind={unknown_kind}; labels={len(labels)}",
    )

    required_layers = [spec["name"] for spec in LAYER_SPECS]
    missing_layers = [name for name in required_layers if name not in doc.layers]
    add(
        "required_layers_present",
        len(missing_layers) == 0,
        f"{len(required_layers)} required layers; missing={missing_layers}",
    )

    insunits = doc.header.get("$INSUNITS", None)
    add("units_mm_insunits_4", insunits == 4, f"$INSUNITS={insunits} (4=mm)")

    layout = doc.layouts.get("Layout1")
    a4_ok = False
    a4_detail = "Layout1 missing"
    if layout is not None:
        paper_width = layout.dxf.get("paper_width", None)
        paper_height = layout.dxf.get("paper_height", None)
        viewport_count = len(layout.query("VIEWPORT"))
        a4_ok = (
            paper_width is not None
            and paper_height is not None
            and abs(float(paper_width) - 297.0) <= 0.1
            and abs(float(paper_height) - 210.0) <= 0.1
            and viewport_count >= 2
        )
        a4_detail = f"paper={paper_width}x{paper_height} mm, viewports={viewport_count}"
    add("a4_layout_configured", a4_ok, a4_detail)

    # --- 汇总 ---
    summary: dict[str, Any] = {
        "floor": {"width_mm": FLOOR["width_mm"], "height_mm": FLOOR["height_mm"], "unit": FLOOR["unit"]},
        "machine_count": len(machines),
        "port_count": len(ports),
        "sensor_count": len(sensors),
        "obstacle_count": len(obstacles),
        "task_count": len(tasks),
        "aisle_count": len(aisles),
        "label_count": len(label_boxes),
        "layer_count": len(list(doc.layers)),
        "machine_ids": sorted(machine_by_id),
        "task_ids": sorted(task_by_id),
        "thresholds": THRESHOLDS,
    }
    dxf_info: dict[str, Any] = {
        "path": _relative_to(dxf_path, repo_root),
        "size_bytes": len(raw_bytes),
        "sha256": sha256,
        "insunits": insunits,
        "audit_errors": audit_errors,
        "audit_fixes": audit_fixes,
    }
    audit = _finalize_audit(dxf_path, audit_path, repo_root, generated_at, checks, summary, dxf_info)
    return audit


def _relative_to(path: Path, root: Path) -> str:
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except Exception:
        return path.as_posix()


def _finalize_audit(
    dxf_path: Path,
    audit_path: Path | None,
    repo_root: Path,
    generated_at: str,
    checks: list[dict[str, Any]],
    summary: dict[str, Any],
    dxf_info: dict[str, Any],
) -> dict[str, Any]:
    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    audit = {
        "schema_version": SCHEMA_VERSION,
        "artifact": "factory_layout_audit",
        "generated_at": generated_at,
        "group_name": GROUP_NAME,
        "project_object": PROJECT_OBJECT,
        "author_role": "P1/R1",
        "generator": {
            "script": "Python_Scripts/layout_generator.py",
            "dxf_version": "R2018",
            "ezdxf_version": ezdxf.__version__,
        },
        "dxf": dxf_info,
        "summary": summary,
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": "PASS" if not failures else "FAIL",
    }
    if audit_path is not None:
        audit_path = Path(audit_path)
        audit_path.parent.mkdir(parents=True, exist_ok=True)
        audit_path.write_text(json.dumps(audit, ensure_ascii=False, indent=2), encoding="utf-8")
    return audit


# ---------------------------------------------------------------------------
# SVG 预览（不依赖第三方绘图库，方便浏览器直接查看）
# ---------------------------------------------------------------------------

_KIND_STYLE = {
    "floor": ("#111827", 6, "none"),
    "safety_zone": ("#6b7280", 2.2, "10 7"),
    "aisle": ("#9ca3af", 2.2, "14 9"),
    "machine": ("#2563eb", 4, "#dbeafe"),
    "port": ("#059669", 2.5, "#d1fae5"),
    "sensor": ("#7c3aed", 2, "#ede9fe"),
    "obstacle": ("#dc2626", 4, "#fee2e2"),
    "task": ("#0891b2", 3, "#cffafe"),
}


def _esc(text: str) -> str:
    return (
        str(text)
        .replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def write_preview_svg(svg_path: Path) -> None:
    """把布局画成一张 SVG 预览图（y 轴向上转成屏幕坐标）。"""
    view_x0, view_y0, view_x1, view_y1 = -900.0, -2250.0, 7900.0, 6900.0
    width = view_x1 - view_x0
    height = view_y1 - view_y0

    def tx(x: float) -> float:
        return x - view_x0

    def ty(y: float) -> float:
        return view_y1 - y

    parts: list[str] = []
    parts.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0f} {height:.0f}" '
        f'width="100%" height="100%" preserveAspectRatio="xMidYMid meet" '
        f'font-family="Microsoft YaHei, SimHei, Arial, sans-serif">'
    )
    parts.append(f'<rect x="0" y="0" width="{width:.0f}" height="{height:.0f}" fill="#ffffff"/>')

    # 图框
    parts.append(
        f'<rect x="{tx(FRAME["x_min"]):.1f}" y="{ty(FRAME["y_max"]):.1f}" '
        f'width="{FRAME["x_max"] - FRAME["x_min"]:.1f}" height="{FRAME["y_max"] - FRAME["y_min"]:.1f}" '
        f'fill="none" stroke="#111827" stroke-width="3"/>'
    )
    ix0 = FRAME["x_min"] + FRAME_INNER_MARGIN
    iy0 = FRAME["y_min"] + FRAME_INNER_MARGIN
    ix1 = FRAME["x_max"] - FRAME_INNER_MARGIN
    iy1 = FRAME["y_max"] - FRAME_INNER_MARGIN
    parts.append(
        f'<rect x="{tx(ix0):.1f}" y="{ty(iy1):.1f}" width="{ix1 - ix0:.1f}" height="{iy1 - iy0:.1f}" '
        f'fill="none" stroke="#111827" stroke-width="1.2"/>'
    )

    # 安全区
    parts.append(
        f'<rect x="{tx(SAFETY_ZONE["x_min"]):.1f}" y="{ty(SAFETY_ZONE["y_max"]):.1f}" '
        f'width="{SAFETY_ZONE["x_max"] - SAFETY_ZONE["x_min"]:.1f}" height="{SAFETY_ZONE["y_max"] - SAFETY_ZONE["y_min"]:.1f}" '
        f'fill="none" stroke="#6b7280" stroke-width="2" stroke-dasharray="10 7"/>'
    )
    # 地面
    parts.append(
        f'<rect x="{tx(FLOOR["x_min"]):.1f}" y="{ty(FLOOR["y_max"]):.1f}" '
        f'width="{FLOOR["width_mm"]:.1f}" height="{FLOOR["height_mm"]:.1f}" '
        f'fill="none" stroke="#111827" stroke-width="5"/>'
    )

    # 通道中心线
    for aisle in AISLES:
        (x1, y1), (x2, y2) = aisle["points"]
        parts.append(
            f'<line x1="{tx(x1):.1f}" y1="{ty(y1):.1f}" x2="{tx(x2):.1f}" y2="{ty(y2):.1f}" '
            f'stroke="#9ca3af" stroke-width="3" stroke-dasharray="16 10"/>'
        )

    # 障碍
    for obstacle in OBSTACLES:
        parts.append(
            f'<rect x="{tx(obstacle["x_min"]):.1f}" y="{ty(obstacle["y_max"]):.1f}" '
            f'width="{obstacle["x_max"] - obstacle["x_min"]:.1f}" height="{obstacle["y_max"] - obstacle["y_min"]:.1f}" '
            f'fill="#fee2e2" stroke="#dc2626" stroke-width="4"/>'
        )

    # 机器
    for machine in MACHINES:
        parts.append(
            f'<rect x="{tx(machine["x_min"]):.1f}" y="{ty(machine["y_max"]):.1f}" '
            f'width="{machine["x_max"] - machine["x_min"]:.1f}" height="{machine["y_max"] - machine["y_min"]:.1f}" '
            f'fill="#dbeafe" stroke="#2563eb" stroke-width="4"/>'
        )
        cx = (machine["x_min"] + machine["x_max"]) / 2.0
        cy = (machine["y_min"] + machine["y_max"]) / 2.0
        label_h = fit_text_height(machine["id"], machine["x_max"] - machine["x_min"])
        parts.append(
            f'<text x="{tx(cx):.1f}" y="{ty(cy):.1f}" font-size="{label_h:.1f}" text-anchor="middle" '
            f'dominant-baseline="central" fill="#1e3a8a" font-weight="700">{_esc(machine["id"])}</text>'
        )

    # 传感器
    for sensor in build_sensors():
        parts.append(
            f'<circle cx="{tx(sensor["x_mm"]):.1f}" cy="{ty(sensor["y_mm"]):.1f}" r="{sensor["radius_mm"]:.1f}" '
            f'fill="#ede9fe" stroke="#7c3aed" stroke-width="2"/>'
        )

    # 装载口
    for port in build_ports():
        parts.append(
            f'<circle cx="{tx(port["x_mm"]):.1f}" cy="{ty(port["y_mm"]):.1f}" r="{port["radius_mm"]:.1f}" '
            f'fill="#d1fae5" stroke="#059669" stroke-width="2.5"/>'
        )

    # 任务点
    markers = choose_task_markers()
    for task in TASKS:
        mx, my = markers[task["task_id"]]
        parts.append(
            f'<circle cx="{tx(mx):.1f}" cy="{ty(my):.1f}" r="{TASK_MARKER_RADIUS:.1f}" '
            f'fill="#cffafe" stroke="#0891b2" stroke-width="3"/>'
        )
        parts.append(
            f'<text x="{tx(mx):.1f}" y="{ty(my):.1f}" font-size="80" text-anchor="middle" '
            f'dominant-baseline="central" fill="#155e75" font-weight="700">{_esc(task["task_id"])}</text>'
        )

    # 标题栏
    tb = TITLE_BLOCK
    parts.append(
        f'<rect x="{tx(tb["x_min"]):.1f}" y="{ty(tb["y_max"]):.1f}" '
        f'width="{tb["x_max"] - tb["x_min"]:.1f}" height="{tb["y_max"] - tb["y_min"]:.1f}" '
        f'fill="#ffffff" stroke="#111827" stroke-width="2.5"/>'
    )
    y_row_top = tb["y_max"] - 440.0
    y_row_mid = y_row_top - 340.0
    parts.append(
        f'<line x1="{tx(tb["x_min"]):.1f}" y1="{ty(y_row_top):.1f}" x2="{tx(tb["x_max"]):.1f}" y2="{ty(y_row_top):.1f}" stroke="#111827" stroke-width="1.5"/>'
    )
    parts.append(
        f'<line x1="{tx(tb["x_min"]):.1f}" y1="{ty(y_row_mid):.1f}" x2="{tx(tb["x_max"]):.1f}" y2="{ty(y_row_mid):.1f}" stroke="#111827" stroke-width="1.5"/>'
    )
    x_mid_split = tb["x_min"] + 1800.0
    parts.append(
        f'<line x1="{tx(x_mid_split):.1f}" y1="{ty(y_row_top):.1f}" x2="{tx(x_mid_split):.1f}" y2="{ty(y_row_mid):.1f}" stroke="#111827" stroke-width="1.5"/>'
    )
    x_bot_split_1 = tb["x_min"] + 1200.0
    x_bot_split_2 = tb["x_min"] + 2200.0
    parts.append(
        f'<line x1="{tx(x_bot_split_1):.1f}" y1="{ty(y_row_mid):.1f}" x2="{tx(x_bot_split_1):.1f}" y2="{ty(tb["y_min"]):.1f}" stroke="#111827" stroke-width="1.5"/>'
    )
    parts.append(
        f'<line x1="{tx(x_bot_split_2):.1f}" y1="{ty(y_row_mid):.1f}" x2="{tx(x_bot_split_2):.1f}" y2="{ty(tb["y_min"]):.1f}" stroke="#111827" stroke-width="1.5"/>'
    )
    center_x = (tb["x_min"] + tb["x_max"]) / 2.0
    tb_texts = [
        (PROJECT_NAME, center_x, y_row_top + 310.0, 170.0),
        (PROJECT_NAME_EN, center_x, y_row_top + 95.0, 105.0),
        ("图名: factory_layout.dxf", (tb["x_min"] + x_mid_split) / 2.0, (y_row_top + y_row_mid) / 2.0, 95.0),
        ("比例 1:1  单位 mm", (x_mid_split + tb["x_max"]) / 2.0, (y_row_top + y_row_mid) / 2.0, 95.0),
        ("图号: c3-layout-01", (tb["x_min"] + x_bot_split_1) / 2.0, (y_row_mid + tb["y_min"]) / 2.0, 85.0),
        (f"绘制: {DRAWN_BY}", (x_bot_split_1 + x_bot_split_2) / 2.0, (y_row_mid + tb["y_min"]) / 2.0, 85.0),
        (f"日期: {date.today().isoformat()}", (x_bot_split_2 + tb["x_max"]) / 2.0, (y_row_mid + tb["y_min"]) / 2.0, 85.0),
    ]
    for text, x, y, fs in tb_texts:
        parts.append(
            f'<text x="{tx(x):.1f}" y="{ty(y):.1f}" font-size="{fs:.1f}" text-anchor="middle" '
            f'dominant-baseline="central" fill="#111827">{_esc(text)}</text>'
        )

    # 说明文字
    notes = [
        ("说明 / Notes:", 120.0),
        ("1. 模型空间 1:1，单位 mm；A4 横向图框见 Layout1。", 105.0),
        ("2. 机台 / 传感器 / 障碍 / 任务 / 装载口均带 XDATA（AppID: C3_FACTORY）。", 105.0),
        ("3. 图层颜色/线型 ByLayer；虚线为安全区与主通道中心线；未注尺寸以 mm 计。", 105.0),
    ]
    y_cursor = -1000.0
    for text, fs in notes:
        parts.append(
            f'<text x="{tx(-420.0):.1f}" y="{ty(y_cursor):.1f}" font-size="{fs:.1f}" text-anchor="start" '
            f'dominant-baseline="central" fill="#111827">{_esc(text)}</text>'
        )
        y_cursor -= 200.0

    # 图例（放在车间底部中间空白区，避免超出图框被裁切）
    legend_x = 1950.0
    legend_y = 1350.0
    legend_items = [
        ("#2563eb", "#dbeafe", "machine / 机台"),
        ("#7c3aed", "#ede9fe", "sensor / 传感器"),
        ("#059669", "#d1fae5", "port / 装载口"),
        ("#0891b2", "#cffafe", "task / 任务点"),
        ("#dc2626", "#fee2e2", "obstacle / 障碍"),
    ]
    for idx, (stroke, fill, label) in enumerate(legend_items):
        y = legend_y - idx * 160.0
        parts.append(
            f'<rect x="{tx(legend_x):.1f}" y="{ty(y + 45):.1f}" width="100" height="100" fill="{fill}" stroke="{stroke}" stroke-width="3"/>'
        )
        parts.append(
            f'<text x="{tx(legend_x + 145):.1f}" y="{ty(y):.1f}" font-size="100" dominant-baseline="central" fill="#374151">{_esc(label)}</text>'
        )

    parts.append("</svg>")
    svg_path.parent.mkdir(parents=True, exist_ok=True)
    svg_path.write_text("\n".join(parts), encoding="utf-8")


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 数字孪生车间工厂布局生成器（P1/R1）")
    parser.add_argument("--dxf", default=str(repo_root / "CAD_Models" / "factory_layout.dxf"), help="输出 DXF 路径")
    parser.add_argument("--audit", default=str(repo_root / "Output_Data" / "logs" / "cad_update_audit.json"), help="审计 JSON 路径")
    parser.add_argument("--preview", default=str(repo_root / "Documentation" / "evidence" / "layout_preview.svg"), help="SVG 预览输出路径")
    parser.add_argument("--no-preview", action="store_true", help="不生成 SVG 预览")
    args = parser.parse_args(list(argv) if argv is not None else None)

    dxf_path = Path(args.dxf).expanduser().resolve()
    audit_path = Path(args.audit).expanduser().resolve()
    preview_path = Path(args.preview).expanduser().resolve()

    try:
        build_dxf(dxf_path)
        audit = audit_dxf(dxf_path, audit_path, repo_root)
        if not args.no_preview:
            write_preview_svg(preview_path)
    except Exception as exc:  # pragma: no cover - 兜底提示
        print(f"[FAIL] layout_generator 运行异常: {exc}", file=sys.stderr)
        raise

    print("=" * 62)
    print("C3 工厂布局生成完成（P1/R1 · layout_generator.py）")
    print("=" * 62)
    print(f"DXF        : {dxf_path}")
    summary = audit["summary"]
    print(f"  车间     : {summary['floor']['width_mm']:.0f} x {summary['floor']['height_mm']:.0f} mm")
    print(f"  机台     : {summary['machine_count']}  ({', '.join(summary['machine_ids'])})")
    print(f"  装载口   : {summary['port_count']}")
    print(f"  传感器   : {summary['sensor_count']}")
    print(f"  障碍     : {summary['obstacle_count']}")
    print(f"  任务点   : {summary['task_count']}  ({', '.join(summary['task_ids'])})")
    print(f"  通道     : {summary['aisle_count']}")
    print(f"  标签     : {summary['label_count']}")
    if not args.no_preview:
        print(f"SVG 预览   : {preview_path}")
    print(f"审计 JSON  : {audit_path}")
    print("-" * 62)
    for check in audit["checks"]:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 62)
    print(f"检查结果   : {audit['passed_count']}/{audit['check_count']} passed, {audit['failed_count']} failed")
    print(f"OVERALL    : {audit['overall']}")
    print("=" * 62)
    return 0 if audit["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
