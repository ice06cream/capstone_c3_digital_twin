#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— 领域数据模型（P2/R2，T4）

本模块只做三件事：
1. 定义 `factory_data.json` 会用到的数据结构（Rect / Machine / Port / Sensor /
   Obstacle / Task / Aisle / Floor / SafetyZone / FactoryData）；
2. 提供几何判定小工具（点是否在矩形内、矩形是否重叠、最短距离、keep-out 扩张等）；
3. 提供 `load_factory_data()` 方便 P3/P4/P5 读取 JSON。

字段名统一 lower_snake_case，与 `Documentation/data_spec.md` 第 2.1 / 2.2 节一致。
本模块不依赖 ezdxf，可被其他脚本直接 import。
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

EPS = 1e-6


# ---------------------------------------------------------------------------
# 几何小工具
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Rect:
    """轴对齐矩形（单位 mm，与 DXF 坐标系一致）。"""

    x_min: float
    y_min: float
    x_max: float
    y_max: float

    @property
    def width_mm(self) -> float:
        return self.x_max - self.x_min

    @property
    def height_mm(self) -> float:
        return self.y_max - self.y_min

    @property
    def center_x_mm(self) -> float:
        return (self.x_min + self.x_max) / 2.0

    @property
    def center_y_mm(self) -> float:
        return (self.y_min + self.y_max) / 2.0

    @property
    def center(self) -> tuple[float, float]:
        return self.center_x_mm, self.center_y_mm

    def contains_point(self, x: float, y: float, eps: float = EPS) -> bool:
        """点是否在矩形内（含边界，容差 eps）。"""
        return (
            self.x_min - eps <= x <= self.x_max + eps
            and self.y_min - eps <= y <= self.y_max + eps
        )

    def overlaps_strict(self, other: "Rect", eps: float = EPS) -> bool:
        """严格相交（仅边界接触不算重叠）。"""
        return (
            self.x_min < other.x_max - eps
            and other.x_min < self.x_max - eps
            and self.y_min < other.y_max - eps
            and other.y_min < self.y_max - eps
        )

    def distance_to_point(self, x: float, y: float) -> float:
        """点到矩形的最短欧氏距离（点在矩形内时为 0）。"""
        dx = max(self.x_min - x, 0.0, x - self.x_max)
        dy = max(self.y_min - y, 0.0, y - self.y_max)
        return (dx * dx + dy * dy) ** 0.5

    def distance_to_rect(self, other: "Rect") -> float:
        """两个矩形间的最短欧氏距离（相交/相切时为 0）。"""
        dx = max(0.0, self.x_min - other.x_max, other.x_min - self.x_max)
        dy = max(0.0, self.y_min - other.y_max, other.y_min - self.y_max)
        return (dx * dx + dy * dy) ** 0.5

    def expand(self, margin_mm: float) -> "Rect":
        """向外扩张 margin_mm（用于障碍 keep-out 区域）。"""
        return Rect(
            x_min=self.x_min - margin_mm,
            y_min=self.y_min - margin_mm,
            x_max=self.x_max + margin_mm,
            y_max=self.y_max + margin_mm,
        )

    def is_inside(self, outer: "Rect", eps: float = EPS) -> bool:
        return (
            self.x_min >= outer.x_min - eps
            and self.y_min >= outer.y_min - eps
            and self.x_max <= outer.x_max + eps
            and self.y_max <= outer.y_max + eps
        )

    def polygon(self) -> list[list[float]]:
        """返回逆时针矩形顶点（便于后续绘图/碰撞检查）。"""
        return [
            [self.x_min, self.y_min],
            [self.x_max, self.y_min],
            [self.x_max, self.y_max],
            [self.x_min, self.y_max],
        ]

    def to_dict(self) -> dict[str, float]:
        return {
            "x_min": float(self.x_min),
            "y_min": float(self.y_min),
            "x_max": float(self.x_max),
            "y_max": float(self.y_max),
        }


# ---------------------------------------------------------------------------
# 工厂对象
# ---------------------------------------------------------------------------


@dataclass
class SafetyZone:
    id: str
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    margin_mm: float

    @property
    def rect(self) -> Rect:
        return Rect(self.x_min, self.y_min, self.x_max, self.y_max)

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "SafetyZone":
        return cls(
            id=str(p["id"]),
            x_min=float(p["x_min"]),
            y_min=float(p["y_min"]),
            x_max=float(p["x_max"]),
            y_max=float(p["y_max"]),
            margin_mm=float(p["margin_mm"]),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "x_min": float(self.x_min),
            "y_min": float(self.y_min),
            "x_max": float(self.x_max),
            "y_max": float(self.y_max),
            "margin_mm": float(self.margin_mm),
        }


@dataclass
class Floor:
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    width_mm: float
    height_mm: float
    unit: str = "mm"

    @property
    def rect(self) -> Rect:
        return Rect(self.x_min, self.y_min, self.x_max, self.y_max)

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Floor":
        return cls(
            x_min=float(p["x_min"]),
            y_min=float(p["y_min"]),
            x_max=float(p["x_max"]),
            y_max=float(p["y_max"]),
            width_mm=float(p["width_mm"]),
            height_mm=float(p["height_mm"]),
            unit=str(p.get("unit", "mm")),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "x_min": float(self.x_min),
            "y_min": float(self.y_min),
            "x_max": float(self.x_max),
            "y_max": float(self.y_max),
            "width_mm": float(self.width_mm),
            "height_mm": float(self.height_mm),
            "unit": self.unit,
        }


@dataclass
class Machine:
    id: str
    type: str
    name: str
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    width_mm: float
    height_mm: float
    center_x_mm: float
    center_y_mm: float
    port_id: str
    port_x_mm: float
    port_y_mm: float
    port_side: str

    @property
    def rect(self) -> Rect:
        return Rect(self.x_min, self.y_min, self.x_max, self.y_max)

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Machine":
        return cls(
            id=str(p["id"]),
            type=str(p["type"]),
            name=str(p["name"]),
            x_min=float(p["x_min"]),
            y_min=float(p["y_min"]),
            x_max=float(p["x_max"]),
            y_max=float(p["y_max"]),
            width_mm=float(p["width_mm"]),
            height_mm=float(p["height_mm"]),
            center_x_mm=float(p["center_x_mm"]),
            center_y_mm=float(p["center_y_mm"]),
            port_id=str(p["port_id"]),
            port_x_mm=float(p["port_x_mm"]),
            port_y_mm=float(p["port_y_mm"]),
            port_side=str(p["port_side"]),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "type": self.type,
            "name": self.name,
            "x_min": float(self.x_min),
            "y_min": float(self.y_min),
            "x_max": float(self.x_max),
            "y_max": float(self.y_max),
            "width_mm": float(self.width_mm),
            "height_mm": float(self.height_mm),
            "center_x_mm": float(self.center_x_mm),
            "center_y_mm": float(self.center_y_mm),
            # data_spec 里约定的 x_mm / y_mm 统一解释为机台中心坐标，方便下游按点使用
            "x_mm": float(self.center_x_mm),
            "y_mm": float(self.center_y_mm),
            "port_id": self.port_id,
            "port_x_mm": float(self.port_x_mm),
            "port_y_mm": float(self.port_y_mm),
            "port_side": self.port_side,
        }


@dataclass
class Port:
    id: str
    machine_id: str
    x_mm: float
    y_mm: float
    side: str
    radius_mm: float

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Port":
        return cls(
            id=str(p["id"]),
            machine_id=str(p["machine_id"]),
            x_mm=float(p["x_mm"]),
            y_mm=float(p["y_mm"]),
            side=str(p["side"]),
            radius_mm=float(p.get("radius_mm", 60.0)),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "port_id": self.id,
            "machine_id": self.machine_id,
            "x_mm": float(self.x_mm),
            "y_mm": float(self.y_mm),
            "side": self.side,
            "radius_mm": float(self.radius_mm),
        }


@dataclass
class Sensor:
    sensor_id: str
    machine_id: str
    type: str
    unit: str
    warning_threshold: float | None
    alarm_threshold: float | None
    x_mm: float
    y_mm: float
    radius_mm: float

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Sensor":
        warning = p.get("warning_threshold")
        alarm = p.get("alarm_threshold")
        return cls(
            sensor_id=str(p["sensor_id"]),
            machine_id=str(p["machine_id"]),
            type=str(p["type"]),
            unit=str(p["unit"]),
            warning_threshold=None if warning is None else float(warning),
            alarm_threshold=None if alarm is None else float(alarm),
            x_mm=float(p["x_mm"]),
            y_mm=float(p["y_mm"]),
            radius_mm=float(p.get("radius_mm", 45.0)),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "sensor_id": self.sensor_id,
            "machine_id": self.machine_id,
            "type": self.type,
            "unit": self.unit,
            "warning_threshold": self.warning_threshold,
            "alarm_threshold": self.alarm_threshold,
            "x_mm": float(self.x_mm),
            "y_mm": float(self.y_mm),
            "radius_mm": float(self.radius_mm),
        }


@dataclass
class Obstacle:
    id: str
    name: str
    shape: str
    x_min: float
    y_min: float
    x_max: float
    y_max: float
    keep_out_mm: float

    @property
    def rect(self) -> Rect:
        return Rect(self.x_min, self.y_min, self.x_max, self.y_max)

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Obstacle":
        return cls(
            id=str(p["id"]),
            name=str(p["name"]),
            shape=str(p.get("shape", "rectangle")),
            x_min=float(p["x_min"]),
            y_min=float(p["y_min"]),
            x_max=float(p["x_max"]),
            y_max=float(p["y_max"]),
            keep_out_mm=float(p["keep_out_mm"]),
        )

    def to_dict(self) -> dict[str, Any]:
        base = self.rect
        zone = base.expand(self.keep_out_mm)
        return {
            "id": self.id,
            "name": self.name,
            "shape": self.shape,
            "x_min": float(self.x_min),
            "y_min": float(self.y_min),
            "x_max": float(self.x_max),
            "y_max": float(self.y_max),
            "keep_out_mm": float(self.keep_out_mm),
            "keep_out_zone": zone.to_dict(),
            "polygon": base.polygon(),
        }


@dataclass
class Task:
    task_id: str
    name: str
    source: str
    target: str
    source_port: str
    target_port: str
    source_x_mm: float
    source_y_mm: float
    target_x_mm: float
    target_y_mm: float
    marker_x_mm: float
    marker_y_mm: float
    prerequisites: list[str] = field(default_factory=list)
    process_step: str = ""

    @property
    def source_xy(self) -> tuple[float, float]:
        return self.source_x_mm, self.source_y_mm

    @property
    def target_xy(self) -> tuple[float, float]:
        return self.target_x_mm, self.target_y_mm

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Task":
        prereqs = p.get("prerequisites", [])
        if not isinstance(prereqs, list) or not all(isinstance(x, str) for x in prereqs):
            raise ValueError(f"task {p.get('task_id')} prerequisites must be list[str]")
        return cls(
            task_id=str(p["task_id"]),
            name=str(p["name"]),
            source=str(p["source"]),
            target=str(p["target"]),
            source_port=str(p["source_port"]),
            target_port=str(p["target_port"]),
            source_x_mm=float(p["source_x_mm"]),
            source_y_mm=float(p["source_y_mm"]),
            target_x_mm=float(p["target_x_mm"]),
            target_y_mm=float(p["target_y_mm"]),
            marker_x_mm=float(p["marker_x_mm"]),
            marker_y_mm=float(p["marker_y_mm"]),
            prerequisites=list(prereqs),
            process_step=str(p.get("process_step", "")),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "task_id": self.task_id,
            "name": self.name,
            "source": self.source,
            "target": self.target,
            "source_port": self.source_port,
            "target_port": self.target_port,
            "source_x_mm": float(self.source_x_mm),
            "source_y_mm": float(self.source_y_mm),
            "target_x_mm": float(self.target_x_mm),
            "target_y_mm": float(self.target_y_mm),
            "marker_x_mm": float(self.marker_x_mm),
            "marker_y_mm": float(self.marker_y_mm),
            "prerequisites": list(self.prerequisites),
            "process_step": self.process_step,
        }


@dataclass
class Aisle:
    id: str
    name: str
    x1_mm: float
    y1_mm: float
    x2_mm: float
    y2_mm: float
    width_mm: float

    @classmethod
    def from_payload(cls, p: dict[str, Any]) -> "Aisle":
        return cls(
            id=str(p["id"]),
            name=str(p.get("name", "")),
            x1_mm=float(p["x1_mm"]),
            y1_mm=float(p["y1_mm"]),
            x2_mm=float(p["x2_mm"]),
            y2_mm=float(p["y2_mm"]),
            width_mm=float(p["width_mm"]),
        )

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "x1_mm": float(self.x1_mm),
            "y1_mm": float(self.y1_mm),
            "x2_mm": float(self.x2_mm),
            "y2_mm": float(self.y2_mm),
            "width_mm": float(self.width_mm),
        }


@dataclass
class FactoryData:
    """`Output_Data/factory_data.json` 的完整内容。"""

    schema_version: str
    project: dict[str, Any]
    source: dict[str, Any]
    floor: Floor
    safety_zone: SafetyZone
    machines: list[Machine]
    ports: list[Port]
    sensors: list[Sensor]
    obstacles: list[Obstacle]
    tasks: list[Task]
    aisles: list[Aisle]
    thresholds: dict[str, Any]
    rules: dict[str, Any]

    def to_dict(self) -> dict[str, Any]:
        floor_dict = self.floor.to_dict()
        floor_dict["safety_zone"] = self.safety_zone.to_dict()
        return {
            "schema_version": self.schema_version,
            "project": dict(self.project),
            "source": dict(self.source),
            "floor": floor_dict,
            "machines": [m.to_dict() for m in self.machines],
            "ports": [p.to_dict() for p in self.ports],
            "sensors": [s.to_dict() for s in self.sensors],
            "obstacles": [o.to_dict() for o in self.obstacles],
            "tasks": [t.to_dict() for t in self.tasks],
            "aisles": [a.to_dict() for a in self.aisles],
            "thresholds": dict(self.thresholds),
            "rules": dict(self.rules),
            "counts": {
                "machines": len(self.machines),
                "ports": len(self.ports),
                "sensors": len(self.sensors),
                "obstacles": len(self.obstacles),
                "tasks": len(self.tasks),
                "aisles": len(self.aisles),
            },
        }


# ---------------------------------------------------------------------------
# 读取 / 便捷查询（供 P3/P4/P5 使用）
# ---------------------------------------------------------------------------


def load_factory_data(path: str | Path) -> dict[str, Any]:
    """读取 `factory_data.json` 并返回 dict；找不到文件时抛出 FileNotFoundError。"""
    p = Path(path)
    if not p.exists():
        raise FileNotFoundError(f"factory_data.json not found: {p}")
    with p.open("r", encoding="utf-8") as fh:
        return json.load(fh)


def rect_from_dict(d: dict[str, Any]) -> Rect:
    return Rect(
        x_min=float(d["x_min"]),
        y_min=float(d["y_min"]),
        x_max=float(d["x_max"]),
        y_max=float(d["y_max"]),
    )


def machine_rects(factory_data: dict[str, Any]) -> dict[str, Rect]:
    return {
        str(m["id"]): Rect(
            float(m["x_min"]),
            float(m["y_min"]),
            float(m["x_max"]),
            float(m["y_max"]),
        )
        for m in factory_data.get("machines", [])
    }


def obstacle_rects(factory_data: dict[str, Any]) -> dict[str, Rect]:
    return {
        str(o["id"]): Rect(
            float(o["x_min"]),
            float(o["y_min"]),
            float(o["x_max"]),
            float(o["y_max"]),
        )
        for o in factory_data.get("obstacles", [])
    }


def check_keys_lower_snake_case(obj: Any, bad_keys: list[str] | None = None, path: str = "$") -> list[str]:
    """递归检查 JSON 中所有 dict key 是否都是 lower_snake_case；返回不合规的路径列表。"""
    import re

    if bad_keys is None:
        bad_keys = []
    pattern = re.compile(r"^[a-z][a-z0-9_]*$")
    if isinstance(obj, dict):
        for key, value in obj.items():
            if not isinstance(key, str) or not pattern.match(key):
                bad_keys.append(f"{path}.{key}")
            check_keys_lower_snake_case(value, bad_keys, f"{path}.{key}")
    elif isinstance(obj, list):
        for idx, item in enumerate(obj):
            check_keys_lower_snake_case(item, bad_keys, f"{path}[{idx}]")
    return bad_keys


__all__ = [
    "EPS",
    "Rect",
    "SafetyZone",
    "Floor",
    "Machine",
    "Port",
    "Sensor",
    "Obstacle",
    "Task",
    "Aisle",
    "FactoryData",
    "load_factory_data",
    "rect_from_dict",
    "machine_rects",
    "obstacle_rects",
    "check_keys_lower_snake_case",
]
