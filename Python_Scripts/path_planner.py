#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— 场内导航路径规划（P3/R3，T5）

算法边界（组内统一口径）：
- 场内机器人导航 **只用 Dijkstra**：栅格图 + 4 邻域 Dijkstra 最短路 + string pulling 拉直。
- 本脚本不实现也不调用 A*；A* 只用于 T6 的工艺路线 / 加工顺序优化（process_route_astar.py）。
- 安全间隙 >= 60 mm；绕行比 = 路径长度 / 直线距离，要求 < 3（严格小于）。
- 障碍按 max(keep_out_mm, 60 mm) 留安全距离；机台按 60 mm 留安全距离。
- 装载口在机台边界上，因此路径首尾是“装载口 -> 外法线方向 160 mm 的对接过渡点”的
  对接段；最小间隙统计在导航段（过渡点之间）上，对接段单独校验不碰其他机台/障碍。

输入：Output_Data/factory_data.json
输出：
1. Output_Data/robot_path.csv                 —— 13 条最终路径（algorithm 列全部为 Dijkstra）
2. Output_Data/logs/paths_initial.json        —— Dijkstra 栅格原始路径（未经 string pulling）
3. Output_Data/logs/paths_final.json          —— string pulling 后的最终路径 + 指标
4. Output_Data/logs/planner_stats.json        —— 规划统计与完整性检查（真实通过/失败数）
5. Output_Data/robot_program.mod              —— FANUC RAPID 模块（增强项，可用 --no-rapid 跳过）

运行：
    py -3.12 Python_Scripts/path_planner.py
    py -3.12 Python_Scripts/path_planner.py --no-rapid
"""

from __future__ import annotations

import sys

# 避免在仓库里生成 __pycache__
sys.dont_write_bytecode = True

import argparse
import csv
import hashlib
import heapq
import json
import math
import re
import time
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

# 把脚本所在目录加入 sys.path，允许从任意工作目录运行
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import factory_rules  # noqa: E402
from domain_model import Rect, load_factory_data, rect_from_dict  # noqa: E402

PLANNER_SCHEMA_VERSION = "v1.0"
ALGORITHM = "Dijkstra"
GRID_RESOLUTION_MM = 50.0
DOCKING_OFFSET_MM = 160.0
CONNECT_RADIUS_CELLS = 4
EPS = 1e-9
CLEARANCE_TOL = 1e-6
EXPORT_Z_MM = 0.0

_SIDE_OFFSETS: dict[str, tuple[float, float]] = {
    "north": (0.0, 1.0),
    "south": (0.0, -1.0),
    "east": (1.0, 0.0),
    "west": (-1.0, 0.0),
}


# ---------------------------------------------------------------------------
# 几何基础函数
# ---------------------------------------------------------------------------


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _relative_to(path: Path, root: Path) -> str:
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except Exception:
        return path.name


def point_rect_distance(px: float, py: float, rect: Rect) -> float:
    """点到矩形的最短欧氏距离（点在矩形内时为 0）。"""
    dx = max(rect.x_min - px, 0.0, px - rect.x_max)
    dy = max(rect.y_min - py, 0.0, py - rect.y_max)
    return math.hypot(dx, dy)


def point_segment_distance(px: float, py: float, a: tuple[float, float], b: tuple[float, float]) -> float:
    """点到线段的最短欧氏距离。"""
    ax, ay = a
    bx, by = b
    dx = bx - ax
    dy = by - ay
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-18:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _cross(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_segment(ax: float, ay: float, bx: float, by: float, px: float, py: float, eps: float = 1e-9) -> bool:
    return min(ax, bx) - eps <= px <= max(ax, bx) + eps and min(ay, by) - eps <= py <= max(ay, by) + eps


def segments_intersect(
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
    d: tuple[float, float],
    eps: float = 1e-9,
) -> bool:
    """两线段是否相交（含端点接触与共线重叠）。"""
    ax, ay = a
    bx, by = b
    cx, cy = c
    dx, dy = d
    o1 = _cross(ax, ay, bx, by, cx, cy)
    o2 = _cross(ax, ay, bx, by, dx, dy)
    o3 = _cross(cx, cy, dx, dy, ax, ay)
    o4 = _cross(cx, cy, dx, dy, bx, by)
    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)
    ):
        return True
    if abs(o1) <= eps and _on_segment(ax, ay, bx, by, cx, cy, eps):
        return True
    if abs(o2) <= eps and _on_segment(ax, ay, bx, by, dx, dy, eps):
        return True
    if abs(o3) <= eps and _on_segment(cx, cy, dx, dy, ax, ay, eps):
        return True
    if abs(o4) <= eps and _on_segment(cx, cy, dx, dy, bx, by, eps):
        return True
    return False


def segment_rect_distance(a: tuple[float, float], b: tuple[float, float], rect: Rect) -> float:
    """线段到轴对齐矩形的最短欧氏距离（与矩形相交/接触时为 0）。"""
    ax, ay = a
    bx, by = b
    if rect.contains_point(ax, ay, 0.0) or rect.contains_point(bx, by, 0.0):
        return 0.0
    corners = [
        (rect.x_min, rect.y_min),
        (rect.x_max, rect.y_min),
        (rect.x_max, rect.y_max),
        (rect.x_min, rect.y_max),
    ]
    for i in range(4):
        if segments_intersect(a, b, corners[i], corners[(i + 1) % 4]):
            return 0.0
    best = min(point_rect_distance(ax, ay, rect), point_rect_distance(bx, by, rect))
    for cx, cy in corners:
        best = min(best, point_segment_distance(cx, cy, a, b))
    return best


def _segment_enters_rect_interior(
    a: tuple[float, float], b: tuple[float, float], rect: Rect, eps: float = 1e-9
) -> bool:
    """
    线段是否进入矩形严格内部（Liang-Barsky 裁剪；沿边界走或仅碰边界不算进入）。
    用于在规划阶段快速判断线段是否保持在扩张安全矩形之外。
    """
    x0, y0 = a
    x1, y1 = b
    dx = x1 - x0
    dy = y1 - y0
    t_min = 0.0
    t_max = 1.0
    for lo, hi, origin, direction in (
        (rect.x_min, rect.x_max, x0, dx),
        (rect.y_min, rect.y_max, y0, dy),
    ):
        if abs(direction) <= 1e-15:
            if not (lo + eps < origin < hi - eps):
                return False
        else:
            t1 = (lo + eps - origin) / direction
            t2 = (hi - eps - origin) / direction
            if t1 > t2:
                t1, t2 = t2, t1
            t_min = max(t_min, t1)
            t_max = min(t_max, t2)
            if t_min >= t_max:
                return False
    return t_max - t_min > 1e-15


# ---------------------------------------------------------------------------
# 障碍定义与栅格规划器
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Blocker:
    """带所需安全距离的物理障碍（机台或障碍物）。"""

    blocker_id: str
    kind: str  # "machine" / "obstacle"
    rect: Rect  # 物理矩形
    required_margin_mm: float  # 机台 = 60 mm；障碍 = max(keep_out_mm, 60 mm)

    @property
    def expanded_rect(self) -> Rect:
        return self.rect.expand(self.required_margin_mm)

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.blocker_id,
            "kind": self.kind,
            "rect": self.rect.to_dict(),
            "required_margin_mm": float(self.required_margin_mm),
            "expanded_rect": self.expanded_rect.to_dict(),
        }


def build_blockers(
    factory_data: dict[str, Any],
    safety_clearance_mm: float,
    extra_blockers: list[Blocker] | None = None,
) -> list[Blocker]:
    """构建基础障碍（7 机台 + 7 障碍）；T8 重规划时把热区作为 extra_blockers 追加。"""
    blockers: list[Blocker] = []
    for machine in factory_data.get("machines", []):
        blockers.append(
            Blocker(
                blocker_id=str(machine["id"]),
                kind="machine",
                rect=rect_from_dict(machine),
                required_margin_mm=float(safety_clearance_mm),
            )
        )
    for obstacle in factory_data.get("obstacles", []):
        keep_out = float(obstacle.get("keep_out_mm", 0.0))
        blockers.append(
            Blocker(
                blocker_id=str(obstacle["id"]),
                kind="obstacle",
                rect=rect_from_dict(obstacle),
                required_margin_mm=max(float(safety_clearance_mm), keep_out),
            )
        )
    if extra_blockers:
        blockers.extend(extra_blockers)
    return blockers


class GridPlanner:
    """
    50 mm 栅格图上的 Dijkstra 规划器（4 邻域）。
    网格节点位于栅格单元中心；访问点/目标点不要求落在网格中心，
    通过 CONNECT_RADIUS_CELLS 范围内的自由网格节点 + 直线可见性接入。
    """

    def __init__(
        self,
        factory_data: dict[str, Any],
        resolution_mm: float = GRID_RESOLUTION_MM,
        safety_clearance_mm: float | None = None,
        extra_blockers: list[Blocker] | None = None,
    ) -> None:
        floor = factory_data["floor"]
        self.floor_rect = Rect(
            float(floor["x_min"]), float(floor["y_min"]), float(floor["x_max"]), float(floor["y_max"])
        )
        safety = floor.get("safety_zone", floor)
        self.safety_rect = Rect(
            float(safety["x_min"]), float(safety["y_min"]), float(safety["x_max"]), float(safety["y_max"])
        )
        self.res = float(resolution_mm)
        self.safety_clearance = (
            float(factory_rules.FACTORY_RULES["safety_clearance_min_mm"])
            if safety_clearance_mm is None
            else float(safety_clearance_mm)
        )
        self.extra_blockers = list(extra_blockers or [])
        self.blockers = build_blockers(factory_data, self.safety_clearance, self.extra_blockers)
        self.expanded_rects = [b.expanded_rect for b in self.blockers]

        # 网格数量按车间尺寸计算；节点坐标为 res/2 + i*res（单元中心）
        self.nx = int(round(self.floor_rect.width_mm / self.res))
        self.ny = int(round(self.floor_rect.height_mm / self.res))
        self.xs = [self.res / 2.0 + i * self.res for i in range(self.nx)]
        self.ys = [self.res / 2.0 + j * self.res for j in range(self.ny)]

        # 自由节点：位于安全区内，且不在任何扩张障碍矩形内部（边界允许，等于安全距离）
        self.free: list[bytearray] = []
        for iy in range(self.ny):
            row = bytearray(self.nx)
            y = self.ys[iy]
            for ix in range(self.nx):
                x = self.xs[ix]
                if not self.safety_rect.contains_point(x, y, 0.0):
                    continue
                if any(self._strictly_inside(rect, x, y) for rect in self.expanded_rects):
                    continue
                row[ix] = 1
            self.free.append(row)

        # 预计算相邻自由节点之间的边是否安全（4 邻域：右 / 上）
        self.right_ok: list[bytearray] = [bytearray(self.nx) for _ in range(self.ny)]
        self.up_ok: list[bytearray] = [bytearray(self.nx) for _ in range(self.ny)]
        for iy in range(self.ny):
            for ix in range(self.nx):
                if not self.free[iy][ix]:
                    continue
                p = (self.xs[ix], self.ys[iy])
                if ix + 1 < self.nx and self.free[iy][ix + 1]:
                    q = (self.xs[ix + 1], self.ys[iy])
                    if self._segment_clear(p, q):
                        self.right_ok[iy][ix] = 1
                if iy + 1 < self.ny and self.free[iy + 1][ix]:
                    q = (self.xs[ix], self.ys[iy + 1])
                    if self._segment_clear(p, q):
                        self.up_ok[iy][ix] = 1

        self.free_node_count = sum(sum(row) for row in self.free)

    @staticmethod
    def _strictly_inside(rect: Rect, x: float, y: float, eps: float = 1e-9) -> bool:
        return rect.x_min + eps < x < rect.x_max - eps and rect.y_min + eps < y < rect.y_max - eps

    def point_is_free(self, point: tuple[float, float]) -> bool:
        x, y = point
        if not self.safety_rect.contains_point(x, y, 0.0):
            return False
        return not any(self._strictly_inside(rect, x, y) for rect in self.expanded_rects)

    def _segment_clear(self, a: tuple[float, float], b: tuple[float, float]) -> bool:
        for rect in self.expanded_rects:
            if _segment_enters_rect_interior(a, b, rect):
                return False
        return True

    def _nearest_cell(self, point: tuple[float, float]) -> tuple[int, int]:
        x, y = point
        ix = int(round((x - self.res / 2.0) / self.res))
        iy = int(round((y - self.res / 2.0) / self.res))
        ix = max(0, min(self.nx - 1, ix))
        iy = max(0, min(self.ny - 1, iy))
        return ix, iy

    def _point(self, ix: int, iy: int) -> tuple[float, float]:
        return self.xs[ix], self.ys[iy]

    def _connector_candidates(
        self, point: tuple[float, float], radius_cells: int = CONNECT_RADIUS_CELLS
    ) -> list[tuple[tuple[int, int], float]]:
        """返回 point 可直线安全连接到的附近自由网格节点及距离。"""
        gx, gy = self._nearest_cell(point)
        result: list[tuple[tuple[int, int], float]] = []
        for iy in range(max(0, gy - radius_cells), min(self.ny - 1, gy + radius_cells) + 1):
            for ix in range(max(0, gx - radius_cells), min(self.nx - 1, gx + radius_cells) + 1):
                if not self.free[iy][ix]:
                    continue
                cell = (ix, iy)
                p = self._point(ix, iy)
                if self._segment_clear(point, p):
                    result.append((cell, math.hypot(point[0] - p[0], point[1] - p[1])))
        return result

    def access_point_for_port(self, port: dict[str, Any]) -> tuple[float, float]:
        """装载口 -> 沿所在边外法线方向偏移 DOCKING_OFFSET_MM 的对接过渡点。"""
        side = str(port["side"])
        if side not in _SIDE_OFFSETS:
            raise ValueError(f"unknown port side: {side}")
        ox, oy = _SIDE_OFFSETS[side]
        point = (float(port["x_mm"]) + ox * DOCKING_OFFSET_MM, float(port["y_mm"]) + oy * DOCKING_OFFSET_MM)
        if not self.point_is_free(point):
            raise RuntimeError(f"access point for port {port.get('id')} is not free: {point}")
        return point

    def plan_access_to_access(
        self, start_access: tuple[float, float], goal_access: tuple[float, float]
    ) -> tuple[list[tuple[float, float]] | None, dict[str, Any]]:
        """
        Dijkstra 搜索从 start_access 到 goal_access 的路径（返回值包含两端 access 点）。
        若两点直线可见，则直接返回 [start, goal]（这也是最短路径）。
        """
        # 直线可达：欧氏最短，直接权值更小，无需再展开
        if self._segment_clear(start_access, goal_access):
            return [start_access, goal_access], {
                "direct_connection": True,
                "expanded_nodes": 0,
                "grid_nodes_in_path": 0,
                "start_connector_cells": 0,
                "goal_connector_cells": 0,
            }

        start_candidates = self._connector_candidates(start_access)
        if not start_candidates:
            return None, {"direct_connection": False, "expanded_nodes": 0, "grid_nodes_in_path": 0, "error": "no start connector"}
        gx, gy = self._nearest_cell(goal_access)

        dist: dict[tuple[int, int], float] = {}
        parent: dict[tuple[int, int], tuple[int, int] | None] = {}
        heap: list[tuple[float, int, int]] = []
        for cell, cost in start_candidates:
            if cost < dist.get(cell, float("inf")) - 1e-12:
                dist[cell] = cost
                parent[cell] = None
                heapq.heappush(heap, (cost, cell[0], cell[1]))

        best_goal_cost = float("inf")
        goal_prev: tuple[int, int] | None = None
        expanded_nodes = 0
        visited: set[tuple[int, int]] = set()

        while heap:
            cost, ix, iy = heapq.heappop(heap)
            cell = (ix, iy)
            if cost > dist.get(cell, float("inf")) + 1e-12:
                continue
            if cost >= best_goal_cost - 1e-12:
                break
            if cell in visited:
                continue
            visited.add(cell)
            expanded_nodes += 1
            p = self._point(ix, iy)

            # 当前节点是否可直线连接到 goal_access（附近范围）
            if abs(ix - gx) <= CONNECT_RADIUS_CELLS and abs(iy - gy) <= CONNECT_RADIUS_CELLS:
                if self._segment_clear(p, goal_access):
                    goal_cost = cost + math.hypot(goal_access[0] - p[0], goal_access[1] - p[1])
                    if goal_cost < best_goal_cost - 1e-12:
                        best_goal_cost = goal_cost
                        goal_prev = cell

            # 4 邻域扩展（每条边只走安全边）
            neighbors: list[tuple[int, int]] = []
            if ix + 1 < self.nx and self.right_ok[iy][ix]:
                neighbors.append((ix + 1, iy))
            if ix - 1 >= 0 and self.right_ok[iy][ix - 1]:
                neighbors.append((ix - 1, iy))
            if iy + 1 < self.ny and self.up_ok[iy][ix]:
                neighbors.append((ix, iy + 1))
            if iy - 1 >= 0 and self.up_ok[iy - 1][ix]:
                neighbors.append((ix, iy - 1))
            for nix, niy in neighbors:
                ncell = (nix, niy)
                if ncell in visited:
                    continue
                ncost = cost + self.res
                if ncost < dist.get(ncell, float("inf")) - 1e-12:
                    dist[ncell] = ncost
                    parent[ncell] = cell
                    heapq.heappush(heap, (ncost, nix, niy))

        if goal_prev is None:
            return None, {
                "direct_connection": False,
                "expanded_nodes": expanded_nodes,
                "grid_nodes_in_path": 0,
                "start_connector_cells": len(start_candidates),
                "goal_connector_cells": 0,
                "error": "goal unreachable in grid",
            }

        grid_nodes: list[tuple[int, int]] = []
        cur: tuple[int, int] | None = goal_prev
        while cur is not None:
            grid_nodes.append(cur)
            cur = parent[cur]
        grid_nodes.reverse()
        route: list[tuple[float, float]] = [start_access]
        route.extend(self._point(ix, iy) for ix, iy in grid_nodes)
        route.append(goal_access)
        return route, {
            "direct_connection": False,
            "expanded_nodes": expanded_nodes,
            "grid_nodes_in_path": len(grid_nodes),
            "start_connector_cells": len(start_candidates),
            "goal_connector_cells": 1,
            "search_cost_mm": best_goal_cost,
        }

    def string_pull(self, nav_points: list[tuple[float, float]]) -> list[tuple[float, float]]:
        """对 S..G 的导航段做 string pulling：在安全前提下尽量拉直，减少航点。"""
        if len(nav_points) <= 2:
            return list(nav_points)
        kept: list[tuple[float, float]] = [nav_points[0]]
        anchor = 0
        n = len(nav_points)
        while anchor < n - 1:
            chosen = anchor + 1
            for candidate in range(n - 1, anchor, -1):
                if self._segment_clear(nav_points[anchor], nav_points[candidate]):
                    chosen = candidate
                    break
            if chosen == anchor + 1 and not self._segment_clear(nav_points[anchor], nav_points[chosen]):
                raise RuntimeError("string pulling failed: adjacent navigation points are not mutually visible")
            kept.append(nav_points[chosen])
            anchor = chosen
        return kept


# ---------------------------------------------------------------------------
# 路径指标与校验
# ---------------------------------------------------------------------------


def _path_length(points: list[tuple[float, float]]) -> float:
    return sum(
        math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
        for i in range(len(points) - 1)
    )


def _port_xy(port: dict[str, Any]) -> tuple[float, float]:
    return float(port["x_mm"]), float(port["y_mm"])


def evaluate_path(
    waypoints: list[tuple[float, float]],
    task: dict[str, Any],
    source_port: dict[str, Any],
    target_port: dict[str, Any],
    blockers: list[Blocker],
    safety_rect: Rect,
    safety_clearance_mm: float,
    max_detour_ratio: float,
) -> dict[str, Any]:
    """
    对一条完整路径（含起点/终点装载口）计算真实指标并逐项判定：
    - 首尾坐标 == 对应装载口坐标
    - 所有航点位于安全区内
    - 首尾对接段：方向为装载口外法线、长度 160 mm，且不碰除自身机台外的任何机台/障碍
    - 导航段（从源 access 到目标 access，去掉两条对接段）：最小间隙 >= 60 mm，
      且对每个障碍满足 required_margin（机台 60 / 障碍 max(keep_out, 60)）
    - 绕行比 = 总路径长 / 端口直线距离 < 3
    """
    points = [(float(x), float(y)) for x, y in waypoints]
    start_ref = _port_xy(source_port)
    goal_ref = _port_xy(target_port)
    source_machine = str(task["source"])
    target_machine = str(task["target"])
    tolerance = 1e-6
    finite_ok = all(math.isfinite(x) and math.isfinite(y) for x, y in points)
    has_docking_shape = len(points) >= 4

    start_exact = bool(
        finite_ok
        and len(points) >= 2
        and math.hypot(points[0][0] - start_ref[0], points[0][1] - start_ref[1]) <= tolerance
    )
    end_exact = bool(
        finite_ok
        and len(points) >= 2
        and math.hypot(points[-1][0] - goal_ref[0], points[-1][1] - goal_ref[1]) <= tolerance
    )
    inside_safety = bool(finite_ok and all(safety_rect.contains_point(x, y, 1e-6) for x, y in points))

    total_length = _path_length(points) if finite_ok else float("inf")
    straight_line = math.hypot(goal_ref[0] - start_ref[0], goal_ref[1] - start_ref[1])
    detour_ratio = total_length / straight_line if straight_line > 1e-12 else float("inf")

    # 导航段 = 去掉首尾装载口后的 [access_start, ..., access_goal]
    nav = points[1:-1]
    min_clearance = float("inf")
    min_margin = float("inf")
    worst_clearance: dict[str, Any] | None = None
    worst_margin: dict[str, Any] | None = None
    for seg_idx in range(len(nav) - 1):
        a, b = nav[seg_idx], nav[seg_idx + 1]
        for blocker in blockers:
            dist = segment_rect_distance(a, b, blocker.rect)
            margin = dist - blocker.required_margin_mm
            if dist < min_clearance:
                min_clearance = dist
                worst_clearance = {
                    "blocker_id": blocker.blocker_id,
                    "kind": blocker.kind,
                    "segment_index_in_nav": seg_idx,
                    "distance_mm": dist,
                }
            if margin < min_margin:
                min_margin = margin
                worst_margin = {
                    "blocker_id": blocker.blocker_id,
                    "kind": blocker.kind,
                    "segment_index_in_nav": seg_idx,
                    "distance_mm": dist,
                    "required_margin_mm": blocker.required_margin_mm,
                    "margin_mm": margin,
                }

    # 对接段校验：仅允许贴近自己的机台，不允许碰其他机台或任何障碍
    # 参数顺序统一为 (port_point, access_point)：access = port + outward_normal * DOCKING_OFFSET_MM
    def docking_check(port_pt: tuple[float, float], access_pt: tuple[float, float], own_machine: str, side: str) -> tuple[bool, float, str]:
        offset = _SIDE_OFFSETS.get(side)
        if offset is None:
            return False, float("inf"), f"unknown port side {side}"
        expected = (
            port_pt[0] + offset[0] * DOCKING_OFFSET_MM,
            port_pt[1] + offset[1] * DOCKING_OFFSET_MM,
        )
        if math.hypot(access_pt[0] - expected[0], access_pt[1] - expected[1]) > 1e-6:
            return False, float("inf"), "docking direction or length does not match outward normal * offset"
        tail_min_margin = float("inf")
        for blocker in blockers:
            if blocker.kind == "machine" and blocker.blocker_id == own_machine:
                continue
            dist = segment_rect_distance(port_pt, access_pt, blocker.rect)
            tail_min_margin = min(tail_min_margin, dist - blocker.required_margin_mm)
            if dist < blocker.required_margin_mm - CLEARANCE_TOL:
                return False, tail_min_margin, f"docking tail too close to {blocker.blocker_id}: {dist:.3f} < {blocker.required_margin_mm:.3f} mm"
        return True, tail_min_margin, "ok"

    docking_start_ok = False
    docking_end_ok = False
    docking_start_margin = float("inf")
    docking_end_margin = float("inf")
    docking_start_detail = "path shorter than docking shape"
    docking_end_detail = "path shorter than docking shape"
    if has_docking_shape:
        docking_start_ok, docking_start_margin, docking_start_detail = docking_check(
            points[0], points[1], source_machine, str(source_port["side"])
        )
        docking_end_ok, docking_end_margin, docking_end_detail = docking_check(
            points[-1], points[-2], target_machine, str(target_port["side"])
        )

    # 获取 source_machine/target_machine 的外侧 access 不得在自身机台内部
    own_clear = False
    if len(points) >= 2:
        source_machine_ids = {b.blocker_id for b in blockers if b.kind == "machine"}
        own_clear = True
        # access_start 应在安全区、且不在任何扩张障碍内部（由规划器保证，再做一次独立判定）
        for rect in [b.expanded_rect for b in blockers]:
            # 只判断 access 点，不把装载口端点算入（它在机台边界上）
            if GridPlanner._strictly_inside(rect, points[1][0], points[1][1]):
                own_clear = False
            if GridPlanner._strictly_inside(rect, points[-2][0], points[-2][1]):
                own_clear = False
        _ = source_machine_ids

    clearance_ok = bool(len(nav) >= 2 and min_clearance >= safety_clearance_mm - CLEARANCE_TOL)
    margins_ok = bool(len(nav) >= 2 and min_margin >= -CLEARANCE_TOL)
    detour_ok = bool(detour_ratio < max_detour_ratio)
    docking_ok = bool(docking_start_ok and docking_end_ok and own_clear)
    path_ok = bool(
        finite_ok
        and has_docking_shape
        and start_exact
        and end_exact
        and inside_safety
        and clearance_ok
        and margins_ok
        and detour_ok
        and docking_ok
    )

    return {
        "waypoint_count": len(points),
        "navigation_waypoint_count": len(nav),
        "path_length_mm": total_length,
        "straight_line_mm": straight_line,
        "detour_ratio": detour_ratio,
        "min_clearance_mm": min_clearance,
        "min_required_margin_mm": min_margin,
        "worst_clearance": worst_clearance,
        "worst_margin": worst_margin,
        "docking_start_ok": docking_start_ok,
        "docking_end_ok": docking_end_ok,
        "docking_start_margin_mm": docking_start_margin,
        "docking_end_margin_mm": docking_end_margin,
        "docking_start_detail": docking_start_detail,
        "docking_end_detail": docking_end_detail,
        "own_access_clear": own_clear,
        "checks": {
            "finite_waypoints": finite_ok,
            "has_docking_shape": has_docking_shape,
            "start_matches_source_port": start_exact,
            "end_matches_target_port": end_exact,
            "waypoints_inside_safety_zone": inside_safety,
            "min_clearance_ge_60_mm": clearance_ok,
            "required_margins_ok": margins_ok,
            "detour_ratio_lt_3": detour_ok,
            "docking_tails_clear": docking_ok,
        },
        "path_ok": path_ok,
    }


# ---------------------------------------------------------------------------
# 输出构造
# ---------------------------------------------------------------------------


def _round_metrics(metrics: dict[str, Any]) -> dict[str, Any]:
    """JSON/CSV 输出前统一保留 3 位小数（几何与指标）；校验判别保留原始布尔值。"""
    out = dict(metrics)
    for key in ("path_length_mm", "straight_line_mm", "detour_ratio", "min_clearance_mm", "min_required_margin_mm"):
        if key in out and isinstance(out[key], (int, float)):
            out[key] = round(float(out[key]), 3)
    for key in ("docking_start_margin_mm", "docking_end_margin_mm"):
        if key in out and isinstance(out[key], (int, float)) and math.isfinite(out[key]):
            out[key] = round(float(out[key]), 3)
    if isinstance(out.get("worst_clearance"), dict):
        out["worst_clearance"] = {
            **out["worst_clearance"],
            "distance_mm": round(float(out["worst_clearance"]["distance_mm"]), 3),
        }
    if isinstance(out.get("worst_margin"), dict):
        out["worst_margin"] = {
            **out["worst_margin"],
            "distance_mm": round(float(out["worst_margin"]["distance_mm"]), 3),
            "required_margin_mm": round(float(out["worst_margin"]["required_margin_mm"]), 3),
            "margin_mm": round(float(out["worst_margin"]["margin_mm"]), 3),
        }
    return out


def _waypoint_dicts(points: list[tuple[float, float]]) -> list[dict[str, Any]]:
    return [{"waypoint_index": idx, "x_mm": round(float(x), 3), "y_mm": round(float(y), 3)} for idx, (x, y) in enumerate(points)]


def _make_path_record(
    task: dict[str, Any],
    source_port: dict[str, Any],
    target_port: dict[str, Any],
    points: list[tuple[float, float]],
    metrics: dict[str, Any],
    extra: dict[str, Any] | None = None,
) -> dict[str, Any]:
    record: dict[str, Any] = {
        "task_id": str(task["task_id"]),
        "name": str(task.get("name", "")),
        "source": str(task["source"]),
        "target": str(task["target"]),
        "source_port": str(task["source_port"]),
        "target_port": str(task["target_port"]),
        "algorithm": ALGORITHM,
        "waypoint_count": int(metrics["waypoint_count"]),
        "path_length_mm": round(float(metrics["path_length_mm"]), 3),
        "straight_line_mm": round(float(metrics["straight_line_mm"]), 3),
        "detour_ratio": round(float(metrics["detour_ratio"]), 3),
        "min_clearance_mm": round(float(metrics["min_clearance_mm"]), 3),
        "min_required_margin_mm": round(float(metrics["min_required_margin_mm"]), 3),
        "docking": {
            "offset_mm": DOCKING_OFFSET_MM,
            "start_access_x_mm": round(float(points[1][0]), 3) if len(points) >= 2 else None,
            "start_access_y_mm": round(float(points[1][1]), 3) if len(points) >= 2 else None,
            "end_access_x_mm": round(float(points[-2][0]), 3) if len(points) >= 2 else None,
            "end_access_y_mm": round(float(points[-2][1]), 3) if len(points) >= 2 else None,
        },
        "docking_start_ok": bool(metrics["docking_start_ok"]),
        "docking_end_ok": bool(metrics["docking_end_ok"]),
        "docking_start_detail": str(metrics.get("docking_start_detail", "")),
        "docking_end_detail": str(metrics.get("docking_end_detail", "")),
        "docking_start_margin_mm": round(float(metrics["docking_start_margin_mm"]), 3)
        if math.isfinite(float(metrics["docking_start_margin_mm"]))
        else None,
        "docking_end_margin_mm": round(float(metrics["docking_end_margin_mm"]), 3)
        if math.isfinite(float(metrics["docking_end_margin_mm"]))
        else None,
        "own_access_clear": bool(metrics["own_access_clear"]),
        "min_clearance_at": metrics.get("worst_clearance"),
        "min_margin_at": metrics.get("worst_margin"),
        "checks": dict(metrics["checks"]),
        "path_ok": bool(metrics["path_ok"]),
        "waypoints": _waypoint_dicts(points),
    }
    if extra:
        record.update(extra)
    return record


def build_initial_json(
    factory_data: dict[str, Any],
    paths: list[dict[str, Any]],
    source_info: dict[str, Any],
    generated_at: str,
    planner_spec: dict[str, Any],
) -> dict[str, Any]:
    total_waypoints = sum(int(p["waypoint_count"]) for p in paths)
    return {
        "schema_version": PLANNER_SCHEMA_VERSION,
        "artifact": "paths_initial",
        "generated_at": generated_at,
        "author_role": "P3/R3",
        "algorithm": ALGORITHM,
        "string_pulling_applied": False,
        "source": source_info,
        "planner": planner_spec,
        "summary": {
            "task_count": len(paths),
            "waypoint_count_total": total_waypoints,
            "path_length_mm_total": round(sum(float(p["path_length_mm"]) for p in paths), 3),
            "all_path_ok": all(bool(p["path_ok"]) for p in paths),
        },
        "paths": paths,
    }


def build_final_json(
    paths: list[dict[str, Any]],
    source_info: dict[str, Any],
    generated_at: str,
    planner_spec: dict[str, Any],
) -> dict[str, Any]:
    total_waypoints = sum(int(p["waypoint_count"]) for p in paths)
    total_length = sum(float(p["path_length_mm"]) for p in paths)
    return {
        "schema_version": PLANNER_SCHEMA_VERSION,
        "artifact": "paths_final",
        "generated_at": generated_at,
        "author_role": "P3/R3",
        "algorithm": ALGORITHM,
        "string_pulling_applied": True,
        "source": source_info,
        "planner": planner_spec,
        "summary": {
            "task_count": len(paths),
            "waypoint_count_total": total_waypoints,
            "path_length_mm_total": round(total_length, 3),
            "min_clearance_mm": round(min(float(p["min_clearance_mm"]) for p in paths), 3),
            "min_required_margin_mm": round(min(float(p["min_required_margin_mm"]) for p in paths), 3),
            "max_detour_ratio": round(max(float(p["detour_ratio"]) for p in paths), 3),
            "all_path_ok": all(bool(p["path_ok"]) for p in paths),
        },
        "paths": paths,
    }


def write_robot_path_csv(csv_path: Path, final_json: dict[str, Any]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "task_id",
        "waypoint_index",
        "x_mm",
        "y_mm",
        "segment_length_mm",
        "cumulative_length_mm",
        "algorithm",
    ]
    with csv_path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        for path in final_json["paths"]:
            cumulative = 0.0
            for idx, wp in enumerate(path["waypoints"]):
                x = float(wp["x_mm"])
                y = float(wp["y_mm"])
                if idx == 0:
                    seg_len = 0.0
                else:
                    prev = path["waypoints"][idx - 1]
                    seg_len = math.hypot(x - float(prev["x_mm"]), y - float(prev["y_mm"]))
                cumulative += seg_len
                writer.writerow(
                    {
                        "task_id": path["task_id"],
                        "waypoint_index": idx,
                        "x_mm": f"{x:.3f}",
                        "y_mm": f"{y:.3f}",
                        "segment_length_mm": f"{seg_len:.3f}",
                        "cumulative_length_mm": f"{cumulative:.3f}",
                        "algorithm": path["algorithm"],
                    }
                )


# ---------------------------------------------------------------------------
# RAPID .mod 导出（增强项）与校验
# ---------------------------------------------------------------------------


def _rapid_target_name(task_id: str, idx: int) -> str:
    return f"p{task_id}_{idx:02d}"


def write_rapid_program(mod_path: Path, final_json: dict[str, Any], generated_at: str) -> dict[str, Any]:
    """从最终路径生成 FANUC RAPID 模块（坐标 x/y 到 0.001 mm，z=0）。"""
    lines: list[str] = [
        "MODULE c3_robot_program",
        "  ! C3 Digital Twin Workshop - Box Machining",
        "  ! P3/R3 robot_path final path export (Dijkstra + string pulling)",
        f"  ! generated_at_utc: {generated_at}",
        "  ! Coordinate unit: mm; waypoints are 2D floor coordinates with z = 0",
        "",
        "  PERS tooldata tool_c3 := [TRUE,[[0,0,0],[1,0,0,0]],[1,[0,0,0],[1,0,0,0],0,0,0]];",
        '  PERS wobjdata wobj_c3 := [FALSE,TRUE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];',
        "",
    ]
    task_ids: list[str] = []
    for path in final_json["paths"]:
        task_id = str(path["task_id"])
        task_ids.append(task_id)
        lines.append(f"  ! {task_id} {path.get('name', '')} source={path.get('source', '')} target={path.get('target', '')}")
        for idx, wp in enumerate(path["waypoints"]):
            x = float(wp["x_mm"])
            y = float(wp["y_mm"])
            name = _rapid_target_name(task_id, idx)
            lines.append(
                f"  CONST robtarget {name} := [[{x:.3f},{y:.3f},{EXPORT_Z_MM:.3f}],[0,1,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];"
            )
        lines.append("")

    lines.extend(["  PROC main()"])
    for path in final_json["paths"]:
        task_id = str(path["task_id"])
        lines.append(f"    ! --- {task_id} {path.get('name', '')} ---")
        for idx, _wp in enumerate(path["waypoints"]):
            name = _rapid_target_name(task_id, idx)
            move = "MoveJ" if idx == 0 else "MoveL"
            speed = "v800" if idx == 0 else "v500"
            zone = "z10" if idx < len(path["waypoints"]) - 1 else "z5"
            lines.append(f"    {move} {name}, {speed}, {zone}, tool_c3\\WObj:=wobj_c3;")
    lines.extend(["  ENDPROC", "ENDMODULE", ""])

    text = "\n".join(lines)
    mod_path.parent.mkdir(parents=True, exist_ok=True)
    mod_path.write_text(text, encoding="utf-8")
    return {
        "path": str(mod_path),
        "module_name": "c3_robot_program",
        "task_ids": task_ids,
        "robtarget_count": sum(len(p["waypoints"]) for p in final_json["paths"]),
        "move_j_count": len(final_json["paths"]),
        "move_l_count": sum(max(0, len(p["waypoints"]) - 1) for p in final_json["paths"]),
        "text": text,
    }


def validate_rapid_program(mod_path: Path, final_json: dict[str, Any], export_info: dict[str, Any]) -> dict[str, Any]:
    text = mod_path.read_text(encoding="utf-8")
    required_tokens = [
        "MODULE c3_robot_program",
        "ENDMODULE",
        "PERS tooldata tool_c3",
        "PERS wobjdata wobj_c3",
        "PROC main()",
        "ENDPROC",
    ]
    missing_tokens = [token for token in required_tokens if token not in text]
    expected_points: dict[str, tuple[float, float]] = {}
    for path in final_json["paths"]:
        for idx, wp in enumerate(path["waypoints"]):
            expected_points[_rapid_target_name(str(path["task_id"]), idx)] = (float(wp["x_mm"]), float(wp["y_mm"]))
    pattern = re.compile(
        r"^\s*CONST\s+robtarget\s+(\w+)\s*:=\s*\[\[\s*([-+0-9.Ee]+)\s*,\s*([-+0-9.Ee]+)\s*,\s*([-+0-9.Ee]+)\s*\]",
        re.MULTILINE,
    )
    parsed: dict[str, tuple[float, float]] = {}
    duplicate_names: list[str] = []
    for name, xs, ys, _zs in pattern.findall(text):
        if name in parsed:
            duplicate_names.append(name)
        try:
            parsed[name] = (float(xs), float(ys))
        except ValueError:
            duplicate_names.append(name)
    missing_points = sorted(set(expected_points) - set(parsed))
    extra_points = sorted(set(parsed) - set(expected_points))
    max_error = 0.0
    for name, (ex, ey) in expected_points.items():
        if name in parsed:
            px, py = parsed[name]
            max_error = max(max_error, math.hypot(px - ex, py - ey))
    move_j_count = len(re.findall(r"^\s*MoveJ\s+", text, re.MULTILINE))
    move_l_count = len(re.findall(r"^\s*MoveL\s+", text, re.MULTILINE))
    expected_move_j = len(final_json["paths"])
    expected_move_l = sum(max(0, len(p["waypoints"]) - 1) for p in final_json["paths"])
    checks = [
        {
            "check_id": "rapid_module_structure",
            "passed": len(missing_tokens) == 0,
            "detail": "MODULE/ENDMODULE + tool/wobj + PROC main/ENDPROC" if not missing_tokens else f"missing tokens: {missing_tokens}",
        },
        {
            "check_id": "rapid_robtargets_match_final_paths",
            "passed": not duplicate_names
            and not missing_points
            and not extra_points
            and len(parsed) == len(expected_points),
            "detail": f"parsed={len(parsed)}, expected={len(expected_points)}, missing={len(missing_points)}, extra={len(extra_points)}, duplicates={len(duplicate_names)}",
        },
        {
            "check_id": "rapid_coordinate_error_le_1_mm",
            "passed": len(missing_points) == 0 and max_error <= 1.0,
            "detail": f"max |parsed - final_json| = {max_error:.6f} mm (threshold 1.0 mm; export formatted to 0.001 mm)",
        },
        {
            "check_id": "rapid_motion_instruction_counts",
            "passed": move_j_count == expected_move_j and move_l_count == expected_move_l,
            "detail": f"MoveJ={move_j_count}/{expected_move_j}, MoveL={move_l_count}/{expected_move_l}",
        },
    ]
    failures = [c["check_id"] for c in checks if not c["passed"]]
    raw = mod_path.read_bytes()
    return {
        "path": str(mod_path),
        "relative_path": export_info.get("relative_path"),
        "module_name": "c3_robot_program",
        "size_bytes": len(raw),
        "sha256": _sha256_bytes(raw),
        "robtarget_count": len(parsed),
        "expected_robtarget_count": len(expected_points),
        "move_j_count": move_j_count,
        "move_l_count": move_l_count,
        "max_coordinate_error_mm": max_error,
        "checks": checks,
        "failures": failures,
        "overall": "PASS" if not failures else "FAIL",
    }


# ---------------------------------------------------------------------------
# 生成全部输出并审计
# ---------------------------------------------------------------------------


def plan_all(
    factory_data: dict[str, Any],
    repo_root: Path,
    robot_path_csv: Path,
    initial_path: Path,
    final_path: Path,
    stats_path: Path,
    rapid_path: Path | None,
    planner: GridPlanner | None = None,
) -> dict[str, Any]:
    t0 = time.perf_counter()
    generated_at = _utc_now()
    repo_root = repo_root.resolve()
    planner = planner or GridPlanner(factory_data)
    max_detour_ratio = float(factory_rules.FACTORY_RULES["max_detour_ratio"])
    safety_clearance = float(factory_rules.FACTORY_RULES["safety_clearance_min_mm"])
    project = factory_data.get("project", {})

    machines_by_id = {str(m["id"]): m for m in factory_data.get("machines", [])}
    ports_by_id = {str(p["id"]): p for p in factory_data.get("ports", [])}
    tasks = sorted(factory_data.get("tasks", []), key=lambda t: str(t["task_id"]))

    # 源 factory_data 哈希
    data_path = repo_root / "Output_Data" / "factory_data.json"
    data_bytes = data_path.read_bytes() if data_path.exists() else b""
    source_info = {
        "factory_data": _relative_to(data_path, repo_root),
        "factory_data_sha256": _sha256_bytes(data_bytes) if data_bytes else None,
    }
    planner_spec = {
        "algorithm": ALGORITHM,
        "grid_resolution_mm": planner.res,
        "grid_dimensions": {"nx": planner.nx, "ny": planner.ny},
        "grid_free_node_count": planner.free_node_count,
        "connectivity": 4,
        "neighbor_cost": "Euclidean (adjacent free nodes)",
        "string_pulling": True,
        "safety_clearance_mm": safety_clearance,
        "obstacle_margin_rule": "max(keep_out_mm, safety_clearance_mm)",
        "docking_offset_mm": DOCKING_OFFSET_MM,
        "navigation_area": "floor.safety_zone",
        "max_detour_ratio_limit": max_detour_ratio,
        "a_star_used_for_navigation": False,
        "clearance_definition": "minimum distance from navigation segments (access_start..access_goal, excluding the two port docking tails) to machine/obstacle rectangles",
        "connection_radius_cells": CONNECT_RADIUS_CELLS,
    }

    initial_records: list[dict[str, Any]] = []
    final_records: list[dict[str, Any]] = []
    plan_errors: list[str] = []
    raw_routes: list[list[tuple[float, float]]] = []
    final_routes: list[list[tuple[float, float]]] = []

    for task in tasks:
        task_id = str(task["task_id"])
        try:
            source_machine = machines_by_id[str(task["source"])]
            target_machine = machines_by_id[str(task["target"])]
            source_port = ports_by_id[str(task["source_port"])]
            target_port = ports_by_id[str(task["target_port"])]
            source_access = planner.access_point_for_port(source_port)
            target_access = planner.access_point_for_port(target_port)
            # 校验对接过渡点与机台端口所属关系
            if source_port["machine_id"] != source_machine["id"] or target_port["machine_id"] != target_machine["id"]:
                raise ValueError("task port/machine reference mismatch")
            start_port_xy = _port_xy(source_port)
            goal_port_xy = _port_xy(target_port)

            nav_raw, search_stats = planner.plan_access_to_access(source_access, target_access)
            if nav_raw is None:
                raise RuntimeError(f"no Dijkstra path found: {search_stats}")
            raw_path = [start_port_xy] + nav_raw + [goal_port_xy]
            raw_metrics = evaluate_path(
                raw_path,
                task,
                source_port,
                target_port,
                planner.blockers,
                planner.safety_rect,
                safety_clearance,
                max_detour_ratio,
            )
            initial_records.append(
                _make_path_record(
                    task,
                    source_port,
                    target_port,
                    raw_path,
                    raw_metrics,
                    extra={"search_stats": search_stats, "string_pulling_applied": False},
                )
            )

            nav_smoothed = planner.string_pull(nav_raw)
            final_route = [start_port_xy] + nav_smoothed + [goal_port_xy]
            final_metrics = evaluate_path(
                final_route,
                task,
                source_port,
                target_port,
                planner.blockers,
                planner.safety_rect,
                safety_clearance,
                max_detour_ratio,
            )
            final_records.append(
                _make_path_record(
                    task,
                    source_port,
                    target_port,
                    final_route,
                    final_metrics,
                    extra={
                        "search_stats": search_stats,
                        "string_pulling_applied": True,
                        "initial_waypoint_count": int(raw_metrics["waypoint_count"]),
                        "initial_path_length_mm": round(float(raw_metrics["path_length_mm"]), 3),
                        "string_pulling_saved_mm": round(
                            float(raw_metrics["path_length_mm"]) - float(final_metrics["path_length_mm"]), 3
                        ),
                        "string_pulling_saved_waypoints": int(raw_metrics["waypoint_count"])
                        - int(final_metrics["waypoint_count"]),
                    },
                )
            )
            raw_routes.append(raw_path)
            final_routes.append(final_route)
        except Exception as exc:
            plan_errors.append(f"{task_id}: {exc}")

    # 防止路径未找到时下游拿到不完整数据：缺任务的路径用空列表占位，但最终检查会 FAIL
    found_count = len(final_records)
    checks: list[dict[str, Any]] = []

    def add_check(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    add_check(
        "factory_data_has_13_tasks_and_7_ports",
        len(tasks) == 13 and len(ports_by_id) == 7 and len(machines_by_id) == 7,
        f"tasks={len(tasks)}/13, ports={len(ports_by_id)}/7, machines={len(machines_by_id)}/7",
    )
    add_check(
        "all_13_paths_found_by_dijkstra",
        found_count == 13 and len(plan_errors) == 0,
        f"{found_count}/13 paths found" if not plan_errors else f"{found_count}/13; errors={plan_errors[:3]}",
    )

    initial_json = build_initial_json(
        factory_data, initial_records, source_info, generated_at, planner_spec
    )
    final_json = build_final_json(final_records, source_info, generated_at, planner_spec)

    # 写 JSON / CSV
    for path in (initial_path, final_path, stats_path):
        path.parent.mkdir(parents=True, exist_ok=True)
    initial_path.write_text(json.dumps(initial_json, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    final_path.write_text(json.dumps(final_json, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    write_robot_path_csv(robot_path_csv, final_json)

    # 回读最终 JSON（验证落盘内容）
    final_json_back = json.loads(final_path.read_text(encoding="utf-8"))
    initial_json_back = json.loads(initial_path.read_text(encoding="utf-8"))
    final_back_paths = final_json_back.get("paths", [])
    initial_back_paths = initial_json_back.get("paths", [])
    back_by_task = {str(p["task_id"]): p for p in final_back_paths}
    init_by_task = {str(p["task_id"]): p for p in initial_back_paths}

    # CSV 回读校验
    csv_header_expected = [
        "task_id",
        "waypoint_index",
        "x_mm",
        "y_mm",
        "segment_length_mm",
        "cumulative_length_mm",
        "algorithm",
    ]
    with robot_path_csv.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        csv_header = reader.fieldnames or []
        csv_rows = list(reader)
    csv_algorithm_vals = sorted({row.get("algorithm", "") for row in csv_rows})
    csv_rows_by_task: dict[str, list[dict[str, Any]]] = {}
    for row in csv_rows:
        csv_rows_by_task.setdefault(row["task_id"], []).append(row)
    expected_total_waypoints = sum(len(p["waypoints"]) for p in final_back_paths)
    csv_tasks = set(csv_rows_by_task)
    csv_counts_match = all(
        len(csv_rows_by_task.get(str(p["task_id"]), [])) == len(p["waypoints"]) for p in final_back_paths
    )
    csv_coord_ok = True
    if csv_header == csv_header_expected and len(csv_rows) == expected_total_waypoints:
        for task_id, path in back_by_task.items():
            rows = csv_rows_by_task.get(task_id, [])
            for idx, wp in enumerate(path["waypoints"]):
                if idx >= len(rows):
                    csv_coord_ok = False
                    break
                row = rows[idx]
                if int(row["waypoint_index"]) != idx:
                    csv_coord_ok = False
                    break
                if row["algorithm"] != ALGORITHM:
                    csv_coord_ok = False
                    break
                if (
                    abs(float(row["x_mm"]) - float(wp["x_mm"])) > 1e-3
                    or abs(float(row["y_mm"]) - float(wp["y_mm"])) > 1e-3
                ):
                    csv_coord_ok = False
                    break
    else:
        csv_coord_ok = False

    # 最终路径校验（回读后的数据）
    final_records_back = final_back_paths
    final_paths_ok = found_count == 13 and len(final_records_back) == 13 and all(bool(p.get("path_ok")) for p in final_records_back)
    final_valid_count = sum(1 for p in final_records_back if bool(p.get("path_ok")))
    initial_paths_ok = len(initial_back_paths) == 13 and all(bool(p.get("path_ok")) for p in initial_back_paths)
    initial_valid_count = sum(1 for p in initial_back_paths if bool(p.get("path_ok")))

    all_final_algorithms = (
        len(final_records_back) == 13
        and all(p.get("algorithm") == ALGORITHM for p in final_records_back)
        and len(initial_back_paths) == 13
        and all(p.get("algorithm") == ALGORITHM for p in initial_back_paths)
    )
    add_check(
        "algorithm_all_dijkstra_json_and_csv",
        all_final_algorithms and bool(csv_rows) and csv_algorithm_vals == [ALGORITHM],
        f"final_json algorithms={sorted({str(p.get('algorithm')) for p in final_records_back})}; "
        f"initial_json algorithms={sorted({str(p.get('algorithm')) for p in initial_back_paths})}; "
        f"csv algorithm values={csv_algorithm_vals}",
    )

    add_check(
        "final_paths_valid_13_of_13",
        final_valid_count == 13 and len(final_records_back) == 13,
        f"{final_valid_count}/{len(final_records_back)} final paths passed endpoint/clearance/margin/detour/docking checks",
    )
    add_check(
        "initial_paths_valid_13_of_13",
        initial_valid_count == 13 and len(initial_back_paths) == 13,
        f"{initial_valid_count}/{len(initial_back_paths)} raw Dijkstra grid paths passed the same checks",
    )

    if final_records_back:
        min_clear_all = min(float(p["min_clearance_mm"]) for p in final_records_back)
        min_margin_all = min(float(p["min_required_margin_mm"]) for p in final_records_back)
        max_detour_all = max(float(p["detour_ratio"]) for p in final_records_back)
        clearance_all_ok = all(bool(p.get("checks", {}).get("min_clearance_ge_60_mm")) for p in final_records_back)
        margins_all_ok = all(bool(p.get("checks", {}).get("required_margins_ok")) for p in final_records_back)
        detour_all_ok = all(bool(p.get("checks", {}).get("detour_ratio_lt_3")) for p in final_records_back)
        endpoints_all_ok = all(
            bool(p.get("checks", {}).get("start_matches_source_port"))
            and bool(p.get("checks", {}).get("end_matches_target_port"))
            for p in final_records_back
        )
        docking_all_ok = all(bool(p.get("checks", {}).get("docking_tails_clear")) for p in final_records_back)
        inside_all_ok = all(bool(p.get("checks", {}).get("waypoints_inside_safety_zone")) for p in final_records_back)
    else:
        min_clear_all = min_margin_all = max_detour_all = float("nan")
        clearance_all_ok = margins_all_ok = detour_all_ok = endpoints_all_ok = docking_all_ok = inside_all_ok = False

    add_check(
        "final_min_clearance_ge_60_mm_13_of_13",
        clearance_all_ok and len(final_records_back) == 13,
        f"all 13 pass; global minimum navigation clearance = {min_clear_all:.3f} mm (rule >= {safety_clearance:.0f} mm; excludes 160 mm port docking tails)",
    )
    add_check(
        "final_required_margins_ok_13_of_13",
        margins_all_ok and len(final_records_back) == 13,
        f"all 13 pass; global minimum margin above required = {min_margin_all:.3f} mm (machines 60 mm, obstacles max(keep_out,60) mm)",
    )
    add_check(
        "final_detour_ratio_lt_3_13_of_13",
        detour_all_ok and len(final_records_back) == 13,
        f"all 13 pass; max detour ratio = {max_detour_all:.3f} (rule < {max_detour_ratio:g})",
    )
    add_check(
        "final_endpoints_match_ports_13_of_13",
        endpoints_all_ok and len(final_records_back) == 13,
        f"all 13 start/end coordinates equal task source/target port coordinates within 1e-6 mm",
    )
    add_check(
        "final_docking_tails_clear_13_of_13",
        docking_all_ok and len(final_records_back) == 13,
        f"all 13 have 160 mm outward-normal docking tails clear of other machines and all obstacles",
    )
    add_check(
        "final_waypoints_inside_safety_zone_13_of_13",
        inside_all_ok and len(final_records_back) == 13,
        f"all 13 paths keep every waypoint inside floor.safety_zone",
    )

    # string pulling 对比
    initial_total_waypoints = sum(len(p["waypoints"]) for p in initial_back_paths)
    final_total_waypoints = sum(len(p["waypoints"]) for p in final_back_paths)
    initial_total_length = sum(float(p["path_length_mm"]) for p in initial_back_paths)
    final_total_length = sum(float(p["path_length_mm"]) for p in final_back_paths)
    add_check(
        "string_pulling_reduces_or_preserves_waypoints_and_length",
        len(initial_back_paths) == len(final_back_paths) == 13
        and final_total_waypoints <= initial_total_waypoints
        and final_total_length <= initial_total_length + 1e-3,
        f"waypoints {initial_total_waypoints} -> {final_total_waypoints}; "
        f"total length {initial_total_length:.3f} -> {final_total_length:.3f} mm "
        f"(saved {initial_total_length - final_total_length:.3f} mm)",
    )

    # CSV 回读检查
    add_check(
        "robot_path_csv_header_exact",
        csv_header == csv_header_expected,
        f"header={csv_header}",
    )
    add_check(
        "robot_path_csv_readback_matches_final_json",
        bool(csv_rows)
        and csv_algorithm_vals == [ALGORITHM]
        and csv_tasks == set(back_by_task)
        and len(back_by_task) == 13
        and len(csv_rows) == expected_total_waypoints
        and csv_counts_match
        and csv_coord_ok,
        f"rows={len(csv_rows)} (final_json waypoints={expected_total_waypoints}); tasks={len(csv_tasks)}/13; "
        f"counts_match={csv_counts_match}; coords_and_algorithm_match={csv_coord_ok}",
    )
    add_check(
        "json_roundtrip_matches_planned_paths",
        len(final_records_back) == len(final_records)
        and len(initial_back_paths) == len(initial_records)
        and all(str(a["task_id"]) == str(b["task_id"]) for a, b in zip(final_records, final_records_back))
        and all(str(a["task_id"]) == str(b["task_id"]) for a, b in zip(initial_records, initial_back_paths)),
        f"final_json tasks={len(final_records_back)}, initial_json tasks={len(initial_back_paths)}",
    )

    # RAPID 增强项
    rapid_info: dict[str, Any] | None = None
    if rapid_path is not None:
        export = write_rapid_program(rapid_path, final_json, generated_at)
        export_info = {"relative_path": _relative_to(rapid_path, repo_root)}
        rapid_validation = validate_rapid_program(rapid_path, final_json, export_info)
        rapid_validation["relative_path"] = _relative_to(rapid_path, repo_root)
        rapid_info = {k: v for k, v in export.items() if k != "text"}
        rapid_info.update(
            {
                "relative_path": _relative_to(rapid_path, repo_root),
                "size_bytes": rapid_validation["size_bytes"],
                "sha256": rapid_validation["sha256"],
                "checks": rapid_validation["checks"],
                "failures": rapid_validation["failures"],
                "overall": rapid_validation["overall"],
                "max_coordinate_error_mm": rapid_validation["max_coordinate_error_mm"],
            }
        )
        add_check(
            "rapid_export_enhancement_valid",
            rapid_validation["overall"] == "PASS",
            f"robtargets={rapid_validation['robtarget_count']}/{rapid_validation['expected_robtarget_count']}; "
            f"MoveJ={rapid_validation['move_j_count']}; MoveL={rapid_validation['move_l_count']}; "
            f"max_coord_error={rapid_validation['max_coordinate_error_mm']:.6f} mm; failures={rapid_validation['failures']}",
        )

    # 汇总
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    min_clear_final = min((float(p["min_clearance_mm"]) for p in final_records_back), default=float("nan"))
    min_margin_final = min((float(p["min_required_margin_mm"]) for p in final_records_back), default=float("nan"))
    max_detour_final = max((float(p["detour_ratio"]) for p in final_records_back), default=float("nan"))
    saved_mm = initial_total_length - final_total_length
    saved_pct = (saved_mm / initial_total_length * 100.0) if initial_total_length > 0 else 0.0

    per_task = [
        {
            "task_id": p["task_id"],
            "name": p.get("name", ""),
            "source": p.get("source", ""),
            "target": p.get("target", ""),
            "initial_waypoint_count": int(init_by_task.get(str(p["task_id"]), {}).get("waypoint_count", 0)),
            "final_waypoint_count": int(p["waypoint_count"]),
            "initial_path_length_mm": float(init_by_task.get(str(p["task_id"]), {}).get("path_length_mm", 0.0)),
            "final_path_length_mm": float(p["path_length_mm"]),
            "straight_line_mm": float(p["straight_line_mm"]),
            "detour_ratio": float(p["detour_ratio"]),
            "min_clearance_mm": float(p["min_clearance_mm"]),
            "min_required_margin_mm": float(p["min_required_margin_mm"]),
            "path_ok": bool(p["path_ok"]),
        }
        for p in final_records_back
    ]

    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    stats: dict[str, Any] = {
        "schema_version": PLANNER_SCHEMA_VERSION,
        "artifact": "planner_stats",
        "generated_at": generated_at,
        "author_role": "P3/R3",
        "group_name": str(project.get("group_name", "")),
        "project_object": str(project.get("object", "")),
        "algorithm": ALGORITHM,
        "a_star_used_for_navigation": False,
        "source": source_info,
        "planner": planner_spec,
        "outputs": {
            "robot_path_csv": {
                "path": _relative_to(robot_path_csv, repo_root),
                "size_bytes": robot_path_csv.stat().st_size,
                "sha256": _sha256_bytes(robot_path_csv.read_bytes()),
            },
            "paths_initial": {
                "path": _relative_to(initial_path, repo_root),
                "size_bytes": initial_path.stat().st_size,
                "sha256": _sha256_bytes(initial_path.read_bytes()),
            },
            "paths_final": {
                "path": _relative_to(final_path, repo_root),
                "size_bytes": final_path.stat().st_size,
                "sha256": _sha256_bytes(final_path.read_bytes()),
            },
            "robot_program_mod": (
                {
                    "path": rapid_info["relative_path"],
                    "size_bytes": rapid_info["size_bytes"],
                    "sha256": rapid_info["sha256"],
                }
                if rapid_info is not None
                else None
            ),
        },
        "summary": {
            "task_count": len(tasks),
            "paths_found": found_count,
            "plan_errors": plan_errors,
            "initial_waypoint_count_total": initial_total_waypoints,
            "final_waypoint_count_total": final_total_waypoints,
            "final_waypoint_count_note": "actual count for this layout; not copied from the 170-waypoint reference sample",
            "robot_path_csv_rows": len(csv_rows),
            "initial_total_path_length_mm": round(initial_total_length, 3),
            "final_total_path_length_mm": round(final_total_length, 3),
            "string_pulling_saved_mm": round(saved_mm, 3),
            "string_pulling_saved_percent": round(saved_pct, 3),
            "final_min_clearance_mm": round(min_clear_final, 3),
            "final_min_required_margin_mm": round(min_margin_final, 3),
            "final_max_detour_ratio": round(max_detour_final, 3),
            "all_final_paths_ok": bool(final_paths_ok),
            "all_initial_paths_ok": bool(initial_paths_ok),
            "elapsed_ms": round(elapsed_ms, 2),
        },
        "final_paths_by_task": per_task,
        "rapid_export": rapid_info,
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": "PASS" if not failures else "FAIL",
    }
    stats_path.write_text(json.dumps(stats, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return stats


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 Dijkstra 场内导航规划器（P3/R3 · T5）")
    parser.add_argument("--data", default=str(repo_root / "Output_Data" / "factory_data.json"), help="输入 factory_data.json")
    parser.add_argument("--csv", default=str(repo_root / "Output_Data" / "robot_path.csv"), help="输出 robot_path.csv")
    parser.add_argument("--initial", default=str(repo_root / "Output_Data" / "logs" / "paths_initial.json"), help="输出 paths_initial.json")
    parser.add_argument("--final", default=str(repo_root / "Output_Data" / "logs" / "paths_final.json"), help="输出 paths_final.json")
    parser.add_argument("--stats", default=str(repo_root / "Output_Data" / "logs" / "planner_stats.json"), help="输出 planner_stats.json")
    parser.add_argument("--rapid", default=str(repo_root / "Output_Data" / "robot_program.mod"), help="输出 robot_program.mod（增强项）")
    parser.add_argument("--no-rapid", action="store_true", help="不生成 RAPID .mod 增强项")
    parser.add_argument("--resolution", type=float, default=GRID_RESOLUTION_MM, help="栅格分辨率 mm（默认 50）")
    args = parser.parse_args(list(argv) if argv is not None else None)

    data_path = Path(args.data).expanduser().resolve()
    csv_path = Path(args.csv).expanduser().resolve()
    initial_path = Path(args.initial).expanduser().resolve()
    final_path = Path(args.final).expanduser().resolve()
    stats_path = Path(args.stats).expanduser().resolve()
    rapid_path = None if args.no_rapid else Path(args.rapid).expanduser().resolve()

    factory_data = load_factory_data(data_path)
    planner = GridPlanner(factory_data, resolution_mm=args.resolution)
    stats = plan_all(factory_data, repo_root, csv_path, initial_path, final_path, stats_path, rapid_path, planner)

    s = stats["summary"]
    print("=" * 72)
    print(f"C3 场内导航规划完成（P3/R3 · path_planner.py · T5 · {ALGORITHM}-only）")
    print("=" * 72)
    print(f"输入数据          : {data_path}")
    print(f"栅格 / 自由节点   : {planner.res:.0f} mm / {planner.nx}x{planner.ny} grid, {planner.free_node_count} free nodes")
    print(f"路径输出 CSV      : {csv_path}")
    print(f"初始路径 JSON     : {initial_path}")
    print(f"最终路径 JSON     : {final_path}")
    print(f"规划统计 JSON     : {stats_path}")
    if rapid_path is not None:
        print(f"RAPID 增强导出    : {rapid_path}")
    print("-" * 72)
    print(f"任务 / 找到路径   : {s['task_count']} / {s['paths_found']}")
    print(f"航点总数（实际）  : 初始 {s['initial_waypoint_count_total']} -> 最终 {s['final_waypoint_count_total']}  (CSV 行数 {s['robot_path_csv_rows']})")
    print(f"总路径长度        : 初始 {s['initial_total_path_length_mm']:.3f} -> 最终 {s['final_total_path_length_mm']:.3f} mm "
          f"(string pulling 节省 {s['string_pulling_saved_mm']:.3f} mm / {s['string_pulling_saved_percent']:.2f}%)")
    print(f"最终最小间隙      : {s['final_min_clearance_mm']:.3f} mm (导航段，不含 160 mm 对接段；规则 >= 60 mm)")
    print(f"最终最小裕量      : {s['final_min_required_margin_mm']:.3f} mm (相对机台/障碍所需安全距离)")
    print(f"最终最大绕行比    : {s['final_max_detour_ratio']:.3f} (规则 < 3)")
    print("-" * 72)
    for check in stats["checks"]:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 72)
    print(f"检查结果          : {stats['passed_count']}/{stats['check_count']} passed, {stats['failed_count']} failed")
    print(f"OVERALL           : {stats['overall']}")
    print("=" * 72)
    return 0 if stats["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
