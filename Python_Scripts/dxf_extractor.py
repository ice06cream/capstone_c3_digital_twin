#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— DXF/XDATA 提取器（P2/R2，T4）

输入：CAD_Models/factory_layout.dxf（P1/R1 生成的 1:1 布局，AppID = C3_FACTORY）
输出：
1. Output_Data/factory_data.json     —— 下游 P3/P4/P5 统一读取的工厂数据
2. Output_Data/logs/extraction_audit.json —— 提取/空间关联审计（真实通过/失败数）

做法：
- 用 ezdxf 重新读 DXF，逐实体读取 C3_FACTORY XDATA；
  XDATA 是 JSON 按 200 字符拆成的若干 (1000, "J|...")，拼接后 json.loads。
- 不 import layout_generator 的常量（不抄源数据），只以 DXF 里的 XDATA 为准；
  工厂规则与阈值只从 factory_rules.py 取（单一来源）。
- 同时核对 DXF 实体几何（矩形/圆/线）与 XDATA 字段是否一致，并做：
  * 7 机 / 7 装载口 / 21 传感器 / 7 障碍 / 13 任务 / 3 通道 计数
  * 21/21 传感器-机台关联（点在机台矩形内 + 每机 3 类齐全）
  * 21/21 阈值与 factory_rules 单一来源一致
  * 13/13 任务-装载口-机台引用一致，prerequisites 合法且无环
  * 机台/障碍在车间内、机台不重叠且净距 >= 规则值、障碍 keep-out 不压机台
- 全部检查都写进审计 JSON，终端逐项打印 PASS/FAIL；overall 为 FAIL 时退出码 1。

运行：
    py -3.12 Python_Scripts/dxf_extractor.py
    py -3.12 Python_Scripts/dxf_extractor.py --dxf ... --output ... --audit ...
"""

from __future__ import annotations

import sys

# 避免在仓库里生成 __pycache__（导入同目录模块前设置）
sys.dont_write_bytecode = True

import argparse
import hashlib
import json
import math
from collections import deque
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

import ezdxf

# 允许从任意工作目录运行：把脚本所在目录加入 sys.path 再 import 同目录模块
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import factory_rules  # noqa: E402
from domain_model import (  # noqa: E402
    Aisle,
    FactoryData,
    Floor,
    Machine,
    Obstacle,
    Port,
    Rect,
    SafetyZone,
    Sensor,
    Task,
    check_keys_lower_snake_case,
)

XDATA_APP_ID = "C3_FACTORY"
XDATA_PREFIX = "J|"
EXTRACTOR_VERSION = "v1.0"
AUDIT_SCHEMA_VERSION = "v1.0"

KIND_ORDER = ["floor", "safety_zone", "aisle", "machine", "port", "sensor", "obstacle", "task", "label"]
CORE_KINDS = ["floor", "safety_zone", "aisle", "machine", "port", "sensor", "obstacle", "task"]
EXPECTED_COUNTS: dict[str, int] = {
    "floor": 1,
    "safety_zone": 1,
    "aisle": 3,
    "machine": int(factory_rules.FACTORY_RULES["expected_machine_count"]),
    "port": int(factory_rules.FACTORY_RULES["expected_port_count"]),
    "sensor": int(factory_rules.FACTORY_RULES["expected_sensor_count"]),
    "obstacle": int(factory_rules.FACTORY_RULES["expected_obstacle_count"]),
    "task": int(factory_rules.FACTORY_RULES["expected_task_count"]),
}
EXPECTED_LABEL_COUNT = 7 + int(factory_rules.FACTORY_RULES["expected_task_count"])  # 7 机台 + 13 任务

# 传感器类型顺序（用于稳定排序）
_SENSOR_TYPE_ORDER = {name: idx for idx, name in enumerate(factory_rules.SENSOR_TYPES)}


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _relative_to(path: Path, root: Path) -> str:
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except Exception:
        # 不同盘符等情况退化为文件名，仍保证不泄露个人目录
        return path.name


def _close(a: float, b: float, eps: float = 1e-6) -> bool:
    return abs(float(a) - float(b)) <= eps


def decode_xdata(entity: Any, app_id: str = XDATA_APP_ID) -> dict[str, Any] | None:
    """
    从单个 DXF 实体的 XDATA 还原 JSON 字典。
    - 没有该 AppID 或没有任何 J| 分块：返回 None
    - JSON 解析失败：返回 None（调用方统计 invalid_json）
    注意：ezdxf 1.4+ 的 get_xdata 返回 DXFTag(code, value)，旧版可能是 (code, value)。
    """
    try:
        tags = entity.get_xdata(app_id)
    except Exception:
        return None
    chunks: list[str] = []
    for tag in tags:
        if hasattr(tag, "code"):
            code, value = tag.code, tag.value
        else:
            code, value = tag[0], tag[1]
        if code == 1000 and isinstance(value, str) and value.startswith(XDATA_PREFIX):
            chunks.append(value[len(XDATA_PREFIX) :])
    if not chunks:
        return None
    try:
        payload = json.loads("".join(chunks))
    except Exception:
        return None
    return payload if isinstance(payload, dict) else None


def _lwpolyline_bbox(entity: Any) -> dict[str, float] | None:
    if entity.dxftype() != "LWPOLYLINE" or not bool(entity.closed):
        return None
    points = [(float(p[0]), float(p[1])) for p in entity.get_points("xy")]
    if len(points) < 4:
        return None
    return {
        "x_min": min(p[0] for p in points),
        "y_min": min(p[1] for p in points),
        "x_max": max(p[0] for p in points),
        "y_max": max(p[1] for p in points),
    }


def _rect_equal(a: dict[str, float], b: dict[str, float], eps: float = 1e-6) -> bool:
    try:
        return all(_close(a[k], b[k], eps) for k in ("x_min", "y_min", "x_max", "y_max"))
    except (KeyError, TypeError, ValueError):
        return False


def _polyline_matches_payload(entity: Any, payload: dict[str, Any]) -> bool:
    box = _lwpolyline_bbox(entity)
    if box is None:
        return False
    if not all(k in payload for k in ("x_min", "y_min", "x_max", "y_max")):
        return False
    expected = {
        "x_min": float(payload["x_min"]),
        "y_min": float(payload["y_min"]),
        "x_max": float(payload["x_max"]),
        "y_max": float(payload["y_max"]),
    }
    return _rect_equal(box, expected)


def _circle_matches_payload(entity: Any, payload: dict[str, Any], x_key: str, y_key: str, r_key: str) -> bool:
    if entity.dxftype() != "CIRCLE":
        return False
    if not all(k in payload for k in (x_key, y_key, r_key)):
        return False
    center = entity.dxf.center
    try:
        return (
            _close(center.x, payload[x_key])
            and _close(center.y, payload[y_key])
            and _close(entity.dxf.radius, payload[r_key])
            and float(entity.dxf.radius) > 0.0
        )
    except (TypeError, ValueError):
        return False


def _line_matches_payload(entity: Any, payload: dict[str, Any]) -> bool:
    if entity.dxftype() != "LINE":
        return False
    if not all(k in payload for k in ("x1_mm", "y1_mm", "x2_mm", "y2_mm")):
        return False
    s, e = entity.dxf.start, entity.dxf.end
    try:
        forward = (
            _close(s.x, payload["x1_mm"])
            and _close(s.y, payload["y1_mm"])
            and _close(e.x, payload["x2_mm"])
            and _close(e.y, payload["y2_mm"])
        )
        reverse = (
            _close(s.x, payload["x2_mm"])
            and _close(s.y, payload["y2_mm"])
            and _close(e.x, payload["x1_mm"])
            and _close(e.y, payload["y1_mm"])
        )
        return forward or reverse
    except (TypeError, ValueError):
        return False


def _entity_geometry_matches(entity: Any, payload: dict[str, Any]) -> bool:
    """核对某实体的真实 DXF 几何与其 XDATA 字段是否一致。"""
    kind = payload.get("kind")
    if kind in ("floor", "safety_zone", "machine", "obstacle"):
        return _polyline_matches_payload(entity, payload)
    if kind == "port":
        return _circle_matches_payload(entity, payload, "x_mm", "y_mm", "radius_mm")
    if kind == "sensor":
        return _circle_matches_payload(entity, payload, "x_mm", "y_mm", "radius_mm")
    if kind == "task":
        return _circle_matches_payload(entity, payload, "marker_x_mm", "marker_y_mm", "marker_radius_mm")
    if kind == "aisle":
        return _line_matches_payload(entity, payload)
    if kind == "label":
        # 标签是图面标注，不是业务数据；只需是带 XDATA 的 TEXT 即可
        return entity.dxftype() == "TEXT"
    return False


def _circle_on_rect_boundary(cx: float, cy: float, rect: Rect, eps: float = 1e-6) -> bool:
    """圆心是否在矩形边界上（含四个角，但必须同时满足坐标范围）。"""
    if not (rect.x_min - eps <= cx <= rect.x_max + eps and rect.y_min - eps <= cy <= rect.y_max + eps):
        return False
    return (
        abs(cx - rect.x_min) <= eps
        or abs(cx - rect.x_max) <= eps
        or abs(cy - rect.y_min) <= eps
        or abs(cy - rect.y_max) <= eps
    )


def _topological_acyclic(edges: dict[str, list[str]]) -> bool:
    """Kahn 拓扑排序判环；edges[node] = 先修节点列表。"""
    indegree = {node: len(set(prereqs)) for node, prereqs in edges.items()}
    followers: dict[str, list[str]] = {node: [] for node in edges}
    for node, prereqs in edges.items():
        for pre in set(prereqs):
            if pre in followers:
                followers[pre].append(node)
    queue = deque([node for node in edges if indegree[node] == 0])
    visited = 0
    while queue:
        node = queue.popleft()
        visited += 1
        for nxt in followers[node]:
            indegree[nxt] -= 1
            if indegree[nxt] == 0:
                queue.append(nxt)
    return visited == len(edges)


# ---------------------------------------------------------------------------
# DXF 读取
# ---------------------------------------------------------------------------


def read_tagged_entities(doc: Any) -> tuple[dict[str, list[tuple[Any, dict[str, Any]]]], dict[str, int]]:
    """
    遍历模型空间，收集所有带 C3_FACTORY XDATA 的实体，按 payload["kind"] 分桶。
    返回 (buckets, read_stats)。
    """
    buckets: dict[str, list[tuple[Any, dict[str, Any]]]] = {kind: [] for kind in KIND_ORDER}
    stats = {
        "entities_in_modelspace": 0,
        "entities_with_appid": 0,
        "invalid_json": 0,
        "unknown_kind": 0,
        "decoded_total": 0,
    }
    msp = doc.modelspace()
    for entity in msp:
        stats["entities_in_modelspace"] += 1
        try:
            entity.get_xdata(XDATA_APP_ID)
        except Exception:
            continue
        stats["entities_with_appid"] += 1
        payload = decode_xdata(entity)
        if payload is None:
            stats["invalid_json"] += 1
            continue
        kind = payload.get("kind")
        if kind not in buckets:
            stats["unknown_kind"] += 1
            continue
        buckets[kind].append((entity, payload))
        stats["decoded_total"] += 1
    return buckets, stats


def extract_factory_data(
    dxf_path: Path, repo_root: Path, extracted_at: str
) -> tuple[dict[str, Any] | None, dict[str, Any], list[dict[str, Any]], dict[str, Any]]:
    """
    读取 DXF，构建 factory_data 字典并执行全部审计检查。
    返回 (factory_data_dict_or_None, summary, checks, dxf_source_info)。
    """
    checks: list[dict[str, Any]] = []

    def add(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    dxf_path = Path(dxf_path)
    dxf_info: dict[str, Any] = {
        "path": _relative_to(dxf_path, repo_root),
        "exists": dxf_path.exists(),
        "size_bytes": 0,
        "sha256": "",
        "dxf_version": "",
        "audit_errors": -1,
        "audit_fixes": -1,
    }
    summary: dict[str, Any] = {}
    if not dxf_path.exists():
        add("dxf_file_exists", False, f"missing: {dxf_info['path']}")
        return None, summary, checks, dxf_info

    raw = dxf_path.read_bytes()
    dxf_info["size_bytes"] = len(raw)
    dxf_info["sha256"] = _sha256_bytes(raw)
    add("dxf_file_exists", True, f"{len(raw)} bytes, sha256={dxf_info['sha256'][:16]}...")

    doc = ezdxf.readfile(dxf_path)
    dxf_info["dxf_version"] = str(doc.dxfversion)
    auditor = doc.audit()
    audit_errors = len(list(auditor.errors))
    audit_fixes = len(list(auditor.fixes))
    dxf_info["audit_errors"] = audit_errors
    dxf_info["audit_fixes"] = audit_fixes
    add("dxf_audit_zero_errors", audit_errors == 0, f"{audit_errors} errors, {audit_fixes} fixes")

    insunits = doc.header.get("$INSUNITS", None)
    add("dxf_units_mm_insunits_4", insunits == 4, f"$INSUNITS={insunits} (4=mm)")

    buckets, read_stats = read_tagged_entities(doc)
    decoded_core = sum(len(buckets[k]) for k in CORE_KINDS)
    expected_core = sum(EXPECTED_COUNTS.values())
    expected_total = expected_core + EXPECTED_LABEL_COUNT

    add(
        "xdata_json_decode_all_entities",
        read_stats["invalid_json"] == 0 and read_stats["unknown_kind"] == 0,
        f"with_appid={read_stats['entities_with_appid']}, decoded={read_stats['decoded_total']}, "
        f"invalid_json={read_stats['invalid_json']}, unknown_kind={read_stats['unknown_kind']}",
    )
    add(
        "xdata_core_entity_count_60_of_60",
        decoded_core == expected_core,
        f"core decoded {decoded_core}/{expected_core} (floor+safety+aisle+machine+port+sensor+obstacle+task)",
    )
    add(
        "xdata_total_tagged_count_80_of_80",
        read_stats["decoded_total"] == expected_total and len(buckets["label"]) == EXPECTED_LABEL_COUNT,
        f"decoded {read_stats['decoded_total']}/{expected_total}; labels {len(buckets['label'])}/{EXPECTED_LABEL_COUNT}",
    )

    # --- 各类型计数 ---
    count_details: list[str] = []
    counts_ok = True
    for kind in CORE_KINDS:
        actual = len(buckets[kind])
        expected = EXPECTED_COUNTS[kind]
        count_details.append(f"{kind}={actual}/{expected}")
        if actual != expected:
            counts_ok = False
    add("entity_counts_floor1_safety1_aisle3_machine7_port7_sensor21_obstacle7_task13", counts_ok, "; ".join(count_details))

    # --- 实体几何与 XDATA 字段一致性 ---
    geom_by_kind: dict[str, int] = {}
    geom_ok_total = 0
    for kind in CORE_KINDS:
        ok = 0
        for entity, payload in buckets[kind]:
            if _entity_geometry_matches(entity, payload):
                ok += 1
        geom_by_kind[kind] = ok
        geom_ok_total += ok
    add(
        "entity_geometry_matches_xdata_60_of_60",
        geom_ok_total == expected_core and all(geom_by_kind[k] == EXPECTED_COUNTS[k] for k in CORE_KINDS),
        ", ".join(f"{k}={geom_by_kind[k]}/{EXPECTED_COUNTS[k]}" for k in CORE_KINDS),
    )

    # --- 构建 dataclass（字段缺失/类型错误会被记录为失败） ---
    build_errors: list[str] = []

    def _build_many(kind: str, builder: Any) -> list[Any]:
        items: list[Any] = []
        for _, payload in buckets[kind]:
            try:
                items.append(builder(payload))
            except Exception as exc:  # 字段缺失/类型错误
                build_errors.append(f"{kind}: {exc}")
        return items

    floors = _build_many("floor", Floor.from_payload)
    safety_zones = _build_many("safety_zone", SafetyZone.from_payload)
    aisles = _build_many("aisle", Aisle.from_payload)
    machines = _build_many("machine", Machine.from_payload)
    ports = _build_many("port", Port.from_payload)
    sensors = _build_many("sensor", Sensor.from_payload)
    obstacles = _build_many("obstacle", Obstacle.from_payload)
    tasks = _build_many("task", Task.from_payload)
    add(
        "domain_model_objects_built_from_xdata",
        len(build_errors) == 0 and decoded_core == expected_core,
        "all 60 core payloads converted" if not build_errors else "; ".join(build_errors[:5]),
    )

    # 稳定排序（便于 diff 和下游读取）
    machines.sort(key=lambda m: m.id)
    ports.sort(key=lambda p: p.id)
    sensors.sort(key=lambda s: (s.machine_id, _SENSOR_TYPE_ORDER.get(s.type, 99), s.sensor_id))
    obstacles.sort(key=lambda o: o.id)
    tasks.sort(key=lambda t: t.task_id)
    aisles.sort(key=lambda a: a.id)

    if build_errors or len(floors) != 1 or len(safety_zones) != 1:
        # 数据不完整，无法安全构建 factory_data；仍返回已有检查
        add("factory_data_assembled", False, "payload conversion failed or floor/safety_zone missing")
        return None, summary, checks, dxf_info

    floor = floors[0]
    safety_zone = safety_zones[0]

    # --- 车间尺寸口径 ---
    rules = factory_rules.FACTORY_RULES
    floor_ok = (
        _close(floor.x_min, 0.0)
        and _close(floor.y_min, 0.0)
        and _close(floor.width_mm, rules["floor_width_mm"])
        and _close(floor.height_mm, rules["floor_height_mm"])
        and _close(floor.x_max - floor.x_min, floor.width_mm)
        and _close(floor.y_max - floor.y_min, floor.height_mm)
        and floor.unit == "mm"
    )
    add(
        "floor_dimensions_7000x6000_mm",
        floor_ok,
        f"x=({floor.x_min:.1f},{floor.x_max:.1f}), y=({floor.y_min:.1f},{floor.y_max:.1f}), "
        f"width={floor.width_mm:.1f}, height={floor.height_mm:.1f}, unit={floor.unit}",
    )
    add(
        "safety_zone_inside_floor",
        safety_zone.rect.is_inside(floor.rect) and _close(safety_zone.margin_mm, 100.0),
        f"safety_zone=({safety_zone.x_min:.0f},{safety_zone.y_min:.0f})-({safety_zone.x_max:.0f},{safety_zone.y_max:.0f}), margin={safety_zone.margin_mm:.0f} mm",
    )

    # --- 字典索引与唯一性 ---
    machine_by_id = {m.id: m for m in machines}
    port_by_id = {p.id: p for p in ports}
    task_by_id = {t.task_id: t for t in tasks}
    obstacle_by_id = {o.id: o for o in obstacles}
    sensor_ids = [s.sensor_id for s in sensors]

    expected_machine_ids = {"CNC_01", "CNC_02", "CNC_03", "CNC_04", "CMM_01", "RAW_BUFFER", "FINISHED_CONVEYOR"}
    add(
        "machine_ids_7_unique_and_expected",
        len(machine_by_id) == len(machines) == 7 and set(machine_by_id) == expected_machine_ids,
        f"ids={sorted(machine_by_id)}",
    )
    add(
        "ids_unique_ports_obstacles_tasks_sensors",
        len(port_by_id) == len(ports) == 7
        and len(obstacle_by_id) == len(obstacles) == 7
        and len(task_by_id) == len(tasks) == 13
        and len(set(sensor_ids)) == len(sensors) == 21,
        f"ports={len(port_by_id)}/{len(ports)}, obstacles={len(obstacle_by_id)}/{len(obstacles)}, "
        f"tasks={len(task_by_id)}/{len(tasks)}, sensors_unique={len(set(sensor_ids))}/{len(sensors)}",
    )

    # --- 机台：在车间内、不重叠、净距 ---
    machines_inside = sum(1 for m in machines if m.rect.is_inside(floor.rect))
    add("machines_inside_floor_7_of_7", machines_inside == 7, f"{machines_inside}/7")
    overlap_pairs: list[tuple[str, str]] = []
    min_gap = float("inf")
    for i in range(len(machines)):
        for j in range(i + 1, len(machines)):
            a, b = machines[i], machines[j]
            if a.rect.overlaps_strict(b.rect):
                overlap_pairs.append((a.id, b.id))
            min_gap = min(min_gap, a.rect.distance_to_rect(b.rect))
    add("machines_no_overlap_0_pairs", len(overlap_pairs) == 0 and len(machines) == 7, f"{len(overlap_pairs)} overlapping pairs")
    add(
        "machine_min_clear_gap_ge_400_mm",
        len(machines) == 7 and min_gap >= float(rules["machine_min_gap_mm"]) - 1e-6,
        f"min clear gap={min_gap:.1f} mm (rule >= {rules['machine_min_gap_mm']:.0f} mm)",
    )

    # --- 装载口：7/7 与机台一一对应、在边界上、XDATA 与机台字段一致 ---
    port_assoc_ok = 0
    ports_by_machine: dict[str, list[Port]] = {}
    for port in ports:
        machine = machine_by_id.get(port.machine_id)
        if machine is None:
            continue
        on_boundary = _circle_on_rect_boundary(port.x_mm, port.y_mm, machine.rect)
        same_as_machine_payload = (
            machine.port_id == port.id
            and _close(machine.port_x_mm, port.x_mm)
            and _close(machine.port_y_mm, port.y_mm)
            and machine.port_side == port.side
        )
        if on_boundary and same_as_machine_payload:
            port_assoc_ok += 1
            ports_by_machine.setdefault(machine.id, []).append(port)
    add(
        "port_machine_association_7_of_7",
        port_assoc_ok == 7
        and set(ports_by_machine) == expected_machine_ids
        and all(len(ports_by_machine.get(mid, [])) == 1 for mid in expected_machine_ids),
        f"{port_assoc_ok}/7 ports on owning machine boundary; one port per machine={set(ports_by_machine) == expected_machine_ids}",
    )

    # --- 传感器：21/21 关联 + 每机 3 类 + 阈值单一来源 ---
    sensor_assoc_ok = 0
    sensor_threshold_ok = 0
    sensor_id_ok = 0
    types_by_machine: dict[str, set[str]] = {mid: set() for mid in machine_by_id}
    for sensor in sensors:
        machine = machine_by_id.get(sensor.machine_id)
        if machine is not None:
            inside = machine.rect.contains_point(sensor.x_mm, sensor.y_mm)
            if inside:
                sensor_assoc_ok += 1
                types_by_machine[machine.id].add(sensor.type)
            expected_id = f"{sensor.machine_id.lower()}_{sensor.type}"
            if sensor.sensor_id == expected_id:
                sensor_id_ok += 1
        if factory_rules.validate_sensor_thresholds(
            sensor.type, sensor.unit, sensor.warning_threshold, sensor.alarm_threshold
        ):
            sensor_threshold_ok += 1
    each_machine_three = all(
        types_by_machine.get(mid) == set(factory_rules.SENSOR_TYPES) for mid in expected_machine_ids
    )
    add(
        "sensor_machine_association_21_of_21",
        len(sensors) == 21 and sensor_assoc_ok == 21 and each_machine_three,
        f"{sensor_assoc_ok}/21 sensor markers inside their owning machine; each machine has status+temperature+vibration={each_machine_three}",
    )
    add(
        "sensor_ids_naming_21_of_21",
        len(sensors) == 21 and sensor_id_ok == 21,
        f"{sensor_id_ok}/21 sensor_id == {{machine_id.lower()}}_{{type}}",
    )
    add(
        "sensor_thresholds_single_source_21_of_21",
        len(sensors) == 21 and sensor_threshold_ok == 21,
        f"{sensor_threshold_ok}/21 match factory_rules.THRESHOLDS "
        f"(temperature 70/80 deg_c, vibration 4.5/7.0 mm/s, status null)",
    )

    # --- 障碍：在车间内、互相不重叠、keep-out 区不压机台 ---
    obstacles_inside = sum(1 for o in obstacles if o.rect.is_inside(floor.rect))
    add("obstacles_inside_floor_7_of_7", obstacles_inside == 7, f"{obstacles_inside}/7")
    obstacle_overlaps: list[tuple[str, str]] = []
    for i in range(len(obstacles)):
        for j in range(i + 1, len(obstacles)):
            if obstacles[i].rect.overlaps_strict(obstacles[j].rect):
                obstacle_overlaps.append((obstacles[i].id, obstacles[j].id))
    add("obstacles_no_overlap_0_pairs", len(obstacle_overlaps) == 0 and len(obstacles) == 7, f"{len(obstacle_overlaps)} overlapping obstacle pairs")

    keep_out_hits: list[tuple[str, str]] = []
    obstacle_machine_hits: list[tuple[str, str]] = []
    for obstacle in obstacles:
        expanded = obstacle.rect.expand(obstacle.keep_out_mm)
        for machine in machines:
            if expanded.overlaps_strict(machine.rect):
                keep_out_hits.append((obstacle.id, machine.id))
            if obstacle.rect.overlaps_strict(machine.rect):
                obstacle_machine_hits.append((obstacle.id, machine.id))
    add("obstacles_no_overlap_machines_0_pairs", len(obstacle_machine_hits) == 0 and len(obstacles) == 7, f"{len(obstacle_machine_hits)} obstacle-machine overlaps")
    add(
        "obstacle_keep_out_zones_clear_of_machines_0_pairs",
        len(keep_out_hits) == 0 and len(obstacles) == 7,
        f"{len(keep_out_hits)} keep-out zone-machine overlaps",
    )

    # --- 任务：13/13 引用一致 + 起终点坐标来自装载口 + prereq 合法无环 ---
    task_ref_ok = 0
    for task in tasks:
        source_machine = machine_by_id.get(task.source)
        target_machine = machine_by_id.get(task.target)
        sp = port_by_id.get(task.source_port)
        tp = port_by_id.get(task.target_port)
        if not (source_machine and target_machine and sp and tp):
            continue
        consistent = (
            sp.machine_id == task.source
            and tp.machine_id == task.target
            and source_machine.port_id == sp.id
            and target_machine.port_id == tp.id
            and _close(task.source_x_mm, sp.x_mm)
            and _close(task.source_y_mm, sp.y_mm)
            and _close(task.target_x_mm, tp.x_mm)
            and _close(task.target_y_mm, tp.y_mm)
        )
        if consistent:
            task_ref_ok += 1
    add(
        "task_port_machine_references_13_of_13",
        len(tasks) == 13 and task_ref_ok == 13,
        f"{task_ref_ok}/13 tasks use exact source/target port coordinates and consistent machine/port ids",
    )

    prereq_valid_ok = 0
    edges: dict[str, list[str]] = {}
    for task in tasks:
        reqs = task.prerequisites
        unique = len(set(reqs)) == len(reqs)
        valid = unique and all(r in task_by_id and r != task.task_id for r in reqs)
        if valid:
            prereq_valid_ok += 1
        edges[task.task_id] = list(reqs)  # 非法引用也会让后续引用检查失败
    all_prereq_refs_exist = all(all(r in task_by_id for r in reqs) for reqs in edges.values())
    acyclic = len(edges) == 13 and all_prereq_refs_exist and _topological_acyclic(
        {tid: [r for r in reqs if r in edges] for tid, reqs in edges.items()}
    )
    add(
        "task_prerequisites_valid_unique_acyclic",
        len(tasks) == 13 and prereq_valid_ok == 13 and acyclic,
        f"{prereq_valid_ok}/13 valid prerequisite lists; no self/duplicate/unknown refs; acyclic={acyclic}",
    )

    # 工艺口径核对：当前 reference 口径 A（CNC 可直接去成品；T05–T08 依赖 T01–T04；T09 依赖 T05–T08；T10–T13 依赖 T01–T04）
    expected_prereq: dict[str, set[str]] = {
        "T01": set(),
        "T02": set(),
        "T03": set(),
        "T04": set(),
        "T05": {"T01"},
        "T06": {"T02"},
        "T07": {"T03"},
        "T08": {"T04"},
        "T09": {"T05", "T06", "T07", "T08"},
        "T10": {"T01"},
        "T11": {"T02"},
        "T12": {"T03"},
        "T13": {"T04"},
    }
    prereq_match = len(task_by_id) == 13 and all(set(task_by_id[tid].prerequisites) == reqs for tid, reqs in expected_prereq.items())
    add(
        "task_prerequisites_match_direct_to_finished_variant",
        prereq_match,
        "reference variant A: CNC may go directly to FINISHED_CONVEYOR (T10-T13 <- T01-T04); change TASKS + rerun if every box must pass CMM",
    )

    # --- 通道 ---
    aisle_ids = [a.id for a in aisles]
    add(
        "aisle_centerlines_3_present",
        len(aisles) == 3 and set(aisle_ids) == {"AISLE_H1", "AISLE_V1", "AISLE_H2"},
        f"aisles={sorted(aisle_ids)}",
    )
    aisles_inside = all(
        floor.rect.contains_point(a.x1_mm, a.y1_mm) and floor.rect.contains_point(a.x2_mm, a.y2_mm) for a in aisles
    )
    add("aisle_centerline_endpoints_inside_floor", len(aisles) == 3 and aisles_inside, f"{len(aisles)} aisles, endpoints inside={aisles_inside}")

    # --- 汇总与输出数据结构 ---
    thresholds: dict[str, Any] = json.loads(json.dumps(factory_rules.THRESHOLDS))  # 深拷贝
    rules_out: dict[str, Any] = json.loads(json.dumps(rules))  # 深拷贝，避免下游误改常量

    # 核对数据里的阈值与单一来源一致（工厂规则来自 factory_rules，DXF 传感器阈值已逐项核对）
    add(
        "thresholds_single_source_factory_rules",
        thresholds == factory_rules.THRESHOLDS and rules_out["thresholds_single_source"] == "Python_Scripts/factory_rules.py",
        "factory_data.json thresholds/rules copied from Python_Scripts/factory_rules.py (single source of truth)",
    )

    source_info = {
        "dxf": dxf_info["path"],
        "dxf_sha256": dxf_info["sha256"],
        "dxf_version": dxf_info["dxf_version"],
        "xdata_app_id": XDATA_APP_ID,
        "xdata_prefix": XDATA_PREFIX,
        "extractor": "Python_Scripts/dxf_extractor.py",
        "extracted_at": extracted_at,
    }
    factory = FactoryData(
        schema_version=factory_rules.SCHEMA_VERSION,
        project=json.loads(json.dumps(factory_rules.PROJECT)),
        source=source_info,
        floor=floor,
        safety_zone=safety_zone,
        machines=machines,
        ports=ports,
        sensors=sensors,
        obstacles=obstacles,
        tasks=tasks,
        aisles=aisles,
        thresholds=thresholds,
        rules=rules_out,
    )
    factory_dict = factory.to_dict()

    # 所有 JSON 字段名检查 lower_snake_case（H57 硬要求）
    bad_keys = check_keys_lower_snake_case(factory_dict)
    add(
        "json_keys_lower_snake_case",
        len(bad_keys) == 0,
        f"0 bad keys" if not bad_keys else f"bad keys: {bad_keys[:10]}",
    )

    summary = {
        "group_name": factory_rules.PROJECT["group_name"],
        "project_object": factory_rules.PROJECT["object"],
        "floor_mm": {"width": floor.width_mm, "height": floor.height_mm, "unit": floor.unit},
        "machine_count": len(machines),
        "port_count": len(ports),
        "sensor_count": len(sensors),
        "obstacle_count": len(obstacles),
        "task_count": len(tasks),
        "aisle_count": len(aisles),
        "label_count": len(buckets["label"]),
        "sensor_machine_association": f"{sensor_assoc_ok}/{len(sensors)}",
        "port_machine_association": f"{port_assoc_ok}/{len(ports)}",
        "task_reference_consistency": f"{task_ref_ok}/{len(tasks)}",
        "machine_ids": sorted(machine_by_id),
        "sensor_ids_unique": len(set(sensor_ids)),
        "task_ids": sorted(task_by_id),
        "obstacle_ids": sorted(obstacle_by_id),
        "thresholds": thresholds,
        "machine_min_clear_gap_mm": round(min_gap, 3) if math.isfinite(min_gap) else None,
        "dxf_audit_errors": audit_errors,
        "xdata_decode_stats": read_stats,
    }
    return factory_dict, summary, checks, dxf_info


# ---------------------------------------------------------------------------
# 入口
# ---------------------------------------------------------------------------


def run_extraction(dxf_path: Path, output_path: Path, audit_path: Path, repo_root: Path) -> dict[str, Any]:
    """执行提取 + 写 JSON + 写审计，返回审计字典。"""
    extracted_at = _utc_now()
    factory_dict, summary, checks, dxf_info = extract_factory_data(dxf_path, repo_root, extracted_at)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    audit_path.parent.mkdir(parents=True, exist_ok=True)

    output_info: dict[str, Any] = {
        "path": _relative_to(output_path, repo_root),
        "written": False,
        "size_bytes": 0,
        "sha256": "",
    }
    if factory_dict is not None:
        text = json.dumps(factory_dict, ensure_ascii=False, indent=2) + "\n"
        output_path.write_text(text, encoding="utf-8")
        # 写完后真正回读文件并解析，确认落盘内容与内存数据一致
        output_bytes = output_path.read_bytes()
        output_info["written"] = True
        output_info["size_bytes"] = len(output_bytes)
        output_info["sha256"] = _sha256_bytes(output_bytes)
        try:
            parsed_back = json.loads(output_path.read_text(encoding="utf-8"))
            readable_ok = parsed_back == factory_dict
            readable_detail = (
                f"{output_info['path']} ({len(output_bytes)} bytes, sha256={output_info['sha256'][:16]}...); "
                f"json.loads roundtrip equal={readable_ok}"
            )
        except Exception as exc:
            readable_ok = False
            readable_detail = f"{output_info['path']} read-back failed: {exc}"
        checks.append(
            {
                "check_id": "factory_data_json_written_readable",
                "passed": readable_ok,
                "detail": readable_detail,
            }
        )
    else:
        checks.append(
            {
                "check_id": "factory_data_json_written_readable",
                "passed": False,
                "detail": "factory_data.json not written because payload conversion failed or floor/safety_zone missing",
            }
        )

    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    audit = {
        "schema_version": AUDIT_SCHEMA_VERSION,
        "artifact": "extraction_audit",
        "generated_at": extracted_at,
        "author_role": "P2/R2",
        "extractor": {"script": "Python_Scripts/dxf_extractor.py", "version": EXTRACTOR_VERSION},
        "dxf": dxf_info,
        "output": output_info,
        "summary": summary,
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": "PASS" if not failures else "FAIL",
    }
    audit_path.write_text(json.dumps(audit, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return audit


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 DXF/XDATA 提取器与空间关联审计（P2/R2 · T4）")
    parser.add_argument("--dxf", default=str(repo_root / "CAD_Models" / "factory_layout.dxf"), help="输入 DXF 路径")
    parser.add_argument("--output", default=str(repo_root / "Output_Data" / "factory_data.json"), help="输出 factory_data.json 路径")
    parser.add_argument("--audit", default=str(repo_root / "Output_Data" / "logs" / "extraction_audit.json"), help="输出提取审计 JSON 路径")
    args = parser.parse_args(list(argv) if argv is not None else None)

    dxf_path = Path(args.dxf).expanduser().resolve()
    output_path = Path(args.output).expanduser().resolve()
    audit_path = Path(args.audit).expanduser().resolve()

    audit = run_extraction(dxf_path, output_path, audit_path, repo_root)

    print("=" * 66)
    print("C3 DXF/XDATA 提取完成（P2/R2 · dxf_extractor.py · T4）")
    print("=" * 66)
    print(f"输入 DXF      : {dxf_path}")
    print(f"输出数据      : {output_path}")
    print(f"提取审计      : {audit_path}")
    print("-" * 66)
    s = audit["summary"]
    if s:
        print(f"组名 / 对象   : {s['group_name']} / {s['project_object']}")
        print(f"车间          : {s['floor_mm']['width']:.0f} x {s['floor_mm']['height']:.0f} {s['floor_mm']['unit']}")
        print(f"机台 / 装载口 : {s['machine_count']} / {s['port_count']}")
        print(f"传感器        : {s['sensor_count']}  (关联 {s['sensor_machine_association']})")
        print(f"障碍          : {s['obstacle_count']}")
        print(f"任务          : {s['task_count']}  (引用一致 {s['task_reference_consistency']})")
        print(f"通道 / 标签   : {s['aisle_count']} / {s['label_count']}")
        print(f"机台最小净距  : {s['machine_min_clear_gap_mm']} mm")
        print(f"阈值          : 温度 {s['thresholds']['temperature']['warning']:.0f}/{s['thresholds']['temperature']['alarm']:.0f} deg_c; "
              f"振动 {s['thresholds']['vibration']['warning']:.1f}/{s['thresholds']['vibration']['alarm']:.1f} mm/s")
    print("-" * 66)
    for check in audit["checks"]:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 66)
    print(f"检查结果      : {audit['passed_count']}/{audit['check_count']} passed, {audit['failed_count']} failed")
    print(f"OVERALL       : {audit['overall']}")
    print("=" * 66)
    return 0 if audit["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
