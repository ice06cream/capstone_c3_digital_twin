#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— 告警判定 + 热区排除 + 全任务重规划（P4/R4，T8）

职责（与 WBS T8 对应）：
1. 阈值分级：读数状态一律由 factory_rules.classify_reading() 判定（NORMAL / WARNING / ALARM）；
   告警事件只在 NORMAL/WARNING -> ALARM 跳变时触发一次（边沿触发，持续 ALARM 不重复报）。
2. 场景：CNC_02 超温（84.0 deg_c >= 80.0 ALARM）+ CNC_04 故障（status=fault -> ALARM）。
   告警后机台立即隔离：热区 = 机台物理矩形外扩 200 mm（factory_rules.ALARM_REROUTE_RULES），
   本次任务内保持，直到人工复位（末尾温度回落也不解除隔离）。
3. 全任务重规划：每次告警 revision + 1；把当前所有热区作为额外障碍（Blocker.kind="hot_zone"）
   追加到 path_planner.GridPlanner，13 条任务全部用 Dijkstra 重新计算（A* 不参与场内寻路，
   任务顺序仍沿用 T6 的 process_route_astar.csv）。受影响任务（进出故障机台，或旧路径进入热区）
   生成 RR-xx 记录并保留 revision；进出故障机台的任务改派到“最近的健康 CNC”（中心距最小）。
4. 真实 MQTT 会话：传感器 4 个快照（正常 -> CNC_02 告警 -> CNC_04 故障 -> 任务结束恢复）、
   2 条告警消息、2 条重规划批次消息、13 条任务最终路径的机器人位姿，全部走 mqtt_transport 的
   内嵌 MQTT 3.1.1 broker（127.0.0.1 随机端口，QoS 1），并把会话证据写入 mqtt_session.json。

输入：
- Output_Data/factory_data.json            （T4 统一数据）
- Output_Data/logs/paths_final.json        （T5 基线 13 条 Dijkstra 路径）
- Output_Data/process_route_astar.csv      （T6 A* 工艺顺序，仅决定执行/重规划遍历顺序）

输出：
- Output_Data/sensor_log.csv               —— 4 tick × 21 传感器 = 84 行读数与状态
- Output_Data/reroute_log.csv              —— RR-xx 受影响任务重规划记录（保留 revision）
- Output_Data/logs/robot_position_log.csv  —— 13 条任务最终路径的机器人位姿日志
- Output_Data/logs/events.json             —— 告警/重规划事件、事件时间线、动作日志
- Output_Data/logs/reroute_paths.json      —— revision 1/2 全量 13 条路径 + 最终激活路径
- Output_Data/logs/mission_summary.json    —— 任务级汇总与逐项检查（T8 验收证据）
- Output_Data/mqtt_session.json            —— 本任务真实 MQTT 会话证据（含告警/重规划消息）

运行：
    py -3.12 Python_Scripts/alarm_reroute.py
"""

from __future__ import annotations

import sys

# 避免在仓库里生成 __pycache__
sys.dont_write_bytecode = True

import argparse
import csv
import hashlib
import json
import math
import re
import time
import uuid
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any, Iterable

# 把脚本所在目录加入 sys.path，允许从任意工作目录运行
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import factory_rules  # noqa: E402
import mqtt_transport as mt  # noqa: E402
import path_planner as pp  # noqa: E402
from domain_model import Rect, load_factory_data  # noqa: E402

SCHEMA_VERSION = "v1.0"
ARTIFACT_SUMMARY = "mission_summary"
ARTIFACT_EVENTS = "events"
ARTIFACT_PATHS = "reroute_paths"
DEFAULT_GROUP_ID = mt.DEFAULT_GROUP_ID
DEFAULT_QOS = mt.DEFAULT_QOS
KEY_PATTERN = re.compile(r"^[a-z][a-z0-9_]*$")

ROBOT_ID = str(factory_rules.ALARM_REROUTE_RULES["robot_id"])
HOT_ZONE_MARGIN_MM = float(factory_rules.ALARM_REROUTE_RULES["hot_zone_margin_mm"])
ALGORITHM = str(factory_rules.ALARM_REROUTE_RULES["reroute_algorithm"])  # Dijkstra
ALARM_LEVEL = str(factory_rules.ALARM_REROUTE_RULES["alarm_level"])
REROUTE_LEVEL = str(factory_rules.ALARM_REROUTE_RULES["reroute_level"])

# 任务时间线（相对秒）：3 个规划快照 -> 机器人执行 13 条任务 -> 结束快照
MISSION_T_ROBOT_START_S = 3.0
MISSION_T_POSE_STEP_S = 0.2
MISSION_T_FINAL_GAP_S = 0.5
MISSION_T_ALARM_OFFSET_S = 0.1  # 同一 tick 内告警/重规划消息相对传感器快照的先后偏移（仅 ts 标注用）

# 场景定义（参考场景：CNC_02 超温 + CNC_04 故障；数值为本组自定，不照抄参考站点）
ALARM_SCENARIO: list[dict[str, Any]] = [
    {
        "tick": 1,
        "mission_t_s": 1.0,
        "alarm_id": "ALM-01",
        "machine_id": "CNC_02",
        "trigger_sensor_id": "cnc_02_temperature",
        "reason": "temperature_overlimit",
        "overrides": {
            "cnc_02_temperature": 84.0,  # >= 80.0 -> ALARM
            "cnc_02_vibration": 5.6,  # >= 4.5 且 < 7.0 -> WARNING（不触发告警事件）
            "cnc_03_vibration": 4.8,  # WARNING（与告警机台无关的预警读数）
        },
    },
    {
        "tick": 2,
        "mission_t_s": 2.0,
        "alarm_id": "ALM-02",
        "machine_id": "CNC_04",
        "trigger_sensor_id": "cnc_04_status",
        "reason": "machine_fault",
        "overrides": {
            "cnc_04_status": "fault",  # -> ALARM
            "cnc_04_temperature": 76.5,  # WARNING
            "cnc_04_vibration": 5.2,  # WARNING
        },
    },
]

# 结束快照：CNC_02 温度回落（NORMAL），但隔离在本任务内不解除；CNC_04 仍 fault，温度/振动为 WARNING
RECOVERY_OVERRIDES: dict[str, Any] = {
    "cnc_02_temperature": 66.0,
    "cnc_02_vibration": 3.1,
    "cnc_03_vibration": 2.4,
    "cnc_04_temperature": 71.0,
    "cnc_04_vibration": 4.9,
}

SENSOR_COLUMNS = [
    "seq",
    "tick",
    "ts",
    "mission_t_s",
    "machine_id",
    "sensor_id",
    "type",
    "value",
    "unit",
    "status",
    "threshold_warning",
    "threshold_alarm",
    "alarm_event_id",
    "mqtt_topic",
]

REROUTE_COLUMNS = [
    "reroute_id",
    "revision",
    "ts",
    "level",
    "alarm_event_id",
    "trigger_machine",
    "trigger_reason",
    "task_id",
    "cause",
    "substitute_machine",
    "source_before",
    "target_before",
    "source_port_before",
    "target_port_before",
    "source_after",
    "target_after",
    "source_port_after",
    "target_port_after",
    "old_length_mm",
    "new_length_mm",
    "length_delta_mm",
    "old_waypoint_count",
    "new_waypoint_count",
    "old_min_distance_to_hot_zone_mm",
    "new_min_distance_to_hot_zone_mm",
    "old_path_entered_hot_zone",
    "new_path_avoided_hot_zone",
    "algorithm",
    "note",
]

ROBOT_COLUMNS = [
    "seq",
    "ts",
    "mission_t_s",
    "robot_id",
    "task_id",
    "active_revision",
    "reroute_id",
    "substitute_machine",
    "waypoint_index",
    "x_mm",
    "y_mm",
    "yaw_deg",
    "mqtt_topic",
]


# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _base_dt() -> datetime:
    return datetime.now(timezone.utc).replace(microsecond=0)


def _ts_at(base: datetime, offset_s: float) -> str:
    return (base + timedelta(seconds=float(offset_s))).strftime("%Y-%m-%dT%H:%M:%SZ")


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else ""


def _rel(path: Path, root: Path) -> str:
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except Exception:
        return path.as_posix()


def _json_text(doc: dict[str, Any]) -> str:
    return json.dumps(doc, ensure_ascii=False, indent=2) + "\n"


def _write_json(path: Path, doc: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(_json_text(doc), encoding="utf-8")


def _read_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def _csv_cell(value: Any) -> Any:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    return value


def _csv_text(columns: list[str], rows: list[dict[str, Any]]) -> str:
    """把行列表序列化为 CSV 文本（与写入磁盘的内容逐字节一致，--no-write 时用于内存回读校验）。"""
    import io

    buf = io.StringIO(newline="")
    writer = csv.DictWriter(buf, fieldnames=columns, lineterminator="\n", extrasaction="ignore")
    writer.writeheader()
    for row in rows:
        writer.writerow({key: _csv_cell(row.get(key)) for key in columns})
    return buf.getvalue()


def _write_csv(path: Path, columns: list[str], rows: list[dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as fh:
        fh.write(_csv_text(columns, rows))


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def _parse_csv_text(text: str) -> list[dict[str, str]]:
    import io

    return list(csv.DictReader(io.StringIO(text, newline="")))


def _bad_json_keys(obj: Any, bad: list[str] | None = None, path: str = "$") -> list[str]:
    """递归检查 JSON key 是否全部为 lower_snake_case（与 T4/T5 相同口径）。"""
    if bad is None:
        bad = []
    if isinstance(obj, dict):
        for key, value in obj.items():
            if not isinstance(key, str) or not KEY_PATTERN.match(key):
                bad.append(f"{path}.{key}")
            _bad_json_keys(value, bad, f"{path}.{key}")
    elif isinstance(obj, list):
        for idx, value in enumerate(obj):
            _bad_json_keys(value, bad, f"{path}[{idx}]")
    return bad


def _round3(value: float) -> float:
    return round(float(value), 3)


# ---------------------------------------------------------------------------
# 几何工具：热区矩形、路径进入判断、到热区最小距离
# ---------------------------------------------------------------------------


def _rect_from_zone(zone: dict[str, Any]) -> Rect:
    return Rect(
        float(zone["x_min_mm"]),
        float(zone["y_min_mm"]),
        float(zone["x_max_mm"]),
        float(zone["y_max_mm"]),
    )


def _make_hot_zone(machine: dict[str, Any], margin_mm: float) -> dict[str, Any]:
    """热区 = 机台物理矩形外扩 margin_mm；返回 lower_snake_case 字段的字典。"""
    rect = pp.rect_from_dict(machine)
    zone = rect.expand(margin_mm)
    return {
        "hot_zone_id": f"HZ_{machine['id']}",
        "machine_id": str(machine["id"]),
        "margin_mm": _round3(margin_mm),
        "x_min_mm": _round3(zone.x_min),
        "y_min_mm": _round3(zone.y_min),
        "x_max_mm": _round3(zone.x_max),
        "y_max_mm": _round3(zone.y_max),
        "machine_x_min_mm": _round3(rect.x_min),
        "machine_y_min_mm": _round3(rect.y_min),
        "machine_x_max_mm": _round3(rect.x_max),
        "machine_y_max_mm": _round3(rect.y_max),
        "status": "active",
        "isolation_rule": "active_for_whole_mission_until_manual_reset",
    }


def _points_enter_rect(points: list[tuple[float, float]], rect: Rect, tol: float = 1e-6) -> bool:
    """路径（含对接段与导航段）是否有点落在矩形内部，或任一线段穿过矩形内部。"""
    if not points:
        return False
    for x, y in points:
        if rect.x_min + tol < x < rect.x_max - tol and rect.y_min + tol < y < rect.y_max - tol:
            return True
    for idx in range(len(points) - 1):
        if pp._segment_enters_rect_interior(points[idx], points[idx + 1], rect):
            return True
    return False


def _min_distance_to_rect(points: list[tuple[float, float]], rect: Rect) -> float:
    """路径所有线段（含对接段）到矩形的最小距离；进入矩形内部时为 0。"""
    if not points:
        return float("inf")
    if _points_enter_rect(points, rect):
        return 0.0
    best = float("inf")
    for idx in range(len(points) - 1):
        best = min(best, pp.segment_rect_distance(points[idx], points[idx + 1], rect))
    return best


def _record_points(record: dict[str, Any]) -> list[tuple[float, float]]:
    return [(float(w["x_mm"]), float(w["y_mm"])) for w in record.get("waypoints", [])]


def _enters_any_hot_zone(points: list[tuple[float, float]], zones: list[dict[str, Any]]) -> bool:
    return any(_points_enter_rect(points, _rect_from_zone(z)) for z in zones)


def _min_distance_to_zones(points: list[tuple[float, float]], zones: list[dict[str, Any]]) -> float:
    if not zones:
        return float("inf")
    return min(_min_distance_to_rect(points, _rect_from_zone(z)) for z in zones)


def _machine_center(machine: dict[str, Any]) -> tuple[float, float]:
    return (
        (float(machine["x_min"]) + float(machine["x_max"])) / 2.0,
        (float(machine["y_min"]) + float(machine["y_max"])) / 2.0,
    )


# ---------------------------------------------------------------------------
# 传感器快照与告警判定（阈值只从 factory_rules 读取）
# ---------------------------------------------------------------------------


def baseline_values(factory_data: dict[str, Any]) -> dict[str, Any]:
    """21 个传感器的正常工况基线值（与 T7 自测同一套确定性取值，全部低于 warning）。"""
    sensors = sorted(factory_data.get("sensors", []), key=lambda s: str(s["sensor_id"]))
    values: dict[str, Any] = {}
    for idx, sensor in enumerate(sensors):
        values[str(sensor["sensor_id"])] = mt._deterministic_sensor_value(str(sensor["type"]), idx)
    return values


def _thresholds_for(type_name: str) -> tuple[float | None, float | None]:
    spec = factory_rules.THRESHOLDS.get(type_name, {})
    warning = spec.get("warning")
    alarm = spec.get("alarm")
    return (
        None if warning is None else float(warning),
        None if alarm is None else float(alarm),
    )


def evaluate_snapshot(
    factory_data: dict[str, Any],
    values: dict[str, Any],
    prev_status: dict[str, str | None],
    tick: int,
    mission_t_s: float,
    ts: str,
    group_id: str,
) -> tuple[list[dict[str, Any]], list[tuple[dict[str, Any], dict[str, Any]]], dict[str, str | None]]:
    """
    对 21 个传感器生成一行日志并判定状态。
    返回 (rows, new_alarm_rows, new_status)：
    - new_alarm_rows 为 [(sensor, row)]，仅包含 prev_status 不是 ALARM 而本次变成 ALARM 的边沿触发项；
      调用方据此创建告警事件并把 alarm_event_id 回填到对应 row。
    """
    sensors = sorted(factory_data.get("sensors", []), key=lambda s: str(s["sensor_id"]))
    rows: list[dict[str, Any]] = []
    new_alarm_rows: list[tuple[dict[str, Any], dict[str, Any]]] = []
    new_status: dict[str, str | None] = {}
    for sensor in sensors:
        sid = str(sensor["sensor_id"])
        machine_id = str(sensor["machine_id"])
        type_name = str(sensor["type"])
        value = values.get(sid)
        status = factory_rules.classify_reading(type_name, value)
        warning, alarm = _thresholds_for(type_name)
        row: dict[str, Any] = {
            "seq": 0,
            "tick": int(tick),
            "ts": ts,
            "mission_t_s": round(float(mission_t_s), 3),
            "machine_id": machine_id,
            "sensor_id": sid,
            "type": type_name,
            "value": value,
            "unit": str(sensor["unit"]),
            "status": status,
            "threshold_warning": warning,
            "threshold_alarm": alarm,
            "alarm_event_id": "",
            "mqtt_topic": mt.sensor_topic(group_id, machine_id, type_name),
        }
        rows.append(row)
        new_status[sid] = status
        if status == ALARM_LEVEL and prev_status.get(sid) != ALARM_LEVEL:
            new_alarm_rows.append((sensor, row))
    return rows, new_alarm_rows, new_status


# ---------------------------------------------------------------------------
# 改派规则与单条任务重规划
# ---------------------------------------------------------------------------


def choose_substitute(
    failed_machine_id: str,
    machines_by_id: dict[str, dict[str, Any]],
    hot_machines: list[str],
) -> tuple[str | None, list[dict[str, Any]]]:
    """
    改派规则（factory_rules.ALARM_REROUTE_RULES.substitute_rule）：
    在“健康且未隔离的同型 CNC”（id 以 CNC_ 开头、不在 hot_machines 中）里选中心距最小者，平局取编号小者。
    返回 (substitute_machine_id, candidates sorted by distance)。
    """
    prefix = str(factory_rules.ALARM_REROUTE_RULES["substitute_candidate_prefix"])
    failed = machines_by_id[failed_machine_id]
    fx, fy = _machine_center(failed)
    candidates: list[tuple[float, str]] = []
    for machine_id, machine in machines_by_id.items():
        if not str(machine_id).startswith(prefix):
            continue
        if machine_id in hot_machines:
            continue
        cx, cy = _machine_center(machine)
        candidates.append((round(math.hypot(cx - fx, cy - fy), 3), str(machine_id)))
    candidates.sort(key=lambda item: (item[0], item[1]))
    rows = [{"machine_id": mid, "center_distance_mm": dist} for dist, mid in candidates]
    return (candidates[0][1] if candidates else None), rows


def plan_effective_task(
    planner: pp.GridPlanner,
    eff_task: dict[str, Any],
    ports_by_id: dict[str, dict[str, Any]],
    safety_clearance: float,
    max_detour_ratio: float,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """对一条（可能已改派机台的）任务做 Dijkstra + string pulling + 指标评估，返回路径记录与搜索统计。"""
    source_port = ports_by_id[str(eff_task["source_port"])]
    target_port = ports_by_id[str(eff_task["target_port"])]
    start_port_xy = (float(source_port["x_mm"]), float(source_port["y_mm"]))
    goal_port_xy = (float(target_port["x_mm"]), float(target_port["y_mm"]))
    source_access = planner.access_point_for_port(source_port)
    target_access = planner.access_point_for_port(target_port)
    nav_raw, search_stats = planner.plan_access_to_access(source_access, target_access)
    if nav_raw is None:
        raise RuntimeError(f"no Dijkstra path for {eff_task['task_id']}: {search_stats}")
    nav_smoothed = planner.string_pull(nav_raw)
    route = [start_port_xy] + nav_smoothed + [goal_port_xy]
    metrics = pp.evaluate_path(
        route,
        eff_task,
        source_port,
        target_port,
        planner.blockers,
        planner.safety_rect,
        safety_clearance,
        max_detour_ratio,
    )
    record = pp._make_path_record(eff_task, source_port, target_port, route, metrics)
    record["search_stats"] = search_stats
    record["string_pulling_applied"] = True
    return record, search_stats


def load_astar_order(route_csv: Path, task_ids: set[str]) -> list[str]:
    """读取 T6 的 A* 工艺顺序；只作为重规划遍历与机器人执行顺序，不参与场内寻路。"""
    if not route_csv.exists():
        raise FileNotFoundError(f"missing {route_csv}; run process_route_astar.py first")
    with route_csv.open("r", encoding="utf-8", newline="") as fh:
        rows = list(csv.DictReader(fh))
    order = [str(row["task_id"]) for row in rows]
    if len(order) != len(task_ids) or set(order) != task_ids:
        raise ValueError(f"A* order does not cover 13 tasks: {order}")
    return order


# ---------------------------------------------------------------------------
# 任务引擎：快照 -> 告警 -> 热区 -> 全任务 Dijkstra 重规划 -> 机器人执行 -> 结束快照
# ---------------------------------------------------------------------------


def build_mission(
    factory_data: dict[str, Any],
    repo_root: Path,
    group_id: str = DEFAULT_GROUP_ID,
    qos: int = DEFAULT_QOS,
) -> dict[str, Any]:
    """运行一次 T8 任务（纯计算 + 组装 MQTT 消息列表，不写文件、不启动 broker，T9 可复用）。"""
    t_mission0 = time.perf_counter()
    base = _base_dt()
    generated_at = base.strftime("%Y-%m-%dT%H:%M:%SZ")
    mission_id = "mission-" + base.strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:6]

    output_dir = repo_root / "Output_Data"
    logs_dir = output_dir / "logs"
    paths_final_path = logs_dir / "paths_final.json"
    route_csv_path = output_dir / "process_route_astar.csv"
    for required in (paths_final_path, route_csv_path):
        if not required.exists():
            raise FileNotFoundError(f"missing input {required}; run T5 path_planner.py and T6 process_route_astar.py first")

    paths_doc = _read_json(paths_final_path)
    safety_clearance = float(factory_rules.FACTORY_RULES["safety_clearance_min_mm"])
    max_detour_ratio = float(factory_rules.FACTORY_RULES["max_detour_ratio"])

    machines = list(factory_data.get("machines", []))
    ports = list(factory_data.get("ports", []))
    sensors = list(factory_data.get("sensors", []))
    tasks = list(factory_data.get("tasks", []))
    machines_by_id = {str(m["id"]): m for m in machines}
    ports_by_id = {str(p["id"]): p for p in ports}
    sensors_by_id = {str(s["sensor_id"]): s for s in sensors}
    tasks_by_id = {str(t["task_id"]): t for t in tasks}
    if len(machines_by_id) != 7 or len(ports_by_id) != 7 or len(sensors_by_id) != 21 or len(tasks_by_id) != 13:
        raise ValueError(
            f"unexpected factory_data scale: machines={len(machines_by_id)}, ports={len(ports_by_id)}, "
            f"sensors={len(sensors_by_id)}, tasks={len(tasks_by_id)}"
        )

    astar_order = load_astar_order(route_csv_path, set(tasks_by_id.keys()))
    paths_by_task = {str(p["task_id"]): p for p in paths_doc.get("paths", [])}
    if set(paths_by_task.keys()) != set(tasks_by_id.keys()):
        raise ValueError("paths_final.json does not cover the 13 tasks; rerun T5 path_planner.py")

    # revision 0 = T5 基线路径（13 条 Dijkstra）
    active: dict[str, dict[str, Any]] = {}
    for tid in astar_order:
        rec = paths_by_task[tid]
        if str(rec.get("algorithm")) != ALGORITHM:
            raise ValueError(f"baseline path {tid} algorithm is {rec.get('algorithm')}, expected {ALGORITHM}")
        active[tid] = {
            "record": rec,
            "revision": 0,
            "reroute_id": None,
            "first_reroute_id": None,
            "last_reroute_id": None,
            "ever_rerouted": False,
            "source": str(rec["source"]),
            "target": str(rec["target"]),
            "source_port": str(rec["source_port"]),
            "target_port": str(rec["target_port"]),
            "original_source": str(tasks_by_id[tid]["source"]),
            "original_target": str(tasks_by_id[tid]["target"]),
            "substitute_machine": None,
        }
    initial_total_length_mm = _round3(sum(float(active[tid]["record"]["path_length_mm"]) for tid in astar_order))
    initial_total_waypoints = int(sum(int(active[tid]["record"]["waypoint_count"]) for tid in astar_order))

    scenario_by_tick = {int(item["tick"]): item for item in ALARM_SCENARIO}
    current_values = baseline_values(factory_data)
    prev_status: dict[str, str | None] = {}
    hot_machines: list[str] = []
    hot_zones: list[dict[str, Any]] = []
    substitute_rows: list[dict[str, Any]] = []
    revision = 0
    rr_counter = 0
    previous_total_length_mm = initial_total_length_mm

    sensor_rows: list[dict[str, Any]] = []
    messages: list[dict[str, Any]] = []
    alarms: list[dict[str, Any]] = []
    reroutes: list[dict[str, Any]] = []
    reroute_batches: list[dict[str, Any]] = []
    revision_summaries: list[dict[str, Any]] = []
    revision_paths: list[dict[str, Any]] = []
    event_log: list[dict[str, Any]] = []
    action_log: list[str] = []

    def run_snapshot(tick: int, mission_t_s: float, overrides: dict[str, Any]) -> list[tuple[dict[str, Any], dict[str, Any]]]:
        nonlocal prev_status
        if overrides:
            current_values.update(overrides)
        ts = _ts_at(base, mission_t_s)
        rows, new_alarm_rows, prev_status = evaluate_snapshot(
            factory_data, current_values, prev_status, tick, mission_t_s, ts, group_id
        )
        for row in rows:
            row["seq"] = len(sensor_rows) + 1
            sensor_rows.append(row)
            payload = mt.make_sensor_payload(sensors_by_id[str(row["sensor_id"])], row["value"], ts=ts)
            messages.append({"message_type": "sensor", "topic": row["mqtt_topic"], "payload": payload})
        counts = {
            "normal": sum(1 for r in rows if r["status"] == "NORMAL"),
            "warning": sum(1 for r in rows if r["status"] == "WARNING"),
            "alarm": sum(1 for r in rows if r["status"] == "ALARM"),
        }
        event_log.append(
            {
                "event": "sensor_snapshot",
                "tick": tick,
                "ts": ts,
                "mission_t_s": round(float(mission_t_s), 3),
                "row_count": len(rows),
                "normal_rows": counts["normal"],
                "warning_rows": counts["warning"],
                "alarm_rows": counts["alarm"],
            }
        )
        action_log.append(
            f"[tick {tick} @ {mission_t_s:.1f}s] sensor snapshot: {len(rows)} rows "
            f"(NORMAL {counts['normal']} / WARNING {counts['warning']} / ALARM {counts['alarm']})"
        )
        return new_alarm_rows

    for tick in (0, 1, 2):
        spec = scenario_by_tick.get(tick)
        mission_t = float(spec["mission_t_s"]) if spec else float(tick)
        new_alarm_rows = run_snapshot(tick, mission_t, spec["overrides"] if spec else {})
        for sensor, row in new_alarm_rows:
            sensor_id = str(row["sensor_id"])
            machine_id = str(row["machine_id"])
            sensor_type = str(row["type"])
            value = row["value"]
            is_primary = bool(spec is not None and sensor_id == str(spec["trigger_sensor_id"]) and machine_id == str(spec["machine_id"]))
            if is_primary:
                alarm_id = str(spec["alarm_id"])
                reason = str(spec["reason"])
            else:
                alarm_id = f"ALM-{len(alarms) + 1:02d}"
                reason = factory_rules.alarm_reason_for(sensor_type, value)
            row["alarm_event_id"] = alarm_id
            ts_event = _ts_at(base, mission_t + MISSION_T_ALARM_OFFSET_S)

            # --- 告警处理：机台隔离 -> 热区 -> 改派 -> 全任务 Dijkstra 重规划 ---
            revision += 1
            if machine_id not in hot_machines:
                hot_machines.append(machine_id)
            hot_zones = [_make_hot_zone(machines_by_id[mid], HOT_ZONE_MARGIN_MM) for mid in hot_machines]

            substitute_rows = []
            sub_map: dict[str, str] = {}
            for mid in hot_machines:
                sub, candidates = choose_substitute(mid, machines_by_id, hot_machines)
                if sub is None:
                    raise RuntimeError(f"no healthy substitute CNC available for {mid}")
                sub_map[mid] = sub
                substitute_rows.append(
                    {
                        "failed_machine": mid,
                        "substitute_machine": sub,
                        "rule": str(factory_rules.ALARM_REROUTE_RULES["substitute_rule"]),
                        "candidates": candidates,
                    }
                )

            hot_blockers = [
                pp.Blocker(
                    blocker_id=f"HZ_{mid}",
                    kind="hot_zone",
                    rect=pp.rect_from_dict(machines_by_id[mid]),
                    required_margin_mm=HOT_ZONE_MARGIN_MM,
                )
                for mid in hot_machines
            ]
            t_plan0 = time.perf_counter()
            planner = pp.GridPlanner(factory_data, extra_blockers=hot_blockers)

            new_active: dict[str, dict[str, Any]] = {}
            rev_records: list[dict[str, Any]] = []
            rev_rrs: list[dict[str, Any]] = []
            changed_task_ids: list[str] = []
            prev_trigger_zone = hot_zones[-1]
            trigger_rect = _rect_from_zone(prev_trigger_zone)

            for tid in astar_order:
                task = tasks_by_id[tid]
                prev = active[tid]
                eff_source = str(prev["source"])
                eff_target = str(prev["target"])
                eff_source_port = str(prev["source_port"])
                eff_target_port = str(prev["target_port"])
                reassigned_this_rev: str | None = None
                if eff_target in hot_machines:
                    sub = sub_map[eff_target]
                    eff_target = sub
                    eff_target_port = str(machines_by_id[sub]["port_id"])
                    reassigned_this_rev = sub
                if eff_source in hot_machines:
                    sub = sub_map[eff_source]
                    eff_source = sub
                    eff_source_port = str(machines_by_id[sub]["port_id"])
                    reassigned_this_rev = sub

                eff_task = dict(task)
                eff_task.update(
                    {
                        "source": eff_source,
                        "target": eff_target,
                        "source_port": eff_source_port,
                        "target_port": eff_target_port,
                    }
                )
                rec, _search_stats = plan_effective_task(
                    planner, eff_task, ports_by_id, safety_clearance, max_detour_ratio
                )
                old_rec = prev["record"]
                old_pts = _record_points(old_rec)
                new_pts = _record_points(rec)
                touches_hot = reassigned_this_rev is not None
                old_enters = _enters_any_hot_zone(old_pts, hot_zones)
                new_enters = _enters_any_hot_zone(new_pts, hot_zones)
                new_min_any = _min_distance_to_zones(new_pts, hot_zones)
                new_avoided = bool((not new_enters) and new_min_any > 0.0)
                old_dist_trigger = _min_distance_to_rect(old_pts, trigger_rect)
                new_dist_trigger = _min_distance_to_rect(new_pts, trigger_rect)
                changed = bool(
                    new_pts != old_pts
                    or eff_source != prev["source"]
                    or eff_target != prev["target"]
                )
                if changed:
                    changed_task_ids.append(tid)
                affected = bool(touches_hot or old_enters or changed)
                cause = (
                    "machine_substitution"
                    if touches_hot
                    else ("hot_zone_avoidance" if old_enters else ("path_recomputed" if changed else ""))
                )

                rr_id: str | None = None
                substitute_machine = reassigned_this_rev if reassigned_this_rev is not None else prev.get("substitute_machine")
                if affected:
                    rr_counter += 1
                    rr_id = f"RR-{rr_counter:02d}"
                    rr_row: dict[str, Any] = {
                        "reroute_id": rr_id,
                        "revision": revision,
                        "ts": ts_event,
                        "level": REROUTE_LEVEL,
                        "alarm_event_id": alarm_id,
                        "trigger_machine": machine_id,
                        "trigger_reason": reason,
                        "task_id": tid,
                        "cause": cause,
                        "substitute_machine": substitute_machine or "",
                        "source_before": str(prev["source"]),
                        "target_before": str(prev["target"]),
                        "source_port_before": str(prev["source_port"]),
                        "target_port_before": str(prev["target_port"]),
                        "source_after": eff_source,
                        "target_after": eff_target,
                        "source_port_after": eff_source_port,
                        "target_port_after": eff_target_port,
                        "old_length_mm": _round3(float(old_rec["path_length_mm"])),
                        "new_length_mm": _round3(float(rec["path_length_mm"])),
                        "length_delta_mm": _round3(float(rec["path_length_mm"]) - float(old_rec["path_length_mm"])),
                        "old_waypoint_count": int(old_rec.get("waypoint_count", len(old_pts))),
                        "new_waypoint_count": int(rec.get("waypoint_count", len(new_pts))),
                        "old_min_distance_to_hot_zone_mm": _round3(old_dist_trigger),
                        "new_min_distance_to_hot_zone_mm": _round3(new_dist_trigger),
                        "old_path_entered_hot_zone": bool(old_enters),
                        "new_path_avoided_hot_zone": new_avoided,
                        "algorithm": ALGORITHM,
                        "note": (
                            f"substitute={substitute_machine}; revision={revision}"
                            if cause == "machine_substitution"
                            else f"old_path_entered={prev_trigger_zone['hot_zone_id']}; revision={revision}"
                        ),
                    }
                    reroutes.append(rr_row)
                    rev_rrs.append(rr_row)

                rec["revision"] = revision
                rec["reroute_id"] = rr_id or ""
                rec["original_source"] = str(task["source"])
                rec["original_target"] = str(task["target"])
                rec["reassigned_machine"] = substitute_machine or ""
                rec["trigger_machine"] = machine_id if rr_id else ""
                rev_records.append(rec)

                new_active[tid] = {
                    "record": rec,
                    "revision": revision,
                    "reroute_id": rr_id,
                    "first_reroute_id": prev["first_reroute_id"] or rr_id,
                    "last_reroute_id": rr_id or prev["last_reroute_id"],
                    "ever_rerouted": bool(prev["ever_rerouted"] or affected),
                    "source": eff_source,
                    "target": eff_target,
                    "source_port": eff_source_port,
                    "target_port": eff_target_port,
                    "original_source": str(task["source"]),
                    "original_target": str(task["target"]),
                    "substitute_machine": substitute_machine,
                }

            # --- 本轮 revision 汇总 ---
            rev_pts = [_record_points(r) for r in rev_records]
            rev_total = _round3(sum(float(r["path_length_mm"]) for r in rev_records))
            rev_ok = sum(1 for r in rev_records if bool(r["path_ok"]))
            rev_min_clear = min(float(r["min_clearance_mm"]) for r in rev_records)
            rev_max_detour = max(float(r["detour_ratio"]) for r in rev_records)
            rev_min_hot_dist = min(_min_distance_to_zones(p, hot_zones) for p in rev_pts)
            rev_all_avoid = bool(all((not _enters_any_hot_zone(p, hot_zones)) and _min_distance_to_zones(p, hot_zones) > 0.0 for p in rev_pts))
            all_ok = bool(rev_ok == len(rev_records) == 13 and all(str(r["algorithm"]) == ALGORITHM for r in rev_records))
            rev_summary: dict[str, Any] = {
                "revision": revision,
                "ts": ts_event,
                "alarm_event_id": alarm_id,
                "trigger_machine": machine_id,
                "trigger_reason": reason,
                "hot_machines": list(hot_machines),
                "hot_zone_ids": [z["hot_zone_id"] for z in hot_zones],
                "substitutes": [dict(s) for s in substitute_rows],
                "replanned_task_count": len(rev_records),
                "paths_ok_count": rev_ok,
                "all_paths_ok": all_ok,
                "algorithm": ALGORITHM,
                "a_star_used_for_navigation": False,
                "grid_free_node_count": int(planner.free_node_count),
                "extra_blocker_ids": [f"HZ_{mid}" for mid in hot_machines],
                "active_total_length_mm": rev_total,
                "active_total_waypoint_count": int(sum(int(r["waypoint_count"]) for r in rev_records)),
                "active_min_clearance_mm": _round3(rev_min_clear),
                "active_max_detour_ratio": _round3(rev_max_detour),
                "active_min_distance_to_hot_zones_mm": _round3(rev_min_hot_dist),
                "all_active_paths_avoid_hot_zones": rev_all_avoid,
                "affected_count": len(rev_rrs),
                "affected_task_ids": [rr["task_id"] for rr in rev_rrs],
                "reassigned_task_ids": [rr["task_id"] for rr in rev_rrs if rr["cause"] == "machine_substitution"],
                "hot_zone_avoidance_task_ids": [rr["task_id"] for rr in rev_rrs if rr["cause"] == "hot_zone_avoidance"],
                "path_changed_task_ids": changed_task_ids,
                "length_delta_vs_previous_revision_mm": _round3(rev_total - previous_total_length_mm),
                "elapsed_ms": round((time.perf_counter() - t_plan0) * 1000.0, 2),
            }
            previous_total_length_mm = rev_total
            revision_summaries.append(rev_summary)
            revision_paths.append(
                {
                    "revision": revision,
                    "alarm_event_id": alarm_id,
                    "trigger_machine": machine_id,
                    "trigger_reason": reason,
                    "hot_machines": list(hot_machines),
                    "hot_zones": [dict(z) for z in hot_zones],
                    "substitutes": [dict(s) for s in substitute_rows],
                    "tasks": rev_records,
                }
            )

            # --- 告警事件与 MQTT 告警/重规划批次消息 ---
            alarm_event: dict[str, Any] = {
                "event_id": alarm_id,
                "alarm_id": alarm_id,
                "machine_id": machine_id,
                "sensor_id": sensor_id,
                "sensor_type": sensor_type,
                "reason": reason,
                "level": ALARM_LEVEL,
                "handling_status": REROUTE_LEVEL if all_ok else "OPEN",
                "value": value,
                "threshold": row["threshold_alarm"],
                "threshold_warning": row["threshold_warning"],
                "unit": row["unit"],
                "ts": ts_event,
                "tick": tick,
                "mission_t_s": round(mission_t + MISSION_T_ALARM_OFFSET_S, 3),
                "revision": revision,
                "hot_zone_id": prev_trigger_zone["hot_zone_id"],
                "hot_zone_margin_mm": HOT_ZONE_MARGIN_MM,
                "reroute_ids": [rr["reroute_id"] for rr in rev_rrs],
                "reroute_message_id": f"RB-{revision:02d}",
                "mqtt_topic": mt.alarm_topic(group_id),
                "handling_note": "hot zone excluded; all 13 tasks re-planned with Dijkstra; affected tasks rerouted",
            }
            alarms.append(alarm_event)

            alarm_payload = mt.make_alarm_payload(
                event_type=reason,
                machine_id=machine_id,
                sensor_id=sensor_id,
                level=ALARM_LEVEL,
                value=value,
                threshold=row["threshold_alarm"],
                ts=ts_event,
            )
            messages.append({"message_type": "alarm", "topic": mt.alarm_topic(group_id), "payload": alarm_payload})

            affected_ids = [rr["task_id"] for rr in rev_rrs]
            rr_ids = [rr["reroute_id"] for rr in rev_rrs]
            batch_id = f"RB-{revision:02d}"
            reroute_payload = mt.make_reroute_payload(
                reroute_id=batch_id,
                revision=revision,
                trigger_machine=machine_id,
                trigger_reason=reason,
                hot_zone=prev_trigger_zone,
                affected_tasks=affected_ids,
                ts=ts_event,
                reroute_ids=rr_ids,
            )
            messages.append({"message_type": "reroute", "topic": mt.reroute_topic(group_id), "payload": reroute_payload})
            reroute_batches.append(
                {
                    "reroute_message_id": batch_id,
                    "revision": revision,
                    "alarm_event_id": alarm_id,
                    "trigger_machine": machine_id,
                    "trigger_reason": reason,
                    "hot_zone_id": prev_trigger_zone["hot_zone_id"],
                    "affected_tasks": affected_ids,
                    "reroute_ids": rr_ids,
                    "ts": ts_event,
                    "mqtt_topic": mt.reroute_topic(group_id),
                    "payload": reroute_payload,
                }
            )
            event_log.append(
                {
                    "event": "alarm_raised",
                    "alarm_id": alarm_id,
                    "revision": revision,
                    "ts": ts_event,
                    "machine_id": machine_id,
                    "sensor_id": sensor_id,
                    "reason": reason,
                    "level": ALARM_LEVEL,
                    "value": value,
                    "threshold": row["threshold_alarm"],
                    "hot_zone_id": prev_trigger_zone["hot_zone_id"],
                }
            )
            event_log.append(
                {
                    "event": "reroute_applied",
                    "reroute_message_id": batch_id,
                    "revision": revision,
                    "ts": ts_event,
                    "trigger_machine": machine_id,
                    "hot_machines": list(hot_machines),
                    "hot_zone_ids": [z["hot_zone_id"] for z in hot_zones],
                    "affected_task_ids": affected_ids,
                    "reroute_ids": rr_ids,
                    "substitute_machine": sub_map.get(machine_id, ""),
                    "replanned_task_count": len(rev_records),
                    "all_paths_ok": all_ok,
                    "active_total_length_mm": rev_total,
                }
            )
            action_log.append(
                f"[revision {revision}] alarm {alarm_id}: {machine_id} {reason} ({sensor_id}={value}, threshold={row['threshold_alarm']}); "
                f"hot zone {prev_trigger_zone['hot_zone_id']} margin={HOT_ZONE_MARGIN_MM:.0f} mm; substitute {machine_id}->{sub_map.get(machine_id)}; "
                f"13 tasks re-planned by Dijkstra; affected {affected_ids} -> {rr_ids}; active total {rev_total:.3f} mm"
            )

            active = new_active

    # --- 机器人沿 A* 工艺顺序执行最终激活路径（revision 2，热区全部排除）---
    robot_rows: list[dict[str, Any]] = []
    mission_t = MISSION_T_ROBOT_START_S
    for tid in astar_order:
        ac = active[tid]
        rec = ac["record"]
        wps = list(rec["waypoints"])
        n = len(wps)
        for idx, wp in enumerate(wps):
            x = float(wp["x_mm"])
            y = float(wp["y_mm"])
            if idx < n - 1:
                yaw = math.degrees(math.atan2(float(wps[idx + 1]["y_mm"]) - y, float(wps[idx + 1]["x_mm"]) - x))
            elif n >= 2:
                yaw = math.degrees(math.atan2(y - float(wps[idx - 1]["y_mm"]), x - float(wps[idx - 1]["x_mm"])))
            else:
                yaw = 0.0
            ts = _ts_at(base, mission_t)
            wp_index = int(wp.get("waypoint_index", idx))
            robot_rows.append(
                {
                    "seq": len(robot_rows) + 1,
                    "ts": ts,
                    "mission_t_s": round(mission_t, 3),
                    "robot_id": ROBOT_ID,
                    "task_id": tid,
                    "active_revision": ac["revision"],
                    "reroute_id": ac["first_reroute_id"] or "",
                    "substitute_machine": ac["substitute_machine"] or "",
                    "waypoint_index": wp_index,
                    "x_mm": _round3(x),
                    "y_mm": _round3(y),
                    "yaw_deg": _round3(yaw),
                    "mqtt_topic": mt.robot_pose_topic(group_id),
                }
            )
            payload = mt.make_robot_pose_payload(ROBOT_ID, tid, wp_index, x, y, yaw, ts=ts)
            messages.append({"message_type": "robot_pose", "topic": mt.robot_pose_topic(group_id), "payload": payload})
            mission_t = round(mission_t + MISSION_T_POSE_STEP_S, 3)
        event_log.append(
            {
                "event": "task_executed",
                "task_id": tid,
                "ts": ts,
                "active_revision": ac["revision"],
                "reroute_id": ac["first_reroute_id"] or "",
                "source": ac["source"],
                "target": ac["target"],
                "substitute_machine": ac["substitute_machine"] or "",
                "waypoint_count": n,
                "path_length_mm": _round3(float(rec["path_length_mm"])),
            }
        )
        action_log.append(
            f"execute {tid}: {ac['source']}->{ac['target']} ({n} waypoints, {float(rec['path_length_mm']):.3f} mm, "
            f"active revision {ac['revision']}, reroute {ac['first_reroute_id'] or '-'})"
        )

    # --- 结束快照（CNC_02 温度回落；隔离仍保持到任务结束；不应再触发新告警）---
    mission_t_final = round(mission_t + MISSION_T_FINAL_GAP_S, 3)
    unexpected_alarms = run_snapshot(3, mission_t_final, RECOVERY_OVERRIDES)
    if unexpected_alarms:
        raise RuntimeError(f"unexpected new alarm(s) in final snapshot: {[r['sensor_id'] for _, r in unexpected_alarms]}")

    # --- 最终激活任务表 ---
    final_tasks: list[dict[str, Any]] = []
    for tid in astar_order:
        ac = active[tid]
        rec = ac["record"]
        pts = _record_points(rec)
        min_hot_dist = _min_distance_to_zones(pts, hot_zones)
        final_tasks.append(
            {
                "task_id": tid,
                "name": str(rec.get("name", "")),
                "original_source": ac["original_source"],
                "original_target": ac["original_target"],
                "source": ac["source"],
                "target": ac["target"],
                "source_port": ac["source_port"],
                "target_port": ac["target_port"],
                "substitute_machine": ac["substitute_machine"] or "",
                "active_revision": ac["revision"],
                "reroute_id": ac["first_reroute_id"] or "",
                "last_reroute_id": ac["last_reroute_id"] or "",
                "algorithm": str(rec["algorithm"]),
                "path_length_mm": _round3(float(rec["path_length_mm"])),
                "waypoint_count": int(rec["waypoint_count"]),
                "min_clearance_mm": _round3(float(rec["min_clearance_mm"])),
                "detour_ratio": _round3(float(rec["detour_ratio"])),
                "path_ok": bool(rec["path_ok"]),
                "min_distance_to_hot_zones_mm": _round3(min_hot_dist),
                "avoided_all_hot_zones": bool((not _enters_any_hot_zone(pts, hot_zones)) and min_hot_dist > 0.0),
            }
        )

    final_total_length_mm = _round3(sum(float(t["path_length_mm"]) for t in final_tasks))
    final_total_waypoints = int(sum(int(t["waypoint_count"]) for t in final_tasks))
    delta_vs_initial_mm = _round3(final_total_length_mm - initial_total_length_mm)
    delta_percent = _round3(delta_vs_initial_mm / initial_total_length_mm * 100.0) if initial_total_length_mm else 0.0

    sensor_counts = {
        "ticks": sorted({int(r["tick"]) for r in sensor_rows}),
        "tick_count": len({int(r["tick"]) for r in sensor_rows}),
        "sensor_rows": len(sensor_rows),
        "normal_rows": sum(1 for r in sensor_rows if r["status"] == "NORMAL"),
        "warning_rows": sum(1 for r in sensor_rows if r["status"] == "WARNING"),
        "alarm_rows": sum(1 for r in sensor_rows if r["status"] == "ALARM"),
        "alarm_events": len(alarms),
        "warning_only_rows": sum(1 for r in sensor_rows if r["status"] == "WARNING" and not r["alarm_event_id"]),
    }

    return {
        "mission_id": mission_id,
        "generated_at": generated_at,
        "group_id": group_id,
        "qos": int(qos),
        "robot_id": ROBOT_ID,
        "hot_zone_margin_mm": HOT_ZONE_MARGIN_MM,
        "astar_order": astar_order,
        "initial_total_length_mm": initial_total_length_mm,
        "initial_total_waypoints": initial_total_waypoints,
        "final_total_length_mm": final_total_length_mm,
        "final_total_waypoints": final_total_waypoints,
        "delta_vs_initial_mm": delta_vs_initial_mm,
        "delta_percent": delta_percent,
        "sensor_rows": sensor_rows,
        "reroutes": reroutes,
        "alarms": alarms,
        "reroute_batches": reroute_batches,
        "revision_summaries": revision_summaries,
        "revision_paths": revision_paths,
        "robot_rows": robot_rows,
        "final_tasks": final_tasks,
        "hot_machines": list(hot_machines),
        "hot_zones": [dict(z) for z in hot_zones],
        "substitute_rows": [dict(s) for s in substitute_rows],
        "messages": messages,
        "event_log": event_log,
        "action_log": action_log,
        "sensor_counts": sensor_counts,
        "alarm_message_count": len(alarms),
        "reroute_message_count": len(reroute_batches),
        "reroute_event_count": len(reroutes),
        "sensor_message_count": len(sensor_rows),
        "pose_message_count": len(robot_rows),
        "mission_t_final": mission_t_final,
        "paths_final_path": paths_final_path,
        "route_csv_path": route_csv_path,
        "data_path": output_dir / "factory_data.json",
        "build_elapsed_ms": round((time.perf_counter() - t_mission0) * 1000.0, 2),
    }


# ---------------------------------------------------------------------------
# 文档构建（events.json / reroute_paths.json / mission_summary.json）
# ---------------------------------------------------------------------------


def _project_fields(factory_data: dict[str, Any]) -> dict[str, str]:
    project = factory_data.get("project", {})
    return {
        "group_name": str(project.get("group_name", "")),
        "project_object": str(project.get("object", "")),
    }


def build_events_doc(mission: dict[str, Any], factory_data: dict[str, Any]) -> dict[str, Any]:
    generated_at = str(mission["generated_at"])
    return {
        "schema_version": SCHEMA_VERSION,
        "artifact": ARTIFACT_EVENTS,
        "generated_at": generated_at,
        "ts": generated_at,
        "author_role": "P4/R4",
        **_project_fields(factory_data),
        "mission_id": mission["mission_id"],
        "scenario_name": "cnc_02_overheat_and_cnc_04_fault",
        "robot_id": mission["robot_id"],
        "hot_zone_margin_mm": mission["hot_zone_margin_mm"],
        "alert_levels": list(factory_rules.FACTORY_RULES["alert_levels"]),
        "alarm_count": len(mission["alarms"]),
        "alarms": mission["alarms"],
        "reroute_count": len(mission["reroutes"]),
        "reroutes": mission["reroutes"],
        "reroute_batch_count": len(mission["reroute_batches"]),
        "reroute_batches": mission["reroute_batches"],
        "faulted_machines": mission["hot_machines"],
        "hot_zones": mission["hot_zones"],
        "substitutes": mission["substitute_rows"],
        "event_log": mission["event_log"],
        "action_log": mission["action_log"],
    }


def build_reroute_paths_doc(mission: dict[str, Any], factory_data: dict[str, Any]) -> dict[str, Any]:
    generated_at = str(mission["generated_at"])
    revisions = mission["revision_paths"]
    final_records = revisions[-1]["tasks"] if revisions else []
    return {
        "schema_version": SCHEMA_VERSION,
        "artifact": ARTIFACT_PATHS,
        "generated_at": generated_at,
        "ts": generated_at,
        "author_role": "P4/R4",
        **_project_fields(factory_data),
        "mission_id": mission["mission_id"],
        "algorithm": ALGORITHM,
        "a_star_used_for_navigation": False,
        "navigation_note": "all 13 tasks in every revision are planned by path_planner.GridPlanner Dijkstra; A* order only comes from T6",
        "safety_clearance_min_mm": float(factory_rules.FACTORY_RULES["safety_clearance_min_mm"]),
        "max_detour_ratio": float(factory_rules.FACTORY_RULES["max_detour_ratio"]),
        "hot_zone_margin_mm": mission["hot_zone_margin_mm"],
        "revision_count": len(revisions),
        "revisions": revisions,
        "final_active_revision": int(revisions[-1]["revision"]) if revisions else 0,
        "final_active_tasks": final_records,
    }


# ---------------------------------------------------------------------------
# 逐项检查（mission_summary.json 的 checks）
# ---------------------------------------------------------------------------


def evaluate_checks(ctx: dict[str, Any]) -> list[dict[str, Any]]:
    mission = ctx["mission"]
    factory_data = ctx["factory_data"]
    session = ctx["session_back"]
    events_back = ctx["events_back"]
    paths_back = ctx["paths_back"]
    sensor_back = ctx["sensor_back"]
    reroute_back = ctx["reroute_back"]
    robot_back = ctx["robot_back"]
    outputs = ctx["outputs"]
    summary_preview = ctx["summary_preview"]
    repo_root = ctx["repo_root"]

    checks: list[dict[str, Any]] = []

    def add_check(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    machines_by_id = {str(m["id"]): m for m in factory_data.get("machines", [])}
    all_task_ids = {str(t["task_id"]) for t in factory_data.get("tasks", [])}
    astar_order = list(mission["astar_order"])
    alarms = mission["alarms"]
    rr = mission["reroutes"]
    rev_summaries = mission["revision_summaries"]
    final_records = mission["revision_paths"][-1]["tasks"] if mission["revision_paths"] else []
    final_tasks = mission["final_tasks"]
    final_by_task = {str(f["task_id"]): f for f in final_tasks}
    robot_rows = mission["robot_rows"]
    hot_machines = mission["hot_machines"]
    zones = mission["hot_zones"]
    rr_ids = [str(r["reroute_id"]) for r in rr]
    hot1 = set(rev_summaries[0]["hot_machines"]) if rev_summaries else set()
    hot2 = set(rev_summaries[1]["hot_machines"]) if len(rev_summaries) > 1 else set()

    # 1. 输入与 A* 顺序
    sources = ctx["sources"]
    input_hashes_ok = all(len(str(sources.get(k, ""))) == 64 for k in ("factory_data_sha256", "paths_final_sha256", "route_csv_sha256"))
    add_check(
        "inputs_available_and_astar_order_has_13_tasks",
        len(astar_order) == 13 and set(astar_order) == all_task_ids and input_hashes_ok,
        f"astar_order={astar_order}; input hashes recorded={input_hashes_ok}",
    )

    # 2. 传感器日志规模 4 tick × 21
    sensor_rows = mission["sensor_rows"]
    ticks = sorted({int(r["tick"]) for r in sensor_rows})
    pairs = {(int(r["tick"]), str(r["sensor_id"])) for r in sensor_rows}
    per_tick_ok = all(sum(1 for r in sensor_rows if int(r["tick"]) == t) == 21 for t in ticks)
    add_check(
        "sensor_log_4_ticks_x_21_sensors",
        len(sensor_rows) == 84 and ticks == [0, 1, 2, 3] and len(pairs) == 84 and per_tick_ok,
        f"rows={len(sensor_rows)}/84, ticks={ticks}, unique_tick_sensor_pairs={len(pairs)}/84",
    )

    # 3. 状态判定与单一来源一致
    rule_ok = sum(
        1 for r in sensor_rows
        if str(r["status"]) == factory_rules.classify_reading(str(r["type"]), r["value"])
    )
    status_values_ok = all(str(r["status"]) in {"NORMAL", "WARNING", "ALARM"} for r in sensor_rows)
    add_check(
        "sensor_status_matches_factory_rules_single_source",
        rule_ok == len(sensor_rows) == 84 and status_values_ok,
        f"status=classify_reading matched {rule_ok}/84 (thresholds temperature 70/80 deg_c, vibration 4.5/7.0 mm/s, status fault->ALARM)",
    )

    # 4. 四个告警等级都出现
    levels = {str(r["status"]) for r in sensor_rows} | {str(a["level"]) for a in alarms} | {str(a["handling_status"]) for a in alarms} | {str(r["level"]) for r in rr}
    expected_levels = {"NORMAL", "WARNING", "ALARM", "REROUTED"}
    add_check(
        "alert_levels_normal_warning_alarm_rerouted_all_present",
        expected_levels.issubset(levels),
        f"observed_levels={sorted(levels)}",
    )

    # 5. 两条告警事件字段与阈值
    alarm_fields_ok = bool(
        len(alarms) == 2
        and alarms[0]["alarm_id"] == "ALM-01"
        and alarms[0]["machine_id"] == "CNC_02"
        and alarms[0]["sensor_id"] == "cnc_02_temperature"
        and alarms[0]["reason"] == "temperature_overlimit"
        and alarms[0]["level"] == "ALARM"
        and alarms[0]["handling_status"] == "REROUTED"
        and alarms[0]["revision"] == 1
        and abs(float(alarms[0]["value"]) - 84.0) <= 1e-9
        and alarms[0]["threshold"] is not None
        and abs(float(alarms[0]["threshold"]) - 80.0) <= 1e-9
        and alarms[1]["alarm_id"] == "ALM-02"
        and alarms[1]["machine_id"] == "CNC_04"
        and alarms[1]["sensor_id"] == "cnc_04_status"
        and alarms[1]["reason"] == "machine_fault"
        and alarms[1]["level"] == "ALARM"
        and alarms[1]["handling_status"] == "REROUTED"
        and alarms[1]["revision"] == 2
        and str(alarms[1]["value"]) == "fault"
        and alarms[1]["threshold"] is None
    )
    add_check(
        "alarm_events_raised_for_scenario_with_factory_rules_thresholds",
        alarm_fields_ok and alarms[0]["hot_zone_id"] == "HZ_CNC_02" and alarms[1]["hot_zone_id"] == "HZ_CNC_04",
        f"alarms={[(a['alarm_id'], a['machine_id'], a['reason'], a['value'], a['threshold']) for a in alarms]}",
    )

    # 6. 边沿触发：持续 ALARM 不重复生成告警事件
    alarm_event_ids = [str(r["alarm_event_id"]) for r in sensor_rows if str(r["alarm_event_id"])]
    cnc02_temp_alarm_rows = sum(1 for r in sensor_rows if r["sensor_id"] == "cnc_02_temperature" and r["status"] == "ALARM")
    cnc04_status_alarm_rows = sum(1 for r in sensor_rows if r["sensor_id"] == "cnc_04_status" and r["status"] == "ALARM")
    cnc02_recovered_rows = sum(1 for r in sensor_rows if r["sensor_id"] == "cnc_02_temperature" and int(r["tick"]) == 3 and r["status"] == "NORMAL")
    add_check(
        "alarm_edge_triggered_no_duplicate_for_persistent_alarm",
        sorted(alarm_event_ids) == ["ALM-01", "ALM-02"]
        and cnc02_temp_alarm_rows == 2 and cnc04_status_alarm_rows == 2 and cnc02_recovered_rows == 1,
        f"event_ids_on_rows={alarm_event_ids} (1 each), cnc_02_temperature ALARM rows={cnc02_temp_alarm_rows} (ticks 1,2), "
        f"cnc_04_status ALARM rows={cnc04_status_alarm_rows} (ticks 2,3), recovered normal rows={cnc02_recovered_rows}",
    )

    # 7. 热区矩形 = 机台矩形外扩 200 mm
    margin = float(factory_rules.ALARM_REROUTE_RULES["hot_zone_margin_mm"])
    zone_ok = [z["hot_zone_id"] for z in zones] == ["HZ_CNC_02", "HZ_CNC_04"]
    zone_details: list[str] = []
    for zone in zones:
        machine = machines_by_id.get(str(zone["machine_id"]))
        if machine is None:
            zone_ok = False
            continue
        expected = pp.rect_from_dict(machine).expand(margin)
        same = (
            abs(float(zone["x_min_mm"]) - expected.x_min) <= 1e-6
            and abs(float(zone["y_min_mm"]) - expected.y_min) <= 1e-6
            and abs(float(zone["x_max_mm"]) - expected.x_max) <= 1e-6
            and abs(float(zone["y_max_mm"]) - expected.y_max) <= 1e-6
            and abs(float(zone["machine_x_min_mm"]) - float(machine["x_min"])) <= 1e-6
            and abs(float(zone["margin_mm"]) - margin) <= 1e-6
        )
        zone_ok = zone_ok and same
        zone_details.append(
            f"{zone['hot_zone_id']}=[{zone['x_min_mm']:.0f},{zone['y_min_mm']:.0f},{zone['x_max_mm']:.0f},{zone['y_max_mm']:.0f}]"
        )
    add_check(
        "hot_zones_equal_machine_rect_expanded_by_hot_zone_margin",
        zone_ok and margin > float(factory_rules.FACTORY_RULES["safety_clearance_min_mm"]),
        f"margin_mm={margin}; " + ", ".join(zone_details),
    )

    # 8. 改派到最近的健康 CNC
    def _subs_of(summary: dict[str, Any]) -> dict[str, str]:
        return {str(s["failed_machine"]): str(s["substitute_machine"]) for s in summary.get("substitutes", [])}

    subs1 = _subs_of(rev_summaries[0]) if rev_summaries else {}
    subs2 = _subs_of(rev_summaries[1]) if len(rev_summaries) > 1 else {}
    nearest1, _ = choose_substitute("CNC_02", machines_by_id, list(hot1)) if "CNC_02" in hot1 else (None, [])
    nearest2, _ = choose_substitute("CNC_04", machines_by_id, list(hot2)) if "CNC_04" in hot2 else (None, [])
    sub_ok = (
        subs1 == {"CNC_02": "CNC_01"}
        and subs2 == {"CNC_02": "CNC_01", "CNC_04": "CNC_03"}
        and nearest1 == subs1.get("CNC_02")
        and nearest2 == subs2.get("CNC_04")
        and all(sub not in hot_machines and str(sub).startswith(str(factory_rules.ALARM_REROUTE_RULES["substitute_candidate_prefix"])) for sub in subs2.values())
        and all(subs2.get(failed) != failed for failed in subs2)
    )
    add_check(
        "machine_substitution_nearest_healthy_cnc",
        sub_ok,
        f"rev1_substitutes={subs1} (nearest healthy CNC to CNC_02); rev2_substitutes={subs2} (nearest healthy CNC to CNC_04, CNC_02 isolated)",
    )

    # 9. revision 单调 + RR 编号连续 + 每个 revision 内按 A* 顺序
    expected_rr_ids = [f"RR-{i:02d}" for i in range(1, len(rr) + 1)]
    rr_revisions = [int(r["revision"]) for r in rr]
    rr_order_ok = True
    for i in range(len(rr) - 1):
        if rr[i]["revision"] == rr[i + 1]["revision"]:
            if astar_order.index(str(rr[i]["task_id"])) >= astar_order.index(str(rr[i + 1]["task_id"])):
                rr_order_ok = False
    add_check(
        "reroute_revisions_monotonic_and_rr_ids_sequential",
        rr_ids == expected_rr_ids
        and sorted(set(rr_revisions)) == [1, 2]
        and rr_revisions == sorted(rr_revisions)
        and [int(a["revision"]) for a in alarms] == [1, 2]
        and [int(s["revision"]) for s in rev_summaries] == [1, 2]
        and rr_order_ok,
        f"reroute_ids={rr_ids}; revisions={rr_revisions}; alarm_revisions={[a['revision'] for a in alarms]}; "
        f"rev1_tasks={[r['task_id'] for r in rr if r['revision'] == 1]}; rev2_tasks={[r['task_id'] for r in rr if r['revision'] == 2]}",
    )

    # 10. reroute_log.csv / events.json / mission 三处计数一致
    per_rev_counts_ok = all(
        sum(1 for r in rr if int(r["revision"]) == int(s["revision"])) == int(s["affected_count"])
        for s in rev_summaries
    )
    events_counts_ok = (
        int(events_back.get("alarm_count", -1)) == len(alarms) == 2
        and int(events_back.get("reroute_count", -1)) == len(rr)
        and int(events_back.get("reroute_batch_count", -1)) == len(mission["reroute_batches"]) == 2
        and [str(x["reroute_id"]) for x in events_back.get("reroutes", [])] == rr_ids
        and [str(x["alarm_id"]) for x in events_back.get("alarms", [])] == ["ALM-01", "ALM-02"]
    )
    csv_counts_ok = (
        len(sensor_back) == 84
        and len(reroute_back) == len(rr)
        and [x["reroute_id"] for x in reroute_back] == rr_ids
        and [x["task_id"] for x in reroute_back] == [str(r["task_id"]) for r in rr]
        and len(robot_back) == len(robot_rows)
    )
    add_check(
        "alarm_and_reroute_counts_consistent_across_events_reroute_log_and_mission",
        per_rev_counts_ok and events_counts_ok and csv_counts_ok,
        f"alarms={len(alarms)}, reroute_entries={len(rr)} (rev1={sum(1 for r in rr if r['revision'] == 1)}, "
        f"rev2={sum(1 for r in rr if r['revision'] == 2)}), reroute_messages={len(mission['reroute_batches'])}; "
        f"csv rows: sensor={len(sensor_back)}, reroute={len(reroute_back)}, robot={len(robot_back)}",
    )

    # 11. 每个 revision 全量 13 条任务均用 Dijkstra 重规划
    replan_ok = len(mission["revision_paths"]) == 2
    rev_details: list[str] = []
    for rev_doc, rev_sum in zip(mission["revision_paths"], rev_summaries):
        tasks_rev = rev_doc.get("tasks", [])
        rev_ok = (
            len(tasks_rev) == 13
            and {str(t["task_id"]) for t in tasks_rev} == all_task_ids
            and all(str(t["algorithm"]) == "Dijkstra" and bool(t["path_ok"]) for t in tasks_rev)
            and int(rev_sum["replanned_task_count"]) == 13
            and int(rev_sum["paths_ok_count"]) == 13
            and bool(rev_sum["all_paths_ok"])
            and str(rev_sum["algorithm"]) == "Dijkstra"
            and rev_sum["a_star_used_for_navigation"] is False
        )
        replan_ok = replan_ok and rev_ok
        rev_details.append(
            f"rev{rev_doc['revision']}: tasks={len(tasks_rev)}/13, algorithm=Dijkstra, free_nodes={rev_sum['grid_free_node_count']}, "
            f"total={rev_sum['active_total_length_mm']:.3f} mm, affected={rev_sum['affected_count']}"
        )
    add_check(
        "all_13_tasks_replanned_with_dijkstra_in_every_revision",
        replan_ok and paths_back.get("a_star_used_for_navigation") is False and paths_back.get("algorithm") == "Dijkstra",
        "; ".join(rev_details),
    )

    # 12. 最终激活路径：path_ok + 最小间隙 >= 60 + 绕行比 < 3
    clearance_tol = 1e-6
    final_ok = len(final_records) == 13
    for rec in final_records:
        checks_map = rec.get("checks", {})
        final_ok = final_ok and bool(rec["path_ok"]) and all(bool(v) for v in checks_map.values())
        final_ok = final_ok and float(rec["min_clearance_mm"]) >= 60.0 - clearance_tol
        final_ok = final_ok and float(rec["detour_ratio"]) < 3.0 - 1e-9
        final_ok = final_ok and str(rec["algorithm"]) == "Dijkstra"
    min_clear_final = min(float(r["min_clearance_mm"]) for r in final_records)
    max_detour_final = max(float(r["detour_ratio"]) for r in final_records)
    add_check(
        "final_active_13_paths_ok_min_clearance_ge_60_and_detour_ratio_lt_3",
        final_ok,
        f"paths_ok=13/13; min_clearance_mm={min_clear_final:.3f} (>=60); max_detour_ratio={max_detour_final:.3f} (<3)",
    )

    # 13. 最终激活路径全部避开所有热区
    min_hot_dist = float("inf")
    any_enters = False
    for rec in final_records:
        pts = _record_points(rec)
        if _enters_any_hot_zone(pts, zones):
            any_enters = True
        min_hot_dist = min(min_hot_dist, _min_distance_to_zones(pts, zones))
    flags_ok = all(bool(f["avoided_all_hot_zones"]) for f in final_tasks)
    rev_avoid_ok = all(bool(s["all_active_paths_avoid_hot_zones"]) for s in rev_summaries)
    add_check(
        "all_active_paths_avoid_all_hot_zones",
        (not any_enters) and min_hot_dist > 0.0 and flags_ok and rev_avoid_ok,
        f"hot_zones={[z['hot_zone_id'] for z in zones]}; enters_any={any_enters}; "
        f"min_distance_to_hot_zone_mm={min_hot_dist:.3f}; every_revision_avoided={rev_avoid_ok}",
    )

    # 14. 受影响旧路径全部重规划且新路径避开热区（含未直接接触故障机台但旧路径穿过热区的任务）
    rr_ok = all(
        (bool(r["old_path_entered_hot_zone"]) or str(r["cause"]) == "machine_substitution")
        and bool(r["new_path_avoided_hot_zone"])
        and float(r["new_min_distance_to_hot_zone_mm"]) > 0.0
        for r in rr
    )
    affected_covers_rr = all(
        list(s["affected_task_ids"]) == [str(r["task_id"]) for r in rr if int(r["revision"]) == int(s["revision"])]
        for s in rev_summaries
    )
    hz_avoid_tasks = [r for r in rr if str(r["cause"]) == "hot_zone_avoidance"]
    hz_avoid_list = [(str(r["reroute_id"]), str(r["task_id"]), "rev" + str(r["revision"])) for r in hz_avoid_tasks]
    add_check(
        "affected_old_paths_all_rerouted_and_new_paths_avoid_hot_zone",
        rr_ok and affected_covers_rr and len(hz_avoid_tasks) >= 1,
        f"reroute_entries={len(rr)}, machine_substitution={sum(1 for r in rr if r['cause'] == 'machine_substitution')}, "
        f"hot_zone_avoidance={hz_avoid_list}",
    )

    # 15. 进出故障机台的任务全部改派，最终激活计划不再使用故障/隔离机台
    expected_reassigned = {
        "T02": "CNC_01",
        "T06": "CNC_01",
        "T11": "CNC_01",
        "T04": "CNC_03",
        "T08": "CNC_03",
        "T13": "CNC_03",
    }
    reassign_ok = True
    for tid, sub in expected_reassigned.items():
        task_final = final_by_task.get(tid, {})
        reassign_ok = reassign_ok and str(task_final.get("substitute_machine", "")) == sub
        reassign_ok = reassign_ok and sub in (str(task_final.get("source", "")), str(task_final.get("target", "")))
    no_hot_usage = all(
        str(f["source"]) not in hot_machines and str(f["target"]) not in hot_machines
        for f in final_tasks
    )
    sub_rr_count = sum(1 for r in rr if str(r["cause"]) == "machine_substitution")
    rev1_aff = {str(r["task_id"]) for r in rr if int(r["revision"]) == 1}
    rev2_aff = {str(r["task_id"]) for r in rr if int(r["revision"]) == 2}
    add_check(
        "tasks_touching_faulty_machines_reassigned_to_healthy_substitutes",
        reassign_ok
        and no_hot_usage
        and sub_rr_count == 6
        and {"T02", "T06", "T11"}.issubset(rev1_aff)
        and {"T04", "T08", "T13"}.issubset(rev2_aff),
        f"expected_reassigned={expected_reassigned}; machine_substitution_reroutes={sub_rr_count}; no_final_task_uses_hot_machine={no_hot_usage}",
    )

    # 16. 机器人位姿日志覆盖 A* 顺序 13 条任务的最终路径航点
    task_seq: list[str] = []
    for row in robot_rows:
        if not task_seq or task_seq[-1] != str(row["task_id"]):
            task_seq.append(str(row["task_id"]))
    expected_pts: list[tuple[float, float]] = []
    for rec in final_records:
        expected_pts.extend(_record_points(rec))
    pts_ok = len(robot_rows) == len(expected_pts)
    if pts_ok:
        for row, (ex, ey) in zip(robot_rows, expected_pts):
            if abs(float(row["x_mm"]) - ex) > 1e-3 or abs(float(row["y_mm"]) - ey) > 1e-3 or not math.isfinite(float(row["yaw_deg"])):
                pts_ok = False
                break
    pose_msgs = [m for m in mission["messages"] if m.get("message_type") == "robot_pose"]
    add_check(
        "robot_position_log_covers_astar_order_and_final_waypoints",
        task_seq == astar_order and pts_ok and len(pose_msgs) == len(robot_rows) and len(robot_rows) == mission["final_total_waypoints"],
        f"tasks_executed={len(task_seq)}/13 in A* order={task_seq == astar_order}; position_rows={len(robot_rows)}, "
        f"final_waypoint_total={mission['final_total_waypoints']}, robot_pose_messages={len(pose_msgs)}",
    )

    # 17. reroute_paths.json 保存 revision 1/2 全量 13 条路径 + 最终激活路径
    rp_ok = (
        int(paths_back.get("revision_count", -1)) == 2
        and len(paths_back.get("revisions", [])) == 2
        and [int(x["revision"]) for x in paths_back.get("revisions", [])] == [1, 2]
        and all(len(x.get("tasks", [])) == 13 and all(str(t["algorithm"]) == "Dijkstra" for t in x.get("tasks", [])) for x in paths_back.get("revisions", []))
        and len(paths_back.get("final_active_tasks", [])) == 13
        and int(paths_back.get("final_active_revision", -1)) == 2
        and paths_back.get("a_star_used_for_navigation") is False
    )
    add_check(
        "reroute_paths_store_all_13_tasks_for_each_revision",
        rp_ok,
        f"revisions={[(x.get('revision'), len(x.get('tasks', []))) for x in paths_back.get('revisions', [])]}; "
        f"final_active_tasks={len(paths_back.get('final_active_tasks', []))}/13",
    )

    # 18. 任务级真实 MQTT 会话（含告警/重规划消息）
    expected_unique_topics = 21 + 1 + 1 + 1  # 21 传感器主题 + robot/pose + alarm + reroute
    mqtt_ok = bool(
        session.get("overall") == "PASS"
        and int(session.get("passed_count", -1)) == int(session.get("check_count", -2))
        and int(session.get("failed_count", -1)) == 0
        and session.get("session_kind") == "mission_t8"
        and session.get("broker_mode") == "embedded"
        and session.get("host") == "127.0.0.1"
        and int(session.get("port", 0)) > 0
        and int(session.get("qos", 0)) == 1
        and int(session.get("pub_count", -1)) == int(session.get("recv_count", -2)) == len(mission["messages"])
        and int(session.get("lost_count", -1)) == 0
        and int(session.get("duplicate_count", -1)) == 0
        and int(session.get("payload_mismatch_count", -1)) == 0
        and int((session.get("broker") or {}).get("protocol_errors", -1)) == 0
        and int(session.get("sensor_message_count", -1)) == 84
        and int(session.get("sensor_rows", -1)) == 84
        and int(session.get("robot_pose_message_count", -1)) == len(robot_rows)
        and int(session.get("alarm_events", -1)) == 2
        and int(session.get("alarm_message_count", -1)) == 2
        and int(session.get("reroute_events", -1)) == len(rr)
        and int(session.get("reroute_message_count", -1)) == 2
        and int(session.get("unique_topic_count", -1)) == expected_unique_topics
        and session.get("evidence_valid") is True
    )
    add_check(
        "mqtt_mission_session_valid_with_alarm_and_reroute_events",
        mqtt_ok,
        f"overall={session.get('overall')}, checks={session.get('passed_count')}/{session.get('check_count')}, "
        f"broker={session.get('broker_mode')} {session.get('host')}:{session.get('port')}, pub/recv={session.get('pub_count')}/{session.get('recv_count')}, "
        f"lost={session.get('lost_count')}, dup={session.get('duplicate_count')}, mismatch={session.get('payload_mismatch_count')}, "
        f"alarm_events={session.get('alarm_events')}, reroute_events={session.get('reroute_events')} (messages={session.get('reroute_message_count')}), "
        f"unique_topics={session.get('unique_topic_count')}/{expected_unique_topics}, evidence_valid={session.get('evidence_valid')}",
    )

    # 19. 输出文件回读、CSV 表头 lower_snake_case、文件哈希
    sensor_headers = list(sensor_back[0].keys()) if sensor_back else []
    reroute_headers = list(reroute_back[0].keys()) if reroute_back else []
    robot_headers = list(robot_back[0].keys()) if robot_back else []
    headers_ok = (
        sensor_headers == SENSOR_COLUMNS
        and reroute_headers == REROUTE_COLUMNS
        and robot_headers == ROBOT_COLUMNS
        and all(KEY_PATTERN.match(h) for h in sensor_headers + reroute_headers + robot_headers)
    )
    sensor_csv_status_ok = True
    for row in sensor_back:
        value = row["value"] if row["type"] == "status" else float(row["value"])
        if str(row["status"]) != factory_rules.classify_reading(str(row["type"]), value):
            sensor_csv_status_ok = False
            break
    reroute_csv_ok = (
        [int(x["revision"]) for x in reroute_back] == rr_revisions
        and [x["cause"] for x in reroute_back] == [str(r["cause"]) for r in rr]
        and all(x["algorithm"] == "Dijkstra" and x["level"] == "REROUTED" for x in reroute_back)
        and {x["alarm_event_id"] for x in reroute_back} == {"ALM-01", "ALM-02"}
        and all(x["new_path_avoided_hot_zone"] == "true" for x in reroute_back)
    )
    robot_csv_ok = (
        len(robot_back) == len(robot_rows)
        and [x["task_id"] for x in robot_back] == [str(r["task_id"]) for r in robot_rows]
        and all(x["robot_id"] == ROBOT_ID and x["mqtt_topic"] == mt.robot_pose_topic(mission["group_id"]) for x in robot_back)
    )
    expected_outputs = {"sensor_log_csv", "reroute_log_csv", "robot_position_log_csv", "events_json", "reroute_paths_json", "mqtt_session_json"}
    outputs_ok = (
        set(outputs.keys()) == expected_outputs
        and all(len(str(v.get("sha256", ""))) == 64 and int(v.get("bytes", 0)) > 0 for v in outputs.values())
    )
    add_check(
        "outputs_readback_rows_csv_headers_and_sha256",
        len(sensor_back) == 84 and headers_ok and sensor_csv_status_ok and reroute_csv_ok and robot_csv_ok and outputs_ok,
        f"rows: sensor={len(sensor_back)}, reroute={len(reroute_back)}, robot={len(robot_back)}; headers lower_snake_case={headers_ok}; "
        f"sensor_csv_status_matches_rules={sensor_csv_status_ok}; reroute_csv_ok={reroute_csv_ok}; robot_csv_ok={robot_csv_ok}; outputs={len(outputs)}/6",
    )

    # 20. 所有 JSON key lower_snake_case
    docs_to_check = {
        "events_back": events_back,
        "paths_back": paths_back,
        "session_back": session,
        "summary_preview": summary_preview,
    }
    bad_keys: list[str] = []
    for name, doc in docs_to_check.items():
        for bad in _bad_json_keys(doc):
            bad_keys.append(f"{name}:{bad}")
    add_check(
        "all_json_keys_lower_snake_case",
        len(bad_keys) == 0,
        f"checked {len(docs_to_check)} JSON documents; bad_keys={bad_keys[:5]}",
    )

    # 21. 仓库干净：没有 __pycache__ / .pyc
    pycache_exists = (repo_root / "Python_Scripts" / "__pycache__").exists()
    pyc_files = [p.name for p in repo_root.rglob("*.pyc")]
    add_check(
        "no_python_bytecode_cache_in_repo",
        (not pycache_exists) and len(pyc_files) == 0,
        f"Python_Scripts/__pycache__ exists={pycache_exists}; pyc_files={len(pyc_files)}",
    )

    return checks


# ---------------------------------------------------------------------------
# mission_summary.json 与 CLI
# ---------------------------------------------------------------------------


def build_summary_doc(
    mission: dict[str, Any],
    factory_data: dict[str, Any],
    session: dict[str, Any],
    sources: dict[str, Any],
    outputs: dict[str, Any],
    checks: list[dict[str, Any]],
    elapsed_ms: float,
) -> dict[str, Any]:
    generated_at = str(mission["generated_at"])
    revs = mission["revision_summaries"]
    rr = mission["reroutes"]
    sub_tasks = [str(r["task_id"]) for r in rr if str(r["cause"]) == "machine_substitution"]
    hz_avoid_tasks = [str(r["task_id"]) for r in rr if str(r["cause"]) == "hot_zone_avoidance"]
    batch_keys = (
        "reroute_message_id",
        "revision",
        "alarm_event_id",
        "trigger_machine",
        "trigger_reason",
        "hot_zone_id",
        "affected_tasks",
        "reroute_ids",
        "ts",
        "mqtt_topic",
    )
    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    overall = "PASS" if checks and not failures else ("FAIL" if checks else "")
    return {
        "schema_version": SCHEMA_VERSION,
        "artifact": ARTIFACT_SUMMARY,
        "generated_at": generated_at,
        "ts": generated_at,
        "author_role": "P4/R4",
        **_project_fields(factory_data),
        "mission_id": mission["mission_id"],
        "scenario_name": "cnc_02_overheat_and_cnc_04_fault",
        "robot_id": mission["robot_id"],
        "alert_levels": list(factory_rules.FACTORY_RULES["alert_levels"]),
        "hot_zone_margin_mm": mission["hot_zone_margin_mm"],
        "hot_machines": mission["hot_machines"],
        "hot_zones": mission["hot_zones"],
        "substitutes": mission["substitute_rows"],
        "revision_count": len(revs),
        "revisions": revs,
        "alarm_count": len(mission["alarms"]),
        "alarms": mission["alarms"],
        "reroute_count": len(rr),
        "reroutes": rr,
        "reroute_batch_count": len(mission["reroute_batches"]),
        "reroute_batches": [{key: b[key] for key in batch_keys} for b in mission["reroute_batches"]],
        "active_tasks": mission["final_tasks"],
        "totals": {
            "initial_total_length_mm": mission["initial_total_length_mm"],
            "revision_1_total_length_mm": float(revs[0]["active_total_length_mm"]) if revs else None,
            "revision_2_total_length_mm": float(revs[1]["active_total_length_mm"]) if len(revs) > 1 else None,
            "final_total_length_mm": mission["final_total_length_mm"],
            "delta_vs_initial_mm": mission["delta_vs_initial_mm"],
            "delta_percent": mission["delta_percent"],
            "initial_total_waypoints": mission["initial_total_waypoints"],
            "final_total_waypoints": mission["final_total_waypoints"],
        },
        "counts": {
            "sensor_rows": len(mission["sensor_rows"]),
            "sensor_ticks": len(mission["sensor_counts"]["ticks"]),
            "normal_rows": mission["sensor_counts"]["normal_rows"],
            "warning_rows": mission["sensor_counts"]["warning_rows"],
            "alarm_rows": mission["sensor_counts"]["alarm_rows"],
            "alarm_events": len(mission["alarms"]),
            "reroute_events": len(rr),
            "reroute_revisions": len(revs),
            "reroute_messages": len(mission["reroute_batches"]),
            "reassigned_tasks": len(sub_tasks),
            "hot_zone_avoidance_tasks": len(hz_avoid_tasks),
            "tasks_executed": len({str(r["task_id"]) for r in mission["robot_rows"]}),
            "robot_position_rows": len(mission["robot_rows"]),
        },
        "sensor_counts": mission["sensor_counts"],
        "mqtt": {
            "session_file": "Output_Data/mqtt_session.json",
            "session_kind": session.get("session_kind"),
            "run_id": session.get("run_id"),
            "broker_mode": session.get("broker_mode"),
            "host": session.get("host"),
            "port": session.get("port"),
            "qos": session.get("qos"),
            "topic_prefix": session.get("topic_prefix"),
            "pub_count": session.get("pub_count"),
            "recv_count": session.get("recv_count"),
            "lost_count": session.get("lost_count"),
            "duplicate_count": session.get("duplicate_count"),
            "payload_mismatch_count": session.get("payload_mismatch_count"),
            "sensor_message_count": session.get("sensor_message_count"),
            "robot_pose_message_count": session.get("robot_pose_message_count"),
            "alarm_events": session.get("alarm_events"),
            "alarm_message_count": session.get("alarm_message_count"),
            "reroute_events": session.get("reroute_events"),
            "reroute_message_count": session.get("reroute_message_count"),
            "unique_topic_count": session.get("unique_topic_count"),
            "evidence_valid": session.get("evidence_valid"),
            "session_checks_passed": session.get("passed_count"),
            "session_check_count": session.get("check_count"),
            "session_overall": session.get("overall"),
        },
        "sources": sources,
        "outputs": outputs,
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": overall,
        "elapsed_ms": round(float(elapsed_ms), 2),
        "note": "T8 alarm + hot-zone exclusion + full-task Dijkstra replanning; all numbers are produced by this run (not copied from the reference site)",
    }


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 告警判定 + 热区排除 + 全任务重规划（P4/R4 · T8）")
    parser.add_argument("--mode", choices=["embedded", "null"], default="embedded", help="embedded 真实内嵌 broker（默认）；null 仅演示不计证据")
    parser.add_argument("--group-id", default=DEFAULT_GROUP_ID, help="主题中的 group_id（默认 group5）")
    parser.add_argument("--qos", type=int, default=DEFAULT_QOS, choices=[0, 1], help="QoS（默认 1）")
    parser.add_argument("--data", default=str(repo_root / "Output_Data" / "factory_data.json"), help="输入 factory_data.json")
    parser.add_argument("--no-write", action="store_true", help="只运行并校验，不写任何输出文件（用于回归/演示）")
    args = parser.parse_args(list(argv) if argv is not None else None)
    write_files = not bool(args.no_write)

    if args.mode == "null":
        print("null 模式仅用于 GUI 演示，不产生 T8 验收证据；请使用默认 embedded 模式。")
        return 2

    t0 = time.perf_counter()
    data_path = Path(args.data).expanduser().resolve()
    factory_data = load_factory_data(data_path)

    output_dir = repo_root / "Output_Data"
    logs_dir = output_dir / "logs"
    sensor_log_path = output_dir / "sensor_log.csv"
    reroute_log_path = output_dir / "reroute_log.csv"
    robot_log_path = logs_dir / "robot_position_log.csv"
    events_path = logs_dir / "events.json"
    paths_path = logs_dir / "reroute_paths.json"
    summary_path = logs_dir / "mission_summary.json"
    session_path = output_dir / "mqtt_session.json"

    mission = build_mission(factory_data, repo_root, group_id=args.group_id, qos=args.qos)
    events_doc = build_events_doc(mission, factory_data)
    paths_doc = build_reroute_paths_doc(mission, factory_data)

    # 与写盘内容逐字节一致的文本（--no-write 时在内存里做同样的回读校验）
    sensor_text = _csv_text(SENSOR_COLUMNS, mission["sensor_rows"])
    reroute_text = _csv_text(REROUTE_COLUMNS, mission["reroutes"])
    robot_text = _csv_text(ROBOT_COLUMNS, mission["robot_rows"])
    events_text = _json_text(events_doc)
    paths_text = _json_text(paths_doc)

    if write_files:
        _write_csv(sensor_log_path, SENSOR_COLUMNS, mission["sensor_rows"])
        _write_csv(reroute_log_path, REROUTE_COLUMNS, mission["reroutes"])
        _write_csv(robot_log_path, ROBOT_COLUMNS, mission["robot_rows"])
        _write_json(events_path, events_doc)
        _write_json(paths_path, paths_doc)

    sources = {
        "factory_data": "Output_Data/factory_data.json",
        "factory_data_sha256": _sha256_file(data_path),
        "paths_final": "Output_Data/logs/paths_final.json",
        "paths_final_sha256": _sha256_file(Path(mission["paths_final_path"])),
        "route_csv": "Output_Data/process_route_astar.csv",
        "route_csv_sha256": _sha256_file(Path(mission["route_csv_path"])),
    }

    session = mt.run_message_session(
        messages=mission["messages"],
        repo_root=repo_root,
        output_path=session_path if write_files else None,
        write_output=write_files,
        group_id=args.group_id,
        qos=args.qos,
        session_kind="mission_t8",
        factory_data=factory_data,
        robot_pose_expected=int(mission["pose_message_count"]),
        alarm_events_expected=int(mission["alarm_message_count"]),
        alarm_messages_expected=int(mission["alarm_message_count"]),
        reroute_events_expected=int(mission["reroute_event_count"]),
        reroute_messages_expected=int(mission["reroute_message_count"]),
        extra_meta={
            "mission_id": mission["mission_id"],
            "alarm_event_ids": [str(a["alarm_id"]) for a in mission["alarms"]],
            "reroute_ids": [str(r["reroute_id"]) for r in mission["reroutes"]],
        },
        extra_sources={
            "paths_final": "Output_Data/logs/paths_final.json",
            "paths_final_sha256": sources["paths_final_sha256"],
            "route_csv": "Output_Data/process_route_astar.csv",
            "route_csv_sha256": sources["route_csv_sha256"],
        },
    )

    # 回读验收：写盘模式从磁盘读回；--no-write 模式解析同一份内存文本
    session_text = _json_text(session)
    if write_files:
        sensor_back = _read_csv(sensor_log_path)
        reroute_back = _read_csv(reroute_log_path)
        robot_back = _read_csv(robot_log_path)
        events_back = _read_json(events_path)
        paths_back = _read_json(paths_path)
        session_back = _read_json(session_path)
    else:
        sensor_back = _parse_csv_text(sensor_text)
        reroute_back = _parse_csv_text(reroute_text)
        robot_back = _parse_csv_text(robot_text)
        events_back = json.loads(events_text)
        paths_back = json.loads(paths_text)
        session_back = json.loads(session_text)

    def _output_info(path: Path, text: str, rows: int | None = None) -> dict[str, Any]:
        if write_files:
            raw = path.read_bytes()
            info: dict[str, Any] = {
                "path": _rel(path, repo_root),
                "bytes": int(len(raw)),
                "sha256": hashlib.sha256(raw).hexdigest(),
            }
        else:
            raw = text.encode("utf-8")
            info = {
                "path": _rel(path, repo_root),
                "bytes": int(len(raw)),
                "sha256": hashlib.sha256(raw).hexdigest(),
                "written": False,
            }
        if rows is not None:
            info["rows"] = int(rows)
        return info

    outputs = {
        "sensor_log_csv": _output_info(sensor_log_path, sensor_text, len(sensor_back)),
        "reroute_log_csv": _output_info(reroute_log_path, reroute_text, len(reroute_back)),
        "robot_position_log_csv": _output_info(robot_log_path, robot_text, len(robot_back)),
        "events_json": _output_info(events_path, events_text),
        "reroute_paths_json": _output_info(paths_path, paths_text),
        "mqtt_session_json": _output_info(session_path, session_text),
    }

    summary_preview = build_summary_doc(mission, factory_data, session_back, sources, outputs, [], 0.0)
    ctx = {
        "mission": mission,
        "factory_data": factory_data,
        "session_back": session_back,
        "events_back": events_back,
        "paths_back": paths_back,
        "sensor_back": sensor_back,
        "reroute_back": reroute_back,
        "robot_back": robot_back,
        "outputs": outputs,
        "summary_preview": summary_preview,
        "repo_root": repo_root,
        "sources": sources,
    }
    checks = evaluate_checks(ctx)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    summary = build_summary_doc(mission, factory_data, session_back, sources, outputs, checks, elapsed_ms)
    summary_text = _json_text(summary)
    if write_files:
        _write_json(summary_path, summary)

    # 回读 mission_summary 并做最后的 key 检查（--no-write 时解析内存文本）
    summary_back = _read_json(summary_path) if write_files else json.loads(summary_text)
    summary_bad_keys = _bad_json_keys(summary_back)
    summary_readback_ok = bool(
        summary_back.get("overall") == summary.get("overall")
        and int(summary_back.get("passed_count", -1)) == int(summary.get("passed_count", -2))
        and int(summary_back.get("check_count", -1)) == int(summary.get("check_count", -2))
        and len(summary_bad_keys) == 0
    )

    print("=" * 76)
    print("C3 告警 + 热区排除 + 全任务重规划完成（P4/R4 · alarm_reroute.py · T8）")
    print("=" * 76)
    print(f"输入 factory_data : {data_path}")
    print(f"任务 ID           : {mission['mission_id']}  (robot {mission['robot_id']}, 热区外扩 {mission['hot_zone_margin_mm']:.0f} mm)")
    print(f"A* 工艺顺序       : {' -> '.join(mission['astar_order'])}")
    print(f"输出              : {sensor_log_path.name}, {reroute_log_path.name}, logs/{robot_log_path.name}, logs/{events_path.name}, logs/{paths_path.name}, mqtt_session.json, logs/{summary_path.name}")
    print("-" * 76)
    for alarm in mission["alarms"]:
        print(
            f"  [{alarm['alarm_id']}] rev {alarm['revision']} | {alarm['machine_id']} {alarm['reason']} | {alarm['sensor_id']}={alarm['value']} "
            f"(threshold={alarm['threshold']}) | level {alarm['level']} -> {alarm['handling_status']} | hot zone {alarm['hot_zone_id']}"
        )
    for rr in mission["reroutes"]:
        print(
            f"  [{rr['reroute_id']}] rev {rr['revision']} | {rr['task_id']} {rr['source_before']}->{rr['target_before']} => "
            f"{rr['source_after']}->{rr['target_after']} | {rr['cause']} | length {rr['old_length_mm']:.3f} -> {rr['new_length_mm']:.3f} mm | "
            f"hot-zone dist {rr['old_min_distance_to_hot_zone_mm']:.3f} -> {rr['new_min_distance_to_hot_zone_mm']:.3f} mm"
        )
    print("-" * 76)
    print(f"路径总长          : 基线 {mission['initial_total_length_mm']:.3f} mm -> 最终 {mission['final_total_length_mm']:.3f} mm "
          f"(delta {mission['delta_vs_initial_mm']:+.3f} mm / {mission['delta_percent']:+.3f}%)")
    print(f"航点总数          : 基线 {mission['initial_total_waypoints']} -> 最终 {mission['final_total_waypoints']}；机器人位姿日志 {len(mission['robot_rows'])} 行")
    sc = mission["sensor_counts"]
    print(f"传感器日志        : {sc['sensor_rows']} 行 / {sc['tick_count']} ticks -> NORMAL {sc['normal_rows']}, WARNING {sc['warning_rows']}, ALARM {sc['alarm_rows']}（告警事件 {sc['alarm_events']}）")
    print(f"MQTT 任务会话     : {session['broker_mode']} {session['host']}:{session['port']}, 发布/接收 {session['pub_count']}/{session['recv_count']} "
          f"(lost={session['lost_count']}, dup={session['duplicate_count']}, mismatch={session['payload_mismatch_count']}), "
          f"sensor={session['sensor_message_count']}, pose={session['robot_pose_message_count']}, alarm={session['alarm_message_count']}, reroute={session['reroute_message_count']}, "
          f"unique_topics={session['unique_topic_count']}, evidence_valid={session['evidence_valid']}")
    print("-" * 76)
    for check in checks:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 76)
    print(f"检查结果          : {summary['passed_count']}/{summary['check_count']} passed, {summary['failed_count']} failed")
    print(f"MQTT 会话检查     : {session['passed_count']}/{session['check_count']} passed")
    print(f"OVERALL           : {summary['overall']}")
    print(f"回读 mission_summary : readable=True, overall={summary_back.get('overall')}, bad_keys={len(summary_bad_keys)}")
    print(f"耗时              : {summary['elapsed_ms']:.1f} ms")
    print("=" * 76)
    return 0 if summary["overall"] == "PASS" and summary_readback_ok else 1


if __name__ == "__main__":
    sys.exit(main())
