#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— 工厂规则与阈值单一来源（P2/R2，T4）

后续模块统一从这里取规则，避免“DXF/JSON 一套阈值、MQTT 判定另一套阈值”：
- 数据提取：`dxf_extractor.py` 用 `THRESHOLDS` / `FACTORY_RULES` 校验并写入 `factory_data.json`
- 告警判定：P4 的 MQTT 服务用 `classify_reading()` 判 NORMAL / WARNING / ALARM
- 验证与看板：P5 读取 `factory_data.json` 的 `thresholds` / `rules` 做一致性检查

字段名 lower_snake_case；阈值来源：参考站点 task3（样例口径，待老师 T2 最终确认）。
"""

from __future__ import annotations

from typing import Any

SCHEMA_VERSION = "v1.0"

PROJECT: dict[str, Any] = {
    "name": "数字孪生车间：箱体加工产线",
    "name_en": "Digital Twin Workshop for Box Machining",
    "course": "Capstone C3",
    "group_name": "人人人人人组",
    "object": "box",
    "object_label": "箱体",
}

# 传感器类型、单位、阈值（warning / alarm 为 None 表示该类型不分级）
SENSOR_TYPES: list[str] = ["status", "temperature", "vibration"]

THRESHOLDS: dict[str, Any] = {
    "temperature": {
        "unit": "deg_c",
        "warning": 70.0,
        "alarm": 80.0,
    },
    "vibration": {
        "unit": "mm/s",
        "warning": 4.5,
        "alarm": 7.0,
    },
    "status": {
        "unit": "state",
        "states": ["idle", "running", "fault"],
        "warning": None,
        "alarm": None,
    },
}

# 工厂级规则（安全/算法边界/一致性要求）
FACTORY_RULES: dict[str, Any] = {
    # 路径与导航
    "safety_clearance_min_mm": 60.0,
    "max_detour_ratio": 3.0,  # 最大绕行比必须严格 < 3
    "machine_min_gap_mm": 400.0,  # 机台之间最小净距（布局规则）
    "navigation_algorithm": "Dijkstra",  # 场内导航只用 Dijkstra
    "process_route_algorithm": "A_star",  # 只在工艺路线/加工顺序优化使用 A*
    "navigation_algorithm_column": "Dijkstra",
    # 数据与传感器
    "sensor_types": SENSOR_TYPES,
    "sensor_association_required_ratio": 1.0,  # 21/21
    "sensors_per_machine": 3,
    "thresholds_single_source": "Python_Scripts/factory_rules.py",
    # 监控/告警约定（P4 使用）
    "alert_levels": ["NORMAL", "WARNING", "ALARM", "REROUTED"],
    "status_fault_level": "ALARM",
    # 参考规模（布局/数据口径）
    "floor_width_mm": 7000.0,
    "floor_height_mm": 6000.0,
    "expected_machine_count": 7,
    "expected_port_count": 7,
    "expected_sensor_count": 21,
    "expected_obstacle_count": 7,
    "expected_task_count": 13,
    # 工艺口径（当前参考口径 A：CNC 可直接去成品；若改全检 CMM，需同步改 layout_generator.TASKS）
    "process_variant": "direct_to_finished",
}


# T8 告警 + 热区排除 + 重规划规则（P4/R4 使用；阈值仍只取 THRESHOLDS / classify_reading）。
# 注意：不要把本字典并进 FACTORY_RULES —— FACTORY_RULES 会被 dxf_extractor 原样写入 factory_data.json，
# 新增键会让 T4 产物与当前数据不一致；T8 规则只在本模块维护，T8/T9 从这里读取。
ALARM_REROUTE_RULES: dict[str, Any] = {
    "hot_zone_margin_mm": 200.0,  # 热区 = 告警机台物理矩形外扩 200 mm；告警后本次任务内保持隔离
    "substitute_rule": "nearest_healthy_cnc_by_center_distance",
    "substitute_candidate_prefix": "CNC_",
    "trigger_edge_only": True,  # 同一传感器持续 ALARM 只在 NORMAL/WARNING -> ALARM 跳变时触发一次告警事件
    "robot_id": "R001",
    "reroute_algorithm": "Dijkstra",
    "alarm_level": "ALARM",
    "reroute_level": "REROUTED",
    "warning_level": "WARNING",
    "normal_level": "NORMAL",
    "reasons": {
        "temperature": "temperature_overlimit",
        "vibration": "vibration_overlimit",
        "status_fault": "machine_fault",
    },
}


def alarm_reason_for(sensor_type: str, value: Any) -> str:
    """把触发 ALARM 的传感器读数映射为告警原因代码（lower_snake_case）。"""
    if sensor_type == "status":
        return str(ALARM_REROUTE_RULES["reasons"]["status_fault"])
    if sensor_type == "temperature":
        return str(ALARM_REROUTE_RULES["reasons"]["temperature"])
    if sensor_type == "vibration":
        return str(ALARM_REROUTE_RULES["reasons"]["vibration"])
    _ = value
    return "unknown_alarm"


def thresholds_for_sensor(sensor_type: str) -> dict[str, Any]:
    """按传感器类型返回阈值配置；未知类型抛 KeyError。"""
    if sensor_type not in THRESHOLDS:
        raise KeyError(f"unknown sensor type: {sensor_type}")
    return THRESHOLDS[sensor_type]


def validate_sensor_thresholds(sensor_type: str, unit: str, warning: Any, alarm: Any) -> bool:
    """校验某个传感器在 DXF/JSON 里的单位与阈值是否与单一来源一致。"""
    spec = THRESHOLDS.get(sensor_type)
    if spec is None:
        return False
    if unit != spec["unit"]:
        return False
    if spec["warning"] is None:
        return warning is None and alarm is None
    try:
        warning_f = float(warning)
        alarm_f = float(alarm)
    except (TypeError, ValueError):
        return False
    return (
        abs(warning_f - float(spec["warning"])) <= 1e-9
        and abs(alarm_f - float(spec["alarm"])) <= 1e-9
    )


def classify_reading(sensor_type: str, value: Any) -> str:
    """
    根据单一来源阈值把读数分成 NORMAL / WARNING / ALARM。
    - temperature / vibration：>= alarm → ALARM；>= warning → WARNING；否则 NORMAL
    - status：fault → ALARM；idle / running → NORMAL
    """
    spec = thresholds_for_sensor(sensor_type)
    if sensor_type == "status":
        if value == "fault":
            return "ALARM"
        return "NORMAL" if value in spec.get("states", []) else "WARNING"
    try:
        numeric = float(value)
    except (TypeError, ValueError):
        return "WARNING"
    alarm = spec.get("alarm")
    warning = spec.get("warning")
    if alarm is not None and numeric >= float(alarm):
        return "ALARM"
    if warning is not None and numeric >= float(warning):
        return "WARNING"
    return "NORMAL"


if __name__ == "__main__":
    # 直接运行本文件时打印规则摘要，方便核对（不修改任何文件）
    print("C3 工厂规则 / 阈值（单一来源）")
    print("=" * 56)
    print("项目:", PROJECT["name"], "/", PROJECT["name_en"])
    print("组名:", PROJECT["group_name"], "| 对象:", PROJECT["object_label"])
    print("阈值:")
    for sensor_type in SENSOR_TYPES:
        spec = THRESHOLDS[sensor_type]
        print(f"  {sensor_type:12s} unit={spec['unit']:6s} warning={spec['warning']} alarm={spec['alarm']}")
    print("规则:")
    for key in (
        "safety_clearance_min_mm",
        "max_detour_ratio",
        "machine_min_gap_mm",
        "navigation_algorithm",
        "process_route_algorithm",
        "sensor_association_required_ratio",
    ):
        print(f"  {key} = {FACTORY_RULES[key]}")
    print("分类示例: temperature 75 ->", classify_reading("temperature", 75))
    print("分类示例: vibration 4.8 ->", classify_reading("vibration", 4.8))
    print("分类示例: status fault ->", classify_reading("status", "fault"))
