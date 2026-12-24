#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— 机器人 2-DOF 运动学（P3/R3，T5）

本模块提供：
1. 2-DOF 平面机械臂正运动学 FK：给定关节角 (q1, q2)，求肘部与末端坐标；
2. 2-DOF 平面机械臂逆运动学 IK：给定目标 (x, y)，求 q1、q2（默认 elbow_positive 分支）；
   超出最大臂展或落入最小死区时抛出 UnreachableError（不可达拒绝）；
3. 自检 / 验证脚本 `validate_kinematics()`：
   - 30 个可达采样点 IK → FK 往返误差检查（30/30 PASS）
   - 6 个不可达点拒绝检查（6/6 PASS）
   - 7 个装载口可达检查（7/7 PASS）
   输出 `Output_Data/logs/kinematics_validation.json`，所有数字均为本组真实运行结果。

机器人规格（组内设定，参考口径的 2-DOF 验证对象）：
- 基座默认位于车间中部通道 (4500, 3000) mm（不在任何机台 / 障碍内）
- 连杆 L1 = 2000 mm，L2 = 1800 mm
- 最大臂展 = 3800 mm，最小臂展（死区半径）= |L1 - L2| = 200 mm
- 关节角为平面绝对角，弧度制；本模块不限制关节转角范围（连续回转关节）
- 运动学是机械臂末端在基座坐标系下的几何验证，与场内 Dijkstra 导航相互独立：
  Dijkstra 负责移动平台 / 机器人沿车间路径行走；本模块只验证 2-DOF 机械臂 FK/IK。

运行：
    py -3.12 Python_Scripts/kinematics.py
    py -3.12 Python_Scripts/kinematics.py --no-write
"""

from __future__ import annotations

import sys

# 避免在仓库里生成 __pycache__
sys.dont_write_bytecode = True

import argparse
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

# 把脚本所在目录加入 sys.path，允许从任意工作目录运行
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

from domain_model import load_factory_data, rect_from_dict  # noqa: E402

KINEMATICS_SCHEMA_VERSION = "v1.0"
ROUNDTRIP_TOLERANCE_MM = 1e-6
DEFAULT_BRANCH = "elbow_positive"


# ---------------------------------------------------------------------------
# 机器人规格与异常
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class RobotSpec:
    """2-DOF 平面机械臂参数（长度单位 mm，角度用弧度）。"""

    dof: int = 2
    l1_mm: float = 2000.0
    l2_mm: float = 1800.0
    base_x_mm: float = 4500.0
    base_y_mm: float = 3000.0
    base_name: str = "central_service_base"

    @property
    def max_reach_mm(self) -> float:
        return self.l1_mm + self.l2_mm

    @property
    def min_reach_mm(self) -> float:
        return abs(self.l1_mm - self.l2_mm)


DEFAULT_SPEC = RobotSpec()


class UnreachableError(ValueError):
    """目标点超出 2-DOF 机械臂可达工作空间时抛出。"""

    def __init__(self, message: str, target_x_mm: float, target_y_mm: float, distance_mm: float) -> None:
        super().__init__(message)
        self.target_x_mm = float(target_x_mm)
        self.target_y_mm = float(target_y_mm)
        self.distance_mm = float(distance_mm)


# ---------------------------------------------------------------------------
# 角度与运动学
# ---------------------------------------------------------------------------


def normalize_angle(angle_rad: float) -> float:
    """把角度归一化到 (-pi, pi]。"""
    two_pi = 2.0 * math.pi
    normalized = (float(angle_rad) + math.pi) % two_pi - math.pi
    if normalized <= -math.pi + 1e-15:
        normalized = math.pi
    return normalized


def forward_kinematics(q1_rad: float, q2_rad: float, spec: RobotSpec = DEFAULT_SPEC) -> dict[str, float]:
    """
    2-DOF 平面机械臂正运动学：
        elbow = base + L1 * [cos(q1), sin(q1)]
        end   = elbow + L2 * [cos(q1 + q2), sin(q1 + q2)]
    返回字典（mm / rad）：elbow_x_mm, elbow_y_mm, end_x_mm, end_y_mm, end_local_x_mm, end_local_y_mm。
    """
    q1 = float(q1_rad)
    q2 = float(q2_rad)
    elbow_x = spec.base_x_mm + spec.l1_mm * math.cos(q1)
    elbow_y = spec.base_y_mm + spec.l1_mm * math.sin(q1)
    end_x = elbow_x + spec.l2_mm * math.cos(q1 + q2)
    end_y = elbow_y + spec.l2_mm * math.sin(q1 + q2)
    return {
        "q1_rad": q1,
        "q2_rad": q2,
        "elbow_x_mm": elbow_x,
        "elbow_y_mm": elbow_y,
        "end_x_mm": end_x,
        "end_y_mm": end_y,
        "end_local_x_mm": end_x - spec.base_x_mm,
        "end_local_y_mm": end_y - spec.base_y_mm,
    }


def inverse_kinematics(
    target_x_mm: float,
    target_y_mm: float,
    spec: RobotSpec = DEFAULT_SPEC,
    branch: str = DEFAULT_BRANCH,
) -> tuple[float, float]:
    """
    2-DOF 平面机械臂逆运动学（解析解）：
        cos(q2) = (r^2 - L1^2 - L2^2) / (2 L1 L2)
        q1 = atan2(y_local, x_local) - atan2(L2 sin(q2), L1 + L2 cos(q2))
    返回 (q1_rad, q2_rad)。目标不可达（超出最大臂展 / 落入最小死区）时抛 UnreachableError。
    branch: "elbow_positive"（默认，q2>=0）或 "elbow_negative"（q2<=0，备用解）。
    """
    if branch not in (DEFAULT_BRANCH, "elbow_negative"):
        raise ValueError(f"unknown IK branch: {branch}")
    l1 = spec.l1_mm
    l2 = spec.l2_mm
    if l1 <= 0.0 or l2 <= 0.0:
        raise ValueError("link lengths must be positive")
    dx = float(target_x_mm) - spec.base_x_mm
    dy = float(target_y_mm) - spec.base_y_mm
    distance = math.hypot(dx, dy)
    if distance > spec.max_reach_mm + 1e-9:
        raise UnreachableError(
            f"target beyond max reach ({distance:.3f} > {spec.max_reach_mm:.3f} mm)",
            target_x_mm,
            target_y_mm,
            distance,
        )
    if distance < spec.min_reach_mm - 1e-9:
        raise UnreachableError(
            f"target inside dead zone ({distance:.3f} < {spec.min_reach_mm:.3f} mm)",
            target_x_mm,
            target_y_mm,
            distance,
        )
    if distance < 1e-12:
        # 仅当 L1 == L2 且目标在基座原点时才会到这里；本规格 L1 != L2，正常不可达
        raise UnreachableError("target coincides with base origin", target_x_mm, target_y_mm, distance)

    cos_q2 = (distance * distance - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    cos_q2 = max(-1.0, min(1.0, cos_q2))  # 边界点浮点误差夹紧
    q2_abs = math.acos(cos_q2)
    q2 = q2_abs if branch == DEFAULT_BRANCH else -q2_abs
    q1 = math.atan2(dy, dx) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return normalize_angle(q1), normalize_angle(q2)


def inverse_kinematics_all(
    target_x_mm: float, target_y_mm: float, spec: RobotSpec = DEFAULT_SPEC
) -> list[tuple[float, float]]:
    """返回两个 IK 分支（正/负 q2）的解列表；不可达时抛 UnreachableError。"""
    return [
        inverse_kinematics(target_x_mm, target_y_mm, spec, branch=DEFAULT_BRANCH),
        inverse_kinematics(target_x_mm, target_y_mm, spec, branch="elbow_negative"),
    ]


def ik_roundtrip(
    target_x_mm: float,
    target_y_mm: float,
    spec: RobotSpec = DEFAULT_SPEC,
    branch: str = DEFAULT_BRANCH,
) -> dict[str, Any]:
    """IK → FK 往返：返回关节角、FK 末端坐标与误差（mm）。"""
    q1, q2 = inverse_kinematics(target_x_mm, target_y_mm, spec, branch=branch)
    fk = forward_kinematics(q1, q2, spec)
    error = math.hypot(fk["end_x_mm"] - float(target_x_mm), fk["end_y_mm"] - float(target_y_mm))
    return {
        "target_x_mm": float(target_x_mm),
        "target_y_mm": float(target_y_mm),
        "q1_rad": q1,
        "q2_rad": q2,
        "q1_deg": math.degrees(q1),
        "q2_deg": math.degrees(q2),
        "elbow_x_mm": fk["elbow_x_mm"],
        "elbow_y_mm": fk["elbow_y_mm"],
        "fk_x_mm": fk["end_x_mm"],
        "fk_y_mm": fk["end_y_mm"],
        "error_mm": error,
    }


# ---------------------------------------------------------------------------
# 验证用固定点集
# ---------------------------------------------------------------------------


def build_reachable_test_points() -> list[dict[str, Any]]:
    """
    30 个固定可达测试点：车间范围内的 6×5 网格。
    x ∈ {1300,2200,3200,5000,5800,6300} mm，y ∈ {1000,2000,3000,4000,5000} mm；
    相对默认基座 (4500, 3000) 的距离约 500–3773.6 mm，全部落在 [200, 3800] mm 可达范围内。
    """
    xs = [1300.0, 2200.0, 3200.0, 5000.0, 5800.0, 6300.0]
    ys = [1000.0, 2000.0, 3000.0, 4000.0, 5000.0]
    points: list[dict[str, Any]] = []
    idx = 0
    for y in ys:
        for x in xs:
            idx += 1
            points.append(
                {
                    "sample_id": f"rp_{idx:02d}",
                    "x_mm": x,
                    "y_mm": y,
                    "distance_from_base_mm": math.hypot(x - DEFAULT_SPEC.base_x_mm, y - DEFAULT_SPEC.base_y_mm),
                }
            )
    return points


def build_unreachable_test_points(spec: RobotSpec = DEFAULT_SPEC) -> list[dict[str, Any]]:
    """6 个不可达测试点：4 个超过最大臂展（车间四角）+ 2 个落入最小死区。"""
    bx, by = spec.base_x_mm, spec.base_y_mm
    points = [
        ("up_01", 0.0, 0.0, "beyond_max_reach"),
        ("up_02", 0.0, 6000.0, "beyond_max_reach"),
        ("up_03", 7000.0, 0.0, "beyond_max_reach"),
        ("up_04", 7000.0, 6000.0, "beyond_max_reach"),
        ("up_05", bx + 100.0, by, "inside_dead_zone"),
        ("up_06", bx, by - 150.0, "inside_dead_zone"),
    ]
    return [
        {
            "sample_id": sid,
            "x_mm": x,
            "y_mm": y,
            "expected_reason": reason,
            "distance_from_base_mm": math.hypot(x - bx, y - by),
        }
        for sid, x, y, reason in points
    ]


# ---------------------------------------------------------------------------
# 验证主逻辑
# ---------------------------------------------------------------------------


def _utc_now() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def _relative_to(path: Path, root: Path) -> str:
    try:
        return path.resolve().relative_to(root.resolve()).as_posix()
    except Exception:
        return path.name


def _spec_to_dict(spec: RobotSpec) -> dict[str, Any]:
    return {
        "dof": spec.dof,
        "l1_mm": float(spec.l1_mm),
        "l2_mm": float(spec.l2_mm),
        "base_x_mm": float(spec.base_x_mm),
        "base_y_mm": float(spec.base_y_mm),
        "base_name": spec.base_name,
        "min_reach_mm": float(spec.min_reach_mm),
        "max_reach_mm": float(spec.max_reach_mm),
        "angle_unit": "rad",
        "angle_normalization": "(-pi, pi]",
        "ik_branch": DEFAULT_BRANCH,
        "joint_limits": None,
        "note": "2-DOF arm FK/IK validation mounted at the central service base; independent of mobile-platform Dijkstra navigation",
    }


def validate_kinematics(
    factory_data: dict[str, Any] | None = None,
    output_path: Path | None = None,
    repo_root: Path | None = None,
    write_output: bool = True,
    spec: RobotSpec = DEFAULT_SPEC,
) -> dict[str, Any]:
    """
    运行 2-DOF 运动学验证，生成审计字典；write_output=True 时写入 JSON。
    所有通过/失败数均为真实计算，不照抄参考站点数字。
    """
    repo_root = repo_root or Path(__file__).resolve().parent.parent
    generated_at = _utc_now()
    checks: list[dict[str, Any]] = []

    def add(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    if factory_data is None:
        data_path = repo_root / "Output_Data" / "factory_data.json"
        factory_data = load_factory_data(data_path)
    ports = list(factory_data.get("ports", []))
    floor = factory_data.get("floor", {})
    floor_rect = rect_from_dict(floor)
    safety = floor.get("safety_zone", {})
    safety_rect = rect_from_dict(safety) if safety else floor_rect

    # --- 规格与基座合法性 ---
    spec_ok = spec.dof == 2 and spec.l1_mm > 0 and spec.l2_mm > 0 and spec.max_reach_mm > spec.min_reach_mm
    add(
        "robot_spec_valid_2dof",
        spec_ok,
        f"2-DOF, L1={spec.l1_mm:.0f} mm, L2={spec.l2_mm:.0f} mm, reach=[{spec.min_reach_mm:.0f}, {spec.max_reach_mm:.0f}] mm",
    )
    base_inside = floor_rect.contains_point(spec.base_x_mm, spec.base_y_mm) and safety_rect.contains_point(
        spec.base_x_mm, spec.base_y_mm
    )
    base_free = True
    base_hits: list[str] = []
    for machine in factory_data.get("machines", []):
        if rect_from_dict(machine).contains_point(spec.base_x_mm, spec.base_y_mm):
            base_free = False
            base_hits.append(str(machine.get("id")))
    for obstacle in factory_data.get("obstacles", []):
        if rect_from_dict(obstacle).contains_point(spec.base_x_mm, spec.base_y_mm):
            base_free = False
            base_hits.append(str(obstacle.get("id")))
    add(
        "robot_base_in_safety_zone_and_free_7_machines",
        base_inside and base_free,
        f"base=({spec.base_x_mm:.0f},{spec.base_y_mm:.0f}) mm, inside_safety_zone={base_inside}, free_of_machines_and_obstacles={base_free}, hits={base_hits}",
    )

    # --- 30 个可达点 IK -> FK 往返 ---
    reachable_points = build_reachable_test_points()
    reachable_results: list[dict[str, Any]] = []
    reachable_passed = 0
    max_error = 0.0
    for sample in reachable_points:
        result: dict[str, Any] = dict(sample)
        try:
            rt = ik_roundtrip(sample["x_mm"], sample["y_mm"], spec)
            result.update(rt)
            result["reachable"] = True
            result["roundtrip_pass"] = bool(rt["error_mm"] <= ROUNDTRIP_TOLERANCE_MM)
            if result["roundtrip_pass"]:
                reachable_passed += 1
            max_error = max(max_error, float(rt["error_mm"]))
            # 同时检查另一个 IK 分支也能回到同一点（仅作内部完整性，不计入 30 点主判定）
            alt = ik_roundtrip(sample["x_mm"], sample["y_mm"], spec, branch="elbow_negative")
            result["alternate_branch_error_mm"] = float(alt["error_mm"])
        except UnreachableError as exc:
            result["reachable"] = False
            result["roundtrip_pass"] = False
            result["error"] = str(exc)
        reachable_results.append(result)
    add(
        "ik_fk_roundtrip_30_of_30",
        len(reachable_points) == 30 and reachable_passed == 30,
        f"{reachable_passed}/{len(reachable_points)} reachable samples returned to target within {ROUNDTRIP_TOLERANCE_MM:g} mm",
    )

    # --- 6 个不可达点拒绝 ---
    unreachable_points = build_unreachable_test_points(spec)
    unreachable_results: list[dict[str, Any]] = []
    rejected_count = 0
    reason_counts: dict[str, int] = {}
    for sample in unreachable_points:
        result = dict(sample)
        try:
            inverse_kinematics(sample["x_mm"], sample["y_mm"], spec)
            result["rejected"] = False
            result["reason"] = "unexpectedly reachable"
        except UnreachableError as exc:
            result["rejected"] = True
            result["reason"] = str(exc)
            rejected_count += 1
            kind = "beyond_max_reach" if "beyond max reach" in str(exc) else "inside_dead_zone"
            reason_counts[kind] = reason_counts.get(kind, 0) + 1
        unreachable_results.append(result)
    add(
        "unreachable_rejected_6_of_6",
        len(unreachable_points) == 6 and rejected_count == 6,
        f"{rejected_count}/{len(unreachable_points)} rejected; {reason_counts}",
    )

    # --- 7 个装载口可达 ---
    port_results: list[dict[str, Any]] = []
    port_passed = 0
    for port in ports:
        px = float(port["x_mm"])
        py = float(port["y_mm"])
        result = {
            "port_id": str(port.get("id", "")),
            "machine_id": str(port.get("machine_id", "")),
            "x_mm": px,
            "y_mm": py,
            "radius_mm": float(port.get("radius_mm", 60.0)),
            "distance_from_base_mm": math.hypot(px - spec.base_x_mm, py - spec.base_y_mm),
        }
        try:
            rt = ik_roundtrip(px, py, spec)
            result.update(rt)
            result["reachable"] = True
            result["roundtrip_pass"] = bool(rt["error_mm"] <= ROUNDTRIP_TOLERANCE_MM)
            if result["roundtrip_pass"]:
                port_passed += 1
            max_error = max(max_error, float(rt["error_mm"]))
        except UnreachableError as exc:
            result["reachable"] = False
            result["roundtrip_pass"] = False
            result["error"] = str(exc)
        port_results.append(result)
    add(
        "ports_reachable_7_of_7",
        len(ports) == 7 and port_passed == 7,
        f"{port_passed}/{len(ports)} ports reachable and FK(IK(port)) within tolerance",
    )
    add(
        "ik_fk_roundtrip_error_le_1e_6_mm",
        len(reachable_results) == 30 and len(port_results) == 7 and max_error <= ROUNDTRIP_TOLERANCE_MM,
        f"max roundtrip error across 30 samples + 7 ports = {max_error:.3e} mm (threshold {ROUNDTRIP_TOLERANCE_MM:g} mm)",
    )

    # 当前所有可达点 + 装载口均满足误差阈值
    all_reachable_roundtrip_ok = (
        all(item.get("roundtrip_pass") for item in reachable_results) and all(item.get("roundtrip_pass") for item in port_results)
    )
    add(
        "all_reachable_targets_roundtrip_ok",
        all_reachable_roundtrip_ok,
        f"30 samples + 7 ports all roundtrip_pass={all_reachable_roundtrip_ok}",
    )

    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    result_doc: dict[str, Any] = {
        "schema_version": KINEMATICS_SCHEMA_VERSION,
        "artifact": "kinematics_validation",
        "generated_at": generated_at,
        "author_role": "P3/R3",
        "group_name": str(factory_data.get("project", {}).get("group_name", "")),
        "project_object": str(factory_data.get("project", {}).get("object", "")),
        "source": {
            "factory_data": _relative_to(Path(output_path).parent.parent.parent / "Output_Data" / "factory_data.json", repo_root)
            if output_path is not None
            else "Output_Data/factory_data.json",
            "factory_data_sha256": None,  # 由 validate 调用方/上层补充时使用；本文件不伪造哈希
        },
        "method": {
            "fk": "elbow = base + L1*[cos(q1),sin(q1)]; end = elbow + L2*[cos(q1+q2),sin(q1+q2)]",
            "ik": "cos(q2)=(r^2-L1^2-L2^2)/(2*L1*L2); q1=atan2(y,x)-atan2(L2*sin(q2),L1+L2*cos(q2))",
            "roundtrip_tolerance_mm": ROUNDTRIP_TOLERANCE_MM,
            "reachable_sample_count": len(reachable_points),
            "unreachable_sample_count": len(unreachable_points),
            "port_target_count": len(ports),
        },
        "robot_spec": _spec_to_dict(spec),
        "summary": {
            "reachable_ik_fk_roundtrip": f"{reachable_passed}/{len(reachable_points)}",
            "unreachable_rejected": f"{rejected_count}/{len(unreachable_points)}",
            "ports_reachable": f"{port_passed}/{len(ports)}",
            "max_roundtrip_error_mm": max_error,
            "roundtrip_tolerance_mm": ROUNDTRIP_TOLERANCE_MM,
            "alternate_branch_max_error_mm": max(
                [float(r.get("alternate_branch_error_mm", 0.0)) for r in reachable_results] + [0.0]
            ),
        },
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": "PASS" if not failures else "FAIL",
        "reachable_samples": reachable_results,
        "unreachable_samples": unreachable_results,
        "ports": port_results,
    }

    if write_output and output_path is not None:
        output_path = Path(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(result_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return result_doc


def _resolve_repo_root(output_path: Path, repo_root: Path | None) -> Path:
    return repo_root or Path(__file__).resolve().parent.parent


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 2-DOF 机器人运动学 FK/IK 验证（P3/R3 · T5）")
    parser.add_argument(
        "--data",
        default=str(repo_root / "Output_Data" / "factory_data.json"),
        help="输入 factory_data.json 路径",
    )
    parser.add_argument(
        "--output",
        default=str(repo_root / "Output_Data" / "logs" / "kinematics_validation.json"),
        help="输出 kinematics_validation.json 路径",
    )
    parser.add_argument("--no-write", action="store_true", help="只运行并打印，不写 JSON")
    args = parser.parse_args(list(argv) if argv is not None else None)

    data_path = Path(args.data).expanduser().resolve()
    output_path = Path(args.output).expanduser().resolve()
    factory_data = load_factory_data(data_path)
    validation = validate_kinematics(
        factory_data=factory_data,
        output_path=output_path,
        repo_root=repo_root,
        write_output=not args.no_write,
    )
    # 在结果中补上输入数据的真实哈希（内存中补充，写文件时一并落盘）
    data_bytes = data_path.read_bytes()
    import hashlib

    validation["source"]["factory_data"] = _relative_to(data_path, repo_root)
    validation["source"]["factory_data_sha256"] = hashlib.sha256(data_bytes).hexdigest()
    if not args.no_write:
        output_path.write_text(json.dumps(validation, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    s = validation["summary"]
    print("=" * 68)
    print("C3 2-DOF 机器人运动学验证完成（P3/R3 · kinematics.py · T5）")
    print("=" * 68)
    print(f"基座 / 连杆     : ({DEFAULT_SPEC.base_x_mm:.0f}, {DEFAULT_SPEC.base_y_mm:.0f}) mm / L1={DEFAULT_SPEC.l1_mm:.0f}, L2={DEFAULT_SPEC.l2_mm:.0f} mm")
    print(f"可达范围        : [{DEFAULT_SPEC.min_reach_mm:.0f}, {DEFAULT_SPEC.max_reach_mm:.0f}] mm")
    print(f"输入数据        : {data_path}")
    if not args.no_write:
        print(f"验证日志        : {output_path}")
    print("-" * 68)
    for check in validation["checks"]:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 68)
    print(
        f"可达点 IK→FK    : {s['reachable_ik_fk_roundtrip']}   "
        f"不可达拒绝: {s['unreachable_rejected']}   装载口: {s['ports_reachable']}"
    )
    print(f"最大往返误差    : {s['max_roundtrip_error_mm']:.3e} mm (阈值 {s['roundtrip_tolerance_mm']:g} mm)")
    print(f"检查结果        : {validation['passed_count']}/{validation['check_count']} passed, {validation['failed_count']} failed")
    print(f"OVERALL         : {validation['overall']}")
    print("=" * 68)
    return 0 if validation["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
