#!/usr/bin/env python3
# -*- coding: utf-8 -*-
r"""
C3 数字孪生车间 —— A* 工艺路线 / 加工顺序优化（P3/R3，T6）

算法边界（组内统一口径）：
- 场内机器人导航只用 Dijkstra（T5 的 path_planner.py / robot_path.csv）；
- 本脚本的 A* 只负责给 13 条搬运/工序任务排先后顺序（工艺路线 / 加工顺序优化），
  A* 的搜索状态是“(已完成任务集合, 最后完成的任务)”，不是车间栅格坐标；
  因此 A* 不用于场内寻路。

问题定义（当前箱体工艺口径 A：CNC 可直接去成品输送）：
- 13 条任务 T01–T13，每条任务有 source/target 与 prerequisites 工艺先后约束；
- 一条工序顺序必须满足：任一任务开始前，它的所有 prerequisites 都已完成；
- 目标：最小化总搬运路径长度
      总长度 = Σ 每条任务自身搬运路径长度 path_mm（固定，来自 T5 Dijkstra 最终路径）
             + Σ 相邻任务之间的空驶长度 deadhead_mm（上一任务 target 装载口 -> 下一任务 source 装载口）；
  第一条任务 deadhead_mm = 0（机器人直接从第一条任务的 source 装载口起步）。
- deadhead_mm 也由 Dijkstra 在同一个 50 mm 栅格上计算（含两端各 160 mm 对接段），
  确保“路径长度”都是可通行的真实场内距离；
- 基线 = 交付任务顺序（T01→T13 固定顺序）；
- A* 启发式 h(mask, last) = Σ_{剩余任务 j} [ path_mm[j] + min_{k ∈ {last} ∪ (剩余\{j})} deadhead_mm[k][j] ]，
  是可采纳且一致的（每个剩余任务都要进入一次，且其前驱只能来自 last 或其余剩余任务）；
- 另用独立的位掩码 DP（Held-Karp 思路，不是 A*）复算同一约束与同一代价矩阵下的最优值，用来验证 A* 解的最优性。

输入：
- Output_Data/factory_data.json（13 任务、prerequisites、7 装载口）
- Output_Data/logs/paths_final.json（T5 最终 Dijkstra 路径长度与 algorithm 标识）

输出：
1. Output_Data/process_route_astar.csv     —— A* 优化后的 13 条工序顺序（rank, task_id, ..., cumulative_mm, prerequisites）
2. Output_Data/logs/process_route_audit.json —— 基线、A* 顺序、A* 搜索统计、DP 最优性校验、死头矩阵与 18 项检查（GUI 页签数据源）

运行：
    py -3.12 Python_Scripts/process_route_astar.py
    py -3.12 Python_Scripts/process_route_astar.py --no-write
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
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

# 把脚本所在目录加入 sys.path，允许从任意工作目录运行
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import factory_rules  # noqa: E402
from domain_model import load_factory_data  # noqa: E402
from path_planner import DOCKING_OFFSET_MM, GridPlanner  # noqa: E402

ASTAR_SCHEMA_VERSION = "v1.0"
NAVIGATION_ALGORITHM = str(factory_rules.FACTORY_RULES["navigation_algorithm"])  # Dijkstra
ROUTE_ALGORITHM = str(factory_rules.FACTORY_RULES["process_route_algorithm"])  # A_star
CSV_FIELDS = [
    "rank",
    "task_id",
    "name",
    "source",
    "target",
    "path_mm",
    "deadhead_mm",
    "cumulative_mm",
    "prerequisites",
]
EPS = 1e-9


# ---------------------------------------------------------------------------
# 基础工具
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


def _polyline_length(points: list[tuple[float, float]]) -> float:
    return sum(
        math.hypot(points[i + 1][0] - points[i][0], points[i + 1][1] - points[i][1])
        for i in range(len(points) - 1)
    )


def _prereq_text(prerequisites: Iterable[str]) -> str:
    return ";".join(str(x) for x in prerequisites)


# ---------------------------------------------------------------------------
# Dijkstra 空驶距离（target 装载口 -> source 装载口）
# ---------------------------------------------------------------------------


def compute_port_distance_matrix(
    factory_data: dict[str, Any], planner: GridPlanner | None = None
) -> tuple[list[str], dict[str, dict[str, float]], list[dict[str, Any]], list[dict[str, Any]]]:
    """
    用 Dijkstra 计算 7 个装载口两两之间的空驶最短距离（对称矩阵）。
    路径形态：port_a -> access_a -> ...(Dijkstra 栅格 + string pulling)... -> access_b -> port_b，
    两端各含 160 mm 外法线对接段；port_a == port_b 时距离为 0。

    说明：栅格 Dijkstra 的原始最短路长度本身严格对称；但 string pulling 的贪心拉直
    从两端出发可能得到长度略不同的折线（最多相差约 0.3 m）。同一条折线反向走同样合法，
    因此这里取两个方向中较短者作为无向空驶距离，保证 deadhead[a][b] == deadhead[b][a]。
    """
    planner = planner or GridPlanner(factory_data)
    ports = sorted(factory_data.get("ports", []), key=lambda p: str(p["id"]))
    port_ids = [str(p["id"]) for p in ports]
    access_by_id: dict[str, tuple[float, float]] = {}
    xy_by_id: dict[str, tuple[float, float]] = {}
    for port in ports:
        pid = str(port["id"])
        xy_by_id[pid] = (float(port["x_mm"]), float(port["y_mm"]))
        access_by_id[pid] = planner.access_point_for_port(port)

    directed: dict[tuple[str, str], dict[str, Any]] = {}
    for pid_a in port_ids:
        for pid_b in port_ids:
            if pid_a == pid_b:
                continue
            nav_raw, search_stats = planner.plan_access_to_access(access_by_id[pid_a], access_by_id[pid_b])
            if nav_raw is None:
                raise RuntimeError(f"no Dijkstra deadhead path from {pid_a} to {pid_b}: {search_stats}")
            nav_final = planner.string_pull(nav_raw)
            full_route = [xy_by_id[pid_a]] + nav_final + [xy_by_id[pid_b]]
            directed[(pid_a, pid_b)] = {
                "raw_length_mm": 2.0 * DOCKING_OFFSET_MM + _polyline_length(nav_raw),
                "smoothed_length_mm": _polyline_length(full_route),
                "raw_waypoint_count": len(nav_raw) + 2,
                "final_waypoint_count": len(full_route),
                "expanded_nodes": int(search_stats.get("expanded_nodes", 0)),
                "direct_connection": bool(search_stats.get("direct_connection", False)),
            }

    matrix: dict[str, dict[str, float]] = {pid: {} for pid in port_ids}
    for pid in port_ids:
        matrix[pid][pid] = 0.0
    asym_before: list[dict[str, Any]] = []
    for i, pid_a in enumerate(port_ids):
        for pid_b in port_ids[i + 1 :]:
            ab = directed[(pid_a, pid_b)]["smoothed_length_mm"]
            ba = directed[(pid_b, pid_a)]["smoothed_length_mm"]
            if abs(ab - ba) > 1e-6:
                asym_before.append(
                    {"a": pid_a, "b": pid_b, "a_to_b_mm": ab, "b_to_a_mm": ba, "abs_diff_mm": abs(ab - ba)}
                )
            symmetric = min(ab, ba)
            matrix[pid_a][pid_b] = symmetric
            matrix[pid_b][pid_a] = symmetric

    details: list[dict[str, Any]] = []
    for pid_a in port_ids:
        for pid_b in port_ids:
            if pid_a == pid_b:
                continue
            d = directed[(pid_a, pid_b)]
            details.append(
                {
                    "from_port": pid_a,
                    "to_port": pid_b,
                    "distance_mm": matrix[pid_a][pid_b],
                    "grid_raw_length_mm": d["raw_length_mm"],
                    "greedy_smoothed_length_mm": d["smoothed_length_mm"],
                    "raw_waypoint_count": d["raw_waypoint_count"],
                    "final_waypoint_count": d["final_waypoint_count"],
                    "expanded_nodes": d["expanded_nodes"],
                    "direct_connection": d["direct_connection"],
                }
            )
    return port_ids, matrix, details, asym_before


# ---------------------------------------------------------------------------
# 输入读取与代价矩阵
# ---------------------------------------------------------------------------


def load_task_path_costs(
    paths_final_path: Path, task_ids: list[str]
) -> dict[str, dict[str, Any]]:
    """从 T5 的 paths_final.json 读取每条任务的最终 Dijkstra 路径长度。"""
    if not paths_final_path.exists():
        raise FileNotFoundError(
            f"missing T5 paths_final.json: {paths_final_path}; run path_planner.py first"
        )
    doc = json.loads(paths_final_path.read_text(encoding="utf-8"))
    paths = doc.get("paths", [])
    by_id: dict[str, dict[str, Any]] = {}
    for path in paths:
        tid = str(path.get("task_id", ""))
        by_id[tid] = path
    missing = [tid for tid in task_ids if tid not in by_id]
    if missing:
        raise ValueError(f"paths_final.json missing tasks: {missing}")
    result: dict[str, dict[str, Any]] = {}
    for tid in task_ids:
        p = by_id[tid]
        result[tid] = {
            "task_id": tid,
            "algorithm": str(p.get("algorithm", "")),
            "path_length_mm": float(p.get("path_length_mm", float("nan"))),
            "waypoint_count": int(p.get("waypoint_count", 0)),
            "path_ok": bool(p.get("path_ok", False)),
        }
    return result


def build_task_cost_matrix(
    tasks: list[dict[str, Any]],
    port_distance: dict[str, dict[str, float]],
) -> list[list[float]]:
    """deadhead[i][j] = 任务 i 的 target 装载口 -> 任务 j 的 source 装载口的 Dijkstra 距离。"""
    n = len(tasks)
    deadhead = [[0.0] * n for _ in range(n)]
    for i in range(n):
        target_port = str(tasks[i]["target_port"])
        for j in range(n):
            if i == j:
                continue
            source_port = str(tasks[j]["source_port"])
            if target_port == source_port:
                deadhead[i][j] = 0.0
            else:
                deadhead[i][j] = float(port_distance[target_port][source_port])
    return deadhead


# ---------------------------------------------------------------------------
# 约束检查、基线、A*、DP 最优性校验
# ---------------------------------------------------------------------------


def build_prereq_masks(tasks: list[dict[str, Any]]) -> tuple[list[int], list[str]]:
    """把 prerequisites 的 task_id 列表转成位掩码，同时返回结构性问题列表。"""
    index = {str(t["task_id"]): i for i, t in enumerate(tasks)}
    problems: list[str] = []
    masks = [0] * len(tasks)
    for i, task in enumerate(tasks):
        for pre in task.get("prerequisites", []) or []:
            pre_id = str(pre)
            if pre_id == str(task["task_id"]):
                problems.append(f"{task['task_id']} depends on itself")
                continue
            if pre_id not in index:
                problems.append(f"{task['task_id']} depends on unknown task {pre_id}")
                continue
            masks[i] |= 1 << index[pre_id]
    return masks, problems


def has_prereq_cycle(prereq_masks: list[int], n: int) -> bool:
    """Kahn 拓扑排序判断 prerequisites 是否有环（有环返回 True）。"""
    indeg = [bin(m).count("1") for m in prereq_masks]
    dependents: list[list[int]] = [[] for _ in range(n)]
    for i, m in enumerate(prereq_masks):
        for j in range(n):
            if (m >> j) & 1:
                dependents[j].append(i)
    queue = [i for i in range(n) if indeg[i] == 0]
    seen = 0
    while queue:
        cur = queue.pop()
        seen += 1
        for nxt in dependents[cur]:
            indeg[nxt] -= 1
            if indeg[nxt] == 0:
                queue.append(nxt)
    return seen != n


def sequence_is_feasible(sequence: list[int], prereq_masks: list[int]) -> bool:
    """序列是否包含每个任务恰好一次，且任意任务开始前其 prerequisites 都已完成。"""
    n = len(prereq_masks)
    if len(sequence) != n or len(set(sequence)) != n:
        return False
    if any(i < 0 or i >= n for i in sequence):
        return False
    done = 0
    for idx in sequence:
        if prereq_masks[idx] & ~done:
            return False
        done |= 1 << idx
    return True


def build_rows(
    sequence: list[int],
    tasks: list[dict[str, Any]],
    deadhead: list[list[float]],
    path_cost: list[float],
) -> list[dict[str, Any]]:
    """把任务顺序展开成 CSV/JSON 行，累计长度 cumulative_mm = 前面所有 path + deadhead 之和。"""
    rows: list[dict[str, Any]] = []
    cumulative = 0.0
    prev: int | None = None
    for rank, idx in enumerate(sequence, start=1):
        task = tasks[idx]
        dh = 0.0 if prev is None else float(deadhead[prev][idx])
        path_mm = float(path_cost[idx])
        cumulative += dh + path_mm
        rows.append(
            {
                "rank": rank,
                "task_id": str(task["task_id"]),
                "name": str(task.get("name", "")),
                "source": str(task["source"]),
                "target": str(task["target"]),
                "path_mm": path_mm,
                "deadhead_mm": dh,
                "cumulative_mm": cumulative,
                "prerequisites": _prereq_text(task.get("prerequisites", []) or []),
            }
        )
        prev = idx
    return rows


def astar_optimize(
    deadhead: list[list[float]],
    path_cost: list[float],
    prereq_masks: list[int],
) -> dict[str, Any]:
    """
    A* 搜索最优工序顺序。
    状态 state = (mask, last)：mask 为已完成任务位掩码，last 为最后完成的任务下标。
    f = g + h；h 见模块 docstring（可采纳且一致）。
    允许在发现更小 g 时重新展开状态（reopening），配合可采纳启发式保证最优。
    """
    t0 = time.perf_counter()
    n = len(path_cost)
    full_mask = (1 << n) - 1
    heur_cache: dict[tuple[int, int], float] = {}

    def heuristic(mask: int, last: int) -> float:
        key = (mask, last)
        cached = heur_cache.get(key)
        if cached is not None:
            return cached
        remaining = [j for j in range(n) if not (mask >> j) & 1]
        if not remaining:
            heur_cache[key] = 0.0
            return 0.0
        total = 0.0
        for j in remaining:
            best_in = deadhead[last][j]
            for k in remaining:
                if k != j and deadhead[k][j] < best_in:
                    best_in = deadhead[k][j]
            total += path_cost[j] + best_in
        heur_cache[key] = total
        return total

    def available_tasks(mask: int) -> list[int]:
        result: list[int] = []
        for j in range(n):
            if (mask >> j) & 1:
                continue
            if prereq_masks[j] & ~mask:
                continue
            result.append(j)
        return result

    best_g: dict[tuple[int, int], float] = {}
    parent: dict[tuple[int, int], tuple[int, int] | None] = {}
    expanded_best_g: dict[tuple[int, int], float] = {}
    heap: list[tuple[float, float, int, int, int]] = []
    counter = 0
    generated = 0
    expanded = 0
    reopened = 0
    max_open = 0
    start_states = 0

    for j in range(n):
        if prereq_masks[j] != 0:
            continue
        state = (1 << j, j)
        g = float(path_cost[j])
        best_g[state] = g
        parent[state] = None
        h = heuristic(state[0], j)
        heapq.heappush(heap, (g + h, -g, counter, state[0], j))
        counter += 1
        generated += 1
        start_states += 1
        max_open = max(max_open, len(heap))

    goal_state: tuple[int, int] | None = None
    goal_cost = float("inf")
    while heap:
        f, neg_g, _tie, mask, last = heapq.heappop(heap)
        g = -neg_g
        state = (mask, last)
        if g > best_g.get(state, float("inf")) + EPS:
            continue  # 过期堆项
        prev_expanded = expanded_best_g.get(state)
        if prev_expanded is not None and g >= prev_expanded - EPS:
            continue  # 已用同样或更小的 g 展开过
        if prev_expanded is not None:
            reopened += 1
        expanded_best_g[state] = g
        expanded += 1
        if mask == full_mask:
            goal_state = state
            goal_cost = g
            break
        for nxt in available_tasks(mask):
            ng = g + float(deadhead[last][nxt]) + float(path_cost[nxt])
            nstate = (mask | (1 << nxt), nxt)
            if ng < best_g.get(nstate, float("inf")) - EPS:
                best_g[nstate] = ng
                parent[nstate] = state
                h = heuristic(nstate[0], nxt)
                heapq.heappush(heap, (ng + h, -ng, counter, nstate[0], nxt))
                counter += 1
                generated += 1
                if len(heap) > max_open:
                    max_open = len(heap)

    if goal_state is None:
        raise RuntimeError("A* found no feasible process route (check prerequisites)")

    sequence: list[int] = []
    cur: tuple[int, int] | None = goal_state
    while cur is not None:
        sequence.append(cur[1])
        cur = parent[cur]
    sequence.reverse()
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return {
        "sequence": sequence,
        "total_cost_mm": goal_cost,
        "expanded_nodes": expanded,
        "generated_nodes": generated,
        "closed_states": len(expanded_best_g),
        "reopened_nodes": reopened,
        "max_open_size": max_open,
        "start_states": start_states,
        "heuristic_cache_size": len(heur_cache),
        "elapsed_ms": elapsed_ms,
    }


def dp_optimal_cost(
    deadhead: list[list[float]],
    path_cost: list[float],
    prereq_masks: list[int],
) -> dict[str, Any]:
    """
    独立的最优性校验：位掩码 DP 计算同一约束、同一代价矩阵下的最小总长度。
    这不是 A*，也不输出工艺路线；仅用于验证 A* 解的最优值。
    """
    t0 = time.perf_counter()
    n = len(path_cost)
    full = (1 << n) - 1
    inf = float("inf")
    dp = [[inf] * n for _ in range(1 << n)]
    for j in range(n):
        if prereq_masks[j] == 0:
            dp[1 << j][j] = float(path_cost[j])
    states_visited = 0
    transitions = 0
    for mask in range(1, 1 << n):
        row = dp[mask]
        for last in range(n):
            base = row[last]
            if base == inf:
                continue
            states_visited += 1
            for nxt in range(n):
                if (mask >> nxt) & 1:
                    continue
                if prereq_masks[nxt] & ~mask:
                    continue
                nmask = mask | (1 << nxt)
                val = base + deadhead[last][nxt] + path_cost[nxt]
                transitions += 1
                if val < dp[nmask][nxt] - EPS:
                    dp[nmask][nxt] = val
    best = min(dp[full])
    return {
        "optimal_total_mm": best,
        "states_visited": states_visited,
        "transitions": transitions,
        "elapsed_ms": (time.perf_counter() - t0) * 1000.0,
    }


# ---------------------------------------------------------------------------
# CSV 读写
# ---------------------------------------------------------------------------


def write_process_route_csv(csv_path: Path, rows: list[dict[str, Any]]) -> None:
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_FIELDS, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow(
                {
                    "rank": int(row["rank"]),
                    "task_id": row["task_id"],
                    "name": row["name"],
                    "source": row["source"],
                    "target": row["target"],
                    "path_mm": f"{float(row['path_mm']):.3f}",
                    "deadhead_mm": f"{float(row['deadhead_mm']):.3f}",
                    "cumulative_mm": f"{float(row['cumulative_mm']):.3f}",
                    "prerequisites": row["prerequisites"],
                }
            )


def read_process_route_csv(csv_path: Path) -> tuple[list[str], list[dict[str, str]]]:
    with csv_path.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        header = list(reader.fieldnames or [])
        rows = list(reader)
    return header, rows


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------


def optimize_process_route(
    factory_data: dict[str, Any],
    repo_root: Path,
    paths_final_path: Path,
    csv_path: Path,
    audit_path: Path,
    write_output: bool = True,
    planner: GridPlanner | None = None,
) -> dict[str, Any]:
    repo_root = repo_root.resolve()
    generated_at = _utc_now()
    project = factory_data.get("project", {})
    tasks = sorted(factory_data.get("tasks", []), key=lambda t: str(t["task_id"]))
    n = len(tasks)
    task_ids = [str(t["task_id"]) for t in tasks]
    task_index = {tid: i for i, tid in enumerate(task_ids)}

    prereq_masks, prereq_problems = build_prereq_masks(tasks)
    cycle = has_prereq_cycle(prereq_masks, n) if n else True

    # --- T5 路径长度输入 ---
    paths_doc = load_task_path_costs(paths_final_path, task_ids)
    path_cost = [float(paths_doc[tid]["path_length_mm"]) for tid in task_ids]
    paths_algorithms = sorted({str(paths_doc[tid]["algorithm"]) for tid in task_ids})
    paths_all_ok = all(bool(paths_doc[tid]["path_ok"]) for tid in task_ids)
    path_cost_finite_positive = all(math.isfinite(c) and c > 0.0 for c in path_cost)

    # --- 装载口空驶 Dijkstra 距离矩阵 ---
    planner = planner or GridPlanner(factory_data)
    port_ids, port_distance, deadhead_details, deadhead_asym = compute_port_distance_matrix(factory_data, planner)

    deadhead = build_task_cost_matrix(tasks, port_distance)

    # --- 基线：固定 T01 -> T13 交付任务顺序 ---
    baseline_seq = list(range(n))
    baseline_rows = build_rows(baseline_seq, tasks, deadhead, path_cost)
    baseline_total = float(baseline_rows[-1]["cumulative_mm"]) if baseline_rows else float("nan")
    baseline_feasible = sequence_is_feasible(baseline_seq, prereq_masks)
    baseline_path_sum = sum(float(r["path_mm"]) for r in baseline_rows)
    baseline_deadhead_sum = sum(float(r["deadhead_mm"]) for r in baseline_rows)

    # --- A* 搜索最优顺序 ---
    astar_res = astar_optimize(deadhead, path_cost, prereq_masks)
    astar_seq = list(astar_res["sequence"])
    astar_rows = build_rows(astar_seq, tasks, deadhead, path_cost)
    astar_total = float(astar_rows[-1]["cumulative_mm"]) if astar_rows else float("nan")
    astar_feasible = sequence_is_feasible(astar_seq, prereq_masks)
    astar_path_sum = sum(float(r["path_mm"]) for r in astar_rows)
    astar_deadhead_sum = sum(float(r["deadhead_mm"]) for r in astar_rows)

    # --- 独立 DP 校验 A* 最优值 ---
    dp_res = dp_optimal_cost(deadhead, path_cost, prereq_masks)
    dp_total = float(dp_res["optimal_total_mm"])

    saved_mm = baseline_total - astar_total
    saved_pct = (saved_mm / baseline_total * 100.0) if baseline_total > 0 and math.isfinite(baseline_total) else 0.0
    # 第一条任务空驶为 0 且其 source_port 是合法装载口
    astar_start_endpoint_ok = False
    if astar_rows:
        first_task = tasks[astar_seq[0]]
        astar_start_endpoint_ok = (
            abs(float(astar_rows[0]["deadhead_mm"])) <= 1e-9
            and str(first_task["source_port"]) in port_ids
        )

    # --- 写 CSV ---
    if write_output:
        write_process_route_csv(csv_path, astar_rows)
    csv_header, csv_rows = read_process_route_csv(csv_path) if csv_path.exists() else ([], [])

    # --- 审计检查 ---
    checks: list[dict[str, Any]] = []

    def add_check(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    add_check(
        "factory_data_has_13_unique_tasks",
        n == 13 and len(task_index) == 13,
        f"tasks={n}/13, unique_task_ids={len(task_index)}/13",
    )
    add_check(
        "prerequisites_valid_and_acyclic",
        len(prereq_problems) == 0 and not cycle,
        f"problems={prereq_problems}; cycle={cycle}",
    )
    add_check(
        "paths_final_13_dijkstra_and_valid",
        len(paths_doc) == 13
        and paths_algorithms == [NAVIGATION_ALGORITHM]
        and paths_all_ok
        and path_cost_finite_positive,
        f"tasks={len(paths_doc)}/13, algorithms={paths_algorithms}, all_path_ok={paths_all_ok}, "
        f"positive_finite_lengths={path_cost_finite_positive}, path_sum_mm={sum(path_cost):.3f}",
    )
    non_diag_port_values = [
        port_distance[a][b] for a in port_ids for b in port_ids if a != b
    ]
    matrix_symmetric = all(
        abs(port_distance[a][b] - port_distance[b][a]) <= 1e-9 for a in port_ids for b in port_ids
    )
    add_check(
        "deadhead_dijkstra_matrix_complete_7_ports",
        len(port_ids) == 7
        and len(deadhead_details) == 42
        and all(math.isfinite(v) and v > 0.0 for v in non_diag_port_values)
        and all(abs(port_distance[a][a]) <= 1e-12 for a in port_ids)
        and matrix_symmetric,
        f"ports={len(port_ids)}/7, directed_pairs={len(deadhead_details)}/42, "
        f"all_positive_finite={all(math.isfinite(v) and v > 0.0 for v in non_diag_port_values)}, "
        f"symmetric={matrix_symmetric}, greedy_smoothing_asym_pairs_before_symmetrization={len(deadhead_asym)}, "
        f"max_before_mm={max((d['abs_diff_mm'] for d in deadhead_asym), default=0.0):.3f}",
    )
    add_check(
        "baseline_fixed_t01_to_t13_feasible",
        baseline_seq == list(range(n)) and baseline_feasible and len(baseline_rows) == 13,
        f"sequence={task_ids[0] if task_ids else '-'}..{task_ids[-1] if task_ids else '-'}, rows={len(baseline_rows)}/13, feasible={baseline_feasible}",
    )
    add_check(
        "astar_sequence_contains_all_13_tasks_once",
        len(astar_seq) == 13 and sorted(astar_seq) == list(range(13)),
        f"sequence={[task_ids[i] for i in astar_seq]}",
    )
    add_check(
        "astar_sequence_satisfies_prerequisites",
        astar_feasible and len(astar_rows) == 13,
        f"feasible={astar_feasible}; every task's prerequisites appear earlier in the sequence",
    )
    # 行累计一致性：path + deadhead 与矩阵一致、cumulative 等于逐行累加、末行等于 total
    rows_consistent = len(astar_rows) == 13
    if rows_consistent:
        running = 0.0
        prev_idx: int | None = None
        for rank_idx, row in enumerate(astar_rows):
            idx = task_index[str(row["task_id"])]
            expected_dh = 0.0 if prev_idx is None else float(deadhead[prev_idx][idx])
            expected_path = float(path_cost[idx])
            running += expected_dh + expected_path
            if (
                int(row["rank"]) != rank_idx + 1
                or abs(float(row["deadhead_mm"]) - expected_dh) > 1e-6
                or abs(float(row["path_mm"]) - expected_path) > 1e-6
                or abs(float(row["cumulative_mm"]) - running) > 1e-6
            ):
                rows_consistent = False
                break
            prev_idx = idx
    add_check(
        "astar_rows_cumulative_and_breakdown_consistent",
        rows_consistent and abs(astar_path_sum + astar_deadhead_sum - astar_total) <= 1e-6,
        f"rows={len(astar_rows)}/13, path_sum+deadhead_sum={astar_path_sum + astar_deadhead_sum:.3f}, total={astar_total:.3f}",
    )
    add_check(
        "astar_total_equals_independent_dp_optimum",
        math.isfinite(astar_total) and math.isfinite(dp_total) and abs(astar_total - dp_total) <= 1e-6,
        f"astar_total={astar_total:.3f} mm, dp_optimum={dp_total:.3f} mm, diff={abs(astar_total - dp_total):.3e} mm",
    )
    add_check(
        "astar_total_strictly_better_than_baseline",
        math.isfinite(astar_total)
        and math.isfinite(baseline_total)
        and astar_total < baseline_total - 1e-6
        and saved_mm > 0.0,
        f"baseline={baseline_total:.3f} mm -> astar={astar_total:.3f} mm, saved={saved_mm:.3f} mm ({saved_pct:.3f}%)",
    )
    add_check(
        "astar_search_statistics_recorded",
        int(astar_res["expanded_nodes"]) > 0
        and int(astar_res["generated_nodes"]) >= int(astar_res["expanded_nodes"])
        and int(astar_res["max_open_size"]) > 0,
        f"expanded={astar_res['expanded_nodes']}, generated={astar_res['generated_nodes']}, "
        f"closed_states={astar_res['closed_states']}, reopened={astar_res['reopened_nodes']}, "
        f"max_open={astar_res['max_open_size']}, elapsed_ms={astar_res['elapsed_ms']:.2f}",
    )
    add_check(
        "astar_used_only_for_process_route_not_navigation",
        paths_algorithms == [NAVIGATION_ALGORITHM]
        and ROUTE_ALGORITHM == "A_star"
        and NAVIGATION_ALGORITHM == "Dijkstra",
        f"navigation_algorithm={NAVIGATION_ALGORITHM} (T5 inputs algorithms={paths_algorithms}); "
        f"route_optimization_algorithm={ROUTE_ALGORITHM}; astar_used_for_navigation=False",
    )
    add_check(
        "task_path_sum_is_order_invariant",
        abs(baseline_path_sum - astar_path_sum) <= 1e-6
        and abs(astar_path_sum - sum(path_cost)) <= 1e-6,
        f"baseline_task_path_sum={baseline_path_sum:.3f} mm, astar_task_path_sum={astar_path_sum:.3f} mm; "
        f"optimization only changes deadhead_mm ({baseline_deadhead_sum:.3f} -> {astar_deadhead_sum:.3f} mm)",
    )
    add_check(
        "astar_first_task_deadhead_zero_and_valid_source_port",
        astar_start_endpoint_ok,
        f"first_task={astar_rows[0]['task_id'] if astar_rows else '-'}, first_deadhead_mm="
        f"{float(astar_rows[0]['deadhead_mm']) if astar_rows else 'nan':.3f}, "
        f"source_port_valid={str(tasks[astar_seq[0]]['source_port']) in port_ids if astar_seq else False}",
    )
    add_check(
        "process_route_csv_header_exact",
        csv_header == CSV_FIELDS,
        f"header={csv_header}",
    )
    csv_readback_ok = (
        len(csv_rows) == 13
        and len(astar_rows) == 13
        and all(
            csv_rows[i]["rank"] == str(astar_rows[i]["rank"])
            and csv_rows[i]["task_id"] == astar_rows[i]["task_id"]
            and csv_rows[i]["name"] == astar_rows[i]["name"]
            and csv_rows[i]["source"] == astar_rows[i]["source"]
            and csv_rows[i]["target"] == astar_rows[i]["target"]
            and csv_rows[i]["prerequisites"] == astar_rows[i]["prerequisites"]
            and abs(float(csv_rows[i]["path_mm"]) - float(astar_rows[i]["path_mm"])) <= 1e-3
            and abs(float(csv_rows[i]["deadhead_mm"]) - float(astar_rows[i]["deadhead_mm"])) <= 1e-3
            and abs(float(csv_rows[i]["cumulative_mm"]) - float(astar_rows[i]["cumulative_mm"])) <= 1e-3
            for i in range(13)
        )
    )
    add_check(
        "process_route_csv_readback_matches_astar_rows",
        csv_readback_ok,
        f"csv_rows={len(csv_rows)}/13, task_order_match={[r['task_id'] for r in csv_rows] == [r['task_id'] for r in astar_rows]}",
    )
    add_check(
        "process_route_csv_cumulative_last_equals_astar_total",
        bool(csv_rows) and abs(float(csv_rows[-1]["cumulative_mm"]) - astar_total) <= 1e-3,
        f"csv_last_cumulative={float(csv_rows[-1]['cumulative_mm']) if csv_rows else float('nan'):.3f} mm, astar_total={astar_total:.3f} mm",
    )

    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])

    # --- 输入/输出元信息 ---
    data_path = repo_root / "Output_Data" / "factory_data.json"
    data_bytes = data_path.read_bytes() if data_path.exists() else b""
    paths_bytes = paths_final_path.read_bytes() if paths_final_path.exists() else b""
    csv_bytes = csv_path.read_bytes() if csv_path.exists() else b""
    deadhead_matrix_mm = [
        [round(float(port_distance[a][b]), 3) for b in port_ids] for a in port_ids
    ]
    task_paths = [
        {
            "task_id": tid,
            "name": str(tasks[i].get("name", "")),
            "source": str(tasks[i]["source"]),
            "target": str(tasks[i]["target"]),
            "source_port": str(tasks[i]["source_port"]),
            "target_port": str(tasks[i]["target_port"]),
            "path_mm": round(float(path_cost[i]), 3),
            "prerequisites": list(tasks[i].get("prerequisites", []) or []),
        }
        for i, tid in enumerate(task_ids)
    ]

    def rounded_rows(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
        out = []
        for row in rows:
            r = dict(row)
            for key in ("path_mm", "deadhead_mm", "cumulative_mm"):
                r[key] = round(float(r[key]), 3)
            out.append(r)
        return out

    audit: dict[str, Any] = {
        "schema_version": ASTAR_SCHEMA_VERSION,
        "artifact": "process_route_audit",
        "generated_at": generated_at,
        "author_role": "P3/R3",
        "group_name": str(project.get("group_name", "")),
        "project_object": str(project.get("object", "")),
        "algorithm_boundary": {
            "navigation_algorithm": NAVIGATION_ALGORITHM,
            "route_optimization_algorithm": ROUTE_ALGORITHM,
            "astar_used_for_navigation": False,
            "note": "Dijkstra only navigates the robot on the shop floor; A* only sequences the 13 process tasks",
        },
        "method": {
            "problem": "precedence-constrained single-robot process task sequencing",
            "objective": "minimize total_mm = sum(task path_mm) + sum(deadhead_mm between consecutive tasks)",
            "baseline_sequence": "fixed task_id order T01 -> T13",
            "astar_state": "(completed_task_bitmask, last_task)",
            "astar_transition": "append any unfinished task whose prerequisites are all completed; edge cost = deadhead_mm[last][next] + path_mm[next]",
            "astar_heuristic": "sum over remaining tasks j of (path_mm[j] + min incoming deadhead_mm to j from {last} U (remaining \\ {j})); admissible and consistent",
            "astar_start": "any task with no prerequisites; first task deadhead_mm = 0 (robot starts at that task's source port)",
            "astar_goal": "all 13 tasks completed",
            "path_mm_source": "Output_Data/logs/paths_final.json (T5 Dijkstra + string pulling final routes)",
            "deadhead_mm_source": "Dijkstra shortest port-to-port route on the same 50 mm grid, including 160 mm docking tails at both ends; symmetric undirected cost (shorter of the two directed smoothed routes)",
            "deadhead_port_distance_source": "path_planner.GridPlanner (Dijkstra-only) on factory_data.json",
            "optimality_check": "independent Held-Karp style bitmask DP over the same prerequisites and cost matrix (not used for navigation and does not produce the exported route)",
            "docking_offset_mm": DOCKING_OFFSET_MM,
        },
        "source": {
            "factory_data": _relative_to(data_path, repo_root),
            "factory_data_sha256": _sha256_bytes(data_bytes) if data_bytes else None,
            "paths_final": _relative_to(paths_final_path, repo_root),
            "paths_final_sha256": _sha256_bytes(paths_bytes) if paths_bytes else None,
        },
        "inputs": {
            "task_count": n,
            "task_ids": task_ids,
            "task_paths": task_paths,
            "port_ids": port_ids,
            "deadhead_matrix_port_ids": port_ids,
            "deadhead_matrix_mm": deadhead_matrix_mm,
            "deadhead_pair_count": len(deadhead_details),
            "deadhead_pairs_total_expanded_nodes": sum(d["expanded_nodes"] for d in deadhead_details),
            "deadhead_matrix_symmetric": matrix_symmetric,
            "deadhead_symmetry_rule": "for each port pair take the shorter of the two directed greedy-smoothed Dijkstra routes, then use the same value in both directions",
            "deadhead_max_abs_asymmetry_before_symmetrization_mm": round(
                max((d["abs_diff_mm"] for d in deadhead_asym), default=0.0), 3
            ),
            "deadhead_asymmetric_pairs_before_symmetrization": [
                {
                    "a": d["a"],
                    "b": d["b"],
                    "a_to_b_mm": round(float(d["a_to_b_mm"]), 3),
                    "b_to_a_mm": round(float(d["b_to_a_mm"]), 3),
                    "abs_diff_mm": round(float(d["abs_diff_mm"]), 3),
                }
                for d in deadhead_asym
            ],
        },
        "baseline": {
            "label": "fixed delivery task order T01 -> T13",
            "sequence_task_ids": [task_ids[i] for i in baseline_seq],
            "task_path_sum_mm": round(baseline_path_sum, 3),
            "deadhead_sum_mm": round(baseline_deadhead_sum, 3),
            "total_mm": round(baseline_total, 3),
            "feasible": baseline_feasible,
            "rows": rounded_rows(baseline_rows),
        },
        "astar": {
            "label": "A* optimized process route",
            "sequence_task_ids": [task_ids[i] for i in astar_seq],
            "task_path_sum_mm": round(astar_path_sum, 3),
            "deadhead_sum_mm": round(astar_deadhead_sum, 3),
            "total_mm": round(astar_total, 3),
            "feasible": astar_feasible,
            "rows": rounded_rows(astar_rows),
            "search": {
                "algorithm": "A_star",
                "graph_search": "tree/graph search with reopening allowed; admissible and consistent heuristic",
                "expanded_nodes": int(astar_res["expanded_nodes"]),
                "generated_nodes": int(astar_res["generated_nodes"]),
                "closed_states": int(astar_res["closed_states"]),
                "reopened_nodes": int(astar_res["reopened_nodes"]),
                "max_open_size": int(astar_res["max_open_size"]),
                "start_states": int(astar_res["start_states"]),
                "heuristic_cache_size": int(astar_res["heuristic_cache_size"]),
                "elapsed_ms": round(float(astar_res["elapsed_ms"]), 3),
                "heuristic_name": "remaining_path_plus_min_incoming_deadhead",
                "optimality_verified_by_dp": bool(abs(astar_total - dp_total) <= 1e-6),
                "dp_optimal_total_mm": round(dp_total, 3),
                "dp_states_visited": int(dp_res["states_visited"]),
                "dp_transitions": int(dp_res["transitions"]),
                "dp_elapsed_ms": round(float(dp_res["elapsed_ms"]), 3),
            },
        },
        "comparison": {
            "baseline_total_mm": round(baseline_total, 3),
            "astar_total_mm": round(astar_total, 3),
            "saved_mm": round(saved_mm, 3),
            "saved_percent": round(saved_pct, 3),
            "task_path_sum_mm": round(astar_path_sum, 3),
            "baseline_deadhead_sum_mm": round(baseline_deadhead_sum, 3),
            "astar_deadhead_sum_mm": round(astar_deadhead_sum, 3),
            "deadhead_saved_mm": round(baseline_deadhead_sum - astar_deadhead_sum, 3),
            "baseline_sequence": [task_ids[i] for i in baseline_seq],
            "astar_sequence": [task_ids[i] for i in astar_seq],
            "expanded_nodes": int(astar_res["expanded_nodes"]),
            "generated_nodes": int(astar_res["generated_nodes"]),
        },
        "outputs": {
            "process_route_astar_csv": {
                "path": _relative_to(csv_path, repo_root) if csv_path.exists() else _relative_to(csv_path, repo_root),
                "size_bytes": len(csv_bytes),
                "sha256": _sha256_bytes(csv_bytes) if csv_bytes else None,
            }
        },
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": "PASS" if not failures else "FAIL",
    }

    if write_output:
        audit_path.parent.mkdir(parents=True, exist_ok=True)
        audit_path.write_text(json.dumps(audit, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return audit


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 A* 工艺路线 / 加工顺序优化（P3/R3 · T6）")
    parser.add_argument(
        "--data",
        default=str(repo_root / "Output_Data" / "factory_data.json"),
        help="输入 factory_data.json",
    )
    parser.add_argument(
        "--paths-final",
        default=str(repo_root / "Output_Data" / "logs" / "paths_final.json"),
        help="输入 T5 paths_final.json",
    )
    parser.add_argument(
        "--csv",
        default=str(repo_root / "Output_Data" / "process_route_astar.csv"),
        help="输出 process_route_astar.csv",
    )
    parser.add_argument(
        "--audit",
        default=str(repo_root / "Output_Data" / "logs" / "process_route_audit.json"),
        help="输出 process_route_audit.json",
    )
    parser.add_argument("--no-write", action="store_true", help="只运行并打印，不写文件")
    args = parser.parse_args(list(argv) if argv is not None else None)

    data_path = Path(args.data).expanduser().resolve()
    paths_final_path = Path(args.paths_final).expanduser().resolve()
    csv_path = Path(args.csv).expanduser().resolve()
    audit_path = Path(args.audit).expanduser().resolve()

    factory_data = load_factory_data(data_path)
    audit = optimize_process_route(
        factory_data=factory_data,
        repo_root=repo_root,
        paths_final_path=paths_final_path,
        csv_path=csv_path,
        audit_path=audit_path,
        write_output=not args.no_write,
    )

    b = audit["baseline"]
    a = audit["astar"]
    c = audit["comparison"]
    s = a["search"]
    print("=" * 72)
    print("C3 A* 工艺路线 / 加工顺序优化完成（P3/R3 · process_route_astar.py · T6）")
    print("=" * 72)
    print(f"输入 factory_data : {data_path}")
    print(f"输入 paths_final  : {paths_final_path}")
    if not args.no_write:
        print(f"输出 CSV          : {csv_path}")
        print(f"输出审计 JSON     : {audit_path}")
    print("-" * 72)
    print(f"基线顺序          : {' -> '.join(b['sequence_task_ids'])}")
    print(f"  path 合计 {b['task_path_sum_mm']:.3f} + 空驶 {b['deadhead_sum_mm']:.3f} = 总长 {b['total_mm']:.3f} mm")
    print(f"A* 顺序           : {' -> '.join(a['sequence_task_ids'])}")
    print(f"  path 合计 {a['task_path_sum_mm']:.3f} + 空驶 {a['deadhead_sum_mm']:.3f} = 总长 {a['total_mm']:.3f} mm")
    print(f"节省              : {c['saved_mm']:.3f} mm ({c['saved_percent']:.3f}%)；空驶减少 {c['deadhead_saved_mm']:.3f} mm")
    print(f"A* 搜索           : expanded={s['expanded_nodes']}, generated={s['generated_nodes']}, max_open={s['max_open_size']}, "
          f"reopened={s['reopened_nodes']}, elapsed={s['elapsed_ms']:.2f} ms")
    print(f"DP 最优性校验     : dp_optimum={s['dp_optimal_total_mm']:.3f} mm, verified={s['optimality_verified_by_dp']}")
    print("-" * 72)
    for check in audit["checks"]:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 72)
    print(f"检查结果          : {audit['passed_count']}/{audit['check_count']} passed, {audit['failed_count']} failed")
    print(f"OVERALL           : {audit['overall']}")
    print("=" * 72)

    # 若写了审计 JSON，回读一次确认可解析且 overall 与内存一致
    if not args.no_write and audit_path.exists():
        back = json.loads(audit_path.read_text(encoding="utf-8"))
        print(f"审计 JSON 回读    : readable=True, overall={back.get('overall')}, check_count={back.get('check_count')}")
    return 0 if audit["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
