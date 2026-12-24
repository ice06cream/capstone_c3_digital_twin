# Python_Scripts

存放全部 Python 脚本（T3–T6 已落地，T7 起按 WBS 逐步补齐）：

- `layout_generator.py`（P1/R1 · T3）：生成 `CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json`、`Documentation/evidence/layout_preview.svg`
- `dxf_extractor.py`（P2/R2 · T4）：从 DXF XDATA 提取 `Output_Data/factory_data.json` 并输出 `Output_Data/logs/extraction_audit.json`
- `domain_model.py`（P2/R2 · T4）：领域数据模型与几何工具（可 import）
- `factory_rules.py`（P2/R2 · T4）：工厂规则与阈值的单一来源（可 import / 直接运行查看规则摘要）
- `kinematics.py`（P3/R3 · T5）：2-DOF 平面机械臂 FK/IK 与自检，输出 `Output_Data/logs/kinematics_validation.json`（可 import `inverse_kinematics` / `forward_kinematics`）
- `path_planner.py`（P3/R3 · T5）：50 mm 栅格 **Dijkstra-only** 场内导航 + string pulling，输出 `Output_Data/robot_path.csv`、`Output_Data/logs/paths_initial.json`、`paths_final.json`、`planner_stats.json` 与 RAPID 增强项 `Output_Data/robot_program.mod`（可 import `GridPlanner` / `evaluate_path` 供 T6/T8 复用）
- `process_route_astar.py`（P3/R3 · T6）：**A* 只做 13 条工序任务的先后顺序优化**（不用于场内寻路），读取 T5 `paths_final.json` 并用 Dijkstra 计算装载口空驶矩阵，输出 `Output_Data/process_route_astar.csv` 与 `Output_Data/logs/process_route_audit.json`（含基线 vs A* 对比、展开节点、DP 最优性校验）

约定：每个脚本可独立运行、含中文注释、文件名 lower_snake_case；GUI 相关文件放在 `gui/` 子目录；数据规范与文件名对应关系见 `Documentation/data_spec.md`。
