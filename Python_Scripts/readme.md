# Python_Scripts

存放全部 Python 脚本（T3–T8 已落地，T9 起按 WBS 逐步补齐）：

- `layout_generator.py`（P1/R1 · T3）：生成 `CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json`、`Documentation/evidence/layout_preview.svg`
- `dxf_extractor.py`（P2/R2 · T4）：从 DXF XDATA 提取 `Output_Data/factory_data.json` 并输出 `Output_Data/logs/extraction_audit.json`
- `domain_model.py`（P2/R2 · T4）：领域数据模型与几何工具（可 import）
- `factory_rules.py`（P2/R2 · T4）：工厂规则与阈值的单一来源（可 import / 直接运行查看规则摘要）；T8 起另含独立字典 `ALARM_REROUTE_RULES`（热区外扩 200 mm、改派规则、边沿触发、告警原因映射）与 `alarm_reason_for()`，不改动 `FACTORY_RULES`/`THRESHOLDS`
- `kinematics.py`（P3/R3 · T5）：2-DOF 平面机械臂 FK/IK 与自检，输出 `Output_Data/logs/kinematics_validation.json`（可 import `inverse_kinematics` / `forward_kinematics`）
- `path_planner.py`（P3/R3 · T5）：50 mm 栅格 **Dijkstra-only** 场内导航 + string pulling，输出 `Output_Data/robot_path.csv`、`Output_Data/logs/paths_initial.json`、`paths_final.json`、`planner_stats.json` 与 RAPID 增强项 `Output_Data/robot_program.mod`（可 import `GridPlanner` / `evaluate_path` 供 T6/T8 复用）
- `process_route_astar.py`（P3/R3 · T6）：**A* 只做 13 条工序任务的先后顺序优化**（不用于场内寻路），读取 T5 `paths_final.json` 并用 Dijkstra 计算装载口空驶矩阵，输出 `Output_Data/process_route_astar.csv` 与 `Output_Data/logs/process_route_audit.json`（含基线 vs A* 对比、展开节点、DP 最优性校验）
- `mqtt_transport.py`（P4/R4 · T7）：进程内最小 MQTT 3.1.1 TCP broker（只监听 `127.0.0.1`）+ paho-mqtt 2.x 客户端；主题/消息构造函数（传感器、位姿、告警、重规划，`make_reroute_payload` 可带 `reroute_ids`）；`run_embedded_session()` 为 T7 传输自测（26 条消息、16 项检查，`--no-write` 不写文件）；`run_message_session()` 为 T8 起通用任务会话（传感器/位姿/告警/重规划任意组合 + 事件计数校验，写 `Output_Data/mqtt_session.json`，`session_kind="mission_t8"`）；`NullBus` 仅 GUI 演示用；可 import `EmbeddedBroker` / `MqttClient` / `run_message_session` 供 T9 复用
- `alarm_reroute.py`（P4/R4 · T8）：告警阈值分级与边沿触发、热区排除（机台矩形外扩 200 mm）、最近健康 CNC 改派、每次告警对 13 条任务做全量 Dijkstra 重规划（`GridPlanner(extra_blockers=热区)`，A* 只沿用 T6 顺序）、机器人沿最终路径位姿日志与真实 MQTT 任务会话；输出 `Output_Data/sensor_log.csv`、`Output_Data/reroute_log.csv`、`Output_Data/logs/robot_position_log.csv`、`logs/events.json`、`logs/reroute_paths.json`、`logs/mission_summary.json`、`Output_Data/mqtt_session.json`；可 import `build_mission()`（纯计算，不写文件不起 broker）供 T9/T10 复用

约定：每个脚本可独立运行、含中文注释、文件名 lower_snake_case；GUI 相关文件放在 `gui/` 子目录；数据规范与文件名对应关系见 `Documentation/data_spec.md`。
