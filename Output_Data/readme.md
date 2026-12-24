# Output_Data

存放运行输出与验证证据（T3–T6 已生成，后续按 WBS 补齐）：

- **已生成（T4）**：`factory_data.json`、`logs/extraction_audit.json`（32/32 PASS）
- **已生成（T3）**：`logs/cad_update_audit.json`（37/37 PASS）
- **已生成（T5）**：`robot_path.csv`（13 条 Dijkstra 路径、62 个实际航点）、`robot_program.mod`（RAPID 增强导出）、`logs/kinematics_validation.json`（7/7 PASS）、`logs/paths_initial.json`、`logs/paths_final.json`、`logs/planner_stats.json`（16/16 PASS）
- **已生成（T6）**：`process_route_astar.csv`（A* 优化后的 13 条工序顺序）、`logs/process_route_audit.json`（17/17 PASS；基线 82,452.927 mm → A* 72,338.040 mm，节省 12.267%，A* 展开 2,355 个状态，DP 最优值一致）
- 计划生成：`sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json`、`logs/events.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv`（T7/T8）
- `logs/` 子目录：运行日志、验证摘要、路径与告警事件记录

所有文件在运行脚本后自动生成，不手工编造数据；重跑后具体数字以对应审计/验证输出为准。
