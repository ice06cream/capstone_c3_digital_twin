# Output_Data

存放运行输出与验证证据（T3/T4 已生成，后续按 WBS 补齐）：

- **已生成**：`factory_data.json`（T4 提取结果）、`logs/cad_update_audit.json`（T3 布局审计 37/37 PASS）、`logs/extraction_audit.json`（T4 提取审计 32/32 PASS）
- 计划生成：`robot_path.csv`、`process_route_astar.csv`
- 计划生成：`sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json`
- `logs/` 子目录：运行日志、验证摘要、路径与告警事件记录

所有文件在运行脚本后自动生成，不手工编造数据；重跑后具体数字以对应审计/验证输出为准。
