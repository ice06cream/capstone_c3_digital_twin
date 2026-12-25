# Output_Data

存放运行输出与验证证据（T3–T8 已生成，后续按 WBS 补齐）：

- **已生成（T4）**：`factory_data.json`、`logs/extraction_audit.json`（32/32 PASS）
- **已生成（T3）**：`logs/cad_update_audit.json`（37/37 PASS）
- **已生成（T5）**：`robot_path.csv`（13 条 Dijkstra 路径、62 个实际航点）、`robot_program.mod`（RAPID 增强导出）、`logs/kinematics_validation.json`（7/7 PASS）、`logs/paths_initial.json`、`logs/paths_final.json`、`logs/planner_stats.json`（16/16 PASS）
- **已生成（T6）**：`process_route_astar.csv`（A* 优化后的 13 条工序顺序）、`logs/process_route_audit.json`（17/17 PASS；基线 82,452.927 mm → A* 72,338.040 mm，节省 12.267%，A* 展开 2,355 个状态，DP 最优值一致）
- **已生成（T8）**：`sensor_log.csv`（4 tick × 21 传感器 = 84 行：NORMAL 72 / WARNING 8 / ALARM 4）、`reroute_log.csv`（RR-01～RR-10：revision 1 3 条、revision 2 7 条）、`logs/robot_position_log.csv`（A* 顺序 13 条任务、67 个航点）、`logs/events.json`（2 条告警、10 条 RR 记录、2 条重规划批次消息、热区与事件时间线）、`logs/reroute_paths.json`（revision 1/2 各 13 条完整 Dijkstra 路径 + 最终激活路径）、`logs/mission_summary.json`（21/21 PASS）、`mqtt_session.json`（T8 任务会话 `session_kind=mission_t8`，18/18 PASS：embedded MQTT 3.1.1 真实 TCP，发布 155 / 接收 155 = sensor 84 + pose 67 + alarm 2 + reroute 2，lost=0、duplicate=0、mismatch=0、24 个唯一主题、QoS 1、`evidence_valid=true`）
- **T7 自测复现**：`py -3.12 Python_Scripts/mqtt_transport.py --no-write`（不写文件，16/16 PASS；不加 `--no-write` 会把 `mqtt_session.json` 覆盖回 T7 的 26 条自测会话）
- `logs/` 子目录：运行日志、验证摘要、路径与告警事件记录

所有文件在运行脚本后自动生成，不手工编造数据；重跑后具体数字以对应审计/验证输出为准。
