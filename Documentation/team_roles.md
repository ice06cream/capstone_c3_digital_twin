# C3 数字孪生车间 — 角色分工表（5 人组）

> 项目对象：箱体加工数字孪生车间  
> 口径：以《第三版》分工表为主（5 岗 P1–P5 / R1–R5，一人一岗、职责互斥、每岗唯一产出；文档/汇报/总结与测试自动化由 AI 承担，各岗核对）；H57 的 4 角色模板与老师早期 `team_division.docx` 仅作参考。  
> 组名：**人人人人人组**　组长：**丁**（兼 P5 / R5）  
> 成员与岗位：郭 P1/R1、全 P2/R2、李 P3/R3、王 P4/R4、丁 P5/R5（组长）。

| 岗位 | 姓名 | C3 主责（箱体加工数字孪生） | 唯一产出（交接物，H57 四目录） | 参考站点角色（仅对照） |
|---|---|---|---|---|
| **P1 / R1** CAD / 图纸 | 郭 | 工厂布局 DXF：7000×6000 mm、7 台机器、21 个传感器、7 个障碍、13 个任务点、安全区/通道；GB/T 图层、A4 图框、标题栏；DXF audit（无重叠、0 错误） | `CAD_Models/factory_layout.dxf`；`Output_Data/logs/cad_update_audit.json`；布局审计/渲染输出 | A 工厂布局 CAD 工程师 |
| **P2 / R2** 数据提取 | 全 | 从 DXF/XDATA 提取机器、传感器、障碍、任务、装载口；空间关联 21/21；工厂规则：阈值、载荷、安全规则 | `Python_Scripts/dxf_extractor.py`、`domain_model.py`、`factory_rules.py`；`Output_Data/factory_data.json`；空间关联/提取审计输出 | B 数据提取与工厂规则工程师 |
| **P3 / R3** 数据组织（算法） | 李 | 机器人 2-DOF 运动学 + **Dijkstra 场内导航**（13 条路径全部通过，本组实测 62 航点；最小间隙 ≥60 mm、最大绕行比 <3、algorithm 全为 Dijkstra）+ RAPID 导出（增强）+ **A\* 工艺路线/加工顺序**（13 条任务、毛坯→CNC→CMM/成品约束、总搬运路径最短） | `Python_Scripts/kinematics.py`、`path_planner.py`、`process_route_astar.py`；`Output_Data/robot_path.csv`、`robot_program.mod`、`process_route_astar.csv`；`Output_Data/logs/paths_initial.json`、`paths_final.json`、`planner_stats.json`、`kinematics_validation.json` | C 运动学、Dijkstra 导航与 A\* 工艺路线工程师 |
| **P4 / R4** MQTT 通信 | 王 | MQTT 主题/QoS/消息规范（传感器 3 类 + 机器人位姿）；发布/订阅与真实 broker 会话；阈值判定 NORMAL/WARNING/ALARM/REROUTED；告警后热区排除 + 全任务 Dijkstra 重规划（本组实测 2 告警 / RR-01～RR-10：6 条改派 + 4 条热区避让，保留 revision） | `Python_Scripts/mqtt_transport.py`、`alarm_reroute.py`；`Documentation/mqtt_spec.md`；`Output_Data/mqtt_session.json`、`sensor_log.csv`、`reroute_log.csv`、`logs/events.json`、`logs/reroute_paths.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv` | D MQTT 与告警重规划工程师 |
| **P5 / R5** 管道 / 看板集成 | 丁（组长） | 应用服务/后端 API 与状态缓存（plan_initial / validate_kinematics / run_mission / handle_reroute）；Flask 控制台（设备状态、Dijkstra 路径、传感器趋势、告警重规划日志、验证证据、A\* 工艺路线；增强：参数化图形、角色页）；系统验证与演示证据；汇总提交 | `Python_Scripts/application_service.py`、`dashboard.py`、`validate_system.py`、`gui/`；`Output_Data/logs/validation_summary.json`、`validation_report.txt`；三态截图/演示视频；`Documentation/capstone3_report.pdf` | E 仪表板、GUI 与系统验证工程师 |
| **AI（不设岗）** | — | 文档、汇报、总结、测试自动化辅助；各岗位核对内容与实际产出、测试结果一致 | README、Prompt Log、报告草稿、四道防线检查清单 | 第三版口径：文档/测试由 AI 承担 |

## 说明

1. **5 人组一人一岗**：P1=R1、P2=R2、P3=R3、P4=R4、P5=R5，与参考站点 5 人技术角色一一对应；岗位名称与唯一产出按第三版口径写。
2. **组长 / 架构师是一顶协调帽子**，不是第六个岗位；本组由丁（P5/R5）兼任，便于统筹全部交接物，不改变各岗位的唯一产出。
3. **算法边界**：Dijkstra 只负责场内机器人导航；A\* 只负责工艺路线 / 加工顺序，不用于场内寻路。
4. **文档/展示不单独设岗**：README、Prompt Log、Capstone Report PDF 等由 AI 主笔，P5 汇总，全员（各岗）核对；H57 的“文档/展示负责人”不照抄。
5. **目录落位**：参考站点的 `layout/ scripts/ logs/ report/ gui/` 不照搬；顶层只用 H57 的 `CAD_Models/`、`Python_Scripts/`、`Output_Data/`、`Documentation/` 四目录（一字不差），GUI 子文件放 `Python_Scripts/gui/`；文件名 lower_snake_case。
6. **增强项（先问老师）**：RAPID `.mod` 导出、参数化图形页、角色页、三态截图、30 s 演示视频、DWG 底图、GB/T 图框细项。
7. **范围优先级**：先保证“数据 → Dijkstra/A* → 内嵌 MQTT 告警重规划 → Flask 控制台 → 验证报告”主线能端到端跑通，再补增强项。Broker 已确定为默认内嵌（embedded）即可，不需要等外部 broker。
