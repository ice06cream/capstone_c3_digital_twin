# C3 数字孪生 Capstone — 项目计划 / WBS 草案 v0.2

> 口径基线：以《第三版》分工表为主；H57 截图里的 4 角色模板与老师早期模板 `team_division.docx` 均只作参考。
> 技术参考：<https://cad.qr4t.cn/capstone/task3/>（参考实现/往届样例，**不是老师评分标准**；里面所有数字是它的样例结果，不是我们的硬指标）。
> C3 范围：工厂布局 + 工艺路径与调度优化 + 实时监控（MQTT 必选）。
> 状态：**组内讨论用草案 v0.2**，已按参考站点补齐“运动学 / Dijkstra 场内导航 / A* 工艺路线 / 告警重规划”；提交前按成员能力和老师补充要求调整。
> 已确认（2026-12-24）：**人人人人人组** — 5 人组（郭 P1/R1、全 P2/R2、李 P3/R3、王 P4/R4、丁 P5/R5 兼组长）；项目对象 = **箱体**（具体工艺约束在 T2 锁定；参考站点部分 CNC 可直接去成品，箱体是否要求每件都经 CMM 需先定）；**Broker 用默认内嵌（embedded）即可**；**目前无 GitHub 仓库链接**，本地包已就绪、待上传；交付物以仓库链接 + 脚本为主体（最终仍按 H57 交 ZIP + PDF 报告）。
> 配套文件：`c3_reference_alignment.md`（参考站点拆解）、`c3_mqtt_broker_guide.md`（Broker 选型说明）、`c3-digital-twin-eli5.html`（图解）。

## 1. 分工映射（第三版 5 岗 → C3，对齐参考站点 5 人技术角色）

| 岗位 | C3 主责（对齐参考实现） | 唯一产出（已按 H57 四目录落位） | 参考站点角色 | H57 4 角色模板（仅参考） |
|---|---|---|---|---|
| P1 / R1 CAD / 图纸 | 工厂布局 DXF：7000×6000 mm、7 机 / 21 传感器 / 7 障碍 / 13 任务点、安全区/通道、GB/T 图层 + A4 图框 + 标题栏 + DXF audit | `CAD_Models/factory_layout.dxf` + `Output_Data/logs/cad_update_audit.json` + 布局审计/渲染输出 | A 工厂布局 CAD 工程师 | CAD 建模负责人 |
| P2 / R2 数据提取 | DXF/XDATA 提取 + 工厂规则（阈值、载荷、安全）：`dxf_extractor.py`、`domain_model.py`、`factory_rules.py`；21/21 传感器-机台关联 | `Output_Data/factory_data.json` + 空间关联/提取审计输出 | B 数据提取与工厂规则工程师 | Python 开发负责人（部分） |
| P3 / R3 数据组织 | 运动学（2-DOF FK/IK）+ **Dijkstra 场内导航** + RAPID 导出 + **A\* 工艺路线/加工顺序**；算法边界：Dijkstra 只导航，A* 只排工序 | `Output_Data/robot_path.csv` + `robot_program.mod` + `logs/kinematics_validation.json`、`paths_initial.json`、`paths_final.json`、`planner_stats.json` + `process_route_astar.csv` | C 运动学、Dijkstra 导航与 A* 工艺路线工程师 | Python 开发负责人（部分） |
| P4 / R4 MQTT 通信 | MQTT 传输（传感器 + 机器人位姿）+ 告警阈值判定 + 热区排除 + 全任务 Dijkstra 重规划（保留 revision；本组实测 2 告警 / RR-01～RR-10） | `Python_Scripts/mqtt_transport.py`、`alarm_reroute.py` + `Documentation/mqtt_spec.md` + `Output_Data/sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json`、`logs/events.json`、`logs/reroute_paths.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv` | D MQTT 与告警重规划工程师 | Python 开发负责人（部分） |
| P5 / R5 管道 / 看板集成 | 应用服务/后端 API + Flask 控制台/GUI + 参数化图形 + 系统验证 + 演示证据 + 汇总提交 | `Python_Scripts/application_service.py`、`dashboard.py`、`validate_system.py`、`gui/` + `validation_report.txt` + 三态截图/演示视频 + `Documentation/capstone3_report.pdf` | E 仪表板、GUI 与系统验证工程师 | 组长/架构师 + Python 开发负责人（部分） |
| AI（不设岗） | 文档、汇报、测试自动化 | README、Prompt Log、报告、检查清单 | — | H57“文档/展示负责人”仅参考；`team_division.docx` 也写明文档/测试由 AI 承担 |

说明：

- **5 人组已确认，一人一岗**：与参考站点 5 人技术角色几乎 1:1（P1↔A、P2↔B、P3↔C、P4↔D、P5↔E），岗位名称和“唯一产出”按第三版口径写。组长是一顶协调帽子：建议组长兼 P5/R5（应用服务 + 控制台 + 验证 + 汇总），便于统筹全部交接物；若组长想亲自扛 MQTT，则兼 P4/R4、另选一人任 P5/R5。等成员名单出来再定最终对应。
- H57 截图里的“文档/展示负责人”不单独设岗：第三版规定文档/汇报由 AI 生成，各岗位核对内容与实际产出一致。
- “组长/架构师”是一顶协调帽子，可由 P5 或组内推选的人兼任，不新增第六个岗位。
- **第三版人数合并（默认主口径）**：5 人 `P1=R1 / P2=R2 / P3=R3 / P4=R4 / P5=R5`；4 人 `P1=R1 / P2=R2+R3 / P3=R4 / P4=R5`；3 人 `P1=R1 / P2=R2+R3 / P3=R4+R5`；2 人 `P1=R1+R2+R3 / P2=R4+R5`。
- **参考站点的合并差异（待组内确认）**：参考站点 4 人/3 人组是合并 `R1+R2`（布局+数据提取）而不是 `R2+R3`。由于本版 R3 背着“运动学 + Dijkstra + A*”约 12h，**4 人组若觉得 R3 太重，可提议按参考合并 `R1+R2`**；但默认仍按第三版表，改法需组内/老师确认。
- **目录提醒**：参考仓库的 `layout/ scripts/ logs/ report/ gui/` 不照搬；顶层只用 H57 的 `CAD_Models/ Python_Scripts/ Output_Data/ Documentation/` 四目录（一字不差），GUI 子文件放 `Python_Scripts/gui/`。文件名用 lower_snake_case。

## 2. WBS（12 个任务 + 4 个里程碑，总工时 50h）

| 编号 | 任务 | 主责 | 协作 | 工时 | 产出 / 验收标准（对齐参考站点口径） | 依赖 |
|---|---|---|---|---|---|---|
| T1 | 仓库骨架与项目计划提交 | P5/R5 | 全员 | 2h | GitHub 仓库（四目录一字不差）+ README + 角色分工表 + Project 看板 | — |
| T2 | C3 范围锁定与验收清单 | P5/R5 | 全员 | 2h | 一页纸：规模（7 机 / 21 传感器 / 7 障碍 / 13 任务，待确认）、算法边界（Dijkstra 导航 / A* 工序）、阈值、MQTT 主题字段、演示脚本 | — |
| T3 | 工厂布局 DXF 与 DXF audit | P1/R1 | P2 | 5h | `CAD_Models/factory_layout.dxf`（7000×6000 mm；7 机 / 21 传感器 / 7 障碍 / 13 任务点；GB/T 图层、A4 图框、标题栏、标签无重叠）+ `Output_Data/logs/cad_update_audit.json` + 布局渲染/审计输出 | T2 |
| T4 | DXF/XDATA 提取 + `factory_data.json` + 工厂规则 | P2/R2 | P1 | 4h | `Python_Scripts/dxf_extractor.py`、`domain_model.py`、`factory_rules.py`；`Output_Data/factory_data.json`；21/21 传感器-机台关联；阈值 70/80 °C、4.5/7.0 mm/s；字段/几何与 DXF 一致 | T3 |
| T5 | 运动学 + Dijkstra 场内导航 + RAPID 导出 | P3/R3 | P2/P5 | 8h | `Python_Scripts/kinematics.py`、`path_planner.py`；`Output_Data/robot_path.csv`（13 条路径全部通过，本组实测 62 航点；最小间隙 ≥60 mm、最大绕行比 <3、algorithm 全为 Dijkstra）；`robot_program.mod`（增强/看要求）；`logs/kinematics_validation.json`、`paths_initial.json`、`paths_final.json`、`planner_stats.json` | T4 |
| T6 | A* 工艺路线 / 加工顺序优化 | P3/R3 | P2/P5 | 4h | 13 条搬运/工序任务；工艺先后约束（毛坯→CNC→CMM/成品）；目标 = 总搬运路径最短；`process_route_astar.csv` + 基线 vs A* 对比（总长度、节省 %、展开节点）+ GUI 页签数据；**A* 不用于场内寻路** | T5 |
| T7 | MQTT 传输与消息规范 | P4/R4 | P3/P5 | 4h | `Python_Scripts/mqtt_transport.py`；`Documentation/mqtt_spec.md`；主题/QoS/消息格式（传感器 + 机器人位姿）；`Output_Data/mqtt_session.json`；真实 MQTT 会话的发布=接收证据（不能只靠 GUI 进程内回放） | T4, T5 |
| T8 | 告警判定 + 热区排除 + 全任务重规划 | P4/R4 | P3/P5 | 6h | 阈值分级 NORMAL/WARNING/ALARM/REROUTED；本组实测 CNC_02 超温 + CNC_04 fault → 2 条告警（ALM-01/02）；热区 = 机台矩形外扩 200 mm、任务内持续隔离；2 轮 revision 各 13 条任务全量 Dijkstra 重算（A* 不参与寻路）、RR-01～RR-10（改派 6 + 热区避让 4），受影响旧路径全部避开热区；`Output_Data/sensor_log.csv`、`reroute_log.csv`、`logs/events.json`、`logs/reroute_paths.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv`、任务会话 `mqtt_session.json` | T5, T6, T7 |
| T9 | 应用服务 / 后端 API 与状态缓存 | P5/R5 | P4/P3 | 3h | `Python_Scripts/application_service.py`（plan_initial / validate_kinematics / run_mission / handle_reroute）；状态缓存/API；可重复运行、退出码 0、无残留线程/锁 | T6, T8 |
| T10 | Dashboard / Flask 控制台 | P5/R5 | P1/P3/P4 | 6h | 页签：概览与设备状态、任务与 Dijkstra 路径、传感器趋势、告警与重规划日志、验证证据、A* 工艺路线；（增强：参数化图形页、角色页）；设备状态/路径/趋势/日志渲染正确 | T6, T9 |
| T11 | 端到端联调 + 系统验证 + 演示证据 | P5/R5 | 全员 | 4h | `Python_Scripts/validate_system.py`；正常 + 边界（Broker 断线/超时/坏字段/不可达目标/空任务）测试；重复运行与清理；`Output_Data/logs/validation_summary.json` + `validation_report.txt`；三态截图/演示视频（增强） | T7–T10 |
| T12 | 文档、Prompt Log、报告与 ZIP | AI 主笔 | 全员核对；P5 汇总 | 2h | README + Prompt Log + `Documentation/capstone3_report.pdf`（双语标题）+ ZIP（全部 `.py` + DWG/DXF + 文档）；脚本可独立运行、含中文注释 | T1–T11 |

### 里程碑

| 里程碑 | 判定标准 | 时间点（建议） | 依赖 |
|---|---|---|---|
| M1 立项与骨架 | GitHub 仓库链接 + WBS 截图（≥8 任务 + 4 里程碑 + 工时）+ 角色分工表提交 | H57 当晚 | T1, T2 |
| M2 数据与导航基线冻结 | DXF audit 0 错误；`factory_data.json` 21/21 关联；13 条 Dijkstra 路径全部通过（本组实测 62 航点、间隙 ≥60 mm、绕行比 <3）；A* 工序顺序与基线对比产出 | W15 中段 | T3–T6 |
| M3 实时监控与告警重规划跑通 | 真实 MQTT 发布=接收（T8 任务会话 155/155）；4 个传感器快照（84 行）+ 67 行位姿日志（mission_t_s 0–16.9 s）；告警 → 热区排除 → 全任务 Dijkstra 重规划（本组实测：2 告警 / 10 条 RR / 2 条重规划批次消息），revision 保留 | W15 末 | T7–T9 |
| M4 端到端演示与交付 | Flask GUI/API 可演示 + 验证报告（写真实通过/失败数）+ 双语标题报告 PDF（含 Prompt Log）+ ZIP | W16 H63 前 | T10–T12 |

## 3. 工时与角色负荷提示

- 总工时 **50h** ≈ 5 人 × 5h/周 × 2 周，或“H57 模板 4h/周/人 × 2 周 = 40h 基线 + 10h 冲刺/缓冲”。如果老师严格要求 40h，需继续砍增强项或缩小规模，不能只改数字不改范围。
- 工时是**任务总投入**，不是主责一个人独做；协作工时拆到 Project 看板里。
- **负荷热点**：R3 的 T5+T6 = 12h（运动学 + Dijkstra + A*），是全场技术瓶颈；R5 的 T9+T10 加 T1/T2/T11/T12 汇总约 15h；R4 的 T7+T8 = 10h。R1（T3 5h）和 R2（T4 4h）核心任务较轻，建议 R2 协 T6（优先约束/任务数据），R1 协 T10（布局坐标与渲染校验），R1/R2 一起分担 T8/T11 的数据核对，避免 R3/R5 过载。
- **增强项清单**（参考有、H57 未明说，先问老师再决定是否排工时）：RAPID `.mod` 导出、参数化图形页、角色页、三态截图、30 s 演示视频、DWG 底图、GB/T 图框细项。
- 每次用 opencode/AI 的提示词、输出要点、人工检查结果，**从今天开始就记进 Prompt Log**；最终报告要交。

## 4. 参考级验收清单（组内自检用）

- [ ] DXF：7 机 / 21 传感器 / 7 障碍 / 13 任务计数准确；DXF audit 0 错误；图层/图框/标题栏/标签无重叠。
- [ ] 数据：`factory_data.json` 字段完整；21/21 传感器-机台关联正确；与 DXF/XDATA 一致；提取脚本可重复运行。
- [ ] 运动学：30 点 IK 往返、6/6 不可达拒绝、7/7 装载口 PASS；路径航点全部通过（本组实测 62 航点，不照抄参考样例的 170 航点）。
- [ ] Dijkstra：13 条路径避障；最小间隙 ≥60 mm；最大绕行比 <3；`algorithm` 列全部 Dijkstra（Dijkstra-only）。
- [ ] A*：13 个任务全部满足先后约束；总搬运路径长度低于基线；A* 未用于场内导航；页签/CSV 有基线与优化对比。
- [ ] MQTT：真实 broker 会话（paho + broker）发布=接收；传感器与机器人位姿消息字段符合 `mqtt_spec.md`；保留会话日志。
- [ ] 告警/重规划：阈值分级与独立判定一致；告警触发后热区排除 + 全任务重算；受影响旧路径全部避开热区；revision 保留。
- [ ] GUI：各页签/API 200；设备状态、Dijkstra 路径、传感器趋势、告警/重规划日志、A* 页、验证证据能打开并有数据。
- [ ] 验证：`validate_system.py` 可重复运行、退出码 0、清理通过；报告里的通过/失败数是**我们真实跑出来的**（参考站点快照本身是 58/78 FAIL，不能照抄它的结论）。
- [ ] 提交：PDF 双语标题 + Prompt Log；ZIP 含全部 `.py` + DWG/DXF + 文档；每个 `.py` 可独立运行、含中文注释；顶层四目录名一字不差。

## 5. 待组内/老师确认（锁定后出可提交版）

1. 规模是否按参考：7 机 / 21 传感器 / 7 障碍 / 13 任务 / 7000×6000 mm？箱体的工艺路线是否要求每件都走 CMM 检测后再到成品（参考站点 T10–T13 允许 CNC 直接去成品输送）？
2. “调度优化”是否按参考的 A* 工序顺序 + 总搬运路径长度？是否不需要甘特图/最大完工时间？
3. 运动学 FK/IK、Dijkstra、RAPID `.mod` 导出各做到什么程度？RAPID 是否必须？
4. 实时监控是否用 status / temperature / vibration + 70/80 °C、4.5/7.0 mm/s 阈值 + 告警重规划？Broker 用 embedded / 本机 Mosquitto / 老师提供？
5. 看板 2D（DXF/Flask）是否够？是否要求 3D、演示视频、三态截图、参数化图形页、角色页？
6. 4 人/3 人组采用第三版合并（`R2+R3`）还是参考合并（`R1+R2`）？
7. 老师是否接受 50h 估算，还是必须压到 40h 并砍增强项？
