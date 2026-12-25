# C3 参考站点拆解：哪些能直接借鉴，哪些要改

> 参考站点：<https://cad.qr4t.cn/capstone/> → 第 3 个卡片“数字孪生车间控制台”（`/capstone/task3/`）
> 页面标注：AutoCAD Capstone 交互站点，来源仓库 `Zhangshuokai/autocad-capstone`（页脚：SK 技术博客 · cad.qr4t.cn）；页面靠 API 读取仓库交付物与验证数据。
> **性质判断：这是一份“参考实现 / 往届样例”，不是 H57 老师发给我们的评分标准。**
> 查证日期：2026-12-24。下面的数字是**参考站点里的样例数据**，不是我们组的硬指标，也不是老师已批准的口径。

---

## 1. 一句话：它把 C3 从“泛泛的三个词”变成了可验收的工程

H57 只给了大方向：

> C3 = 数字孪生（工厂布局 + 工艺路径与调度优化 + 实时监控），MQTT 必选。

参考站点把它落成了：

> **7000×6000 mm 车间布局 DXF（7 台机器 / 21 个传感器 / 7 个障碍 / 13 个搬运任务）→ 提取 factory_data.json → 机器人 Dijkstra 场内导航（13 条路径）→ A* 工艺路线/加工顺序优化 → MQTT 上报传感器与机器人位姿 → 超温/故障告警 → 热区排除 + 全任务 Dijkstra 重规划 → Flask 控制台 + 验证报告。**

这正好对应我们第三版 5 个岗位，只是参考站点的技术深度比我们初版 WBS 想得高很多。

---

## 2. 参考站点的关键硬指标（样例，不是老师硬性要求）

| 模块 | 参考口径 | 说明 |
|---|---|---|
| 车间布局 | 7000×6000 mm；**7 台机器**、**21 个传感器**、**7 个障碍**、**13 个任务点**、安全区/通道 | 机器：CNC_01–04、CMM_01、RAW_BUFFER、FINISHED_CONVEYOR |
| 布局规范 | GB/T 图层/线型/字高、A4 图框、标题栏、标签无重叠；DXF audit 0 错误 | 还提到可选 DWG 底图与 DXF/XDATA 空间查询 |
| 数据提取 | DXF/XDATA → `factory_data.json`；**21/21 传感器-机台关联正确**；字段/几何与 DXF 一致 | 工厂规则：阈值、载荷、安全规则 |
| 传感器 | 每台机器 3 类：**status / temperature / vibration**；共 21 个 | 温度 warning 70 °C / alarm 80 °C；振动 warning 4.5 / alarm 7.0 mm/s |
| 机器人运动学 | 2-DOF FK/IK、不可达拒绝；30 点 IK 往返、6/6 不可达拒绝、7/7 装载口 PASS | 我们最初完全没排这项 |
| 场内导航 | **只用 Dijkstra**：栅格搜索 + string pulling；13 条路径（参考样例 170 航点；本组实测 62 航点）；最小间隙 ≥60 mm；最大绕行比 <3 | `robot_path.csv` 的 algorithm 列必须全是 Dijkstra |
| RAPID 导出 | 生成 FANUC `robot_program.mod`，程序结构/工具/工件/程序点正确，C0/C7 Dijkstra 重算误差 ≤1 mm | 可选/增强项，看老师是否要求 |
| 工艺路线优化 | **A\***：对 13 条搬运/工序任务排加工顺序；约束是毛坯→CNC→CMM/成品；目标是**总搬运路径最短** | 参考结果：基线 T01→T13 `51,699.26 mm` → A* `37,122.12 mm`，省 `28.2%` |
| 算法边界 | **Dijkstra 只做场内机器人导航；A\* 只做工艺路线/加工顺序，不用于场内寻路** | 和 Capstone 4 的 A* 同口径，最容易混的一点 |
| MQTT 与告警 | embedded MQTT 3.1.1 broker + paho；传传感器 + 机器人位姿；参考 mission 30 s、**2 个告警、6 次重规划**、630 行传感器数据、798 次发布=接收 | 参考样例：CNC_02 超温、CNC_04 FAULT、RR-01～RR-06 保留 revision；**本组 T8 实测**：CNC_02 超温 + CNC_04 fault → 2 告警 / 2 条重规划批次消息 / 10 条 RR（6 改派 + 4 热区避让），84 行传感器日志 + 67 行位姿，155 条发布=接收（sensor 84 + pose 67 + alarm 2 + reroute 2），revision 保留 |
| 重规划 | 热区排除后**全任务 Dijkstra 重算**；参考：6/6 受影响旧路径全部避开热区，热区间隙 79.12 mm | 不是只把设备标红，是要“真的改路” |
| Dashboard / GUI | Flask 深色控制台，页签：概览与设备状态 / 任务与 Dijkstra 路径 / 传感器趋势 / 告警与重规划日志 / 验证证据 / 参数化图形 / A* 工艺路线 / 团队分工（2–5 人） | 参考是 **2D DXF + Flask**，不是 3D 大屏 |
| 演示证据 | 三态截图；演示视频 30 s / 300 帧 / 1280×720；验证报告 + GUI 自动化测试 | 增强项，看时间 |
| 系统验证 | 参考脚本 `validate_system.py` 计划 82 项（站点当前快照 `validation`：78 项、通过 58、失败 20、overall FAIL） | **注意：参考站点自己的验证快照并没过**，不要照抄它的“通过结论” |

参考交付物：`layout/factory_layout.dxf`、`factory_data.json`、`robot_path.csv`、`robot_program.mod`、`logs/*.json`、`sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json`、`logs/events.json`、`logs/mission_summary.json`、`logs/robot_position_log.csv`、三态截图、`digital_twin_demo.mp4`、`validation_report.txt`、`report/Capstone3_Report.pdf`。

---

## 3. 它纠正了我们初版草案的 5 个“想当然”

1. **“调度优化”不是甘特图/最大完工时间。**
   参考站点里 A* 优化的是 **13 条工序任务的先后顺序**，KPI 是**总搬运路径长度**（mm）和相对基线的节省百分比。我们之前写的“最大完工时间、平均等待时间、甘特图”是猜的，应删掉/改成待确认可选项。
2. **C3 不只是平面布局 + 数据看板，还包含机器人运动学与 Dijkstra 场内导航。**
   参考 5 人分工里专门有一个“运动学、Dijkstra 导航与 A* 工艺路线”工程师；这是工作量大头，不能漏排。
3. **“实时监控”不是只有 running/idle/fault 三态。**
   参考是 3 类传感器（status / temperature / vibration）+ 阈值分级（NORMAL / WARNING / ALARM）+ 告警后热区排除与路径重规划（REROUTED）。MQTT 也不只传设备状态，还传机器人位姿。
4. **参考仓库目录 ≠ H57 目录模板。**
   参考用 `layout/ scripts/ logs/ report/ gui/`；H57 要求顶层四个目录 `CAD_Models/ Python_Scripts/ Output_Data/ Documentation/` 一字不差。我们要**借它的逻辑，装进 H57 的四个目录**（见第 5 节），不要照搬它的根目录结构。
5. **“算法”要写清边界。**
   参考反复强调 Dijkstra-only 场内导航、A* 只排工序，且把边界写进验收准则。我们组内也必须先统一：不能有人说“A* 找路”、有人说“Dijkstra 排产”。

---

## 4. 参考 5 人技术分工 ↔ 第三版 P1–P5（5 人时几乎 1:1）

| 第三版岗位 | 参考站点 5 人角色 | 主责模块（参考命名） | 参考交付物 |
|---|---|---|---|
| P1 / R1 CAD / 图纸 | A 工厂布局 CAD 工程师 | `layout_generator.py`、`cad_gateway.py`、`drawing_frame.py` | `layout/factory_layout.dxf`、布局 audit |
| P2 / R2 数据提取 | B 数据提取与工厂规则工程师 | `dxf_extractor.py`、`domain_model.py`、`factory_rules.py` | `factory_data.json`、空间关联审计 |
| P3 / R3 数据组织 | C 运动学、Dijkstra 导航与 A* 工艺路线工程师 | `kinematics.py`、`path_planner.py`、`gui/process_route_astar.py` | `robot_path.csv`、`robot_program.mod`、`logs/paths_*.json`、A* 页签 |
| P4 / R4 MQTT 通信 | D MQTT 与告警重规划工程师 | `mqtt_transport.py`、`application_service.py` | `sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json`、`mission_summary.json` |
| P5 / R5 管道 / 看板集成 | E 仪表板、GUI 与系统验证工程师 | `dashboard.py`、`demo_recorder.py`、`validate_system.py`、`gui/gui_app.py` | 截图/视频、`validation_report.txt`、GUI 验证证据 |
| AI（不设岗） | 文档/汇报/测试自动化 | README、Prompt Log、报告、检查清单 | 第三版口径不变 |

**人数合并的差异（需要组内确认）：**

- 2 人：两套口径一致 —— `R1+R2+R3` / `R4+R5`。
- 3 人：第三版 `R1` / `R2+R3` / `R4+R5`；参考 `R1+R2` / `R3` / `R4+R5`。
- 4 人：第三版 `R1` / `R2+R3` / `R4` / `R5`；参考 `R1+R2` / `R3` / `R4` / `R5`。
- 差异只在“R1 和 R2 合并，还是 R2 和 R3 合并”。**默认仍按第三版**；但如果 R3 的“运动学 + Dijkstra + A*”太重，4 人组可以提议改按参考的 `R1+R2` 合并（更均衡），由组内/老师确认后调整，不改 5 人 1:1 映射。

---

## 5. 参考文件 → H57 四目录的落位（提交必须用右边）

| 参考站点路径/交付物 | 我们的落位（H57 四目录） |
|---|---|
| `layout/factory_layout.dxf`、DWG 底图 | `CAD_Models/factory_layout.dxf`（+ `CAD_Models/factory_layout.dwg` 若有） |
| `scripts/*.py`、`gui/*.py` | `Python_Scripts/*.py`；GUI 多文件放 `Python_Scripts/gui/` 子目录 |
| `factory_data.json` | `Output_Data/factory_data.json` |
| `robot_path.csv`、`robot_program.mod` | `Output_Data/robot_path.csv`、`Output_Data/robot_program.mod` |
| `sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json` | `Output_Data/sensor_log.csv`、`Output_Data/reroute_log.csv`、`Output_Data/mqtt_session.json` |
| `logs/events.json`、`mission_summary.json`、`robot_position_log.csv`、`validation_summary.json` | `Output_Data/logs/...` |
| `validation_report.txt`、三态截图、`digital_twin_demo.mp4` | `Documentation/evidence/...`（或 `Output_Data/logs/`，组内统一） |
| `report/Capstone3_Report.pdf`、`README.md`、Prompt Log | `Documentation/capstone3_report.pdf`、`Documentation/readme.md`、`Documentation/prompt_log.md` |

> 文件名按 H57 要求用 lower_snake_case（参考里的 `Capstone3_Report.pdf` 这类名字我们改成 `capstone3_report.pdf`）；目录名严格按 H57 模板（含大写）。不要为了照参考而改顶层目录名，也不要新增 `layout/`、`logs/`、`report/` 这些根目录，以免和 H57 冲突。

---

## 6. 参考站点给我们的 6 个“避坑提醒”

1. **参考站点验证快照 = FAIL（58/78）**：如果照抄它的“完成清单”或声称“82/82 全过”，会翻车。我们的验证报告要写真实数字，失败就列失败项。
2. **参考的 GUI 默认是进程内回放（NullPublisher），不启动 MQTT/AutoCAD**：所以“GUI 能跑”不能当作“MQTT 通了”的证据。H57 明确 MQTT 必选，我们要单独保留真实 MQTT 会话的发布=接收证据（`mqtt_session.json` + 日志）。
3. **A* 结果（51,699→37,122 mm，省 28.2%）是参考样例数据**：不要写进我们的成果或报告里当自己的结果；我们只借“基线 vs A* 对比”的表达方式。
4. **Prompt Log 从第一次用 AI 就要记**：参考站点没有体现 Prompt Log，但 H57 明确要求最终 PDF 含 Prompt Log，这是我们的必做项，别被参考带漏。
5. **“零脚手架”**：参考站点的代码是公开参考，不是老师给的脚手架；我们直接抄代码/视频/报告会违反独立完成要求。正确用法是借结构、指标口径、验收清单，自己写、自己跑、自己截图。
6. **视频/三态截图/参数化图形/角色页/RAPID 都是“参考有、H57 没明说”的增强项**：先锁定老师是否要求，再决定排不排工时。

---

## 7. 需要我们组/老师确认的 7 件事

1. C3 规模是否就按参考的 **7 机 / 21 传感器 / 7 障碍 / 13 任务 / 7000×6000 mm**？还是可以缩小？
2. “工艺路径与调度优化”是否按参考的 **A* 工序顺序 + 总搬运路径长度** 来做？不要求甘特图/最大完工时间吧？
3. **场内导航 Dijkstra**、**运动学 FK/IK**、**RAPID `.mod` 导出** 三项要做到什么程度？RAPID 是否必须？
4. 实时监控是否按 **status / temperature / vibration 三类传感器 + 70/80 °C、4.5/7.0 mm/s 阈值 + 告警重规划**？Broker 用本机 embedded / Mosquitto 还是老师提供？
5. 看板是否 2D（DXF/Flask）就够？参考没有 3D。是否要求 3D、演示视频、三态截图、参数化图形页、角色页？
6. 4 人/3 人组用第三版合并（`R2+R3`）还是参考合并（`R1+R2`）？
7. H57 只要求“≥8 任务 + 4 里程碑 + 每任务工时”，参考级全做约 50h（5 人）；老师是否接受超过 4h/周/人的估算，还是必须压到 40h 并砍增强项？
