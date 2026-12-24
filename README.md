# 数字孪生车间：箱体加工产线 / Digital Twin Workshop for Box Machining

> Capstone C3 · AutoCAD / 智能制造课程 · **5 人组**  
> 组名：**人人人人人组**　组长：**丁**（兼 P5/R5）  
> 成员与岗位：郭 P1/R1 · 全 P2/R2 · 李 P3/R3 · 王 P4/R4 · 丁 P5/R5  
> 仓库链接：<https://github.com/ice06cream/capstone_c3_digital_twin>  
> 当前状态：**H57 立项材料已上传 GitHub（README + WBS 截图 + 角色分工表 + 四目录）；T3 工厂布局 37/37 审计 PASS，T4 `factory_data.json` 提取 32/32 审计 PASS，T5 运动学 7/7 检查 PASS + Dijkstra 场内导航 16/16 检查 PASS，T6 A* 工艺路线 17/17 检查 PASS（基线 82,452.927 mm → A* 72,338.040 mm，节省 10,114.887 mm / 12.267%，A* 展开 2,355 个状态，DP 复算最优值一致）——T3–T6 均在本地 `D:\CAD作业\Capstone_GroupX` 通过，新增文件待上传 GitHub**；W15–W16 按 WBS 推进 T7–T12 脚本、联调与最终交付。  

## 1. 项目一句话

用 **DXF 工厂布局 + 数据提取 + Dijkstra 场内导航 + A\* 工艺路线优化 + MQTT 实时监控与告警重规划 + Flask 控制台**，为箱体加工产线做一个会随传感器数据变化的数字孪生车间。

> 项目对象：**箱体**。参考工艺主线：毛坯入库 → CNC 加工箱体 → CMM 检测 → 成品输送。箱体是否每件都必须经 CMM 检测仍需向老师确认；**当前布局暂按参考口径 A 生成**：CNC 可直接去成品输送（T10–T13 仅依赖 T01–T04）；若老师要求全检，只改 `TASKS` 的 `prerequisites` 并重跑。  
> 技术参考：<https://cad.qr4t.cn/capstone/task3/>（公开参考实现，仅借鉴结构、口径与验收思路；所有数字为样例，不是老师评分标准，也不代表本组结果）。

## 2. 参考规模（当前已按此口径生成 T3 布局；老师若要求调整再改参数）

| 项目 | 参考口径（样例） | 说明 |
|---|---|---|
| 车间尺寸 | 7000 × 6000 mm | DXF 布局 |
| 机器 | 7 台 | CNC_01–04、CMM_01、RAW_BUFFER、FINISHED_CONVEYOR |
| 传感器 | 21 个 | 每台机器 status / temperature / vibration 三类 |
| 障碍 | 7 个 | 另含安全区 / 通道 |
| 搬运/工序任务 | 13 条（T01–T13） | 作为 A\* 工序优化的对象 |
| 告警阈值 | 温度 warning 70 / alarm 80 °C；振动 warning 4.5 / alarm 7.0 mm/s | 参考值，T2 确认 |

## 3. 四条工作主线（按第三版 5 岗）

| 主线 | 主责 | 关键产出 |
|---|---|---|
| 工厂布局与数据 | P1/R1 + P2/R2 | `CAD_Models/factory_layout.dxf`、`Output_Data/factory_data.json`、DXF audit、21/21 传感器关联 |
| 场内导航与工艺路线 | P3/R3 | `Output_Data/robot_path.csv`、`robot_program.mod`（增强）、`Output_Data/process_route_astar.csv`、路径与 IK 日志 |
| MQTT 实时监控与告警重规划 | P4/R4 | `Documentation/mqtt_spec.md`、`Output_Data/mqtt_session.json`、`sensor_log.csv`、`reroute_log.csv`、`Output_Data/logs/events.json`、`mission_summary.json` |
| 应用服务、控制台与验证 | P5/R5 | `Python_Scripts/application_service.py`、`dashboard.py`、`validate_system.py`、验证报告、截图/演示证据、报告 PDF |

算法边界（组内统一口径）：**Dijkstra 只负责场内机器人导航；A\* 只负责工艺路线 / 加工顺序，不用于场内寻路。**

## 4. 目录结构（H57 四目录，一字不差）

```text
capstone_c3_digital_twin/   # GitHub 仓库根目录（建议名）
├── CAD_Models/          # 工厂布局 DWG / DXF 源文件
├── Python_Scripts/      # 全部 .py（中文注释、可独立运行）；GUI 子文件放 gui/
├── Output_Data/         # JSON / CSV / 路径 / 日志 / 验证证据
│   └── logs/
├── Documentation/       # README / WBS / 分工表 / Prompt Log / 报告 / 截图与视频
│   └── evidence/
└── README.md
```

命名规范：顶层目录名严格按 H57 模板（含大写）；目录内新建文件名、字段名用 **lower_snake_case**，禁止中文和空格。

## 5. 文档索引

| 文档 | 说明 |
|---|---|
| [`Documentation/team_roles.md`](Documentation/team_roles.md) | 第三版 5 岗角色分工表（P1–P5 / R1–R5） |
| [`Documentation/wbs.md`](Documentation/wbs.md) | WBS 草案 v0.2：12 个任务 + 4 个里程碑 + 50h |
| [`Documentation/wbs.png`](Documentation/wbs.png) | H57 今晚提交用的 WBS 截图（已生成；源文件 `wbs.html`） |
| [`Documentation/deliverables.md`](Documentation/deliverables.md) | 交付物链接索引、H57 提交文案、无 GitHub 时的上传步骤 |
| [`Documentation/prompt_log.md`](Documentation/prompt_log.md) | Prompt Log（从第一次使用 AI 起记录） |
| [`Documentation/mqtt_spec.md`](Documentation/mqtt_spec.md) | MQTT 主题 / 消息 / Broker 模式规范（草案） |
| [`Documentation/data_spec.md`](Documentation/data_spec.md) | 数据规范、DXF/XDATA 字段约定与目录映射 |
| [`Documentation/evidence/layout_preview.png`](Documentation/evidence/layout_preview.png) | T3 工厂布局渲染预览（源文件 `layout_preview.svg`） |
| [`Output_Data/factory_data.json`](Output_Data/factory_data.json) | T4 DXF/XDATA 提取结果（P3/P4/P5 统一输入） |
| [`Output_Data/logs/extraction_audit.json`](Output_Data/logs/extraction_audit.json) | T4 提取与空间关联审计（32/32 通过） |
| [`Output_Data/logs/kinematics_validation.json`](Output_Data/logs/kinematics_validation.json) | T5 2-DOF 运动学 FK/IK 验证（30/30 往返、6/6 不可达拒绝、7/7 装载口可达） |
| [`Output_Data/robot_path.csv`](Output_Data/robot_path.csv) | T5 13 条 Dijkstra 场内路径航点（`algorithm` 全为 `Dijkstra`） |
| [`Output_Data/logs/planner_stats.json`](Output_Data/logs/planner_stats.json) | T5 规划统计与 16 项路径检查（初始/最终路径见同目录 `paths_initial.json`、`paths_final.json`） |
| [`Output_Data/robot_program.mod`](Output_Data/robot_program.mod) | T5 FANUC RAPID 导出（增强项，62 个 `robtarget`） |
| [`Output_Data/process_route_astar.csv`](Output_Data/process_route_astar.csv) | T6 A* 优化后的 13 条工序顺序（rank / task_id / path_mm / deadhead_mm / cumulative_mm / prerequisites） |
| [`Output_Data/logs/process_route_audit.json`](Output_Data/logs/process_route_audit.json) | T6 基线 vs A* 对比、搜索统计、DP 最优性校验与 17 项检查（GUI 页签数据源） |
| `Documentation/capstone3_report.pdf` | 最终 Capstone Report PDF（W16 前生成，含双语标题 + Prompt Log） |

## 6. 运行方式（W15 起逐步补齐）

```powershell
# Python 3.12（本机已装 3.12.10，并已安装下列依赖）：
# py -3.12 -m pip install ezdxf paho-mqtt flask
# 注意：本机 WindowsApps 里的 python 可能是占位，统一用 py -3.12 运行脚本。

# 1) 生成工厂布局 DXF
py -3.12 Python_Scripts/layout_generator.py

# 2) 提取 factory_data.json
py -3.12 Python_Scripts/dxf_extractor.py

# 2.1) 2-DOF 运动学 FK/IK 验证（T5）
py -3.12 Python_Scripts/kinematics.py

# 2.2) Dijkstra 场内导航 + 路径审计 + RAPID 导出（T5；加 --no-rapid 可跳过 .mod）
py -3.12 Python_Scripts/path_planner.py

# 2.3) A* 工艺路线 / 加工顺序优化（T6；依赖 T5 的 paths_final.json）
py -3.12 Python_Scripts/process_route_astar.py

# 3) 默认自测：内嵌 MQTT broker + 全链路 mission（无需外部 broker）
py -3.12 Python_Scripts/run_digital_twin.py --mode selftest

# 4) 可选：连接外部 Mosquitto / 老师提供的 broker
py -3.12 Python_Scripts/run_digital_twin.py --mode full --broker-host 127.0.0.1 --broker-port 1883

# 5) 启动控制台（仅演示时可用回放模式；MQTT 验收证据用上面的真实会话）
py -3.12 Python_Scripts/dashboard.py
```

> **当前进度**：T3 已实现——`Python_Scripts/layout_generator.py` 生成 `CAD_Models/factory_layout.dxf`、`Output_Data/logs/cad_update_audit.json`（37/37 PASS，DXF audit 0 errors）与 `Documentation/evidence/layout_preview.svg` / `.png`。T4 已实现——`Python_Scripts/dxf_extractor.py`（配合 `domain_model.py`、`factory_rules.py`）从 XDATA 提取 `Output_Data/factory_data.json`，输出 `Output_Data/logs/extraction_audit.json`（32/32 PASS：60/60 实体几何一致、21/21 传感器关联、13/13 任务引用一致）；字段结构见 `Documentation/data_spec.md` 第 2.2 节。T5 已实现——`Python_Scripts/kinematics.py` 完成 2-DOF FK/IK 验证（30/30 可达往返、6/6 不可达拒绝、7/7 装载口可达，最大误差 2.034e-12 mm）；`Python_Scripts/path_planner.py` 用 **Dijkstra-only** 栅格规划 + string pulling 生成 13 条路径，`Output_Data/robot_path.csv` 实际 62 个航点（初始 674 → 最终 62），导航段最小间隙 78.320 mm（≥60 mm），最大绕行比 1.322（<3），总长 45677.507 mm，`planner_stats.json` 16/16 PASS；同时导出增强项 `Output_Data/robot_program.mod`（62 个 `robtarget` 全部校验一致）；字段结构见 `Documentation/data_spec.md` 第 2.3 节。T6 已实现——`Python_Scripts/process_route_astar.py` 用 A* 只对 13 条工序任务排先后（状态为“已完成任务集合 + 最后一个任务”，A* 不用于场内寻路）：基线固定顺序 T01→T13 总长 82,452.927 mm，A* 优化顺序 T03→T07→T12→T02→T06→T11→T01→T05→T10→T04→T08→T09→T13 总长 72,338.040 mm，节省 10,114.887 mm（12.267%）；A* 展开 2,355 个状态、生成 3,410 个状态；独立位掩码 DP 复算最优值 72,338.040 mm 一致；`Output_Data/process_route_astar.csv` 与 `Output_Data/logs/process_route_audit.json` 检查 17/17 PASS；字段结构见 `Documentation/data_spec.md` 第 2.4 节。其余入口（`run_digital_twin.py`、`dashboard.py` 等）随 T7–T11 逐步补齐。

## 7. 交付提醒

- H57 今晚：GitHub 仓库链接 + WBS 截图 + 角色分工表（可整理成一串链接，见 `Documentation/deliverables.md`）。
- W16（H63）前：ZIP（全部 `.py` + DWG/DXF + 文档）+ Capstone Report PDF（**双语标题 + Prompt Log**）；所有脚本可独立运行、含中文注释。
- Prompt Log 从第一次使用 AI 就开始记，不要等到最后补。
