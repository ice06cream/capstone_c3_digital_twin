# C3 数据规范与目录映射（草案 v0.5）

> 主责：P2/R2（提取）+ P3/R3（数据模型/算法输入）；协作：P1/R1、P4/R4、P5/R5。状态：T3/T4 已按第 2.1/2.2 节落地并通过本地审计，T5 已按第 2.3 节落地并通过本地审计，T6 已按第 2.4 节落地并通过本地审计；T2 最终确认后冻结 v1.0。  
> 项目对象：箱体加工数字孪生车间（参考规模：7 机 / 21 传感器 / 7 障碍 / 13 任务 / 7000×6000 mm，待确认）。

## 1. 数据流

```text
CAD_Models/factory_layout.dxf
        │  P2/R2: dxf_extractor.py + domain_model.py + factory_rules.py
        ▼
Output_Data/factory_data.json
        ├── P3/R3: kinematics.py / path_planner.py → robot_path.csv、robot_program.mod、paths 日志
        ├── P3/R3: process_route_astar.py → process_route_astar.csv（A* 工序顺序）
        ├── P4/R4: mqtt_transport.py / application_service.py → mqtt_session.json、sensor_log.csv、reroute_log.csv、events.json
        └── P5/R5: application_service.py / dashboard.py / validate_system.py → 控制台、验证报告
```

## 2. `factory_data.json` 顶层结构（已实现；实际字段见 2.2）

| 字段 | 类型 | 说明 |
|---|---|---|
| `schema_version` | string | 数据规范版本，当前 `"v1.0"` |
| `project` | object | 项目名（中/英）、课程、组名、对象（`object="box"` / `箱体`） |
| `source` | object | 来源 DXF 相对路径、`dxf_sha256`、DXF 版本、XDATA AppID、提取器、提取时间（UTC） |
| `floor` | object | 车间 `x_min/x_max/y_min/y_max`、`width_mm/height_mm`、`unit="mm"`；内嵌 `safety_zone` |
| `machines` | array | 7 台：`id`、`type`、`name`、矩形四至、尺寸、中心 `x_mm/y_mm`（= `center_x_mm/center_y_mm`）、装载口 `port_id/port_x_mm/port_y_mm/port_side` |
| `ports` | array | 7 个装载口：`id`、`port_id`、`machine_id`、`x_mm`、`y_mm`、`side`、`radius_mm` |
| `sensors` | array | 21 个：`sensor_id`、`machine_id`、`type`（status/temperature/vibration）、`unit`、`warning_threshold`、`alarm_threshold`、`x_mm`、`y_mm`、`radius_mm` |
| `obstacles` | array | 7 个障碍：`id`、`name`、`shape`、矩形四至、`keep_out_mm`、`keep_out_zone`（扩张后矩形）、`polygon` |
| `tasks` | array | 13 条搬运/工序任务：`task_id`、`name`、`source`、`target`、`source_port/target_port`、起终点坐标、`marker_x_mm/marker_y_mm`、`prerequisites`、`process_step` |
| `aisles` | array | 3 条主通道中心线：`id`、`name`、`x1_mm/y1_mm/x2_mm/y2_mm`、`width_mm` |
| `thresholds` | object | 温度 70/80 °C、振动 4.5/7.0 mm/s；status 状态表（参考口径，来自 `factory_rules.py`） |
| `rules` | object | 安全间隙 ≥60 mm、最大绕行比 <3、机台净距 ≥400 mm、算法边界（Dijkstra 导航 / A* 工艺路线）等 |
| `counts` | object | 各数组实际条数（7/7/21/7/13/3），便于一致性检查 |

## 2.1 DXF / XDATA 约定（P1/R1 已实现：`Python_Scripts/layout_generator.py`）

- 生成文件：`CAD_Models/factory_layout.dxf`（R2018，模型空间 1:1，单位 mm）
- 审计文件：`Output_Data/logs/cad_update_audit.json`（当前快照 37 项检查，37/37 PASS，0 DXF audit 错误）
- 渲染预览：`Documentation/evidence/layout_preview.svg`、`Documentation/evidence/layout_preview.png`
- 所有业务实体带 XDATA：**AppID = `C3_FACTORY`**。一条 XDATA 内容为 JSON，按 200 字符拆成多个 `(1000, "J|...")` 组码；提取时把各段去掉开头 `J|` 后拼接，再 `json.loads`。
- 提取时按 `payload["kind"]` 区分实体；图框、标题栏、说明文字**不带** XDATA，提取脚本应忽略。

| `kind` | DXF 实体 / 图层 | 关键字段（lower_snake_case） |
|---|---|---|
| `floor` | 闭合 `LWPOLYLINE` / `floor_boundary` | `id`, `x_min`, `y_min`, `x_max`, `y_max`, `width_mm=7000`, `height_mm=6000`, `unit="mm"` |
| `safety_zone` | 闭合 `LWPOLYLINE` / `safety_zone` | `id`, `x_min`, `y_min`, `x_max`, `y_max`, `margin_mm=100` |
| `aisle` | `LINE` / `aisle` | `id`, `name`, `x1_mm`, `y1_mm`, `x2_mm`, `y2_mm`, `width_mm` |
| `machine` | 闭合 `LWPOLYLINE` / `machine` | `id`, `type`, `name`, `x_min`, `y_min`, `x_max`, `y_max`, `width_mm`, `height_mm`, `center_x_mm`, `center_y_mm`, `port_id`, `port_x_mm`, `port_y_mm`, `port_side` |
| `port` | `CIRCLE` / `port` | `id`, `machine_id`, `x_mm`, `y_mm`, `side`, `radius_mm=60`（圆心在机台矩形边界上） |
| `sensor` | `CIRCLE` / `sensor` | `sensor_id`, `machine_id`, `type`(\[`status`/`temperature`/`vibration`\]), `unit`, `warning_threshold`, `alarm_threshold`, `x_mm`, `y_mm`, `radius_mm=45`（圆心在所属机台矩形内） |
| `obstacle` | 闭合 `LWPOLYLINE` / `obstacle` | `id`, `name`, `shape="rectangle"`, `x_min`, `y_min`, `x_max`, `y_max`, `keep_out_mm` |
| `task` | `CIRCLE` / `task` | `task_id`, `name`, `source`, `target`, `source_port`, `target_port`, `source_x_mm`, `source_y_mm`, `target_x_mm`, `target_y_mm`, `marker_x_mm`, `marker_y_mm`, `marker_radius_mm=90`, `prerequisites`, `process_step` |
| `label` | `TEXT` / `label` | `label_id`, `target_type`(\[`machine`/`task`\]), `target_id`, `text`, `x_mm`, `y_mm`, `height_mm`（用于标签无重叠审计，可忽略） |

补充口径：

- **任务坐标**：`task` 的 `source_x_mm/source_y_mm`、`target_x_mm/target_y_mm` 来自对应装载口（`port`）的精确坐标，是 Dijkstra 的起终点；`marker_x_mm/marker_y_mm` 只是图上圆形标记的位置（已自动避让机台/障碍/其他任务点），**不要**拿它当路径起终点。
- **传感器**：7 机 × 3 类 = 21 个；`sensor_id` 为 `{machine_id小写}_{type}`，如 `cnc_01_temperature`。温度 `unit="deg_c"`、阈值 `70.0/80.0`；振动 `unit="mm/s"`、阈值 `4.5/7.0`；`status` 的阈值字段为 `null`。
- **任务与工艺（当前按参考口径 A）**：`T01–T04` 为 `RAW_BUFFER → CNC_01..04`，无前置；`T05–T08` 为 `CNC_01..04 → CMM_01`，依赖对应 `T01–T04`；`T09` 为 `CMM_01 → FINISHED_CONVEYOR`，依赖 `T05–T08`；`T10–T13` 为 `CNC_01..04 → FINISHED_CONVEYOR`，仅依赖对应 `T01–T04`（CNC 可直接去成品）。若后续确认“箱体每件都必须经 CMM 检测”，需要改 `TASKS` 的 `prerequisites` 并重跑 `layout_generator.py` 与后续 A\*。
- **故障排查**：`Python_Scripts/layout_generator.py` 每次运行都会重新生成 DXF、审计 JSON 和 SVG 预览，并在终端逐项打印 37 项检查 PASS/FAIL；`--no-preview` 可跳过 SVG。

## 2.2 提取结果与脚本（P2/R2 已实现：T4）

| 文件 | 作用 |
|---|---|
| `Python_Scripts/dxf_extractor.py` | 读 `CAD_Models/factory_layout.dxf`，按 AppID `C3_FACTORY` 解码分段 JSON XDATA，生成 `factory_data.json` 与提取审计；不依赖 `layout_generator.py` 的常量 |
| `Python_Scripts/domain_model.py` | 领域数据模型（`Rect`、`Floor`、`SafetyZone`、`Machine`、`Port`、`Sensor`、`Obstacle`、`Task`、`Aisle`、`FactoryData`）与小工具；可被 P3/P4/P5 `import` |
| `Python_Scripts/factory_rules.py` | 工厂规则与阈值**单一来源**（`PROJECT`、`THRESHOLDS`、`FACTORY_RULES`、`validate_sensor_thresholds()`、`classify_reading()`） |
| `Output_Data/factory_data.json` | 下游统一输入（结构见第 2 节，字段名全部 lower_snake_case） |
| `Output_Data/logs/extraction_audit.json` | 提取审计：当前实际运行 **32/32 PASS**（真实数字，重跑会更新 `generated_at` 与哈希） |

提取审计覆盖（以本次实际结果为准）：

- DXF audit **0 错误**；`$INSUNITS=4`（mm）；`C3_FACTORY` XDATA 带标签实体 **80/80** 可解码（60 个核心业务实体 + 20 个标签），无效 JSON 0、未知 kind 0。
- 1 车间 + 1 安全区 + 3 通道 + 7 机 + 7 装载口 + 21 传感器 + 7 障碍 + 13 任务 = 60 个核心实体；真实几何（矩形包围盒 / 圆心与半径 / 线段端点）与 XDATA **60/60** 一致。
- 机台 ID 7 个正确；均在车间内、两两不重叠，最小净距 **600 mm ≥ 400 mm**；7 个装载口都在所属机台边界上且与机台字段一致（7/7）。
- 传感器-机台关联 **21/21**（点在所属机台矩形内，且每台 status/temperature/vibration 三类齐全）；`sensor_id` 命名 21/21；阈值与 `factory_rules.THRESHOLDS` 一致 21/21。
- 障碍 7 个均在车间内、互不重叠、不压机台，`keep_out` 扩张区也不压机台；3 条通道端点均在车间内。
- 任务-装载口-机台引用、起终点坐标 **13/13** 一致；`prerequisites` 合法、无重复/自依赖/未知引用、无环；当前匹配参考口径 A（CNC 可直接去成品）。
- `factory_data.json` 写入后回读，所有字段名通过 lower_snake_case 检查。

> 运行方式：`py -3.12 Python_Scripts/dxf_extractor.py`（可重复运行；`--dxf/--output/--audit` 可改路径；overall FAIL 时退出码 1）。  
> 注意：`task` 的 `marker_x_mm/marker_y_mm` 只是图上标注圆心，提取时保留供画图；P3 的 Dijkstra 必须使用 `source_x_mm/source_y_mm`、`target_x_mm/target_y_mm`（装载口精确坐标）。

## 2.3 运动学与 Dijkstra 场内导航输出（P3/R3 已实现：T5）

| 文件 | 作用 |
|---|---|
| `Python_Scripts/kinematics.py` | 2-DOF 平面机械臂 FK/IK（基座 `(4500, 3000)` mm，L1=2000 mm，L2=1800 mm，可达范围 200–3800 mm）；`validate_kinematics()` 可被应用服务复用 |
| `Python_Scripts/path_planner.py` | 50 mm 栅格 + 4 邻域 **Dijkstra-only** 场内导航 + string pulling；含 `GridPlanner`、`evaluate_path()` 可供 T6/T8 复用（不实现 A\*） |
| `Output_Data/logs/kinematics_validation.json` | `reachable_samples`（30 点 IK→FK 往返）、`unreachable_samples`（6 个不可达拒绝）、`ports`（7 个装载口可达）与 `checks/overall` |
| `Output_Data/robot_path.csv` | 13 条最终路径航点：`task_id, waypoint_index, x_mm, y_mm, segment_length_mm, cumulative_length_mm, algorithm`（`algorithm` 全为 `Dijkstra`） |
| `Output_Data/logs/paths_initial.json` | Dijkstra 栅格原始路径（未拉直，`string_pulling_applied=false`） |
| `Output_Data/logs/paths_final.json` | string pulling 后的最终路径与逐项检查（`algorithm="Dijkstra"`、`string_pulling_applied=true`） |
| `Output_Data/logs/planner_stats.json` | 规划统计、逐任务对比、输出文件 sha256 与 16 项检查结果 |
| `Output_Data/robot_program.mod` | FANUC RAPID 增强项导出（`MODULE c3_robot_program`，每个最终航点一个 `robtarget`） |

当前实际运行口径（真实结果，重跑会更新 `generated_at` 与哈希）：

- 运动学：可达点 IK→FK 往返 **30/30**，不可达点拒绝 **6/6**（超臂展 4 + 死区 2），装载口可达 **7/7**；最大往返误差 `2.034e-12 mm`（阈值 `1e-6 mm`）；检查 7/7 PASS。
- Dijkstra：栅格 `140×120`（50 mm），自由节点 12226；13/13 条路径找到；导航段最小间隙 **78.320 mm ≥ 60 mm**；相对所需安全距离的最小裕量 18.320 mm；最大绕行比 **1.322 < 3**；全部航点位于 `floor.safety_zone`。
- 路径形态：每条路径为 `[源装载口, 源 access, ..., 目标 access, 目标装载口]`；access = 装载口沿 `side` 外法线偏移 160 mm 的对接过渡点；对接段单独校验（只允许贴近所属机台，不碰其他机台/障碍）。
- string pulling：初始 674 航点 → 最终 **62 航点**（参考样例的 170 航点是其自身布局的结果，本组不照抄）；总长度 `50642.940 → 45677.507 mm`（节省 `4965.433 mm / 9.80%`）；`planner_stats.json` 检查 **16/16 PASS**。
- RAPID：62/62 `robtarget` 与最终航点一致，`MoveJ=13`、`MoveL=49`，最大坐标误差 `0.000000 mm`（导出保留 0.001 mm）。
- 算法边界：`path_planner.py` 只有 Dijkstra，不 import/调用 A\*；A\* 留给 T6 `process_route_astar.py` 只做 13 条任务顺序优化。

> 运行方式：`py -3.12 Python_Scripts/kinematics.py`；`py -3.12 Python_Scripts/path_planner.py`（可加 `--no-rapid` 跳过增强项；overall FAIL 时退出码 1）。

## 2.4 A* 工艺路线 / 加工顺序优化输出（P3/R3 已实现：T6）

| 文件 | 作用 |
|---|---|
| `Python_Scripts/process_route_astar.py` | 只做 13 条工序任务的先后顺序优化：状态 `(mask, last_task)`，A* 不搜索栅格、不用于场内寻路；含 `astar_optimize()`、`dp_optimal_cost()`（仅最优性校验） |
| `Output_Data/process_route_astar.csv` | A* 优化后的 13 行工序顺序，列为 `rank, task_id, name, source, target, path_mm, deadhead_mm, cumulative_mm, prerequisites`（`prerequisites` 多个时用 `;` 分隔，无前置为空） |
| `Output_Data/logs/process_route_audit.json` | 基线顺序与 A* 顺序的逐行明细、总长度对比、A* 搜索统计、DP 最优性校验、7×7 装载口空驶距离矩阵、输入/输出 sha256 与 17 项检查；同时作为后续 Flask「A* 工艺路线」页签数据源 |

问题定义与口径（真实结果，重跑会更新 `generated_at` 与哈希）：

- **决策变量**：13 条任务的一个排列，必须满足 `factory_data.json` 的 `prerequisites`（任一任务开始前其前置任务都已完成）。
- **目标**：最小化总搬运路径长度 `total_mm = Σ path_mm + Σ deadhead_mm`。
  - `path_mm` = 每条任务自身从 source 装载口到 target 装载口的路径长度，固定取 T5 `Output_Data/logs/paths_final.json` 的最终 Dijkstra + string pulling 路径长度（13 条合计 `45,677.507 mm`，与顺序无关）；
  - `deadhead_mm` = 上一任务 target 装载口 → 下一任务 source 装载口的空驶距离，用 `path_planner.GridPlanner` 的 Dijkstra 在同一 50 mm 栅格上计算（含两端各 160 mm 对接段；同一装载口为 0）；7 个装载口 42 个有向对全部计算，先取两个方向贪心平滑路径的较短者再对称化（原始栅格 Dijkstra 长度本身严格对称），矩阵对称；
  - 第一条任务 `deadhead_mm = 0`（机器人直接从第一条任务的 source 装载口起步），不设返程。
- **基线**：固定交付任务顺序 `T01→T13`，满足工艺约束；总长 `82,452.927 mm`（path 合计 `45,677.507` + 空驶 `36,775.420`）。
- **A* 启发式**：`h(mask, last) = Σ_{剩余任务 j} [ path_mm[j] + min_{k ∈ {last} ∪ (剩余 \ {j})} deadhead_mm[k][j] ]`，可采纳且一致；允许 reopening，`reopened_nodes = 0`。
- **A* 实际结果**：顺序 `T03→T07→T12→T02→T06→T11→T01→T05→T10→T04→T08→T09→T13`；总长 `72,338.040 mm`（path 合计 `45,677.507` + 空驶 `26,660.533`）；相对基线节省 `10,114.887 mm`（`12.267%`），全部来自空驶减少；展开 `2,355` 个状态、生成 `3,410` 个状态、最大开放表 `1,290`。
- **最优性校验**：独立的位掩码 DP 在同一工艺约束、同一代价矩阵下复算最优值 `72,338.040 mm`，与 A* 差值 `0.000e+00 mm`（DP 只做校验，不导出路线，也不用于导航）。
- **算法边界**：`navigation_algorithm="Dijkstra"`（T5 输入 `paths_final.json` 的 `algorithm` 全部为 `Dijkstra`）；`route_optimization_algorithm="A_star"`；`astar_used_for_navigation=false`。
- **检查结果**：`process_route_audit.json` 17/17 PASS（含 13 任务唯一、prerequisites 合法无环、Dijkstra 输入 13/13、空驶矩阵 42/42 对称、基线可行、A* 顺序满足全部前置、逐行累计一致、A* 总长 = DP 最优、严格优于基线、CSV 表头与回读一致等）。

> 运行方式：`py -3.12 Python_Scripts/process_route_astar.py`（依赖 T5 的 `paths_final.json`；`--no-write` 只算不写；overall FAIL 时退出码 1）。若后续箱体改为全检 CMM（口径 B），重跑 T3/T4/T5 后本节结果会自动随新 prerequisites 重算。

## 3. 关键数据口径

- **传感器**：每台机器 3 个传感器（`status`、`temperature`、`vibration`），总计 7 × 3 = 21 个；`sensor_id` 与 `machine_id` 的关联必须 21/21 正确。
- **任务与工艺**：13 条任务 T01–T13；箱体是否每件都经 CMM 检测后成品，决定 `prerequisites`：参考站点 T05–T08 依赖 T01–T04，T09 依赖 T05–T08，T10–T13 只依赖 T01–T04（CNC 可直接去成品）；若箱体要求全检，需要把 T10–T13 改为依赖对应 CMM 任务，A\* 结果会变化。
- **算法边界**：Dijkstra 只用于场内机器人导航（`robot_path.csv` 的 `algorithm` 列全部为 `Dijkstra`）；A\* 只用于工艺路线/加工顺序优化（输出 `process_route_astar.csv`）。
- **阈值**：70/80 °C、4.5/7.0 mm/s 为参考值，写入 `factory_rules.py` 单一来源，MQTT 判定与 `factory_data.json` 必须一致。

## 4. 参考文件 → H57 四目录落位

| 参考站点 | 本组落位 |
|---|---|
| `layout/factory_layout.dxf` | `CAD_Models/factory_layout.dxf` |
| `scripts/*.py`、`gui/*.py` | `Python_Scripts/*.py`、`Python_Scripts/gui/` |
| `factory_data.json` | `Output_Data/factory_data.json` |
| `robot_path.csv`、`robot_program.mod` | `Output_Data/robot_path.csv`、`Output_Data/robot_program.mod` |
| `sensor_log.csv`、`reroute_log.csv`、`mqtt_session.json` | `Output_Data/sensor_log.csv`、`Output_Data/reroute_log.csv`、`Output_Data/mqtt_session.json` |
| `logs/*` | `Output_Data/logs/*` |
| `validation_report.txt`、截图、视频 | `Documentation/evidence/`（或 `Output_Data/logs/`，组内统一） |
| `report/Capstone3_Report.pdf` | `Documentation/capstone3_report.pdf` |

> 命名：顶层目录严格按 H57 模板（含大写）；文件名、字段名 lower_snake_case，禁止中文和空格。
