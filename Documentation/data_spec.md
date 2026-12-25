# C3 数据规范与目录映射（草案 v0.7）

> 主责：P2/R2（提取）+ P3/R3（数据模型/算法输入）；协作：P1/R1、P4/R4、P5/R5。状态：T3/T4 已按第 2.1/2.2 节落地并通过本地审计，T5 已按第 2.3 节落地并通过本地审计，T6 已按第 2.4 节落地并通过本地审计，T7 已按第 2.5 节落地并通过本地审计，T8 已按第 2.6 节落地并通过本地审计（21/21，MQTT 任务会话 18/18）；T2 最终确认后冻结 v1.0。  
> 项目对象：箱体加工数字孪生车间（参考规模：7 机 / 21 传感器 / 7 障碍 / 13 任务 / 7000×6000 mm，待确认）。

## 1. 数据流

```text
CAD_Models/factory_layout.dxf
        │  P2/R2: dxf_extractor.py + domain_model.py + factory_rules.py
        ▼
Output_Data/factory_data.json
        ├── P3/R3: kinematics.py / path_planner.py → robot_path.csv、robot_program.mod、paths 日志
        ├── P3/R3: process_route_astar.py → process_route_astar.csv（A* 工序顺序）
        ├── P4/R4: mqtt_transport.py（T7 传输层）/ alarm_reroute.py（T8 告警+热区排除+全任务重规划）→ mqtt_session.json、sensor_log.csv、reroute_log.csv、logs/events.json、logs/reroute_paths.json、logs/robot_position_log.csv、logs/mission_summary.json
        └── P5/R5: application_service.py / dashboard.py / validate_system.py → 状态缓存、控制台、验证报告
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

## 2.5 MQTT 传输与真实会话证据（P4/R4 已实现：T7）

| 文件 | 作用 |
|---|---|
| `Python_Scripts/mqtt_transport.py` | 进程内最小 MQTT 3.1.1 TCP broker（只监听 `127.0.0.1`，随机空闲端口）+ paho-mqtt 2.x 客户端封装；主题/消息构造函数（传感器/位姿/告警/重规划，重规划可带 `reroute_ids`）；`run_embedded_session()` 为 T7 真实会话自测；`run_message_session()` 为 T8 起通用任务会话；`NullBus` 仅 GUI 回放 |
| `Output_Data/mqtt_session.json` | **T8 之后为任务会话证据**（`session_kind="mission_t8"`，schema `v1.2`）：155 条消息逐条记录、18 项检查、`alarm_events=2`、`reroute_events=10`（详见 2.6）；T7 自测用 `--no-write` 复跑、不写文件 |
| `Documentation/mqtt_spec.md` | 主题、消息体、Broker 模式与 QoS 规范（v0.4，与本脚本一致；含 T7 自测与 T8 任务会话两组实测字段） |

T7 实测口径（真实运行，端口/耗时/时间戳重跑会更新）：

- **Broker**：`broker_mode="embedded"`，监听 `127.0.0.1` 随机空闲端口（本次 61327，重跑会变），协议 MQTT 3.1.1，`host="127.0.0.1"`；`external` 当前仅预留（CLI 返回 2、不写证据），`null` 仅 GUI 演示不计证据。
- **主题**：前缀 `capstone/group5/c3`；传感器 `.../sensor/{machine_id}/{type}`（21 个唯一主题）+ 机器人位姿 `.../robot/pose`（1 个），共 22 个唯一主题；订阅通配符 `capstone/group5/c3/#`，QoS 1。
- **消息构成**：21 条传感器（7 机 × status/temperature/vibration，正常工况值，`status` 由 `factory_rules.classify_reading` 判定，21/21 匹配规则）+ 5 条机器人位姿（A* 首道工序 `T03` 在 T5 `paths_final.json` 中的 5 个 Dijkstra 航点，索引 0–4）。
- **计数（实测）**：`pub_count=26`、`recv_count=26`、`lost_count=0`、`duplicate_count=0`、`payload_mismatch_count=0`；`sensor_rows=21`、`sensor_message_count=21`、`robot_pose_message_count=5`、`alarm_events=0`、`reroute_events=0`、`unique_topic_count=22`。
- **Broker 统计（实测）**：`connect_packets=2`、`client_connections=2`、`subscribe_packets=1`、`subscriptions_granted=1`、`publish_received=26`、`publish_forwarded=26`、`puback_sent=26`、`protocol_errors=0`、`retained_messages=0`；paho-mqtt 2.2.0。
- **消息体字段**：传感器 `machine_id, sensor_id, type, value, unit, status, ts, version`（`version="v1"`，`ts` UTC `Z`）；机器人位姿 `robot_id, task_id, waypoint_index, x_mm, y_mm, yaw_deg, ts, version`。全部字段 lower_snake_case（脚本逐条校验）。
- **证据有效性**：`evidence_valid` 不是硬编码，仅当 `overall="PASS"`、embedded、`127.0.0.1`、协议错误为 0 且 `pub_count==recv_count` 时为 `true`。
- **检查结果**：`mqtt_session.json` 16/16 PASS（会话完成、embedded 仅本机、2 客户端真实 TCP 连接、通配符订阅 QoS 1、21 传感器主题覆盖、位姿沿 A* 首道工序路径、发布数=预期、发布数=接收数且丢失 0、broker 入站/转发/PUBACK 计数一致、逐条 payload 哈希无缺失/意外/重复、QoS 1、传感器 payload 符合规则、位姿 payload 与路径一致、主题前缀与字段命名、会话耗时与端口记录）。
- **T8 衔接**：告警/重规划消息构造函数（`make_alarm_payload`、`make_reroute_payload`）已在 T8 任务会话中实际发布；T8 的 `sensor_log.csv`、`reroute_log.csv`、`logs/events.json`、`logs/reroute_paths.json`、`logs/robot_position_log.csv`、`logs/mission_summary.json` 及任务会话版 `mqtt_session.json` 见第 2.6 节。

> 运行方式：`py -3.12 Python_Scripts/mqtt_transport.py`（默认 embedded 真实会话并写 `mqtt_session.json`；**T8 之后复跑 T7 自测请加 `--no-write`**，否则会把 `mqtt_session.json` 覆盖回 26 条 T7 自测会话）；`--no-session` 只打印主题/消息示例；overall FAIL 时退出码 1。

## 2.6 告警判定 + 热区排除 + 全任务重规划（P4/R4 已实现：T8）

| 文件 | 作用 |
|---|---|
| `Python_Scripts/alarm_reroute.py` | T8 主脚本：4 个传感器快照 → 边沿触发告警 → 机台热区（矩形外扩 200 mm，任务内持续隔离）→ 最近健康 CNC 改派 → 每次告警把当前热区作为 `Blocker(kind="hot_zone")` 追加进 `GridPlanner(extra_blockers=...)`，用 **Dijkstra** 把 13 条任务全部重算（A* 不参与场内寻路，只沿用 T6 顺序）→ 受影响任务生成 RR 记录并保留 revision → 机器人执行最终路径 + 真实 MQTT 任务会话；`build_mission()` 为纯计算入口，供 T9/T10 复用 |
| `Python_Scripts/factory_rules.py` | 新增独立字典 `ALARM_REROUTE_RULES` 与 `alarm_reason_for()`：`hot_zone_margin_mm=200.0`、`substitute_rule="nearest_healthy_cnc_by_center_distance"`、`substitute_candidate_prefix="CNC_"`、`trigger_edge_only=True`、`robot_id="R001"`、`reroute_algorithm="Dijkstra"`、`alarm_level="ALARM"`、`reroute_level="REROUTED"`、`reasons={temperature: temperature_overlimit, vibration: vibration_overlimit, status_fault: machine_fault}`；**不改动** `FACTORY_RULES`/`THRESHOLDS`（`factory_data.json` 哈希保持不变） |
| `Python_Scripts/path_planner.py` | `build_blockers(..., extra_blockers=None)` 与 `GridPlanner(..., extra_blockers=None)` 新增可选额外障碍；默认行为不变（T5 产物不受影响） |
| `Output_Data/sensor_log.csv` | 4 tick × 21 传感器 = 84 行。列：`seq, tick, ts, mission_t_s, machine_id, sensor_id, type, value, unit, status, threshold_warning, threshold_alarm, alarm_event_id, mqtt_topic` |
| `Output_Data/reroute_log.csv` | 10 条 RR 记录（revision 1：3 条；revision 2：7 条）。列：`reroute_id, revision, ts, level, alarm_event_id, trigger_machine, trigger_reason, task_id, cause, substitute_machine, source_before, target_before, source_port_before, target_port_before, source_after, target_after, source_port_after, target_port_after, old_length_mm, new_length_mm, length_delta_mm, old_waypoint_count, new_waypoint_count, old_min_distance_to_hot_zone_mm, new_min_distance_to_hot_zone_mm, old_path_entered_hot_zone, new_path_avoided_hot_zone, algorithm, note` |
| `Output_Data/logs/robot_position_log.csv` | 机器人执行最终路径的位姿日志，67 行（13 条任务）。列：`seq, ts, mission_t_s, robot_id, task_id, active_revision, reroute_id, substitute_machine, waypoint_index, x_mm, y_mm, yaw_deg, mqtt_topic` |
| `Output_Data/logs/events.json` | `alarms`、`reroutes`、`reroute_batches`、`reroute_count`、`alarm_count`、`faulted_machines`、`hot_zones`、`substitutes`、`event_log`（`sensor_snapshot`/`alarm_raised`/`reroute_applied`/`task_executed`）、`action_log` |
| `Output_Data/logs/reroute_paths.json` | `revisions`（revision 1、2 各 13 条完整路径记录 + `hot_zones`/`substitutes`）、`final_active_revision=2`、`final_active_tasks`（13 条）、`algorithm="Dijkstra"`、`a_star_used_for_navigation=false` |
| `Output_Data/logs/mission_summary.json` | 任务级汇总：`revisions`、`alarms`、`reroutes`、`reroute_batches`、`active_tasks`、`totals`、`counts`、`sensor_counts`、`mqtt` 摘要、`sources`/`outputs`（含 SHA-256）、`checks`、`overall`、`elapsed_ms` |
| `Output_Data/mqtt_session.json` | T8 任务会话（`session_kind="mission_t8"`）：155 条消息（sensor 84 / robot_pose 67 / alarm 2 / reroute 2）、24 个唯一主题、18 项检查 PASS、`alarm_events=2`、`reroute_events=10`、`reroute_message_count=2`、`evidence_valid=true` |

场景与实测口径（真实运行，端口/耗时/时间戳重跑会更新；以下数值均为本组脚本算出，不照抄参考站点）：

- **传感器快照（4 tick）**：tick 0（`mission_t_s=0.0`）全部正常；tick 1（1.0 s）CNC_02 `temperature=84.0`（ALARM，阈值 80.0）、CNC_02 `vibration=5.6`（WARNING）、CNC_03 `vibration=4.8`（WARNING）；tick 2（2.0 s）CNC_04 `status="fault"`（ALARM，阈值 `null`）、CNC_04 `temperature=76.5`（WARNING）、CNC_04 `vibration=5.2`（WARNING），CNC_02 温度保持 84.0（持续 ALARM 但边沿触发不重复报）；tick 3（任务结束后）CNC_02 恢复 `66.0 / 3.1`（NORMAL，但热区仍隔离到任务结束）、CNC_04 `status` 仍 `fault`、温度 71.0、振动 4.9（WARNING）。合计 84 行：**NORMAL 72 / WARNING 8 / ALARM 4**，告警事件 2（每行 `status` 均与 `factory_rules.classify_reading` 一致）。
- **告警事件**：`ALM-01` = CNC_02 `temperature_overlimit`（`sensor_id=cnc_02_temperature`，`value=84.0`，`threshold=80.0`，tick 1，revision 1，`handling_status="REROUTED"`）；`ALM-02` = CNC_04 `machine_fault`（`sensor_id=cnc_04_status`，`value="fault"`，`threshold=null`，tick 2，revision 2，`handling_status="REROUTED"`）。告警先于机器人执行发生。
- **热区（`hot_zone_margin_mm=200`，任务内持续隔离，直到人工复位）**：`HZ_CNC_02` = `[3100, 4000]–[4300, 5200]`；`HZ_CNC_04` = `[3100, 2400]–[4300, 3600]`。热区字段：`hot_zone_id, machine_id, margin_mm, x_min_mm, y_min_mm, x_max_mm, y_max_mm, machine_x_min_mm, machine_y_min_mm, machine_x_max_mm, machine_y_max_mm, status, isolation_rule`。
- **改派规则**：在健康且未隔离的 `CNC_` 机台中取中心欧氏距离最小者（平局取编号小者）。revision 1：CNC_02 → **CNC_01**（候选距离 CNC_01 1400.0 / CNC_04 1600.0 / CNC_03 2126.029 mm）；revision 2：CNC_02 → CNC_01（CNC_01 1400.0 / CNC_03 2126.029），CNC_04 → **CNC_03**（CNC_03 1400.0 / CNC_01 2126.029）。受影响任务的 `source`/`target` 与装载口改为替代机台（如 T02 `RAW_BUFFER→CNC_02` ⇒ `RAW_BUFFER→CNC_01`、`target_port=PORT_CNC_01`）。
- **全任务重规划（每次告警 revision +1；13 条任务全部用 `GridPlanner` Dijkstra + string pulling 重算）**：
  - revision 1（hot = CNC_02）：栅格自由节点 11974；总长 **47,355.887 mm** / 64 航点；最小间隙 78.320 mm；最大绕行比 1.322；到热区最小距离 92.063 mm；受影响 **T02、T06、T11**（均因改派触碰故障机台）→ `RR-01`～`RR-03`。
  - revision 2（hot = CNC_02 + CNC_04）：栅格自由节点 11722；总长 **49,942.438 mm** / **67 航点**；最小间隙 78.446 mm；最大绕行比 1.269；到热区最小距离 0.783 mm（>0，全部路径不含对接段均不进入任何热区内部）；受影响 **T07、T12、T11、T10、T04、T08、T13** → `RR-04`～`RR-10`。
  - RR-01～RR-10 中：`cause=machine_substitution` 6 条（T02、T06、T11@rev1、T04、T08、T13），`cause=hot_zone_avoidance` 4 条（T07、T12、T11@rev2、T10 —— 这些任务旧路径进入 CNC_04 热区，机台未变但路径需绕行）。
  - 与 T5 基线（45,677.507 mm / 62 航点）相比，最终总长增加 **4,264.931 mm（+9.337%）**；增量来自改派到更远机台与绕开热区。
- **RR 明细（`reroute_log.csv`，按 A* 顺序，旧→新长度 mm）**：RR-01 T02 `RAW_BUFFER→CNC_02 ⇒ RAW_BUFFER→CNC_01` 4677.380→3321.668（改派，热区距离 0→800.000）；RR-02 T06 `CNC_02→CMM_01 ⇒ CNC_01→CMM_01` 1635.751→2996.416（改派，0→92.063）；RR-03 T11 `CNC_02→FINISHED_CONVEYOR ⇒ CNC_01→FINISHED_CONVEYOR` 3809.828→5483.255（改派，0→586.610）；RR-04 T07 `CNC_03→CMM_01` 2960.303→2961.885（避让，0→0.783）；RR-05 T12 `CNC_03→FINISHED_CONVEYOR` 5227.661→5454.016（避让，0→25.426）；RR-06 T11 `CNC_01→FINISHED_CONVEYOR` 5483.255→5709.610（避让，0→25.426）；RR-07 T10 `CNC_01→FINISHED_CONVEYOR` 5483.255→5709.610（避让，0→25.426）；RR-08 T04 `RAW_BUFFER→CNC_04 ⇒ RAW_BUFFER→CNC_03` 4402.339→3007.959（改派，0→800.000）；RR-09 T08 `CNC_04→CMM_01 ⇒ CNC_03→CMM_01` 1560.645→2961.885（改派，0→0.783）；RR-10 T13 `CNC_04→FINISHED_CONVEYOR ⇒ CNC_03→FINISHED_CONVEYOR` 3554.972→5454.016（改派，0→25.426）。`new_path_avoided_hot_zone=true` 10/10。
- **最终激活计划（revision 2）**：T11 经历两次重规划（先改派 CNC_01，后因旧路径进入 CNC_04 热区再避让），`reroute_id=RR-06`、`last_reroute_id` 同；其余受影响任务各 1 条 RR；未受影响任务 T01、T03、T05、T09 也随 revision 2 全量重算并保持 `path_ok`。13 条最终任务均不引用 CNC_02/CNC_04，`algorithm="Dijkstra"`，`path_ok=true`，`min_clearance_mm ≥ 78.446 ≥ 60`，`detour_ratio ≤ 1.269 < 3`。
- **机器人执行**：按 T6 A* 顺序 `T03→T07→T12→T02→T06→T11→T01→T05→T10→T04→T08→T09→T13` 执行最终 13 条路径，`mission_t_s` 从 3.0 s 起每航点 +0.2 s，共 67 行位姿（3.0–16.2 s）；`yaw_deg` 指向下一航点（末航点沿用上一段方向）；tick 3 的 `mission_t_s=16.9`（最后位姿之后的下一时间槽 16.4 s 再 +0.5 s）。
- **MQTT 任务会话**：消息顺序为 tick0 21 sensor → tick1 21 sensor → ALM-01 → RB-01（`reroute_id="RB-01"`、`affected_tasks=["T02","T06","T11"]`、`reroute_ids=["RR-01","RR-02","RR-03"]`）→ tick2 21 sensor → ALM-02 → RB-02（`affected_tasks=["T07","T12","T11","T10","T04","T08","T13"]`、`reroute_ids=["RR-04"…"RR-10"]`）→ 67 pose → tick3 21 sensor；实测 `pub_count=155`、`recv_count=155`、`lost=0`、`duplicate=0`、`payload_mismatch_count=0`、`sensor_message_count=84`、`robot_pose_message_count=67`、`alarm_message_count=2`、`reroute_message_count=2`、`alarm_events=2`、`reroute_events=10`、`unique_topic_count=24`、`qos=1`、`evidence_valid=true`，会话检查 18/18 PASS。
- **检查结果**：`mission_summary.json` **21/21 PASS**（输入哈希与 A* 顺序、84 行日志与状态单一来源、四级告警等级均出现、2 条告警阈值、边沿触发、热区=机台+200 mm、最近健康 CNC 改派、revision/RR 编号单调、三处计数一致、每轮 revision 13/13 Dijkstra、最终路径 `path_ok`/间隙/绕行比、全部路径避开全部热区、受影响旧路径全部重规划、触碰故障机台任务全部改派、位姿日志覆盖 A* 顺序与最终航点、`reroute_paths` 保留全 revision、MQTT 任务会话有效、输出回读与表头/哈希、JSON key lower_snake_case、无 `__pycache__`）。

> 运行方式：`py -3.12 Python_Scripts/alarm_reroute.py`（默认 embedded 任务会话，写全部输出并就地把 `mqtt_session.json` 更新为任务会话；`--no-write` 只跑校验不写文件；`--mode null` 仅演示不计证据、退出码 2；overall FAIL 时退出码 1）。依赖 T4 `factory_data.json`、T5 `logs/paths_final.json`、T6 `process_route_astar.csv`。

## 3. 关键数据口径

- **传感器**：每台机器 3 个传感器（`status`、`temperature`、`vibration`），总计 7 × 3 = 21 个；`sensor_id` 与 `machine_id` 的关联必须 21/21 正确。
- **任务与工艺**：13 条任务 T01–T13；箱体是否每件都经 CMM 检测后成品，决定 `prerequisites`：参考站点 T05–T08 依赖 T01–T04，T09 依赖 T05–T08，T10–T13 只依赖 T01–T04（CNC 可直接去成品）；若箱体要求全检，需要把 T10–T13 改为依赖对应 CMM 任务，A\* 结果会变化。
- **算法边界**：Dijkstra 只用于场内机器人导航（`robot_path.csv` 的 `algorithm` 列全部为 `Dijkstra`）；A\* 只用于工艺路线/加工顺序优化（输出 `process_route_astar.csv`）。
- **阈值**：70/80 °C、4.5/7.0 mm/s 为参考值，写入 `factory_rules.py` 单一来源，MQTT 判定与 `factory_data.json` 必须一致。
- **告警与重规划（T8）**：告警事件仅在同一传感器由非 ALARM 变为 ALARM 时触发一次（边沿触发）；热区 = 告警机台物理矩形外扩 200 mm，任务内持续隔离；每次告警 revision +1，13 条任务全部用 Dijkstra 重算（A* 顺序不变、不参与寻路）；触碰故障机台的任务改派到最近健康 CNC；旧路径进入热区的任务保持机台不变、仅重算绕行路径；所有受影响任务都记录 RR 编号。T8 规则常量在 `factory_rules.ALARM_REROUTE_RULES`，不并入 `FACTORY_RULES`（避免改变 `factory_data.json`）。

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
