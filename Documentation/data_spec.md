# C3 数据规范与目录映射（草案 v0.3）

> 主责：P2/R2（提取）+ P3/R3（数据模型/算法输入）；协作：P1/R1、P4/R4、P5/R5。状态：T3/T4 已按第 2.1/2.2 节落地并通过本地审计；T2 最终确认后冻结 v1.0。  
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
