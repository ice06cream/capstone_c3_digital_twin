# C3 数据规范与目录映射（草案 v0.2）

> 主责：P2/R2（提取）+ P3/R3（数据模型/算法输入）；协作：P1/R1、P4/R4、P5/R5。状态：草案；T3 的 DXF/XDATA 字段已按第 2.1 节生成，T2 最终确认后冻结 v1.0。  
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

## 2. `factory_data.json` 顶层结构（草案）

| 字段 | 类型 | 说明 |
|---|---|---|
| `schema_version` | string | 数据规范版本，如 `"v1.0"` |
| `project` | object | 项目名、组号、对象（`box` / 箱体） |
| `floor` | object | `x_min/x_max/y_min/y_max`（mm）；参考 `0..7000` × `0..6000` |
| `machines` | array | `id`、`type`、`x_mm`、`y_mm`、尺寸/装载口；参考 7 台：CNC_01–04、CMM_01、RAW_BUFFER、FINISHED_CONVEYOR |
| `sensors` | array | `sensor_id`、`machine_id`、`type`（status/temperature/vibration）、`unit`、阈值；21 个，21/21 关联 |
| `obstacles` | array | 7 个障碍：`id`、多边形/矩形坐标、`keep_out_mm` |
| `tasks` | array | 13 条搬运/工序任务：`task_id`、`name`、`source`、`target`、`prerequisites` |
| `thresholds` | object | 温度 70/80 °C、振动 4.5/7.0 mm/s（参考，T2 确认） |
| `rules` | object | 安全间隙（≥60 mm）、绕行比上限（<3）、载荷/速度等工厂规则 |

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
