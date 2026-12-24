# C3 数据规范与目录映射（草案 v0.1）

> 主责：P2/R2（提取）+ P3/R3（数据模型/算法输入）；协作：P1/R1、P4/R4、P5/R5。状态：草案，T2 确认后冻结 v1.0。  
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
