# MQTT 主题 / 消息 / Broker 规范（草案 v0.4）

> 主责：P4 / R4（MQTT 通信）；协作：P3/R3、P5/R5。状态：**T7 传输自测（16/16）与 T8 告警/重规划任务会话（18/18）均已实现并通过本地真实会话验证（2026-12-24）**；默认使用内嵌 broker（`embedded`），`external` 仅作可选预留、当前版本未实测；不依赖公共 broker / 云平台。待 T2 锁定后冻结为 v1.0。  
> 参考：参考站点 `mqtt_transport.py`（embedded MQTT 3.1.1 broker + paho）；H57 要求 MQTT 为 C3 必选。实现见 `Python_Scripts/mqtt_transport.py`（传输层）与 `Python_Scripts/alarm_reroute.py`（T8 任务会话），实测证据见 `Output_Data/mqtt_session.json`（**T8 之后为任务会话 `session_kind="mission_t8"`**，T7 自测用 `--no-write` 复跑）。

## 1. Broker 模式（一套代码三种模式）

| 模式 | 说明 | 用途 | 是否算 MQTT 验收证据 |
|---|---|---|---|
| `embedded`（**本项目默认，已实现并实测**） | `mqtt_transport.py` 在进程内启动最小 MQTT 3.1.1 TCP broker（只监听 `127.0.0.1`，默认随机空闲端口；可用 `--port` 指定）+ paho-mqtt 2.x 发布/订阅客户端 | 自测、答辩、重复运行、最终验收证据 | 是（真实 TCP 发布/订阅，`broker_mode=embedded`、`evidence_valid=true`） |
| `external`（可选备用，**当前预留、未实测**） | 计划用于连接外部 broker（本机 Mosquitto / 老师提供的 broker）；当前版本 `--mode external` 只打印提示并以退出码 2 结束，不写任何 MQTT 验收 JSON | 仅在老师明确要求外部 broker 时再接入并单独留证 | 接入后并真实跑通才算；当前版本不算 |
| `null/replay` | 不连 broker，进程内回放（`NullBus`，参考 GUI 默认的 NullPublisher 思路） | 仅控制台画面演示 | **否**，`evidence_valid=false`，不得写入 MQTT 验收结论 |

安全约定：外部 broker 若后续启用，账号密码只走环境变量 / 命令行参数，不写入仓库、README、报告或 Prompt Log；公共测试 broker 只作应急，topic 必须带本组前缀，不传敏感数据。当前 `embedded` 模式只在 `127.0.0.1` 回环监听，无账号密码。

## 2. Topic 命名（T7/T8 已按此实现）

统一前缀：`capstone/{group_id}/c3/`；本组 `group_id = group5`，即 `capstone/group5/c3/`。

| 方向 | Topic | 说明 |
|---|---|---|
| 传感器上报（机器 → 后端） | `capstone/{group_id}/c3/sensor/{machine_id}/{sensor_type}` | `sensor_type` ∈ `status` / `temperature` / `vibration`；7 台机器 × 3 类 = 21 个传感器主题 |
| 机器人位姿上报 | `capstone/{group_id}/c3/robot/pose` | 机器人平面位置、朝向、当前任务与航点序号 |
| 告警事件 | `capstone/{group_id}/c3/alarm` | 阈值越限 / 设备故障告警（T8 已发布：ALM-01 CNC_02 超温、ALM-02 CNC_04 fault） |
| 重规划事件 | `capstone/{group_id}/c3/reroute` | 热区排除与受影响任务重规划（T8 已发布 RB-01/RB-02，含 `revision`、矩形热区、受影响任务、`reroute_ids`） |
| 控制指令（可选） | `capstone/{group_id}/c3/cmd/{target}` | 启停/触发告警等；当前只定义主题构造函数，不发布 |

- T7 自测实际发布 22 个唯一主题：21 个传感器主题 + `capstone/group5/c3/robot/pose`；
- T8 任务会话实际发布 **24 个唯一主题**：21 个传感器主题 + `.../robot/pose` + `.../alarm` + `.../reroute`；订阅端使用通配符 `capstone/group5/c3/#`（QoS 1）。

## 3. 消息体（JSON，字段 lower_snake_case，version 必填）

所有消息体由 `mqtt_transport.py` 的构造函数生成，字段名全部 lower_snake_case，`version` 固定 `"v1"`；发布时用 `json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":"))` 编码为 UTF-8。

### 3.1 传感器消息（`make_sensor_payload`）

示例（实际字段与单位以 `Output_Data/factory_data.json` 为准；`sensor_id` 为小写）：

```json
{
  "machine_id": "CNC_02",
  "sensor_id": "cnc_02_temperature",
  "type": "temperature",
  "value": 82.4,
  "unit": "deg_c",
  "status": "ALARM",
  "ts": "2026-12-24T14:30:00Z",
  "version": "v1"
}
```

字段：`machine_id`、`sensor_id`、`type`、`value`、`unit`、`status`、`ts`（UTC ISO-8601，`Z` 结尾）、`version`。`status` 一律由 `factory_rules.classify_reading(type, value)` 判定（单一来源，客户端不重复写阈值逻辑）。

### 3.2 阈值分级（来自 `factory_rules.py`，T7 消息的 `status` 判定依据）

| 类型 | NORMAL | WARNING | ALARM | 单位 |
|---|---|---|---|---|
| temperature | < 70 | 70 ~ < 80 | ≥ 80 | `deg_c` |
| vibration | < 4.5 | 4.5 ~ < 7.0 | ≥ 7.0 | `mm/s` |
| status | `idle` / `running` | 其他未知状态 | `fault` | `state` |

状态集合：`NORMAL` → `WARNING` → `ALARM` → `REROUTED`。传感器消息的 `status` 只取 `NORMAL` / `WARNING` / `ALARM`（由 `classify_reading` 判定）；`REROUTED` 用于 T8 告警处理完成后的告警事件 `handling_status` 与重规划记录 `level`，不是传感器原始 `status` 的取值。T7 自测只发送正常工况读数（温度 54.0–61.5 `deg_c`、振动 1.8–3.2 `mm/s`、status 均为 `idle`），全部判为 `NORMAL`；T8 任务会话在 4 个快照中注入告警：tick 1 CNC_02 温度 84.0 → `ALARM`，tick 2 CNC_04 `status=fault` → `ALARM`，并伴随若干 `WARNING` 读数（详见 `Documentation/data_spec.md` 第 2.6 节）。

### 3.3 机器人位姿消息（`make_robot_pose_payload`）

```json
{
  "robot_id": "R001",
  "task_id": "T03",
  "waypoint_index": 0,
  "x_mm": 1200.0,
  "y_mm": 1200.0,
  "yaw_deg": 90.0,
  "ts": "2026-12-24T14:30:01Z",
  "version": "v1"
}
```

字段：`robot_id`、`task_id`、`waypoint_index`、`x_mm`、`y_mm`、`yaw_deg`、`ts`、`version`。

- **T7 自测**：沿 **A\* 工艺路线第一道工序**（`Output_Data/process_route_astar.csv` 第 1 行 = `T03`）在 T5 最终 Dijkstra 路径（`Output_Data/logs/paths_final.json`）上的全部航点（实际 5 个，索引 0–4）逐个发布。
- **T8 任务会话**：告警与两轮重规划完成后，机器人按 A\* 顺序执行 13 条任务，每道工序沿 **revision 2 最终 Dijkstra 路径**（热区已排除）全部航点发布，共 **67 条**位姿消息（T03 5 + T07 5 + T12 6 + T02 5 + T06 4 + T11 6 + T01 5 + T05 4 + T10 6 + T04 5 + T08 5 + T09 5 + T13 6）；`mission_t_s` 从 3.0 s 起每航点 +0.2 s。
- `yaw_deg` 取当前航点指向下一航点的方向（末航点沿用上一段方向）。位姿路径始终是 `GridPlanner` 的 Dijkstra 航点，A\* 只决定先做哪条任务。

### 3.4 告警 / 重规划消息（T8 已按此发布）

告警消息（`make_alarm_payload`，真实样例之一）：

```json
{
  "event_type": "temperature_overlimit",
  "machine_id": "CNC_02",
  "sensor_id": "cnc_02_temperature",
  "level": "ALARM",
  "value": 84.0,
  "threshold": 80.0,
  "ts": "2026-12-24T10:11:50Z",
  "version": "v1"
}
```

字段：`event_type`（原因代码：`temperature_overlimit` / `vibration_overlimit` / `machine_fault`）、`machine_id`、`sensor_id`、`level`（固定 `ALARM`）、`value`、`threshold`（`status` 类故障无阈值时为 `null`）、`ts`、`version`。第二条告警 `event_type=machine_fault`、`machine_id=CNC_04`、`sensor_id=cnc_04_status`、`value="fault"`、`threshold=null`。

重规划消息（`make_reroute_payload`，`reroute_id` 为**批次号** `RB-01`/`RB-02`，每条受影响任务的 RR 编号放在 `reroute_ids` 并写入 `reroute_log.csv`）：

```json
{
  "event_type": "reroute",
  "reroute_id": "RB-01",
  "revision": 1,
  "trigger_machine": "CNC_02",
  "trigger_reason": "temperature_overlimit",
  "hot_zone": {
    "hot_zone_id": "HZ_CNC_02",
    "machine_id": "CNC_02",
    "margin_mm": 200.0,
    "x_min_mm": 3100.0,
    "y_min_mm": 4000.0,
    "x_max_mm": 4300.0,
    "y_max_mm": 5200.0,
    "machine_x_min_mm": 3300.0,
    "machine_y_min_mm": 4200.0,
    "machine_x_max_mm": 4100.0,
    "machine_y_max_mm": 5000.0,
    "status": "active",
    "isolation_rule": "active_for_whole_mission_until_manual_reset"
  },
  "affected_tasks": ["T02", "T06", "T11"],
  "ts": "2026-12-24T10:11:50Z",
  "version": "v1",
  "reroute_ids": ["RR-01", "RR-02", "RR-03"]
}
```

字段：`event_type`（固定 `reroute`）、`reroute_id`（批次号）、`revision`、`trigger_machine`、`trigger_reason`、`hot_zone`（**矩形**热区 = 告警机台物理矩形外扩 200 mm，字段 `hot_zone_id`、`machine_id`、`margin_mm`、`x_min_mm`、`y_min_mm`、`x_max_mm`、`y_max_mm`、`machine_x_min_mm`、`machine_y_min_mm`、`machine_x_max_mm`、`machine_y_max_mm`、`status`、`isolation_rule`）、`affected_tasks`（按 A\* 顺序）、`ts`、`version`，以及可选 `reroute_ids`（传了受影响任务的 RR 编号时附加）。RB-02 的 `revision=2`、`affected_tasks=["T07","T12","T11","T10","T04","T08","T13"]`、`reroute_ids=["RR-04"…"RR-10"]`、`hot_zone` 为 `HZ_CNC_04`（`[3100,2400]–[4300,3600]`）。

## 4. QoS / 会话约定

- T7 自测与 T8 任务会话的全部消息（传感器 / 位姿 / 告警 / 重规划）均使用 **QoS 1**（至少一次）：broker 对每条 PUBLISH 回 PUBACK，再转发给匹配订阅者（QoS 1）；`mqtt_session.json` 中 `qos=1`，所有发布/接收记录 `qos=1`。
- 保留 `revision` 字段用于去重与追溯（T8 为 1、2）；同一会话内重规划消息的 `revision` 必须严格递增。
- 会话 JSON 的 `schema_version` 当前为 `v1.2`。
- `client_id` 唯一：`c3-{group_id}-publisher-{run_id 末 6 位}` / `c3-{group_id}-subscriber-{run_id 末 6 位}`，避免互相踢下线。
- 保留消息（retained）：T7/T8 默认不使用（`retained_messages=0`）；broker 代码保留 retained 兼容能力。
- 心跳 / LWT：客户端 keepalive=30 s；LWT 当前未启用，作为可选增强。
- 报文范围：内嵌 broker 支持 CONNECT/CONNACK、SUBSCRIBE/SUBACK（`+` / `#` 通配符）、UNSUBSCRIBE/UNSUBACK、PUBLISH QoS 0/1（QoS 1 回 PUBACK）、PINGREQ/PINGRESP、DISCONNECT；QoS 2 只做最小 PUBREC 应答，本项目不使用。

## 5. 验收记录（`Output_Data/mqtt_session.json`）

> **当前仓库里的 `mqtt_session.json` 是 T8 任务会话**（`session_kind="mission_t8"`，`py -3.12 Python_Scripts/alarm_reroute.py` 写出）；T7 自测（26 条消息，文档无 `session_kind` 字段）可用 `mqtt_transport.py --no-write` 复跑验证、不写文件。

### 5.1 T8 任务会话（实际字段，真实运行 2026-12-24）

**18/18 检查 PASS，`evidence_valid=true`**：

| 字段 | T8 实测值 | 说明 |
|---|---|---|
| `session_kind` | `mission_t8` | T8 告警 + 重规划 + 位姿 + 传感器全量任务会话 |
| `broker_mode` | `embedded` | 进程内 MQTT 3.1.1 TCP broker，只监听 `127.0.0.1` |
| `host` / `port` | `127.0.0.1` / 随机空闲端口 | 端口每次运行不同，回读文件为准 |
| `qos` | `1` | 全部发布与接收消息均为 QoS 1 |
| `pub_count` / `recv_count` | `155` / `155` | `lost_count=0`、`duplicate_count=0`、`payload_mismatch_count=0` |
| `message_type_counts` | `sensor 84` / `robot_pose 67` / `alarm 2` / `reroute 2` | 顺序：tick0 21 sensor → tick1 21 sensor → ALM-01 → RB-01 → tick2 21 sensor → ALM-02 → RB-02 → 67 pose → tick3 21 sensor |
| `sensor_rows` / `sensor_message_count` | `84` | 4 个快照 × 21 传感器 |
| `robot_pose_message_count` | `67` | A\* 顺序 13 条任务的 revision 2 最终路径航点总数 |
| `alarm_events` / `alarm_message_count` | `2` / `2` | ALM-01（CNC_02 超温 84.0 °C ≥ 80.0）、ALM-02（CNC_04 `status=fault`） |
| `reroute_events` / `reroute_message_count` | `10` / `2` | 10 条 RR 记录（`reroute_log.csv`）；2 条批次消息 RB-01（3 条 RR）/ RB-02（7 条 RR） |
| `unique_topic_count` / `topic_prefix` | `24` / `capstone/group5/c3` | 21 个传感器主题 + 位姿 + alarm + reroute |
| `duration_s` / `mission_duration_s` | 实测约 `0.12 s`（重跑会变） | 整个内嵌会话耗时；`message_duration_s` 为发布阶段耗时 |
| `check_count` / `passed_count` / `failed_count` | `18` / `18` / `0` | 含告警消息、重规划消息（revision 严格递增）、位姿消息、传感器主题覆盖、事件计数等检查 |
| `evidence_valid` | `true` | 仅在 `overall=PASS`、`session_kind=mission_t8`、embedded、`127.0.0.1`、协议错误为 0、`pub_count==recv_count`、`alarm_events>0`、`reroute_events>0` 时才为 `true` |

`mqtt_session.json` 还包含：`broker`（`connect_packets=2`、`client_connections=2`、`subscribe_packets=1`、`subscriptions_granted=1`、`publish_received=155`、`publish_forwarded=155`、`puback_sent=155`、`protocol_errors=0`、`paho_version=2.2.0` 等）、`publisher`、`subscriber`（`topic_filter=capstone/group5/c3/#`、`granted_qos=[1]`、`unique_topics_received=24`）、`checks`（18 项逐条明细）、`message_log`（155 条逐条记录：`seq`、`message_type`、`topic`、`qos`、`payload_bytes`、`payload_sha256`、`published_ok`、`received_ok`、`received_qos`、`payload`）、`topic_counts`（数组，元素为 `{"topic": ..., "count": ...}`，不用 topic 字符串作 JSON key）、`samples`（`sensor_message`、`robot_pose_message`、`alarm_message`、`reroute_message` 各一条）、`source`（`factory_data_sha256`、`paths_final_sha256`、`route_csv_sha256`）、`mission_id`、`alarm_event_ids`、`reroute_ids`，以及 `alarm_events`、`reroute_events`、`alarm_message_count`、`reroute_message_count`、`sensor_rows`、`mission_duration_s`、`ts` 等任务级字段。

### 5.2 T7 传输自测（`--no-write` 复跑，实际字段）

T7 自测（`py -3.12 Python_Scripts/mqtt_transport.py --no-write`）仍 **16/16 检查 PASS**、不写文件：

| 字段 | T7 自测值 | 说明 |
|---|---|---|
| 文档结构 | T7 自测会话（**无** `session_kind` 字段） | `run_embedded_session()` 只做传输与正常工况自测；`session_kind="mission_t8"` 只出现在 `run_message_session()` 写出的 T8 任务会话中。因此复跑 T7 自测建议加 `--no-write`，避免覆盖任务会话证据 |
| `pub_count` / `recv_count` | `26` / `26` | 21 条传感器 + 5 条机器人位姿（A\* 首道工序 T03 的 5 个 Dijkstra 航点）；`lost=0`、`duplicate=0`、`mismatch=0` |
| `alarm_events` / `reroute_events` | `0` / `0` | T7 只做传输自测，告警/重规划在 T8 任务会话中 |
| `unique_topic_count` | `22` | 21 个传感器主题 + 1 个位姿主题 |
| `check_count` | `16` | 16 项传输/主题/payload 检查 |
| `evidence_valid` | `true`（T7 自测通过时） | 表示该次 T7 传输自测真实 TCP 完成；它不含告警/重规划，T8 任务验收以 `mission_t8` 会话为准 |

> 说明：以上计数/耗时/端口/时间戳均为真实运行值，重跑后以新生成的 JSON 为准；若失败/丢失要如实记录并在后续 `validation_report.txt` 说明（当前 T7 16/16、T8 18/18 均无失败、无丢失）。`payload_sha256` 为发布原始字节的 SHA-256，逐条与订阅端接收到的字节比对一致。`run_message_session()` 在订阅端收齐消息后、采样 broker 统计前会短暂等待 `publish_forwarded` 等计数追平，避免 broker 先转发后计数的偶发竞态（只影响统计采样时机，不改变任何计数口径或消息）。

## 6. 运行方式

```powershell
# T8 任务会话（默认 embedded；写 sensor_log.csv / reroute_log.csv / logs/* / mqtt_session.json）
py -3.12 Python_Scripts/alarm_reroute.py

# T8 只跑校验不写文件（回归/演示）；--mode null 仅演示、不计证据（退出码 2）
py -3.12 Python_Scripts/alarm_reroute.py --no-write

# T7 传输自测（复跑请加 --no-write，避免把 mqtt_session.json 覆盖回 26 条自测会话）
py -3.12 Python_Scripts/mqtt_transport.py --no-write

# 只打印主题与消息格式示例，不启动会话、不写文件
py -3.12 Python_Scripts/mqtt_transport.py --no-session
```

`mqtt_transport.py` 可选参数：`--group-id`（默认 `group5`）、`--qos`（0 或 1，默认 1）、`--port`（默认 0=随机空闲端口）、`--data`、`--output`；`--mode null` 与 `--mode external` 均返回退出码 2，不产生验收证据。`alarm_reroute.py` 可选参数：`--mode embedded|null`、`--group-id`、`--qos`、`--data`、`--no-write`。

> 后续 T9 会复用 `run_message_session()`（embedded 任务会话）与 `NullBus`（仅 GUI 回放演示）：控制台的回放画面不作为 MQTT 验收证据，验收仍以任务会话真实 TCP 的 `mqtt_session.json`（`session_kind="mission_t8"`、`evidence_valid=true`）为准。主题和消息构造函数保持向后兼容。
