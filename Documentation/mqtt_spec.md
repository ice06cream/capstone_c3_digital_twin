# MQTT 主题 / 消息 / Broker 规范（草案 v0.1）

> 主责：P4 / R4（MQTT 通信）；协作：P3/R3、P5/R5。状态：草案 v0.2；**已确认（2026-12-24）：默认用内嵌 broker（embedded）足够，external 仅作可选备用；不依赖公共 broker / 云平台**。待 T2 锁定后冻结为 v1.0。  
> 参考：参考站点 `mqtt_transport.py`（embedded MQTT 3.1.1 broker + paho）；H57 要求 MQTT 为 C3 必选。

## 1. Broker 模式（一套代码三种模式）

| 模式 | 说明 | 用途 | 是否算 MQTT 验收证据 |
|---|---|---|---|
| `embedded`（**本项目默认，已确认够用**） | `mqtt_transport.py` 在进程内启动最小 MQTT 3.1.1 broker（监听 `127.0.0.1`，默认端口可随机/1883）+ paho 客户端 | 自测、答辩、重复运行、最终验收证据 | 是（真实 MQTT 发布/订阅，记录 `broker_mode=embedded`） |
| `external`（可选备用） | paho 连接外部 broker（本机 Mosquitto / 老师提供的 broker），通过 CLI 或环境变量传 host/port/账号 | 仅在老师明确要求外部 broker 时启用 | 是（记录 `broker_mode=external`、host、port，密码脱敏） |
| `null/replay` | 不连 broker，进程内回放（参考 GUI 默认的 NullPublisher 思路） | 仅控制台画面演示 | **否**，不得写入 MQTT 验收结论 |

安全约定：账号密码只走环境变量 / 命令行参数，不写入仓库、README、报告或 Prompt Log；公共测试 broker 只作应急，topic 必须带本组前缀，不传敏感数据。

## 2. Topic 命名（草案，待 T2 确认）

统一前缀：`capstone/{group_id}/c3/`

| 方向 | Topic | 说明 |
|---|---|---|
| 传感器上报（机器 → 后端） | `capstone/{group_id}/c3/sensor/{machine_id}/{sensor_type}` | `sensor_type` ∈ `status` / `temperature` / `vibration`；每台机器 3 个传感器 |
| 机器人位姿上报 | `capstone/{group_id}/c3/robot/pose` | 机器人位置/姿态/当前任务 |
| 告警事件 | `capstone/{group_id}/c3/alarm` | 阈值越限 / 设备故障告警（如 CNC_02 超温、CNC_04 FAULT） |
| 重规划事件 | `capstone/{group_id}/c3/reroute` | RR-01～RR-06，含 revision、受影响任务、新路径摘要 |
| 控制指令（可选） | `capstone/{group_id}/c3/cmd/{target}` | 启停/触发告警等；双向验证用 |

## 3. 消息体（JSON，字段 lower_snake_case，version 必填）

### 3.1 传感器消息示例：CNC_02 温度告警

```json
{
  "machine_id": "CNC_02",
  "sensor_id": "CNC_02_TEMPERATURE_01",
  "type": "temperature",
  "value": 82.4,
  "unit": "C",
  "status": "ALARM",
  "ts": "2026-12-24T14:30:00+08:00",
  "version": "v1"
}
```

### 3.2 阈值分级（参考值，T2 确认）

| 类型 | NORMAL | WARNING | ALARM | 单位 |
|---|---|---|---|---|
| temperature | < 70 | 70 ~ < 80 | ≥ 80 | °C |
| vibration | < 4.5 | 4.5 ~ < 7.0 | ≥ 7.0 | mm/s |
| status | RUNNING / IDLE 等 | — | FAULT 等 | — |

状态集合：`NORMAL` → `WARNING` → `ALARM` → `REROUTED`（告警处理完成后的重规划状态）。

### 3.3 机器人位姿消息示例

```json
{
  "robot_id": "R001",
  "task_id": "T01",
  "x_mm": 1200.0,
  "y_mm": 800.0,
  "yaw_deg": 90.0,
  "ts": "2026-12-24T14:30:01+08:00",
  "version": "v1"
}
```

### 3.4 告警 / 重规划消息示例

```json
{
  "event_type": "reroute",
  "reroute_id": "RR-01",
  "revision": 1,
  "trigger_machine": "CNC_02",
  "trigger_reason": "temperature_alarm",
  "hot_zone": {"x_mm": 3200, "y_mm": 1800, "radius_mm": 600},
  "affected_tasks": ["T02", "T06", "T11"],
  "ts": "2026-12-24T14:30:02+08:00",
  "version": "v1"
}
```

## 4. QoS / 会话约定（草案）

- 传感器状态 / 高频数据：默认 QoS 1（至少一次），便于统计 `pub_count == recv_count`；如高频压力大再评估 QoS 0。
- 告警 / 重规划 / 控制指令：QoS 1；保留 `revision` 字段用于去重与追溯。
- `client_id` 唯一：`{group_id}-{role}-{pid}`，避免互相踢下线。
- 保留消息（retained）：可选；若使用需在 `mqtt_session.json` 记录。
- 心跳 / LWT：可选增强；基础验收先记录连接与断线测试。

## 5. 验收记录（写入 `Output_Data/mqtt_session.json`）

至少包含：

```json
{
  "broker_mode": "embedded",
  "host": "127.0.0.1",
  "port": 1883,
  "qos": 1,
  "mission_duration_s": 30.0,
  "pub_count": 0,
  "recv_count": 0,
  "lost_count": 0,
  "sensor_rows": 0,
  "alarm_events": 0,
  "reroute_events": 0,
  "topics": ["..."],
  "run_id": "...",
  "ts": "..."
}
```

> 说明：以上计数必须在运行后填入真实值；如果失败/丢失要如实记录并在 `validation_report.txt` 说明。
