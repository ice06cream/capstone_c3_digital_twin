#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
C3 数字孪生车间 —— MQTT 传输与消息规范（P4/R4，T7）

本模块提供：
1. `EmbeddedBroker`：进程内最小 MQTT 3.1.1 TCP broker（仅绑定 127.0.0.1，随机空闲端口），
   支持 CONNECT/CONNACK、SUBSCRIBE/SUBACK（含 `+` / `#` 通配符）、UNSUBSCRIBE/UNSUBACK、
   PUBLISH QoS 0/1（QoS 1 回 PUBACK）、PUBACK、PINGREQ/PINGRESP、DISCONNECT、retained 消息；
2. `MqttClient`：基于 paho-mqtt 2.x 的真实 TCP 客户端封装，负责连接、订阅、JSON 发布（QoS 1）、
   接收记录与发布/接收计数；
3. Topic / 消息体构造函数（传感器 + 机器人位姿 + 告警 / 重规划主题），供 T8/T9 复用；
4. `run_embedded_session()`：真实 MQTT 会话自测——内嵌 broker 启动后，发布客户端通过 TCP 发布
   21 条传感器消息（7 机 × 3 类）与机器人位姿消息（沿 A* 第一道工序路径的每个航点），
   订阅客户端用 `capstone/group5/c3/#` 通配符订阅并接收；逐条核对 payload 哈希与计数，
   输出 `Output_Data/mqtt_session.json` 作为“真实发布=接收”的验收证据。

Broker 模式：
- embedded（默认，本项目验收口径）：进程内 broker + paho 客户端，全部走本机真实 TCP 回环；
- external（可选备用，当前版本预留、未实测）：`--mode external` 只提示外部 broker 未启用并退出，不写验收 JSON；
  若后续老师要求外部 broker，再按同一主题/消息格式接入并单独留证；
- null（仅 GUI 演示，不算 MQTT 验收证据）：`NullBus` 仅进程内记录，不建立 TCP 连接。

运行：
    py -3.12 Python_Scripts/mqtt_transport.py
    py -3.12 Python_Scripts/mqtt_transport.py --no-session
"""

from __future__ import annotations

import sys

# 避免在仓库里生成 __pycache__
sys.dont_write_bytecode = True

import argparse
import csv
import hashlib
import importlib.metadata
import json
import math
import re
import socket
import socketserver
import threading
import time
import uuid
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Iterable

# 把脚本所在目录加入 sys.path，允许从任意工作目录运行
_SCRIPT_DIR = Path(__file__).resolve().parent
if str(_SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(_SCRIPT_DIR))

import factory_rules  # noqa: E402
from domain_model import load_factory_data  # noqa: E402

MQTT_SCHEMA_VERSION = "v1.2"
DEFAULT_GROUP_ID = "group5"
DEFAULT_HOST = "127.0.0.1"
DEFAULT_QOS = 1
DEFAULT_VERSION_FIELD = "v1"
KEY_PATTERN = re.compile(r"^[a-z][a-z0-9_]*$")
EMBEDDED_BROKER_DESCRIPTION = (
    "in-process minimal MQTT 3.1.1 TCP broker on 127.0.0.1 (socketserver + paho-mqtt 2.x client)"
)

try:
    import paho.mqtt.client as mqtt  # type: ignore

    PAHO_AVAILABLE = True
    try:
        PAHO_VERSION = importlib.metadata.version("paho-mqtt")
    except importlib.metadata.PackageNotFoundError:  # pragma: no cover
        PAHO_VERSION = "unknown"
except Exception:  # pragma: no cover - paho 必装环境才会走这里
    mqtt = None  # type: ignore
    PAHO_AVAILABLE = False
    PAHO_VERSION = "missing"


# ---------------------------------------------------------------------------
# 主题与消息构造函数（T8/T9 复用）
# ---------------------------------------------------------------------------


def topic_prefix(group_id: str = DEFAULT_GROUP_ID) -> str:
    return f"capstone/{group_id}/c3"


def sensor_topic(group_id: str, machine_id: str, sensor_type: str) -> str:
    return f"{topic_prefix(group_id)}/sensor/{machine_id}/{sensor_type}"


def robot_pose_topic(group_id: str) -> str:
    return f"{topic_prefix(group_id)}/robot/pose"


def alarm_topic(group_id: str) -> str:
    return f"{topic_prefix(group_id)}/alarm"


def reroute_topic(group_id: str) -> str:
    return f"{topic_prefix(group_id)}/reroute"


def command_topic(group_id: str, target: str) -> str:
    return f"{topic_prefix(group_id)}/cmd/{target}"


def utc_now_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def make_sensor_payload(
    sensor: dict[str, Any],
    value: Any,
    ts: str | None = None,
) -> dict[str, Any]:
    """按 mqtt_spec 构造传感器消息体；status 由 factory_rules.classify_reading 判定（单一来源）。"""
    sensor_type = str(sensor["type"])
    status = factory_rules.classify_reading(sensor_type, value)
    return {
        "machine_id": str(sensor["machine_id"]),
        "sensor_id": str(sensor["sensor_id"]),
        "type": sensor_type,
        "value": value,
        "unit": str(sensor["unit"]),
        "status": status,
        "ts": ts or utc_now_iso(),
        "version": DEFAULT_VERSION_FIELD,
    }


def make_robot_pose_payload(
    robot_id: str,
    task_id: str,
    waypoint_index: int,
    x_mm: float,
    y_mm: float,
    yaw_deg: float,
    ts: str | None = None,
) -> dict[str, Any]:
    """按 mqtt_spec 构造机器人位姿消息体（平面 2D 坐标，单位 mm / deg）。"""
    return {
        "robot_id": robot_id,
        "task_id": task_id,
        "waypoint_index": int(waypoint_index),
        "x_mm": round(float(x_mm), 3),
        "y_mm": round(float(y_mm), 3),
        "yaw_deg": round(float(yaw_deg), 3),
        "ts": ts or utc_now_iso(),
        "version": DEFAULT_VERSION_FIELD,
    }


def make_alarm_payload(
    event_type: str,
    machine_id: str,
    sensor_id: str,
    level: str,
    value: Any,
    threshold: Any,
    ts: str | None = None,
) -> dict[str, Any]:
    """告警消息体（T8 使用）；T7 只定义格式，不发布告警。"""
    return {
        "event_type": event_type,
        "machine_id": machine_id,
        "sensor_id": sensor_id,
        "level": level,
        "value": value,
        "threshold": threshold,
        "ts": ts or utc_now_iso(),
        "version": DEFAULT_VERSION_FIELD,
    }


def make_reroute_payload(
    reroute_id: str,
    revision: int,
    trigger_machine: str,
    trigger_reason: str,
    hot_zone: dict[str, Any],
    affected_tasks: list[str],
    ts: str | None = None,
    reroute_ids: list[str] | None = None,
) -> dict[str, Any]:
    """重规划消息体（T8 使用）；保留 revision 便于追溯，可选 reroute_ids 对应任务级 RR 记录。"""
    payload: dict[str, Any] = {
        "event_type": "reroute",
        "reroute_id": reroute_id,
        "revision": int(revision),
        "trigger_machine": trigger_machine,
        "trigger_reason": trigger_reason,
        "hot_zone": hot_zone,
        "affected_tasks": list(affected_tasks),
        "ts": ts or utc_now_iso(),
        "version": DEFAULT_VERSION_FIELD,
    }
    if reroute_ids is not None:
        payload["reroute_ids"] = list(reroute_ids)
    return payload


# ---------------------------------------------------------------------------
# MQTT 3.1.1 编解码工具
# ---------------------------------------------------------------------------


def _encode_remaining_length(length: int) -> bytes:
    if length < 0:
        raise ValueError("negative remaining length")
    out = bytearray()
    while True:
        byte = length % 128
        length //= 128
        if length > 0:
            byte |= 0x80
        out.append(byte)
        if length == 0:
            break
    return bytes(out)


def _encode_utf8(text: str) -> bytes:
    raw = text.encode("utf-8")
    if len(raw) > 65535:
        raise ValueError("MQTT UTF-8 string too long")
    return len(raw).to_bytes(2, "big") + raw


def _decode_utf8(buf: bytes, offset: int) -> tuple[str, int]:
    if offset + 2 > len(buf):
        raise ValueError("truncated MQTT UTF-8 length")
    length = int.from_bytes(buf[offset : offset + 2], "big")
    start = offset + 2
    end = start + length
    if end > len(buf):
        raise ValueError("truncated MQTT UTF-8 string")
    return buf[start:end].decode("utf-8", errors="replace"), end


def _recv_exact(sock: socket.socket, count: int) -> bytes | None:
    chunks = bytearray()
    while len(chunks) < count:
        try:
            chunk = sock.recv(count - len(chunks))
        except (TimeoutError, socket.timeout):
            continue
        if not chunk:
            return None
        chunks.extend(chunk)
    return bytes(chunks)


def _read_packet(sock: socket.socket, first_byte: bytes) -> tuple[int, bytes] | None:
    """读取剩余长度与可变头/载荷，返回 (remaining_length, payload)。"""
    multiplier = 1
    remaining = 0
    for _ in range(4):
        one = _recv_exact(sock, 1)
        if one is None:
            return None
        encoded = one[0]
        remaining += (encoded & 0x7F) * multiplier
        if (encoded & 0x80) == 0:
            break
        multiplier *= 128
    else:
        return None
    payload = _recv_exact(sock, remaining) if remaining else b""
    if payload is None:
        return None
    _ = first_byte
    return remaining, payload


def _build_publish(topic: str, payload: bytes, qos: int, packet_id: int | None, retain: bool = False) -> bytes:
    flags = (int(qos) & 0x03) << 1
    if retain:
        flags |= 0x01
    variable = _encode_utf8(topic)
    if qos > 0:
        if packet_id is None:
            raise ValueError("packet_id required for QoS > 0")
        variable += int(packet_id).to_bytes(2, "big")
    body = variable + payload
    return bytes([0x30 | flags]) + _encode_remaining_length(len(body)) + body


def _build_puback(packet_id: int) -> bytes:
    return bytes([0x40, 0x02]) + int(packet_id).to_bytes(2, "big")


def _build_suback(packet_id: int, granted: list[int]) -> bytes:
    body = int(packet_id).to_bytes(2, "big") + bytes(granted)
    return bytes([0x90]) + _encode_remaining_length(len(body)) + body


def _build_unsuback(packet_id: int) -> bytes:
    return bytes([0xB0, 0x02]) + int(packet_id).to_bytes(2, "big")


def topic_matches(topic_filter: str, topic: str) -> bool:
    """MQTT 主题通配符匹配：`+` 匹配一级，`#` 匹配剩余全部（含零级）。"""
    f_parts = topic_filter.split("/")
    t_parts = topic.split("/")
    i = 0
    while i < len(f_parts):
        part = f_parts[i]
        if part == "#":
            return True
        if i >= len(t_parts):
            return False
        if part != "+" and part != t_parts[i]:
            return False
        i += 1
    return i == len(t_parts)


# ---------------------------------------------------------------------------
# 进程内最小 MQTT 3.1.1 Broker（真实 TCP）
# ---------------------------------------------------------------------------


class _ClientConn:
    def __init__(self, sock: socket.socket, address: tuple[str, int]) -> None:
        self.sock = sock
        self.address = address
        self.client_id = ""
        self.subscriptions: dict[str, int] = {}
        self.send_lock = threading.Lock()
        self.closed = False

    def send(self, data: bytes) -> bool:
        with self.send_lock:
            if self.closed:
                return False
            try:
                self.sock.sendall(data)
                return True
            except OSError:
                self.closed = True
                return False


class EmbeddedBroker:
    """进程内最小 MQTT 3.1.1 broker（监听 127.0.0.1，真实 TCP socket）。"""

    def __init__(self, host: str = DEFAULT_HOST, port: int = 0) -> None:
        if host not in ("127.0.0.1", "localhost"):
            raise ValueError("embedded broker is restricted to localhost (127.0.0.1) only")
        self.host = "127.0.0.1"
        self.port = int(port)
        self._server: _ThreadingTCPServer | None = None
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._lock = threading.RLock()
        self._clients: list[_ClientConn] = []
        self._retained: dict[str, tuple[bytes, int]] = {}
        self._out_packet_id = 0
        self._stats: dict[str, int] = {
            "connect_packets": 0,
            "client_connections": 0,
            "subscribe_packets": 0,
            "subscriptions_granted": 0,
            "unsubscribe_packets": 0,
            "publish_received": 0,
            "publish_forwarded": 0,
            "puback_sent": 0,
            "pingreq_packets": 0,
            "disconnect_packets": 0,
            "client_disconnects": 0,
            "protocol_errors": 0,
        }

    # --- 生命周期 ---
    def start(self) -> "EmbeddedBroker":
        if self._server is not None:
            return self
        self._stop_event.clear()
        server = _ThreadingTCPServer((self.host, self.port), _MqttHandler)
        server.broker = self  # type: ignore[attr-defined]
        self._server = server
        self.port = int(server.server_address[1])
        self._thread = threading.Thread(
            target=server.serve_forever,
            kwargs={"poll_interval": 0.05},
            name="c3-embedded-mqtt-broker",
            daemon=True,
        )
        self._thread.start()
        return self

    def stop(self) -> None:
        if self._server is None:
            return
        self._stop_event.set()
        try:
            self._server.shutdown()
        except Exception:
            pass
        with self._lock:
            clients = list(self._clients)
        for conn in clients:
            conn.closed = True
            try:
                conn.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                conn.sock.close()
            except OSError:
                pass
        try:
            self._server.server_close()
        except Exception:
            pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        self._server = None
        self._thread = None

    def stats(self) -> dict[str, Any]:
        with self._lock:
            out = dict(self._stats)
            out.update(
                {
                    "protocol": "MQTT 3.1.1",
                    "bind_host": self.host,
                    "bind_port": self.port,
                    "active_clients": len(self._clients),
                    "retained_messages": len(self._retained),
                }
            )
        return out

    # --- 连接管理 ---
    def _register(self, conn: _ClientConn) -> None:
        with self._lock:
            self._clients.append(conn)

    def _unregister(self, conn: _ClientConn) -> None:
        with self._lock:
            if conn in self._clients:
                self._clients.remove(conn)
                self._stats["client_disconnects"] += 1
            conn.closed = True

    def _next_packet_id(self) -> int:
        with self._lock:
            self._out_packet_id = self._out_packet_id % 65535 + 1
            return self._out_packet_id

    # --- 报文处理 ---
    def _handle_connect(self, conn: _ClientConn, payload: bytes) -> None:
        try:
            protocol_name, offset = _decode_utf8(payload, 0)
            if offset + 4 > len(payload):
                raise ValueError("truncated CONNECT variable header")
            _level = payload[offset]
            connect_flags = payload[offset + 1]
            offset += 4  # level(1) + flags(1) + keepalive(2)
            client_id, offset = _decode_utf8(payload, offset)
            if connect_flags & 0x02:  # clean_session
                conn.subscriptions.clear()
            if not client_id:
                client_id = f"anon-{uuid.uuid4().hex[:6]}"
            conn.client_id = client_id
            with self._lock:
                self._stats["connect_packets"] += 1
                self._stats["client_connections"] += 1
            _ = protocol_name
            conn.send(bytes([0x20, 0x02, 0x00, 0x00]))  # CONNACK: accepted
        except Exception:
            with self._lock:
                self._stats["protocol_errors"] += 1
            conn.send(bytes([0x20, 0x02, 0x00, 0x01]))  # unacceptable protocol

    def _handle_publish(self, conn: _ClientConn, flags: int, payload: bytes) -> None:
        try:
            qos = (flags >> 1) & 0x03
            retain = bool(flags & 0x01)
            topic, offset = _decode_utf8(payload, 0)
            packet_id: int | None = None
            if qos > 0:
                if offset + 2 > len(payload):
                    raise ValueError("truncated PUBLISH packet id")
                packet_id = int.from_bytes(payload[offset : offset + 2], "big")
                offset += 2
            body = payload[offset:]
            if qos == 1 and packet_id is not None:
                conn.send(_build_puback(packet_id))
                with self._lock:
                    self._stats["puback_sent"] += 1
            elif qos == 2 and packet_id is not None:
                # 最小实现：QoS2 按 PUBREC/PUBCOMP 简化处理（本项目实际只用 QoS 1）
                conn.send(bytes([0x50, 0x02]) + int(packet_id).to_bytes(2, "big"))
            with self._lock:
                self._stats["publish_received"] += 1
                if retain:
                    if body:
                        self._retained[topic] = (bytes(body), qos)
                    else:
                        self._retained.pop(topic, None)
            self._route_publish(topic, body, qos)
        except Exception:
            with self._lock:
                self._stats["protocol_errors"] += 1

    def _route_publish(self, topic: str, body: bytes, qos: int) -> None:
        with self._lock:
            targets: list[tuple[_ClientConn, int]] = []
            for conn in list(self._clients):
                if conn.closed:
                    continue
                matched_qos: int | None = None
                for topic_filter, sub_qos in conn.subscriptions.items():
                    if topic_matches(topic_filter, topic):
                        matched_qos = int(sub_qos) if matched_qos is None else max(matched_qos, int(sub_qos))
                if matched_qos is not None:
                    targets.append((conn, min(int(qos), matched_qos)))
        for conn, send_qos in targets:
            packet_id = self._next_packet_id() if send_qos > 0 else None
            packet = _build_publish(topic, bytes(body), send_qos, packet_id, retain=False)
            if conn.send(packet):
                with self._lock:
                    self._stats["publish_forwarded"] += 1

    def _handle_subscribe(self, conn: _ClientConn, payload: bytes) -> None:
        try:
            if len(payload) < 2:
                raise ValueError("truncated SUBSCRIBE")
            packet_id = int.from_bytes(payload[0:2], "big")
            offset = 2
            granted: list[int] = []
            new_filters: list[tuple[str, int]] = []
            while offset < len(payload):
                topic_filter, offset = _decode_utf8(payload, offset)
                if offset >= len(payload):
                    raise ValueError("truncated SUBSCRIBE qos")
                req_qos = payload[offset] & 0x03
                offset += 1
                granted_qos = 1 if req_qos >= 1 else 0
                conn.subscriptions[topic_filter] = granted_qos
                granted.append(granted_qos)
                new_filters.append((topic_filter, granted_qos))
            conn.send(_build_suback(packet_id, granted))
            with self._lock:
                self._stats["subscribe_packets"] += 1
                self._stats["subscriptions_granted"] += len(granted)
            # 发送匹配的 retained 消息（本项目默认不使用 retained，保留兼容）
            with self._lock:
                retained_items = list(self._retained.items())
            for topic, (body, qos) in retained_items:
                for topic_filter, granted_qos in new_filters:
                    if topic_matches(topic_filter, topic):
                        send_qos = min(qos, granted_qos)
                        pid = self._next_packet_id() if send_qos > 0 else None
                        if conn.send(_build_publish(topic, body, send_qos, pid, retain=True)):
                            with self._lock:
                                self._stats["publish_forwarded"] += 1
                        break
        except Exception:
            with self._lock:
                self._stats["protocol_errors"] += 1

    def _handle_unsubscribe(self, conn: _ClientConn, payload: bytes) -> None:
        try:
            if len(payload) < 2:
                raise ValueError("truncated UNSUBSCRIBE")
            packet_id = int.from_bytes(payload[0:2], "big")
            offset = 2
            while offset < len(payload):
                topic_filter, offset = _decode_utf8(payload, offset)
                conn.subscriptions.pop(topic_filter, None)
            conn.send(_build_unsuback(packet_id))
            with self._lock:
                self._stats["unsubscribe_packets"] += 1
        except Exception:
            with self._lock:
                self._stats["protocol_errors"] += 1


class _ThreadingTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True
    block_on_close = False


class _MqttHandler(socketserver.BaseRequestHandler):
    def handle(self) -> None:
        broker: EmbeddedBroker = self.server.broker  # type: ignore[attr-defined]
        sock: socket.socket = self.request
        conn = _ClientConn(sock, self.client_address)
        broker._register(conn)
        try:
            while not broker._stop_event.is_set() and not conn.closed:
                header = _recv_exact(sock, 1)
                if header is None:
                    break
                first = header[0]
                packet_type = first >> 4
                flags = first & 0x0F
                parsed = _read_packet(sock, header)
                if parsed is None:
                    break
                _remaining, payload = parsed
                if packet_type == 1:  # CONNECT
                    broker._handle_connect(conn, payload)
                elif packet_type == 3:  # PUBLISH
                    broker._handle_publish(conn, flags, payload)
                elif packet_type == 4:  # PUBACK from subscriber (acknowledgement only)
                    pass
                elif packet_type == 6:  # PUBREL -> PUBCOMP
                    if len(payload) >= 2:
                        conn.send(bytes([0x70, 0x02]) + payload[:2])
                elif packet_type == 8:  # SUBSCRIBE
                    broker._handle_subscribe(conn, payload)
                elif packet_type == 10:  # UNSUBSCRIBE
                    broker._handle_unsubscribe(conn, payload)
                elif packet_type == 12:  # PINGREQ
                    conn.send(bytes([0xD0, 0x00]))
                    with broker._lock:
                        broker._stats["pingreq_packets"] += 1
                elif packet_type == 14:  # DISCONNECT
                    with broker._lock:
                        broker._stats["disconnect_packets"] += 1
                    break
                else:
                    # 未支持的报文类型直接忽略
                    pass
        except (OSError, ConnectionError, ValueError):
            pass
        finally:
            broker._unregister(conn)
            try:
                sock.close()
            except OSError:
                pass


# ---------------------------------------------------------------------------
# paho-mqtt 客户端封装（真实 TCP）
# ---------------------------------------------------------------------------


class MqttClient:
    """paho-mqtt 2.x 客户端封装：连接、订阅、JSON 发布（QoS 1）、消息记录。"""

    def __init__(
        self,
        client_id: str,
        host: str,
        port: int,
        qos: int = DEFAULT_QOS,
        on_message: Callable[[dict[str, Any], str], None] | None = None,
        keepalive: int = 30,
    ) -> None:
        if not PAHO_AVAILABLE:
            raise RuntimeError("paho-mqtt is not installed; run: py -3.12 -m pip install paho-mqtt")
        if qos not in (0, 1):
            raise ValueError("this wrapper supports QoS 0 or 1")
        self.client_id = client_id
        self.host = host
        self.port = int(port)
        self.qos = int(qos)
        self.keepalive = int(keepalive)
        self._on_message_user = on_message
        self._client: Any = None
        self._connected = threading.Event()
        self._subscribed = threading.Event()
        self._disconnected = threading.Event()
        self._messages_lock = threading.Lock()
        self._messages_cond = threading.Condition(self._messages_lock)
        self._published_lock = threading.Lock()
        self.messages: list[dict[str, Any]] = []
        self.published: list[dict[str, Any]] = []
        self.connect_reason = ""
        self.granted_qos: list[int] = []
        self._last_sub_mid: int | None = None
        self._suback_mids: set[int] = set()
        self.connect_count = 0

    # --- paho 回调（CallbackAPIVersion.VERSION2 签名） ---
    def _on_connect(self, client: Any, userdata: Any, flags: Any, reason_code: Any, properties: Any = None) -> None:
        code = getattr(reason_code, "value", reason_code)
        self.connect_reason = str(reason_code)
        if code == 0:
            self.connect_count += 1
            self._connected.set()
        else:
            self._connected.clear()

    def _on_disconnect(
        self, client: Any, userdata: Any, disconnect_flags: Any, reason_code: Any, properties: Any = None
    ) -> None:
        self._disconnected.set()

    def _on_subscribe(
        self, client: Any, userdata: Any, mid: int, reason_code_list: Any, properties: Any = None
    ) -> None:
        self.granted_qos = [getattr(rc, "value", int(rc) if isinstance(rc, int) else 1) for rc in reason_code_list]
        self._suback_mids.add(int(mid))
        self._subscribed.set()

    def _on_message(self, client: Any, userdata: Any, message: Any) -> None:
        raw = bytes(message.payload)
        try:
            parsed = json.loads(raw.decode("utf-8"))
            parse_ok = True
        except Exception:
            parsed = None
            parse_ok = False
        record = {
            "topic": str(message.topic),
            "qos": int(message.qos),
            "retain": bool(message.retain),
            "payload": parsed,
            "parse_ok": parse_ok,
            "payload_bytes": len(raw),
            "payload_sha256": hashlib.sha256(raw).hexdigest(),
            "received_at": utc_now_iso(),
            "mid": int(getattr(message, "mid", 0)),
        }
        with self._messages_cond:
            self.messages.append(record)
            self._messages_cond.notify_all()
        if self._on_message_user is not None:
            self._on_message_user(parsed if isinstance(parsed, dict) else {}, record["topic"])

    # --- 生命周期 ---
    def start(self, timeout: float = 5.0) -> "MqttClient":
        if self._client is not None:
            return self
        self._connected.clear()
        self._disconnected.clear()
        client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=self.client_id,
            clean_session=True,
            protocol=mqtt.MQTTv311,
        )
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_subscribe = self._on_subscribe
        client.on_message = self._on_message
        client.connect(self.host, self.port, keepalive=self.keepalive)
        client.loop_start()
        self._client = client
        if not self._connected.wait(timeout):
            client.loop_stop()
            raise TimeoutError(f"MQTT client {self.client_id} did not connect within {timeout}s")
        return self

    def subscribe(self, topic_filter: str, qos: int | None = None, timeout: float = 5.0) -> dict[str, Any]:
        if self._client is None:
            raise RuntimeError("client not started")
        sub_qos = self.qos if qos is None else int(qos)
        self._subscribed.clear()
        result, mid = self._client.subscribe(topic_filter, qos=sub_qos)
        if result != mqtt.MQTT_ERR_SUCCESS:
            raise RuntimeError(f"subscribe failed rc={result}")
        self._last_sub_mid = int(mid)
        deadline = time.time() + timeout
        while time.time() < deadline:
            if self._last_sub_mid in self._suback_mids:
                break
            time.sleep(0.01)
        if self._last_sub_mid not in self._suback_mids:
            raise TimeoutError(f"SUBACK not received for {topic_filter}")
        return {
            "topic_filter": topic_filter,
            "requested_qos": sub_qos,
            "granted_qos": list(self.granted_qos),
            "mid": self._last_sub_mid,
        }

    def publish_json(
        self,
        topic: str,
        payload: dict[str, Any],
        qos: int | None = None,
        retain: bool = False,
        timeout: float = 10.0,
    ) -> dict[str, Any]:
        if self._client is None:
            raise RuntimeError("client not started")
        pub_qos = self.qos if qos is None else int(qos)
        raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
        info = self._client.publish(topic, raw, qos=pub_qos, retain=retain)
        ok = False
        error = ""
        try:
            info.wait_for_publish(timeout=timeout)
            ok = bool(info.is_published())
            if not ok:
                error = f"publish not completed rc={info.rc}"
        except Exception as exc:  # RuntimeError / TimeoutError 等
            error = str(exc)
        record = {
            "topic": topic,
            "qos": pub_qos,
            "retain": bool(retain),
            "payload": payload,
            "payload_bytes": len(raw),
            "payload_sha256": hashlib.sha256(raw).hexdigest(),
            "published": ok,
            "error": error,
            "published_at": utc_now_iso(),
        }
        with self._published_lock:
            self.published.append(record)
        return record

    def wait_for_count(self, count: int, timeout: float = 15.0) -> bool:
        deadline = time.time() + timeout
        with self._messages_cond:
            while len(self.messages) < count:
                remaining = deadline - time.time()
                if remaining <= 0:
                    return False
                self._messages_cond.wait(timeout=min(0.2, remaining))
            return True

    def stop(self, timeout: float = 5.0) -> None:
        client = self._client
        if client is None:
            return
        try:
            client.disconnect()
        except Exception:
            pass
        self._disconnected.wait(timeout=timeout)
        try:
            client.loop_stop()
        except Exception:
            pass
        self._client = None

    def stats(self) -> dict[str, Any]:
        with self._published_lock:
            pub_records = len(self.published)
            pub_ok = sum(1 for r in self.published if r["published"])
        with self._messages_lock:
            recv = len(self.messages)
        return {
            "client_id": self.client_id,
            "host": self.host,
            "port": self.port,
            "connected": bool(self._connected.is_set()),
            "connect_count": self.connect_count,
            "publish_attempts": pub_records,
            "published_ok": pub_ok,
            "received_count": recv,
        }


# ---------------------------------------------------------------------------
# Null 模式（仅 GUI 演示，不算 MQTT 验收证据）
# ---------------------------------------------------------------------------


class NullBus:
    """
    进程内空总线（null 模式）：不创建 broker、不连 TCP、不算 MQTT 证据；
    只在进程内保存消息并按主题通配符回调订阅者，供 T10 控制台做无网络回放演示。
    """

    def __init__(self) -> None:
        self.mode = "null"
        self.evidence_valid = False
        self.messages: list[dict[str, Any]] = []
        self._subs: list[tuple[str, Callable[[dict[str, Any], str], None] | None]] = []

    def start(self) -> "NullBus":
        return self

    def stop(self) -> None:
        return None

    def subscribe(
        self,
        topic_filter: str,
        qos: int | None = None,
        on_message: Callable[[dict[str, Any], str], None] | None = None,
    ) -> dict[str, Any]:
        self._subs.append((topic_filter, on_message))
        return {"topic_filter": topic_filter, "requested_qos": int(qos or 0), "granted_qos": [0]}

    def publish_json(
        self,
        topic: str,
        payload: dict[str, Any],
        qos: int | None = None,
        retain: bool = False,
        timeout: float = 10.0,
    ) -> dict[str, Any]:
        _ = timeout
        raw = json.dumps(payload, ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
        record = {
            "topic": topic,
            "qos": 0,
            "retain": False,
            "payload": payload,
            "payload_bytes": len(raw),
            "payload_sha256": hashlib.sha256(raw).hexdigest(),
            "published": True,
            "error": "",
            "published_at": utc_now_iso(),
        }
        self.messages.append(record)
        for topic_filter, callback in list(self._subs):
            if callback is not None and topic_matches(topic_filter, topic):
                callback(payload, topic)
        return record

    def stats(self) -> dict[str, Any]:
        return {"client_id": "null-bus", "host": "none", "port": 0, "connected": False, "published_ok": len(self.messages), "received_count": 0}


# ---------------------------------------------------------------------------
# 自测会话：21 条传感器 + 机器人位姿，真实 TCP 发布 -> 订阅
# ---------------------------------------------------------------------------


def _deterministic_sensor_value(sensor_type: str, index: int) -> Any:
    """自测用的确定性正常工况值（全部低于 warning 阈值；T8 再注入告警场景）。"""
    if sensor_type == "temperature":
        return round(54.0 + (index % 7) * 1.25, 2)  # 54.0 .. 61.5 < 70
    if sensor_type == "vibration":
        return round(1.8 + (index % 5) * 0.35, 2)  # 1.8 .. 3.2 < 4.5
    if sensor_type == "status":
        return "running" if index % 3 != 0 else "idle"
    return 0.0


def build_selftest_messages(
    factory_data: dict[str, Any],
    repo_root: Path,
    group_id: str = DEFAULT_GROUP_ID,
) -> list[dict[str, Any]]:
    """
    构造 T7 传输自测消息：
    - 21 条传感器消息（factory_data.sensors 全部 7 机 × 3 类，topic = .../sensor/{machine_id}/{type}）；
    - 机器人位姿消息：沿 A* 工艺路线第一道工序（process_route_astar.csv 第 1 行）对应 T5 最终路径的每个航点，
      yaw_deg 取当前航点指向下一航点的方向（末航点沿用上一段方向）。
    """
    messages: list[dict[str, Any]] = []
    ts = utc_now_iso()
    sensors = sorted(factory_data.get("sensors", []), key=lambda s: str(s["sensor_id"]))
    for idx, sensor in enumerate(sensors):
        value = _deterministic_sensor_value(str(sensor["type"]), idx)
        payload = make_sensor_payload(sensor, value, ts=ts)
        messages.append(
            {
                "message_type": "sensor",
                "topic": sensor_topic(group_id, str(sensor["machine_id"]), str(sensor["type"])),
                "payload": payload,
            }
        )

    # 读取 A* 第一道工序与 T5 最终路径
    pose_task_id, waypoints = _first_astar_task_and_waypoints(repo_root)
    if not waypoints:
        # 极端回退：没有 T6/T5 产物时，至少发布 2 个位姿点，保持模块可独立运行
        pose_task_id = pose_task_id or "T01"
        waypoints = [
            {"waypoint_index": 0, "x_mm": 1200.0, "y_mm": 1200.0},
            {"waypoint_index": 1, "x_mm": 1200.0, "y_mm": 1360.0},
        ]

    for idx, wp in enumerate(waypoints):
        x = float(wp["x_mm"])
        y = float(wp["y_mm"])
        if idx < len(waypoints) - 1:
            nx = float(waypoints[idx + 1]["x_mm"])
            ny = float(waypoints[idx + 1]["y_mm"])
            yaw = math.degrees(math.atan2(ny - y, nx - x))
        elif len(waypoints) >= 2:
            px = float(waypoints[idx - 1]["x_mm"])
            py = float(waypoints[idx - 1]["y_mm"])
            yaw = math.degrees(math.atan2(y - py, x - px))
        else:
            yaw = 0.0
        payload = make_robot_pose_payload(
            robot_id="R001",
            task_id=pose_task_id,
            waypoint_index=int(wp.get("waypoint_index", idx)),
            x_mm=x,
            y_mm=y,
            yaw_deg=yaw,
            ts=ts,
        )
        messages.append(
            {
                "message_type": "robot_pose",
                "topic": robot_pose_topic(group_id),
                "payload": payload,
            }
        )
    return messages


def _first_astar_task_and_waypoints(repo_root: Path) -> tuple[str, list[dict[str, Any]]]:
    route_csv = repo_root / "Output_Data" / "process_route_astar.csv"
    paths_final_path = repo_root / "Output_Data" / "logs" / "paths_final.json"
    if not route_csv.exists() or not paths_final_path.exists():
        return "", []
    with route_csv.open("r", encoding="utf-8", newline="") as fh:
        rows = list(csv.DictReader(fh))
    if not rows:
        return "", []
    task_id = str(rows[0]["task_id"])
    paths_doc = json.loads(paths_final_path.read_text(encoding="utf-8"))
    for path in paths_doc.get("paths", []):
        if str(path.get("task_id")) == task_id:
            return task_id, list(path.get("waypoints", []))
    return task_id, []


def _wait_stats_settled(
    broker: "EmbeddedBroker",
    subscriber: "MqttClient",
    publisher: "MqttClient",
    expected_count: int,
    timeout: float = 5.0,
) -> None:
    """
    订阅端收齐 expected_count 条后，broker 线程里的 publish_forwarded 计数可能还没 +1
    （broker 先 conn.send 把报文发给订阅端，回调先到、计数后到）。
    采样统计前短暂等待三个统计量都追平，避免偶发的 25/26 竞态；
    只等到超时为止，不修改任何消息或统计口径。
    """
    deadline = time.time() + float(timeout)
    while time.time() < deadline:
        bs = broker.stats()
        ss = subscriber.stats()
        ps = publisher.stats()
        if (
            int(bs.get("publish_forwarded", 0)) >= expected_count
            and int(bs.get("publish_received", 0)) >= expected_count
            and int(bs.get("puback_sent", 0)) >= expected_count
            and int(ss.get("received_count", 0)) >= expected_count
            and int(ps.get("published_ok", 0)) >= expected_count
        ):
            return
        time.sleep(0.002)


def run_embedded_session(
    factory_data: dict[str, Any],
    repo_root: Path,
    output_path: Path | None = None,
    write_output: bool = True,
    group_id: str = DEFAULT_GROUP_ID,
    qos: int = DEFAULT_QOS,
) -> dict[str, Any]:
    """执行一次真实的内嵌 broker 会话并返回 mqtt_session 审计字典。"""
    t_session = time.perf_counter()
    generated_at = utc_now_iso()
    project = factory_data.get("project", {})
    run_id = "mqtt-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:6]
    messages = build_selftest_messages(factory_data, repo_root, group_id=group_id)
    expected_count = len(messages)

    broker = EmbeddedBroker(host="127.0.0.1", port=0)
    subscriber = MqttClient(
        client_id=f"c3-{group_id}-subscriber-{run_id[-6:]}",
        host="127.0.0.1",
        port=0,
        qos=qos,
    )
    publisher = MqttClient(
        client_id=f"c3-{group_id}-publisher-{run_id[-6:]}",
        host="127.0.0.1",
        port=0,
        qos=qos,
    )
    publish_records: list[dict[str, Any]] = []
    subscribe_info: dict[str, Any] = {}
    broker_stats_before_stop: dict[str, Any] = {}
    subscriber_stats_before_stop: dict[str, Any] = {}
    publisher_stats_before_stop: dict[str, Any] = {}
    wait_ok = False
    message_duration_s = 0.0
    error_text = ""

    try:
        broker.start()
        broker_port = broker.port
        subscriber.port = broker_port
        publisher.port = broker_port
        subscriber.start(timeout=5.0)
        publisher.start(timeout=5.0)
        subscribe_info = subscriber.subscribe(f"{topic_prefix(group_id)}/#", qos=qos, timeout=5.0)
        t_pub0 = time.perf_counter()
        for msg in messages:
            rec = publisher.publish_json(msg["topic"], msg["payload"], qos=qos)
            rec["message_type"] = msg["message_type"]
            publish_records.append(rec)
        t_pub1 = time.perf_counter()
        wait_ok = subscriber.wait_for_count(expected_count, timeout=15.0)
        message_duration_s = time.perf_counter() - t_pub0
        _ = t_pub1
        if wait_ok:
            _wait_stats_settled(broker, subscriber, publisher, expected_count)
        broker_stats_before_stop = broker.stats()
        subscriber_stats_before_stop = subscriber.stats()
        publisher_stats_before_stop = publisher.stats()
    except Exception as exc:
        error_text = f"{type(exc).__name__}: {exc}"
    finally:
        try:
            publisher.stop()
        except Exception:
            pass
        try:
            subscriber.stop()
        except Exception:
            pass
        try:
            broker.stop()
        except Exception:
            pass

    received = list(subscriber.messages)
    total_duration_s = time.perf_counter() - t_session

    pub_count = sum(1 for r in publish_records if r.get("published"))
    recv_count = len(received)
    lost_count = max(0, pub_count - recv_count)

    published_counter = Counter((r["topic"], r["payload_sha256"]) for r in publish_records if r.get("published"))
    received_counter = Counter((r["topic"], r["payload_sha256"]) for r in received)
    missing = published_counter - received_counter
    unexpected = received_counter - published_counter
    missing_count = sum(missing.values())
    unexpected_count = sum(unexpected.values())
    duplicate_count = sum(v - 1 for v in received_counter.values() if v > 1)
    payload_mismatch_count = missing_count + unexpected_count
    integrity_ok = missing_count == 0 and unexpected_count == 0 and duplicate_count == 0

    sensor_pub = [r for r in publish_records if r.get("message_type") == "sensor"]
    pose_pub = [r for r in publish_records if r.get("message_type") == "robot_pose"]
    sensor_recv = [r for r in received if "/sensor/" in r["topic"]]
    pose_recv = [r for r in received if r["topic"] == robot_pose_topic(group_id)]
    topics_sorted = sorted({r["topic"] for r in publish_records})
    # 用 [{"topic": ..., "count": ...}] 而不是以 topic 字符串作 JSON key，保证所有 JSON key 都是 lower_snake_case
    topic_counts = [
        {"topic": topic, "count": count}
        for topic, count in sorted(Counter(r["topic"] for r in publish_records).items())
    ]

    # 传感器 topic 覆盖 7 机 × 3 类
    sensors = sorted(factory_data.get("sensors", []), key=lambda s: str(s["sensor_id"]))
    expected_sensor_topics = {
        sensor_topic(group_id, str(s["machine_id"]), str(s["type"])) for s in sensors
    }
    published_sensor_topics = {r["topic"] for r in sensor_pub}
    sensor_topics_ok = (
        len(sensors) == 21
        and len(expected_sensor_topics) == 21
        and published_sensor_topics == expected_sensor_topics
        and len(sensor_pub) == 21
    )

    # 传感器载荷字段 / 阈值状态校验
    sensor_by_id = {str(s["sensor_id"]): s for s in sensors}
    sensor_payload_ok = 0
    for r in sensor_recv:
        p = r.get("payload") or {}
        sid = str(p.get("sensor_id", ""))
        s = sensor_by_id.get(sid)
        if not isinstance(p, dict) or s is None:
            continue
        required = {"machine_id", "sensor_id", "type", "value", "unit", "status", "ts", "version"}
        expected_status = factory_rules.classify_reading(str(p.get("type", "")), p.get("value"))
        if (
            required.issubset(p.keys())
            and str(p.get("machine_id")) == str(s["machine_id"])
            and str(p.get("type")) == str(s["type"])
            and str(p.get("unit")) == str(s["unit"])
            and str(p.get("status")) == expected_status
            and str(p.get("version")) == DEFAULT_VERSION_FIELD
        ):
            sensor_payload_ok += 1

    # 机器人位姿校验：A* 第一道工序路径的全部航点
    pose_task_id, expected_waypoints = _first_astar_task_and_waypoints(repo_root)
    if not expected_waypoints:
        pose_task_id = pose_task_id or "T01"
        expected_waypoints = [
            {"waypoint_index": 0, "x_mm": 1200.0, "y_mm": 1200.0},
            {"waypoint_index": 1, "x_mm": 1200.0, "y_mm": 1360.0},
        ]
    pose_payload_ok = 0
    for r in pose_recv:
        p = r.get("payload") or {}
        required = {"robot_id", "task_id", "waypoint_index", "x_mm", "y_mm", "yaw_deg", "ts", "version"}
        if not isinstance(p, dict) or not required.issubset(p.keys()):
            continue
        if str(p.get("task_id")) != pose_task_id or str(p.get("version")) != DEFAULT_VERSION_FIELD:
            continue
        try:
            idx = int(p["waypoint_index"])
            if 0 <= idx < len(expected_waypoints):
                ew = expected_waypoints[idx]
                if (
                    abs(float(p["x_mm"]) - float(ew["x_mm"])) <= 1e-6
                    and abs(float(p["y_mm"]) - float(ew["y_mm"])) <= 1e-6
                    and math.isfinite(float(p["yaw_deg"]))
                ):
                    pose_payload_ok += 1
        except Exception:
            continue

    all_pub_qos1 = bool(publish_records) and all(int(r["qos"]) == 1 for r in publish_records)
    all_recv_qos1 = bool(received) and all(int(r["qos"]) == 1 for r in received)
    broker_port = int(broker_stats_before_stop.get("bind_port", 0) or 0)
    broker_port_ok = (
        broker_port > 0
        and broker_port == int(publisher.port)
        and broker_port == int(subscriber.port)
    )
    allowed_topics = expected_sensor_topics | {robot_pose_topic(group_id)}
    unexpected_topics = sorted(t for t in topics_sorted if t not in allowed_topics)
    received_payloads_are_dict = bool(received) and all(isinstance(r.get("payload"), dict) for r in received)
    snake_case_keys_ok = received_payloads_are_dict and all(
        KEY_PATTERN.match(k) for r in received for k in (r.get("payload") or {}).keys()
    )
    version_field_ok = received_payloads_are_dict and all(
        str((r.get("payload") or {}).get("version")) == DEFAULT_VERSION_FIELD for r in received
    )

    # --- 检查项 ---
    checks: list[dict[str, Any]] = []

    def add_check(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    add_check(
        "session_completed_without_error",
        error_text == "" and wait_ok,
        f"error='{error_text}', wait_for_expected_messages={wait_ok}",
    )
    add_check(
        "broker_mode_embedded_and_localhost_only",
        broker_stats_before_stop.get("bind_host") == "127.0.0.1"
        and int(broker_stats_before_stop.get("bind_port", 0)) > 0
        and "external" not in str(broker_stats_before_stop.get("bind_host", ""))
        and "cloud" not in str(broker_stats_before_stop.get("bind_host", "")),
        f"broker_mode=embedded, host={broker_stats_before_stop.get('bind_host')}, port={broker_stats_before_stop.get('bind_port')}, protocol={broker_stats_before_stop.get('protocol')}",
    )
    add_check(
        "real_tcp_broker_connections_2_clients",
        int(broker_stats_before_stop.get("connect_packets", 0)) >= 2
        and int(broker_stats_before_stop.get("client_connections", 0)) >= 2
        and int(broker_stats_before_stop.get("protocol_errors", 0)) == 0
        and int(subscriber_stats_before_stop.get("connect_count", 0)) >= 1
        and int(publisher_stats_before_stop.get("connect_count", 0)) >= 1,
        f"connect_packets={broker_stats_before_stop.get('connect_packets')}, "
        f"client_connections={broker_stats_before_stop.get('client_connections')}, "
        f"protocol_errors={broker_stats_before_stop.get('protocol_errors')}, "
        f"subscriber_connect={subscriber_stats_before_stop.get('connect_count')}, "
        f"publisher_connect={publisher_stats_before_stop.get('connect_count')}",
    )
    add_check(
        "subscriber_wildcard_subscription_granted_qos1",
        int(broker_stats_before_stop.get("subscribe_packets", 0)) >= 1
        and int(broker_stats_before_stop.get("subscriptions_granted", 0)) >= 1
        and list(subscribe_info.get("granted_qos", [])) == [qos]
        and str(subscribe_info.get("topic_filter", "")) == f"{topic_prefix(group_id)}/#",
        f"topic_filter={subscribe_info.get('topic_filter')}, requested_qos={subscribe_info.get('requested_qos')}, "
        f"granted_qos={subscribe_info.get('granted_qos')}, subscribe_packets={broker_stats_before_stop.get('subscribe_packets')}",
    )
    add_check(
        "sensor_topics_cover_21_sensors_7_machines_3_types",
        sensor_topics_ok,
        f"sensor_messages={len(sensor_pub)}/21, unique_sensor_topics={len(published_sensor_topics)}/21, "
        f"expected_sensor_topics={len(expected_sensor_topics)}/21",
    )
    add_check(
        "robot_pose_messages_published_along_astar_first_task",
        len(pose_pub) == len(expected_waypoints)
        and len(pose_pub) >= 2
        and pose_task_id != ""
        and all(str((r.get("payload") or {}).get("task_id")) == pose_task_id for r in pose_pub),
        f"task_id={pose_task_id}, pose_messages={len(pose_pub)}/{len(expected_waypoints)}, "
        f"waypoint_indices={[int((r.get('payload') or {}).get('waypoint_index', -1)) for r in pose_pub]}",
    )
    add_check(
        "pub_count_equals_expected_messages",
        pub_count == expected_count and len(publish_records) == expected_count and publisher_stats_before_stop.get("published_ok") == expected_count,
        f"expected={expected_count} (sensor 21 + robot_pose {len(expected_waypoints)}), pub_count={pub_count}, "
        f"publisher_published_ok={publisher_stats_before_stop.get('published_ok')}",
    )
    add_check(
        "pub_count_equals_recv_count_and_lost_zero",
        pub_count == recv_count and lost_count == 0 and subscriber_stats_before_stop.get("received_count") == recv_count,
        f"pub_count={pub_count}, recv_count={recv_count}, lost_count={lost_count}, "
        f"subscriber_received={subscriber_stats_before_stop.get('received_count')}",
    )
    add_check(
        "broker_inbound_publish_equals_pub_count",
        int(broker_stats_before_stop.get("publish_received", -1)) == pub_count,
        f"broker.publish_received={broker_stats_before_stop.get('publish_received')}, pub_count={pub_count}",
    )
    add_check(
        "broker_forwarded_equals_recv_count_single_subscriber",
        int(broker_stats_before_stop.get("publish_forwarded", -1)) == recv_count
        and int(broker_stats_before_stop.get("puback_sent", -1)) == pub_count,
        f"broker.publish_forwarded={broker_stats_before_stop.get('publish_forwarded')}, recv_count={recv_count}, "
        f"broker.puback_sent={broker_stats_before_stop.get('puback_sent')}",
    )
    add_check(
        "payload_roundtrip_integrity_no_missing_unexpected_duplicates",
        integrity_ok and missing_count == 0 and unexpected_count == 0 and duplicate_count == 0,
        f"missing={missing_count}, unexpected={unexpected_count}, duplicates={duplicate_count}, payload_mismatch={payload_mismatch_count}",
    )
    add_check(
        "qos1_used_for_all_published_and_received_messages",
        qos == 1 and all_pub_qos1 and all_recv_qos1,
        f"session_qos={qos}, all_pub_qos1={all_pub_qos1}, all_recv_qos1={all_recv_qos1}",
    )
    add_check(
        "sensor_payloads_match_factory_rules",
        len(sensor_recv) == len(sensors) and sensor_payload_ok == len(sensors),
        f"sensor_payloads_valid={sensor_payload_ok}/{len(sensors)} "
        f"(fields + unit + status=classify_reading + version=v1)",
    )
    add_check(
        "robot_pose_payloads_match_astar_first_task_waypoints",
        len(pose_recv) == len(expected_waypoints) and pose_payload_ok == len(expected_waypoints),
        f"robot_pose_payloads_valid={pose_payload_ok}/{len(expected_waypoints)} task_id={pose_task_id}",
    )
    add_check(
        "topic_prefix_and_snake_case_json_keys",
        all(t.startswith(f"{topic_prefix(group_id)}/") for t in topics_sorted)
        and unexpected_topics == []
        and snake_case_keys_ok
        and version_field_ok,
        f"topic_prefix={topic_prefix(group_id)}, unique_topics={len(topics_sorted)}, "
        f"unexpected_topics={unexpected_topics}, snake_case_keys_ok={snake_case_keys_ok}, "
        f"version_field_ok={version_field_ok} (version={DEFAULT_VERSION_FIELD})",
    )
    add_check(
        "session_duration_measured_and_session_json_metrics_ready",
        message_duration_s >= 0.0 and total_duration_s > 0.0 and broker_port_ok,
        f"message_duration_s={message_duration_s:.4f}, total_duration_s={total_duration_s:.4f}, "
        f"broker_port={broker_stats_before_stop.get('bind_port')}",
    )

    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    overall = "PASS" if not failures else "FAIL"
    evidence_valid = bool(
        overall == "PASS"
        and broker_stats_before_stop.get("bind_host") == "127.0.0.1"
        and broker_port > 0
        and int(broker_stats_before_stop.get("protocol_errors", 1)) == 0
        and pub_count == recv_count
    )

    # 消息日志（含完整 payload，作为逐条送达证据）
    received_by_key = {(r["topic"], r["payload_sha256"]): r for r in received}
    message_log: list[dict[str, Any]] = []
    for seq, rec in enumerate(publish_records, start=1):
        key = (rec["topic"], rec["payload_sha256"])
        matched = received_by_key.get(key)
        message_log.append(
            {
                "seq": seq,
                "message_type": rec.get("message_type", ""),
                "topic": rec["topic"],
                "qos": int(rec["qos"]),
                "payload_bytes": int(rec["payload_bytes"]),
                "payload_sha256": rec["payload_sha256"],
                "published_ok": bool(rec["published"]),
                "received_ok": matched is not None,
                "received_qos": int(matched["qos"]) if matched is not None else None,
                "payload": rec["payload"],
            }
        )

    samples = {
        "sensor_message": next((m for m in message_log if m["message_type"] == "sensor"), None),
        "robot_pose_message": next((m for m in message_log if m["message_type"] == "robot_pose"), None),
    }

    data_path = repo_root / "Output_Data" / "factory_data.json"
    data_bytes = data_path.read_bytes() if data_path.exists() else b""
    session_doc: dict[str, Any] = {
        "schema_version": MQTT_SCHEMA_VERSION,
        "artifact": "mqtt_session",
        "generated_at": generated_at,
        "ts": generated_at,
        "author_role": "P4/R4",
        "group_name": str(project.get("group_name", "")),
        "project_object": str(project.get("object", "")),
        "run_id": run_id,
        "broker_mode": "embedded",
        "host": "127.0.0.1",
        "port": broker_port,
        "qos": int(qos),
        "topic_prefix": topic_prefix(group_id),
        "duration_s": round(float(total_duration_s), 4),
        "mission_duration_s": round(float(total_duration_s), 4),
        "message_duration_s": round(float(message_duration_s), 4),
        "pub_count": int(pub_count),
        "recv_count": int(recv_count),
        "lost_count": int(lost_count),
        "duplicate_count": int(duplicate_count),
        "payload_mismatch_count": int(payload_mismatch_count),
        "sensor_rows": int(len(sensor_pub)),
        "sensor_message_count": int(len(sensor_pub)),
        "robot_pose_message_count": int(len(pose_pub)),
        "alarm_events": 0,
        "alarm_event_count": 0,
        "reroute_events": 0,
        "reroute_event_count": 0,
        "expected_message_count": int(expected_count),
        "unique_topic_count": len(topics_sorted),
        "topics": topics_sorted,
        "topic_counts": topic_counts,
        "evidence_valid": evidence_valid,
        "note": "real embedded MQTT 3.1.1 TCP broker on 127.0.0.1 + paho-mqtt publisher/subscriber; not a GUI replay",
        "source": {
            "factory_data": "Output_Data/factory_data.json",
            "factory_data_sha256": hashlib.sha256(data_bytes).hexdigest() if data_bytes else None,
            "route_csv": "Output_Data/process_route_astar.csv",
            "paths_final": "Output_Data/logs/paths_final.json",
        },
        "broker": {
            **broker_stats_before_stop,
            "implementation": EMBEDDED_BROKER_DESCRIPTION,
            "paho_version": PAHO_VERSION,
            "listen_scope": "localhost_only_127.0.0.1",
        },
        "publisher": {
            **publisher_stats_before_stop,
            "client_id": publisher.client_id,
            "connect_reason": publisher.connect_reason,
        },
        "subscriber": {
            **subscriber_stats_before_stop,
            "client_id": subscriber.client_id,
            "topic_filter": str(subscribe_info.get("topic_filter", f"{topic_prefix(group_id)}/#")),
            "requested_qos": int(subscribe_info.get("requested_qos", qos) or qos),
            "granted_qos": list(subscribe_info.get("granted_qos", [])),
            "unique_topics_received": len({r["topic"] for r in received}),
        },
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": overall,
        "message_log": message_log,
        "samples": samples,
    }

    if write_output and output_path is not None:
        output_path = Path(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(session_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return session_doc


# ---------------------------------------------------------------------------
# 通用任务会话（T8 告警/重规划/位姿/传感器全量消息走同一个真实内嵌 broker）
# ---------------------------------------------------------------------------


def run_message_session(
    messages: list[dict[str, Any]],
    repo_root: Path,
    output_path: Path | None = None,
    write_output: bool = True,
    group_id: str = DEFAULT_GROUP_ID,
    qos: int = DEFAULT_QOS,
    session_kind: str = "mission_t8",
    factory_data: dict[str, Any] | None = None,
    robot_pose_expected: int | None = None,
    alarm_events_expected: int = 0,
    alarm_messages_expected: int | None = None,
    reroute_events_expected: int = 0,
    reroute_messages_expected: int | None = None,
    extra_meta: dict[str, Any] | None = None,
    extra_sources: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """
    把一组已构造好的消息（传感器/位姿/告警/重规划）通过真实内嵌 MQTT 3.1.1 broker 发布并订阅核对。
    与 T7 自测会话（run_embedded_session）共用同一套 broker/客户端与消息日志格式；
    区别：消息数量与构成由调用方决定，并额外校验告警/重规划消息与事件计数（T8 任务会话使用）。
    """
    t_session = time.perf_counter()
    generated_at = utc_now_iso()
    run_id = f"{session_kind}-" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:6]
    expected_count = len(messages)
    if robot_pose_expected is None:
        robot_pose_expected = sum(1 for m in messages if m.get("message_type") == "robot_pose")
    if alarm_messages_expected is None:
        alarm_messages_expected = sum(1 for m in messages if m.get("message_type") == "alarm")
    if reroute_messages_expected is None:
        reroute_messages_expected = sum(1 for m in messages if m.get("message_type") == "reroute")
    sensor_expected = sum(1 for m in messages if m.get("message_type") == "sensor")
    expected_type_counts = {
        "sensor": sensor_expected,
        "robot_pose": int(robot_pose_expected),
        "alarm": int(alarm_messages_expected),
        "reroute": int(reroute_messages_expected),
    }

    broker = EmbeddedBroker(host="127.0.0.1", port=0)
    subscriber = MqttClient(
        client_id=f"c3-{group_id}-subscriber-{run_id[-6:]}",
        host="127.0.0.1",
        port=0,
        qos=qos,
    )
    publisher = MqttClient(
        client_id=f"c3-{group_id}-publisher-{run_id[-6:]}",
        host="127.0.0.1",
        port=0,
        qos=qos,
    )
    publish_records: list[dict[str, Any]] = []
    subscribe_info: dict[str, Any] = {}
    broker_stats_before_stop: dict[str, Any] = {}
    subscriber_stats_before_stop: dict[str, Any] = {}
    publisher_stats_before_stop: dict[str, Any] = {}
    wait_ok = False
    message_duration_s = 0.0
    error_text = ""

    try:
        broker.start()
        broker_port = broker.port
        subscriber.port = broker_port
        publisher.port = broker_port
        subscriber.start(timeout=5.0)
        publisher.start(timeout=5.0)
        subscribe_info = subscriber.subscribe(f"{topic_prefix(group_id)}/#", qos=qos, timeout=5.0)
        t_pub0 = time.perf_counter()
        for msg in messages:
            rec = publisher.publish_json(msg["topic"], msg["payload"], qos=qos)
            rec["message_type"] = msg.get("message_type", "")
            publish_records.append(rec)
        wait_ok = subscriber.wait_for_count(expected_count, timeout=30.0)
        message_duration_s = time.perf_counter() - t_pub0
        if wait_ok:
            _wait_stats_settled(broker, subscriber, publisher, expected_count)
        broker_stats_before_stop = broker.stats()
        subscriber_stats_before_stop = subscriber.stats()
        publisher_stats_before_stop = publisher.stats()
    except Exception as exc:
        error_text = f"{type(exc).__name__}: {exc}"
    finally:
        try:
            publisher.stop()
        except Exception:
            pass
        try:
            subscriber.stop()
        except Exception:
            pass
        try:
            broker.stop()
        except Exception:
            pass

    received = list(subscriber.messages)
    total_duration_s = time.perf_counter() - t_session

    pub_count = sum(1 for r in publish_records if r.get("published"))
    recv_count = len(received)
    lost_count = max(0, pub_count - recv_count)

    published_counter = Counter((r["topic"], r["payload_sha256"]) for r in publish_records if r.get("published"))
    received_counter = Counter((r["topic"], r["payload_sha256"]) for r in received)
    missing = published_counter - received_counter
    unexpected = received_counter - published_counter
    missing_count = sum(missing.values())
    unexpected_count = sum(unexpected.values())
    duplicate_count = sum(v - 1 for v in received_counter.values() if v > 1)
    payload_mismatch_count = missing_count + unexpected_count
    integrity_ok = missing_count == 0 and unexpected_count == 0 and duplicate_count == 0

    published_type_counts = Counter(r.get("message_type", "") for r in publish_records if r.get("published"))
    type_by_key: dict[tuple[str, str], str] = {}
    for m in messages:
        raw = json.dumps(m["payload"], ensure_ascii=False, sort_keys=True, separators=(",", ":")).encode("utf-8")
        type_by_key[(m["topic"], hashlib.sha256(raw).hexdigest())] = str(m.get("message_type", ""))
    received_type_counts: Counter[str] = Counter()
    for key, cnt in received_counter.items():
        received_type_counts[type_by_key.get(key, "")] += cnt
    type_counts_ok = all(
        published_type_counts.get(k, 0) == v and received_type_counts.get(k, 0) == v
        for k, v in expected_type_counts.items()
    ) and sum(expected_type_counts.values()) == expected_count

    topics_sorted = sorted({r["topic"] for r in publish_records})
    topic_counts = [
        {"topic": topic, "count": count}
        for topic, count in sorted(Counter(r["topic"] for r in publish_records).items())
    ]

    sensors = sorted((factory_data or {}).get("sensors", []), key=lambda s: str(s["sensor_id"]))
    sensor_pub = [r for r in publish_records if r.get("message_type") == "sensor"]
    sensor_recv = [r for r in received if "/sensor/" in r["topic"]]
    expected_sensor_topics = {
        sensor_topic(group_id, str(s["machine_id"]), str(s["type"])) for s in sensors
    }
    published_sensor_topics = {r["topic"] for r in sensor_pub}
    if sensors:
        sensor_topics_ok = (
            len(sensors) == 21
            and len(expected_sensor_topics) == 21
            and published_sensor_topics == expected_sensor_topics
            and len(sensor_pub) == sensor_expected
        )
        sensor_topics_detail = (
            f"sensor_messages={len(sensor_pub)}/{sensor_expected}, unique_sensor_topics={len(published_sensor_topics)}/21, "
            f"expected_sensor_topics={len(expected_sensor_topics)}/21"
        )
    else:
        sensor_topics_ok = sensor_expected == 0
        sensor_topics_detail = "factory_data not supplied; no sensor messages expected"

    # 告警消息校验
    alarm_topic_name = alarm_topic(group_id)
    alarm_recv = [r for r in received if r["topic"] == alarm_topic_name]
    alarm_required = {"event_type", "machine_id", "sensor_id", "level", "value", "threshold", "ts", "version"}
    alarm_payload_ok = 0
    for r in alarm_recv:
        p = r.get("payload") or {}
        if (
            isinstance(p, dict)
            and alarm_required.issubset(p.keys())
            and str(p.get("event_type", "")) != ""
            and str(p.get("level", "")) == "ALARM"
            and str(p.get("version", "")) == DEFAULT_VERSION_FIELD
        ):
            alarm_payload_ok += 1
    alarm_messages_ok = (
        len(alarm_recv) == int(alarm_messages_expected)
        and alarm_payload_ok == int(alarm_messages_expected)
        and len(alarm_recv) == sum(1 for r in publish_records if r.get("message_type") == "alarm")
    )

    # 重规划消息校验：revision 严格递增（同一会话内）
    reroute_topic_name = reroute_topic(group_id)
    reroute_recv = [r for r in received if r["topic"] == reroute_topic_name]
    reroute_required = {
        "event_type", "reroute_id", "revision", "trigger_machine", "trigger_reason",
        "hot_zone", "affected_tasks", "ts", "version",
    }
    reroute_payload_ok = 0
    reroute_revisions: list[int] = []
    for r in reroute_recv:
        p = r.get("payload") or {}
        if (
            isinstance(p, dict)
            and reroute_required.issubset(p.keys())
            and str(p.get("event_type", "")) == "reroute"
            and isinstance(p.get("hot_zone"), dict)
            and isinstance(p.get("affected_tasks"), list)
            and str(p.get("version", "")) == DEFAULT_VERSION_FIELD
        ):
            reroute_payload_ok += 1
            try:
                reroute_revisions.append(int(p.get("revision")))
            except Exception:
                reroute_revisions.append(-1)
    reroute_revisions_ok = all(
        reroute_revisions[i] < reroute_revisions[i + 1] for i in range(len(reroute_revisions) - 1)
    )
    reroute_messages_ok = (
        len(reroute_recv) == int(reroute_messages_expected)
        and reroute_payload_ok == int(reroute_messages_expected)
        and reroute_revisions_ok
        and len(reroute_recv) == sum(1 for r in publish_records if r.get("message_type") == "reroute")
    )

    # 位姿消息校验
    pose_topic_name = robot_pose_topic(group_id)
    pose_recv = [r for r in received if r["topic"] == pose_topic_name]
    pose_required = {"robot_id", "task_id", "waypoint_index", "x_mm", "y_mm", "yaw_deg", "ts", "version"}
    pose_payload_ok = 0
    for r in pose_recv:
        p = r.get("payload") or {}
        try:
            if (
                isinstance(p, dict)
                and pose_required.issubset(p.keys())
                and math.isfinite(float(p["x_mm"]))
                and math.isfinite(float(p["y_mm"]))
                and math.isfinite(float(p["yaw_deg"]))
                and str(p.get("version", "")) == DEFAULT_VERSION_FIELD
            ):
                pose_payload_ok += 1
        except Exception:
            continue
    pose_messages_ok = len(pose_recv) == int(robot_pose_expected) and pose_payload_ok == int(robot_pose_expected)

    all_pub_qos1 = bool(publish_records) and all(int(r["qos"]) == 1 for r in publish_records)
    all_recv_qos1 = bool(received) and all(int(r["qos"]) == 1 for r in received)
    broker_port = int(broker_stats_before_stop.get("bind_port", 0) or 0)
    broker_port_ok = (
        broker_port > 0
        and broker_port == int(publisher.port)
        and broker_port == int(subscriber.port)
    )
    received_payloads_are_dict = bool(received) and all(isinstance(r.get("payload"), dict) for r in received)
    snake_case_keys_ok = received_payloads_are_dict and all(
        KEY_PATTERN.match(k) for r in received for k in (r.get("payload") or {}).keys()
    )
    version_field_ok = received_payloads_are_dict and all(
        str((r.get("payload") or {}).get("version")) == DEFAULT_VERSION_FIELD for r in received
    )

    checks: list[dict[str, Any]] = []

    def add_check(check_id: str, passed: bool, detail: str = "") -> None:
        checks.append({"check_id": check_id, "passed": bool(passed), "detail": detail})

    add_check(
        "session_completed_without_error",
        error_text == "" and wait_ok,
        f"error='{error_text}', wait_for_expected_messages={wait_ok}",
    )
    add_check(
        "broker_mode_embedded_and_localhost_only",
        broker_stats_before_stop.get("bind_host") == "127.0.0.1"
        and int(broker_stats_before_stop.get("bind_port", 0)) > 0
        and "external" not in str(broker_stats_before_stop.get("bind_host", ""))
        and "cloud" not in str(broker_stats_before_stop.get("bind_host", "")),
        f"broker_mode=embedded, host={broker_stats_before_stop.get('bind_host')}, "
        f"port={broker_stats_before_stop.get('bind_port')}, protocol={broker_stats_before_stop.get('protocol')}",
    )
    add_check(
        "real_tcp_broker_connections_2_clients",
        int(broker_stats_before_stop.get("connect_packets", 0)) >= 2
        and int(broker_stats_before_stop.get("client_connections", 0)) >= 2
        and int(broker_stats_before_stop.get("protocol_errors", 0)) == 0
        and int(subscriber_stats_before_stop.get("connect_count", 0)) >= 1
        and int(publisher_stats_before_stop.get("connect_count", 0)) >= 1,
        f"connect_packets={broker_stats_before_stop.get('connect_packets')}, "
        f"client_connections={broker_stats_before_stop.get('client_connections')}, "
        f"protocol_errors={broker_stats_before_stop.get('protocol_errors')}",
    )
    add_check(
        "subscriber_wildcard_subscription_granted_qos1",
        int(broker_stats_before_stop.get("subscribe_packets", 0)) >= 1
        and int(broker_stats_before_stop.get("subscriptions_granted", 0)) >= 1
        and list(subscribe_info.get("granted_qos", [])) == [qos]
        and str(subscribe_info.get("topic_filter", "")) == f"{topic_prefix(group_id)}/#",
        f"topic_filter={subscribe_info.get('topic_filter')}, requested_qos={subscribe_info.get('requested_qos')}, "
        f"granted_qos={subscribe_info.get('granted_qos')}",
    )
    add_check(
        "pub_count_equals_expected_messages",
        pub_count == expected_count
        and len(publish_records) == expected_count
        and publisher_stats_before_stop.get("published_ok") == expected_count,
        f"expected={expected_count}, pub_count={pub_count}, "
        f"publisher_published_ok={publisher_stats_before_stop.get('published_ok')}",
    )
    add_check(
        "message_type_counts_match_expected",
        type_counts_ok and sum(published_type_counts.values()) == expected_count,
        f"expected={expected_type_counts}, published={dict(published_type_counts)}, received={dict(received_type_counts)}",
    )
    add_check(
        "pub_count_equals_recv_count_and_lost_zero",
        pub_count == recv_count and lost_count == 0 and subscriber_stats_before_stop.get("received_count") == recv_count,
        f"pub_count={pub_count}, recv_count={recv_count}, lost_count={lost_count}, "
        f"subscriber_received={subscriber_stats_before_stop.get('received_count')}",
    )
    add_check(
        "broker_inbound_publish_equals_pub_count",
        int(broker_stats_before_stop.get("publish_received", -1)) == pub_count,
        f"broker.publish_received={broker_stats_before_stop.get('publish_received')}, pub_count={pub_count}",
    )
    add_check(
        "broker_forwarded_equals_recv_count_single_subscriber",
        int(broker_stats_before_stop.get("publish_forwarded", -1)) == recv_count
        and int(broker_stats_before_stop.get("puback_sent", -1)) == pub_count,
        f"broker.publish_forwarded={broker_stats_before_stop.get('publish_forwarded')}, recv_count={recv_count}, "
        f"broker.puback_sent={broker_stats_before_stop.get('puback_sent')}",
    )
    add_check(
        "payload_roundtrip_integrity_no_missing_unexpected_duplicates",
        integrity_ok and missing_count == 0 and unexpected_count == 0 and duplicate_count == 0,
        f"missing={missing_count}, unexpected={unexpected_count}, duplicates={duplicate_count}, "
        f"payload_mismatch={payload_mismatch_count}",
    )
    add_check(
        "qos1_used_for_all_published_and_received_messages",
        qos == 1 and all_pub_qos1 and all_recv_qos1,
        f"session_qos={qos}, all_pub_qos1={all_pub_qos1}, all_recv_qos1={all_recv_qos1}",
    )
    add_check(
        "topic_prefix_and_snake_case_json_keys",
        all(t.startswith(f"{topic_prefix(group_id)}/") for t in topics_sorted)
        and snake_case_keys_ok
        and version_field_ok,
        f"topic_prefix={topic_prefix(group_id)}, unique_topics={len(topics_sorted)}, "
        f"snake_case_keys_ok={snake_case_keys_ok}, version_field_ok={version_field_ok}",
    )
    add_check(
        "session_duration_measured_and_session_json_metrics_ready",
        message_duration_s >= 0.0 and total_duration_s > 0.0 and broker_port_ok,
        f"message_duration_s={message_duration_s:.4f}, total_duration_s={total_duration_s:.4f}, broker_port={broker_port}",
    )
    add_check("sensor_topics_cover_21_sensors_7_machines_3_types", sensor_topics_ok, sensor_topics_detail)
    add_check(
        "alarm_messages_roundtrip_valid",
        alarm_messages_ok,
        f"alarm_messages_received={len(alarm_recv)}/{alarm_messages_expected}, "
        f"payload_valid={alarm_payload_ok}/{alarm_messages_expected} (level=ALARM, version=v1)",
    )
    add_check(
        "reroute_messages_roundtrip_valid",
        reroute_messages_ok,
        f"reroute_messages_received={len(reroute_recv)}/{reroute_messages_expected}, "
        f"payload_valid={reroute_payload_ok}/{reroute_messages_expected}, revisions={reroute_revisions}",
    )
    add_check(
        "robot_pose_messages_valid",
        pose_messages_ok,
        f"robot_pose_messages={len(pose_recv)}/{robot_pose_expected}, payload_valid={pose_payload_ok}/{robot_pose_expected}",
    )
    add_check(
        "alarm_and_reroute_events_recorded",
        int(alarm_events_expected) > 0
        and int(reroute_events_expected) > 0
        and int(alarm_events_expected) == int(alarm_messages_expected)
        and int(reroute_events_expected) >= int(reroute_messages_expected)
        and len(alarm_recv) == int(alarm_events_expected),
        f"alarm_events={alarm_events_expected} (alarm messages {len(alarm_recv)}), "
        f"reroute_events={reroute_events_expected} (reroute messages {len(reroute_recv)})",
    )

    failures = [c["check_id"] for c in checks if not c["passed"]]
    passed_count = sum(1 for c in checks if c["passed"])
    overall = "PASS" if not failures else "FAIL"
    evidence_valid = bool(
        overall == "PASS"
        and session_kind == "mission_t8"
        and broker_stats_before_stop.get("bind_host") == "127.0.0.1"
        and broker_port > 0
        and int(broker_stats_before_stop.get("protocol_errors", 1)) == 0
        and pub_count == recv_count
        and int(alarm_events_expected) > 0
        and int(reroute_events_expected) > 0
    )

    received_by_key = {(r["topic"], r["payload_sha256"]): r for r in received}
    message_log: list[dict[str, Any]] = []
    for seq, rec in enumerate(publish_records, start=1):
        key = (rec["topic"], rec["payload_sha256"])
        matched = received_by_key.get(key)
        message_log.append(
            {
                "seq": seq,
                "message_type": rec.get("message_type", ""),
                "topic": rec["topic"],
                "qos": int(rec["qos"]),
                "payload_bytes": int(rec["payload_bytes"]),
                "payload_sha256": rec["payload_sha256"],
                "published_ok": bool(rec["published"]),
                "received_ok": matched is not None,
                "received_qos": int(matched["qos"]) if matched is not None else None,
                "payload": rec["payload"],
            }
        )

    samples = {
        "sensor_message": next((m for m in message_log if m["message_type"] == "sensor"), None),
        "robot_pose_message": next((m for m in message_log if m["message_type"] == "robot_pose"), None),
        "alarm_message": next((m for m in message_log if m["message_type"] == "alarm"), None),
        "reroute_message": next((m for m in message_log if m["message_type"] == "reroute"), None),
    }

    project = (factory_data or {}).get("project", {})
    data_path = repo_root / "Output_Data" / "factory_data.json"
    data_bytes = data_path.read_bytes() if data_path.exists() else b""
    source_info: dict[str, Any] = {
        "factory_data": "Output_Data/factory_data.json",
        "factory_data_sha256": hashlib.sha256(data_bytes).hexdigest() if data_bytes else None,
    }
    if extra_sources:
        source_info.update(extra_sources)

    session_doc: dict[str, Any] = {
        "schema_version": MQTT_SCHEMA_VERSION,
        "artifact": "mqtt_session",
        "session_kind": session_kind,
        "generated_at": generated_at,
        "ts": generated_at,
        "author_role": "P4/R4",
        "group_name": str(project.get("group_name", "")),
        "project_object": str(project.get("object", "")),
        "run_id": run_id,
        "broker_mode": "embedded",
        "host": "127.0.0.1",
        "port": broker_port,
        "qos": int(qos),
        "topic_prefix": topic_prefix(group_id),
        "duration_s": round(float(total_duration_s), 4),
        "mission_duration_s": round(float(total_duration_s), 4),
        "message_duration_s": round(float(message_duration_s), 4),
        "pub_count": int(pub_count),
        "recv_count": int(recv_count),
        "lost_count": int(lost_count),
        "duplicate_count": int(duplicate_count),
        "payload_mismatch_count": int(payload_mismatch_count),
        "sensor_rows": int(len(sensor_pub)),
        "sensor_message_count": int(len(sensor_pub)),
        "robot_pose_message_count": int(len(pose_recv)),
        "alarm_events": int(alarm_events_expected),
        "alarm_event_count": int(alarm_events_expected),
        "alarm_message_count": int(len(alarm_recv)),
        "reroute_events": int(reroute_events_expected),
        "reroute_event_count": int(reroute_events_expected),
        "reroute_message_count": int(len(reroute_recv)),
        "expected_message_count": int(expected_count),
        "message_type_counts": [
            {"message_type": k, "count": int(v)} for k, v in sorted(published_type_counts.items())
        ],
        "unique_topic_count": len(topics_sorted),
        "topics": topics_sorted,
        "topic_counts": topic_counts,
        "evidence_valid": evidence_valid,
        "note": "real embedded MQTT 3.1.1 TCP broker on 127.0.0.1 + paho-mqtt publisher/subscriber; not a GUI replay",
        "source": source_info,
        "broker": {
            **broker_stats_before_stop,
            "implementation": EMBEDDED_BROKER_DESCRIPTION,
            "paho_version": PAHO_VERSION,
            "listen_scope": "localhost_only_127.0.0.1",
        },
        "publisher": {
            **publisher_stats_before_stop,
            "client_id": publisher.client_id,
            "connect_reason": publisher.connect_reason,
        },
        "subscriber": {
            **subscriber_stats_before_stop,
            "client_id": subscriber.client_id,
            "topic_filter": str(subscribe_info.get("topic_filter", f"{topic_prefix(group_id)}/#")),
            "requested_qos": int(subscribe_info.get("requested_qos", qos) or qos),
            "granted_qos": list(subscribe_info.get("granted_qos", [])),
            "unique_topics_received": len({r["topic"] for r in received}),
        },
        "checks": checks,
        "check_count": len(checks),
        "passed_count": passed_count,
        "failed_count": len(failures),
        "failures": failures,
        "overall": overall,
        "message_log": message_log,
        "samples": samples,
    }
    if extra_meta:
        for key, value in extra_meta.items():
            if key not in session_doc:
                session_doc[key] = value

    if write_output and output_path is not None:
        output_path = Path(output_path)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(json.dumps(session_doc, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return session_doc


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------


def main(argv: Iterable[str] | None = None) -> int:
    repo_root = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="C3 MQTT 传输与真实会话证据（P4/R4 · T7）")
    parser.add_argument("--mode", choices=["embedded", "external", "null"], default="embedded", help="broker 模式（默认 embedded；external 当前预留未实测）")
    parser.add_argument("--host", default="127.0.0.1", help="external 预留参数（embedded 固定 127.0.0.1）")
    parser.add_argument("--port", type=int, default=0, help="embedded 端口（0=随机空闲端口）")
    parser.add_argument("--group-id", default=DEFAULT_GROUP_ID, help="主题中的 group_id（默认 group5）")
    parser.add_argument("--qos", type=int, default=DEFAULT_QOS, choices=[0, 1], help="QoS（默认 1）")
    parser.add_argument("--data", default=str(repo_root / "Output_Data" / "factory_data.json"), help="输入 factory_data.json")
    parser.add_argument("--output", default=str(repo_root / "Output_Data" / "mqtt_session.json"), help="输出 mqtt_session.json")
    parser.add_argument("--no-write", action="store_true", help="只运行并打印，不写 JSON")
    parser.add_argument("--no-session", action="store_true", help="只打印主题与消息格式示例，不启动会话")
    args = parser.parse_args(list(argv) if argv is not None else None)

    data_path = Path(args.data).expanduser().resolve()
    output_path = Path(args.output).expanduser().resolve()
    factory_data = load_factory_data(data_path)

    if args.no_session:
        print("C3 MQTT 主题 / 消息格式（P4/R4 · T7）")
        print("=" * 68)
        print("topic_prefix :", topic_prefix(args.group_id))
        print("sensor       :", sensor_topic(args.group_id, "{machine_id}", "{sensor_type}"))
        print("robot_pose   :", robot_pose_topic(args.group_id))
        print("alarm        :", alarm_topic(args.group_id))
        print("reroute      :", reroute_topic(args.group_id))
        print("cmd          :", command_topic(args.group_id, "{target}"))
        sensors = sorted(factory_data.get("sensors", []), key=lambda s: str(s["sensor_id"]))
        if sensors:
            sample = make_sensor_payload(sensors[0], _deterministic_sensor_value(str(sensors[0]["type"]), 0))
            print("sensor sample:", json.dumps(sample, ensure_ascii=False, sort_keys=True))
        print("pose sample  :", json.dumps(make_robot_pose_payload("R001", "T01", 0, 1200.0, 1200.0, 90.0), ensure_ascii=False, sort_keys=True))
        return 0

    if args.mode == "null":
        print("null 模式仅用于 GUI 演示，不产生 MQTT 验收证据；T7 验收请使用 embedded 模式。")
        return 2

    if args.mode == "external":
        print("external 模式为可选预留接口，当前版本未启用外部 broker 实测；T7 验收请使用默认 embedded 模式。")
        if not args.no_write:
            print("未写入 mqtt_session.json（external 会话未实际执行，避免伪造 MQTT 证据）。")
        return 2

    session = run_embedded_session(
        factory_data=factory_data,
        repo_root=repo_root,
        output_path=output_path,
        write_output=not args.no_write,
        group_id=args.group_id,
        qos=args.qos,
    )

    print("=" * 72)
    print("C3 MQTT 传输真实会话完成（P4/R4 · mqtt_transport.py · T7）")
    print("=" * 72)
    print(f"输入 factory_data : {data_path}")
    if not args.no_write:
        print(f"输出 mqtt_session : {output_path}")
    print(f"Broker 模式       : {session['broker_mode']}  ({session['host']}:{session['port']}, {session['broker'].get('protocol')}, QoS {session['qos']})")
    print(f"主题前缀          : {session['topic_prefix']}")
    print(f"发布 / 接收       : {session['pub_count']} / {session['recv_count']}  (lost={session['lost_count']}, duplicates={session['duplicate_count']}, mismatch={session['payload_mismatch_count']})")
    print(f"消息构成          : 传感器 {session['sensor_message_count']} + 机器人位姿 {session['robot_pose_message_count']}；唯一主题 {session['unique_topic_count']}")
    print(f"Broker 统计       : inbound={session['broker'].get('publish_received')}, forwarded={session['broker'].get('publish_forwarded')}, "
          f"puback_sent={session['broker'].get('puback_sent')}, connect_packets={session['broker'].get('connect_packets')}, "
          f"protocol_errors={session['broker'].get('protocol_errors')}")
    print(f"会话耗时          : duration_s={session['duration_s']:.4f}, message_duration_s={session['message_duration_s']:.4f}")
    print("-" * 72)
    for check in session["checks"]:
        mark = "PASS" if check["passed"] else "FAIL"
        print(f"  [{mark}] {check['check_id']}: {check['detail']}")
    print("-" * 72)
    print(f"检查结果          : {session['passed_count']}/{session['check_count']} passed, {session['failed_count']} failed")
    print(f"OVERALL           : {session['overall']}")
    print("=" * 72)

    if not args.no_write and output_path.exists():
        back = json.loads(output_path.read_text(encoding="utf-8"))
        print(f"mqtt_session 回读 : readable=True, overall={back.get('overall')}, pub_count={back.get('pub_count')}, recv_count={back.get('recv_count')}")
    return 0 if session["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
