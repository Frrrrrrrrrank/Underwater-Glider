"""CLI 的本机快照、Pi/Jetson 的有线摘要。两种入口均没有设备写接口。

链路分层
--------
- ``source_link``：台站到直接上游（CLI 回环 HTTP 或艇端 TCP）是否在收数据。
- ``status``：上游报告的设备链路。CLI 模式取 CLI 自己的设备状态，因此
  “CLI 在线但板端断开”与“CLI 本身不可达”会以不同的组合出现。
- 传感器停更由各样本的 ``age_ms/fresh`` 表达，链路仍为 connected。

断链时保留最后一帧的值供诊断，但 StateStore 会把它们全部标为不新鲜，
且年龄继续从原接收时刻增长；重连后只有新收到的帧能刷新。
"""
from __future__ import annotations

import http.client
import ipaddress
import json
import math
import os
import socket
import threading
import time
import uuid

from .models import LinkStatus, utc_now_iso
from .session_recorder import disabled_recording_snapshot

MAX_FRAME = 256 * 1024
ORIGINS = {"live", "sim", "bag", "fixture"}
LINK_STATUSES = {status.value for status in LinkStatus}
HEARTBEAT_TIMEOUT_S = 1.0


class FrameRejected(ValueError):
    """单帧内容无效：丢弃该帧并计数，不断开连接、不刷新心跳。"""


def _reject_constant(name):
    # 标准 JSON 没有 NaN/Infinity；放行会让 REST/WS 序列化失败。
    raise FrameRejected(f"非标准 JSON 数值 {name}")


def strict_json(raw):
    def finite_number(text):
        value = float(text)
        if not math.isfinite(value):
            raise FrameRejected("数值超出有限范围")
        return value
    try:
        return json.loads(raw, parse_constant=_reject_constant, parse_float=finite_number)
    except FrameRejected:
        raise
    except (ValueError, RecursionError) as exc:
        raise FrameRejected(f"JSON 无法解析：{exc}") from None


def read_cli_snapshot(port: int) -> dict:
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=0.8)
    try:
        connection.request("GET", "/snapshot")
        response = connection.getresponse()
        if response.status != 200:
            raise ValueError(f"CLI 快照 HTTP {response.status}")
        body = response.read(MAX_FRAME + 1)
        if len(body) > MAX_FRAME:
            raise ValueError("CLI 快照超长")
        payload = strict_json(body)
        if not isinstance(payload, dict) or payload.get("schema_version") != 1:
            raise ValueError("CLI 快照版本不匹配")
        return payload
    finally:
        connection.close()


def check_samples(samples):
    if not isinstance(samples, dict):
        raise FrameRejected("遥测列表无效")
    for name, item in samples.items():
        if not isinstance(name, str) or not name:
            raise FrameRejected("遥测名称无效")
        if not isinstance(item, dict) or not isinstance(item.get("data"), dict):
            raise FrameRejected(f"{name} 样本无效")
        if type(item.get("age_ms")) is not int or item["age_ms"] < 0:
            raise FrameRejected(f"{name} 年龄无效")
        if type(item.get("stale_after_ms")) is not int or item["stale_after_ms"] <= 0:
            raise FrameRejected(f"{name} 时限无效")
        if type(item.get("fresh")) is not bool:
            raise FrameRejected(f"{name} 时效标志无效")
        invalid = item.get("invalid_fields", {})
        if not isinstance(invalid, dict) or not all(isinstance(v, str) for v in invalid.values()):
            raise FrameRejected(f"{name} 无效字段表无效")
        if "quality" in item:
            quality = item["quality"]
            if (not isinstance(quality, dict) or quality.get("status") not in ("valid", "invalid", "unknown")
                    or not isinstance(quality.get("reasons"), list)
                    or not all(isinstance(v, str) for v in quality["reasons"])):
                raise FrameRejected(f"{name} 质量标记无效")


def check_required(required):
    if not isinstance(required, list) or not all(isinstance(key, str) and key for key in required):
        raise FrameRejected("缺少观测清单")


def _normalise_sample(item):
    """上游未给出质量时补成“未上报”，前端不必猜字段是否存在。"""
    item.setdefault("invalid_fields", {})
    item.setdefault("quality", {"status": "unknown", "reasons": ["quality_not_reported"]})
    return item


class ExternalSource:
    def __init__(self, store, mode, recorder=None):
        if mode not in {"contcp", "rov"}:
            raise ValueError("外部数据源只支持 contcp 或 rov")
        self.store = store
        self.mode = mode
        self.recorder = recorder
        self.host = os.getenv("URGC_ROV_HOST", "127.0.0.1")
        self.port = int(os.getenv("URGC_ROV_PORT", "8810"))
        self.cli_port = int(os.getenv("UG_MONITOR_PORT", "8801"))
        self.vehicle = os.getenv("URGC_VEHICLE_ID", "hippo") if mode == "rov" else "glider"
        self.origin = os.getenv("URGC_ORIGIN", "live") if mode == "rov" else "live"
        self.kind = os.getenv("URGC_VEHICLE_TYPE", "hippo4") if mode == "rov" else "glider"
        if self.origin not in ORIGINS or (mode == "rov" and self.kind not in {"hippo4", "auv8"}):
            raise ValueError("未知艇型或数据来源")
        if self.origin == "fixture" and not ipaddress.ip_address(self.host).is_loopback:
            raise ValueError("夹具仅允许连接本机回环，远程夹具请转发到本机")
        self._stopping = threading.Event()
        self._thread = None
        self._experiment = {}
        self._record_session = None
        self._boot = None
        self._seq = -1
        self._session = None
        self._connected_at = None
        self._connection = None
        self._counters = self._fresh_counters()
        self.store.replace_external(self._identity(), self._link_fields(
            "waiting", "waiting", "等待数据源"), {}, [])

    @staticmethod
    def _fresh_counters():
        # 计数按记录会话（连接 + 启动标识）统计；rejected 统计本连接的坏帧。
        return {"frames_accepted": 0, "duplicate_frames": 0,
                "missed_frames": 0, "rejected_frames": 0}

    def _identity(self):
        return {"id": self.vehicle, "type": self.kind, "origin": self.origin, "source": self.mode}

    def _link_fields(self, status, source_link, error):
        link = {"transport": "cli_snapshot" if self.mode == "contcp" else "wired_tcp",
                "status": status, "source_link": source_link, "last_error": error,
                "peer": self.host if self.mode == "rov" else "127.0.0.1"}
        link.update(self._counters)
        return link

    def _lost(self, reason, status="disconnected"):
        """上游不可达：保留最后的样本供诊断，由 StateStore 统一标记为过期。"""
        self.store.update_external_link(self._link_fields(status, status, reason))

    def recording_snapshot(self):
        if self.recorder is not None:
            return self.recorder.snapshot()
        result = disabled_recording_snapshot()
        if self.mode == "contcp" and self._experiment:
            result.update(self._experiment)
        return result

    def start(self):
        self._thread = threading.Thread(target=self._run, daemon=True, name="urgc-external-source")
        self._thread.start()

    @property
    def shutdown_pending(self):
        return self._thread is not None and self._thread.is_alive()

    def stop(self):
        self._stopping.set()
        if self._thread is not None:
            self._thread.join(3)
        if self.recorder is not None:
            self.recorder.stop()

    def _end_recording(self, reason):
        if self._record_session is not None:
            self.recorder.end_session(reason)
            self._record_session = None

    def _run(self):
        while not self._stopping.is_set():
            try:
                if self.mode == "contcp":
                    self._read_cli()
                    self._stopping.wait(0.2)
                else:
                    self.read_rov_frames()
            except (ValueError, TypeError, KeyError, OSError, http.client.HTTPException) as exc:
                self._lost(str(exc) or type(exc).__name__)
                self._end_recording(str(exc) or type(exc).__name__)
                self._stopping.wait(0.5)
        self._end_recording("台站退出")
        self._lost("台站退出", "stopped")

    def _read_cli(self):
        frame = read_cli_snapshot(self.cli_port)
        samples = frame["telemetry"]
        check_samples(samples)
        link = frame["device_link"]
        if not isinstance(link, dict) or link.get("status") not in LINK_STATUSES:
            raise ValueError("CLI 设备链路状态无效")
        required = frame["state"]["required_topics"]
        check_required(required)
        link = dict(link, transport="cli_snapshot", source_link="connected")
        experiment = frame.get("experiment", {})
        self._experiment = experiment if isinstance(experiment, dict) else {}
        self.store.replace_external(self._identity(), link,
                                    {name: _normalise_sample(item) for name, item in samples.items()},
                                    required)

    def read_rov_frames(self):
        with socket.create_connection((self.host, self.port), timeout=1.0) as peer:
            self._connection = uuid.uuid4().hex
            self._connected_at = utc_now_iso()
            self._counters["rejected_frames"] = 0
            buffer = bytearray()
            deadline = time.monotonic() + HEARTBEAT_TIMEOUT_S
            while not self._stopping.is_set():
                peer.settimeout(max(0.001, deadline - time.monotonic()))
                try:
                    chunk = peer.recv(16384)
                except socket.timeout:
                    raise ConnectionError("有效心跳超时") from None
                if not chunk:
                    raise ConnectionError("艇端连接已关闭")
                buffer.extend(chunk)
                while b"\n" in buffer:
                    raw, _, remaining = buffer.partition(b"\n")
                    buffer = bytearray(remaining)
                    if len(raw) > MAX_FRAME:
                        raise ValueError("艇端帧超长")
                    try:
                        accepted = self._accept(bytes(raw))
                    except FrameRejected as exc:
                        # 单帧损坏不拆分记录会话；若一直损坏，心跳超时自然断链。
                        self._counters["rejected_frames"] += 1
                        self.store.update_external_link(
                            dict(self._counters, last_error=f"丢弃坏帧：{exc}"))
                        continue
                    if accepted:
                        deadline = time.monotonic() + HEARTBEAT_TIMEOUT_S
                if len(buffer) > MAX_FRAME:
                    raise ValueError("艇端帧超长")
                if time.monotonic() >= deadline:
                    raise ConnectionError("有效心跳超时")

    def _accept(self, raw):
        try:
            text = raw.decode("utf-8")
        except UnicodeDecodeError:
            raise FrameRejected("艇端帧不是 UTF-8") from None
        frame = strict_json(text)
        if not isinstance(frame, dict):
            raise FrameRejected("艇端帧不是对象")
        # 版本、身份不符属于配置错误：断开并在页面显示，而非逐帧丢弃。
        if frame.get("v") != 1:
            raise ValueError("未知艇端协议版本")
        if (frame.get("vehicle_id"), frame.get("vehicle_type"), frame.get("origin")) != (
                self.vehicle, self.kind, self.origin):
            raise ValueError("艇 ID、艇型或数据来源与本次配置不符")
        boot, seq = frame.get("boot_id"), frame.get("seq")
        if not isinstance(boot, str) or not boot or type(seq) is not int or seq < 0:
            raise FrameRejected("无效启动标识或序号")
        if boot == self._boot and seq <= self._seq:
            # 重传或乱序旧帧：不刷新值、年龄和心跳。
            self._counters["duplicate_frames"] += 1
            self.store.update_external_link({"duplicate_frames": self._counters["duplicate_frames"]})
            return False
        check_samples(frame.get("samples"))
        required = frame.get("required")
        check_required(required)

        now = utc_now_iso()
        session = f"{self._connection}-{boot}"
        if session != self._session:
            # 新连接或艇端重启：计数和记录会话重新开始；跨会话跳号不计缺失。
            rejected = self._counters["rejected_frames"]
            self._counters = self._fresh_counters()
            self._counters["rejected_frames"] = rejected
            self._session = session
        elif seq > self._seq + 1:
            self._counters["missed_frames"] += seq - self._seq - 1
        self._counters["frames_accepted"] += 1

        if self.recorder is not None and self._record_session != session:
            self._end_recording("艇端重新启动")
            self.recorder.begin_session(session, self.host)
            self._record_session = session
        samples = {}
        for name, item in frame["samples"].items():
            samples[name] = _normalise_sample(dict(
                item, source=self.origin, received_at=now,
                sampled_at=None, device_tick_ms=None, session_id=session))
        link = self._link_fields("connected", "connected", None)
        link.update(session_id=session, connected_at=self._connected_at, last_rx_at=now)
        identity = self._identity()
        identity["seq"] = seq
        identity["boot_id"] = boot
        self.store.replace_external(identity, link, samples, required)
        if self.recorder is not None:
            # 原样记录实际收到的摘要行；接收时刻由记录器写在行首。
            self.recorder.record(text, None, received_at=now)
        self._boot, self._seq = boot, seq
        return True
