"""Jetson 主动推送艇况。URGC 只接收这一条流，操纵走另一条会话。"""
from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import dataclass
from ipaddress import IPv4Address
import json
import logging
from math import isfinite
import os
from pathlib import Path
import re
import socket
import ssl
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4

from .auv2_manual import ManualClient, PadReader, U64_MAX, pad_wait_reason
from .models import LinkStatus
from .session_recorder import disabled_recording_snapshot

LOGGER = logging.getLogger(__name__)
TOPICS = {"auv_estimator": 250, "auv_attitude": 250, "auv_pressure": 250, "auv_depth": 250}
MAX_FRAME = 16384
POWER_PORT = 17883
ID = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,62}")


@dataclass(frozen=True)
class Settings:
    host: str
    vehicle_id: str
    origin: str = "live"
    port: int = 8810
    manual: str = "off"
    manual_port: int = 17882
    index: int = 0
    power_button: bool = False

    def __post_init__(self):
        ip = IPv4Address(self.host)
        if ip.is_unspecified or ip.is_multicast or int(ip) >> 24 in (0, 255):
            raise ValueError("必须给定 Jetson 的 IPv4 单播地址")
        if not ID.fullmatch(self.vehicle_id) or self.origin not in ("live", "sim"):
            raise ValueError("艇号或来源不合法")
        if self.manual not in ("off", "sim", "pad", "dry", "execute"):
            raise ValueError("操纵模式必须是 off/sim/pad/dry/execute")
        if self.manual == "execute" and (self.origin != "live" or self.manual_port == 17882):
            raise ValueError("执行模式只能接本艇 live 专用端口")
        if self.power_button and (self.manual != "pad" or self.origin != "live"
                                  or POWER_PORT in (self.port, self.manual_port)):
            raise ValueError("网页动力入口仅供实艇手柄，回显与执行端口必须分离")
        if not 0 <= self.index <= 3 or self.manual_port == self.port or any(
                not 1024 <= port <= 65535 for port in (self.port, self.manual_port)):
            raise ValueError("手柄编号或 TCP 端口配置不合法")

    @classmethod
    def from_env(cls):
        manual = os.getenv("URGC_AUV2_MANUAL", "off")
        # 旧终端遗留的环境变量不能绕过本轮网页确认。只允许网页把 pad 切到 live。
        if manual == "execute":
            raise ValueError("不能直接启动动力连接，请用 URGC-AUV2.cmd 在网页确认")
        return cls(host=os.environ["URGC_AUV2_HOST"], vehicle_id=os.environ["URGC_AUV2_ID"],
                   origin=os.getenv("URGC_AUV2_ORIGIN", "live"),
                   port=int(os.getenv("URGC_AUV2_PORT", "8810")), manual=manual,
                   manual_port=int(os.getenv("URGC_AUV2_MANUAL_PORT",
                                             "17883" if manual in ("dry", "execute") else "17882")),
                   index=int(os.getenv("URGC_AUV2_PAD", "0")),
                   power_button=os.getenv("URGC_AUV2_POWER_BUTTON") == "1")

    def launch_profile(self) -> dict:
        """供本机启动器逐项比对。只返回公开连接参数，不传证书路径或私钥。"""
        return {"vehicle": "auv2", "vehicle_id": self.vehicle_id, "origin": self.origin,
                "host": self.host, "port": self.port, "manual": self.manual,
                "manual_port": self.manual_port, "pad_index": self.index,
                "power_button": self.power_button}

    def idle_manual_status(self) -> dict:
        """即使关闭手柄或还没收到艇况，界面也能区分当前选项和操纵链路状态。"""
        transport = {"execute": "live", "dry": "dry", "off": "off"}.get(self.manual, "preview")
        return {"mode": self.manual, "pad_index": self.index, "transport": transport,
                "attempt": 0, "can_connect": False,
                "running": False, "restart_required": False, "stop_confirmed": False,
                "error": None, "end_reason": None, "count": 0, "stop_requested": False}


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("艇况包含重复字段")
        result[key] = value
    return result


def _finite(text):
    value = float(text)
    if not isfinite(value):
        raise ValueError("非有限艇况字段")
    return value


def _integer(value, upper=U64_MAX):
    return type(value) is int and 0 <= value <= upper


def parse_frame(raw: bytes, cfg: Settings) -> dict:
    """身份和时效优先。缺测用 null 表示，不能把错误帧当成新的艇况心跳。"""
    if not 0 < len(raw) <= MAX_FRAME:
        raise ValueError("艇况帧长度不合法")
    frame = json.loads(raw.decode("utf-8"), object_pairs_hook=_unique,
                       parse_constant=_finite, parse_float=_finite)
    if (not isinstance(frame, dict) or type(frame.get("v")) is not int or frame["v"] != 1
            or frame.get("vehicle_type") != "auv2" or frame.get("vehicle_id") != cfg.vehicle_id
            or frame.get("origin") != cfg.origin or not isinstance(frame.get("boot_id"), str)
            or not ID.fullmatch(frame["boot_id"]) or not _integer(frame.get("seq")) or not frame["seq"]
            or not isinstance(frame.get("samples"), dict) or not set(TOPICS).issubset(frame["samples"])):
        raise ValueError("AUV2 艇号、数据来源或帧头不匹配")
    # 新版本可增添样本组，未经校验的扩展不会进入 StateStore。
    frame["samples"] = {key: frame["samples"][key] for key in TOPICS}
    for name, ttl in TOPICS.items():
        group = frame["samples"][name]
        if (not isinstance(group, dict) or not _integer(group.get("sample_us"))
                or not _integer(group.get("age_ms"), 2**32 - 1) or group.get("ttl_ms") != ttl
                or type(group.get("valid")) is not bool or not isinstance(group.get("reason"), str)
                or not isinstance(group.get("data"), dict)):
            raise ValueError("AUV2 样本头不合法 " + name)
        if not group["valid"]:
            continue
        if not group["sample_us"] or group["age_ms"] >= ttl:
            raise ValueError("过期或零时刻样本标记为有效")
        data = group["data"]
        fields = {"auv_attitude": {"roll_deg": 180, "pitch_deg": 90, "yaw_deg": 360},
                  "auv_pressure": {"pressure_pa": 4e6, "surface_pa": 4e6},
                  "auv_depth": {"depth_m": 1000}, "auv_estimator": {"reset_count": U64_MAX}}
        for key, bound in fields[name].items():
            value = data.get(key)
            if key == "yaw_deg" and value is None:
                continue
            if type(value) not in (int, float) or not -bound <= value <= bound:
                raise ValueError("AUV2 数值不合法 " + key)
        if name == "auv_pressure" and (data["pressure_pa"] <= 0 or data["surface_pa"] <= 0
                                       or not _integer(data.get("device_id")) or not data["device_id"]):
            raise ValueError("水压来源不明")
        if name == "auv_estimator" and not _integer(data["reset_count"]):
            raise ValueError("估计器重置次数错误")
    return frame


def operator_context(vehicle_id=None):
    """仅在互认证通过时建立动力连接，不使用回显端口兜底。"""
    keys = ("URGC_AUV2_CA", "URGC_AUV2_CERT", "URGC_AUV2_KEY")
    if vehicle_id and not any(key in os.environ for key in keys):
        folder = Path(os.environ["LOCALAPPDATA"]) / "URGC" / "certs" / vehicle_id
        ca, cert, private = folder / "ca.pem", folder / "operator-lab.pem", folder / "operator-lab.key"
    else:
        # 不混用不同来源的证书组。显式配置缺少任意一项时只允许回显。
        ca, cert, private = (os.environ[key] for key in keys)
    context = ssl.create_default_context(cafile=ca)
    context.minimum_version = ssl.TLSVersion.TLSv1_3
    context.load_cert_chain(cert, private, password=lambda: b"")
    return context


class Auv2Link:
    """艇况和双击入口的只读回显可恢复。执行连接始终逐次人工确认。"""
    def __init__(self, store, cfg: Settings, preview):
        self._store, self.cfg, self._preview = store, cfg, preview
        self._stop = Event()
        self._lock = Lock()
        self._manual = None
        self._attempt = 0
        self._session = None
        self._boot = None
        self._latest = 0.0
        self._thread = Thread(target=self._run, daemon=True, name="auv2-telemetry")
        self._tls = None
        self._preparing: PadReader | None = None
        self._power = None
        self._outcome = None
        self._last_reason = None
        self._retry_at = 0.
        if cfg.manual in ("dry", "execute"):
            self._tls = operator_context()

    def start(self):
        self._thread.start()

    def stop(self):
        with self._lock:
            self._stop.set()
        if self._thread.ident is not None:
            self._thread.join(2.0)
        if self._manual:
            self._manual.stop()

    @property
    def shutdown_pending(self):
        return self._thread.is_alive() or bool(self._manual and self._manual.shutdown_pending)

    @staticmethod
    def recording_snapshot():
        return disabled_recording_snapshot()

    def _current(self, session):
        with self._lock:
            return self._fresh_locked(session)

    def _fresh_locked(self, session):
        return (not self._stop.is_set() and session is not None and self._session == session
                and 0 <= monotonic() - self._latest < 0.150)

    def _start_manual_locked(self, session, reader):
        """首次连接与手动重连走同一构造路径。新线程首次检查艇况前会等本锁释放。"""
        manual = ManualClient(
            self.cfg.host, self.cfg.manual_port, session, lambda: self._current(session),
            reader=reader, tls=self._tls, vehicle_id=self.cfg.vehicle_id, boot_id=self._boot,
            target="live" if self.cfg.manual == "execute" else "dry")
        manual.start()
        # 从不清空旧引用，否则下一帧艇况会把退出误认为首次连接。
        self._manual = manual
        self._attempt += 1
        self._retry_at = monotonic() + 1.

    def reconnect_pad(self, session: str, attempt: int) -> int:
        """只替换已退出的回显线程。页面不能选择艇、地址、输入来源或执行模式。"""
        if self.cfg.power_button or self.cfg.manual not in ("pad", "sim") or self._tls is not None:
            raise ValueError("当前模式不支持网页重连")
        with self._lock:
            if not self._fresh_locked(session):
                raise ValueError("艇况已变化或中断，请等艇况恢复后再连接")
            if self._manual is None or self._attempt != attempt:
                raise ValueError("连接状态已更新，请查看当前回显")
            if self._manual.shutdown_pending:
                raise ValueError("上一轮连接还未退出")
            reader = None
            if self.cfg.manual == "pad":
                # 本机仅读已有的 XInput 快照。沿用这个 reader，防止检查后短按 X 被漏掉。
                reader = PadReader(self._preview, self.cfg.index)
                reason = pad_wait_reason(reader(), reconnect=True)
                if reason:
                    raise ValueError(reason)
            if not self._fresh_locked(session):
                raise ValueError("艇况超过 150 ms 未更新，请等艇况恢复")
            self._start_manual_locked(session, reader)
            LOGGER.info("操作员重新连接 AUV2 %s 回显，第 %d 次。", self.cfg.manual, self._attempt)
            return self._attempt

    def _settle_locked(self):
        """保存执行通道的独立结论，随后恢复的普通回显没有权力清除它。"""
        power = self._power
        if not power or power.shutdown_pending:
            return
        state = power.snapshot()
        echo = state.get("echo") or {}
        if not power.take_sent:
            # 连接失败没有提供新的锁态证据，不能清除上一轮尚未确认的告警。
            if self._outcome != "unconfirmed":
                self._outcome = "not_connected"
        elif (power.exit_locked and echo.get("stop_confirmed")
              and echo.get("lock_state") == "disarmed"):
            self._outcome = "locked"
        else:
            self._outcome = "unconfirmed"
        self._last_reason = state.get("end_reason")
        self._manual = self._power = None
        self._retry_at = 0.
        LOGGER.info("本轮动力连接结束 %s，%s", self._outcome, self._last_reason)

    def _power_blocker_locked(self, session, reader):
        # 这个函数也用于高频页面快照。这里只看内存，不读盘或缓存上次的证书结果。
        if not self.cfg.power_button or self._power is not None:
            return "当前不可接入动力"
        if not self._fresh_locked(session) or not self._manual or self._manual.session != session:
            return "等待本艇遥测更新"
        return pad_wait_reason(reader(), reconnect=True)

    def _check_power_locked(self, session: str, attempt: int, reader: PadReader) -> None:
        self._settle_locked()
        if self._attempt != attempt or attempt < 1:
            raise ValueError("回显会话已变化，请重新确认")
        reason = self._power_blocker_locked(session, reader)
        if reason:
            raise ValueError(reason)

    async def connect_power(self, session: str, attempt: int, *,
                            cancelled: Callable[[], bool] | None = None) -> ManualClient:
        """每次人工确认都重读本机文件。只有本轮检查通过，才结束原来的普通回显。"""
        reader = PadReader(self._preview, self.cfg.index, operator=True)
        with self._lock:
            self._check_power_locked(session, attempt, reader)
            if self._preparing is not None:
                raise ValueError("正在检查本轮动力连接")
            self._preparing = reader
        try:
            # 只把文件读取交给工作线程。磁盘慢时艇况、回显和退出都应继续响应。
            # 加载失败不复用上次的身份，网页也不接收路径、私钥或底层异常。
            try:
                tls = await asyncio.to_thread(operator_context, self.cfg.vehicle_id)
            except (FileNotFoundError, KeyError):
                raise ValueError("本机缺少操作证书或私钥，补齐后再点「连接动力」") from None
            except (OSError, ValueError):
                raise ValueError("本机操作证书或私钥读取失败，请检查文件后重试") from None

            with self._lock:
                if self._preparing is not reader or (cancelled and cancelled()):
                    raise ValueError("已取消本次动力连接")
                # 复用同一个 reader 才能识别读文件期间短按 X 或拔插手柄的事件。
                self._check_power_locked(session, attempt, reader)
                power = ManualClient(
                    self.cfg.host, POWER_PORT, session, lambda: self._current(session),
                    reader=reader, tls=tls, vehicle_id=self.cfg.vehicle_id,
                    boot_id=self._boot, target="live", replace_preview=self._manual)
                self._manual.request_stop()
                power.start()
                self._power = self._manual = power
                self._attempt += 1
                LOGGER.info("操作员确认本轮动力连接 %s", power.control_session)
                return power
        finally:
            with self._lock:
                if self._preparing is reader:
                    self._preparing = None

    def exit_power(self, owner=None):
        # 即使艇况已经超时，也不能阻止操作员主动退出。旧网页关闭不能停止新会话。
        with self._lock:
            if owner is None:
                self._preparing = None
            if self._power is not None and (owner is None or self._power is owner):
                self._power.request_stop("operator_exit")

    def _power_snapshot_locked(self, session):
        phase, reason = "preview", None
        echo = {}
        if self._power:
            state = self._power.snapshot()
            echo = state["echo"] or {}
            phase = "stopping" if state["stop_requested"] else "connected" if echo else "connecting"
            reason = echo.get("output_reason")
        else:
            reader = PadReader(self._preview, self.cfg.index, operator=True)
            reason = self._power_blocker_locked(session, reader)
        return dict(phase=phase, reason=reason, attempt=self._attempt,
                    can_start=phase == "preview" and reason is None,
                    outcome=self._outcome, last_reason=self._last_reason,
                    lock_state=echo.get("lock_state", "unknown"), held_ms=echo.get("held_ms", 0))

    def decorate(self, snapshot):
        """只向对应 REST/WS 快照附加同会话回显，防止旧线程把数据串给新连接。"""
        identity = snapshot.get("vehicle")
        with self._lock:
            self._settle_locked()
            if self.cfg.power_button:
                snapshot["auv_power"] = self._power_snapshot_locked(
                    identity.get("session_id") if identity else None)
            manual, attempt = self._manual, self._attempt
            mode = "execute" if self._power else self.cfg.manual
            can_connect = bool(not self.cfg.power_button and self.cfg.manual in ("pad", "sim") and self._tls is None
                               and manual and not manual.shutdown_pending and identity
                               and self._fresh_locked(identity["session_id"]))
        if not manual:
            snapshot["auv_manual"] = self.cfg.idle_manual_status()
            snapshot["auv_echo"] = None
            return
        state, waiting = manual.state_snapshot()
        state.update(mode=mode, pad_index=self.cfg.index,
                     attempt=attempt, can_connect=can_connect)
        echo = state.pop("echo")
        stop_confirmed = bool(echo and echo["stop_confirmed"])
        if not identity or identity["session_id"] != manual.session:
            # 可重连的是遥测，禁止将旧操纵会话、旧杆量或任何非零回显挂到新艇况上。
            if identity:
                identity.pop("control_session_id", None)
            snapshot["auv_echo"] = None
            snapshot["auv_manual"] = {
                **self.cfg.idle_manual_status(), "restart_required": True,
                "mode": mode, "transport": state["transport"],
                "attempt": attempt, "can_connect": can_connect,
                "stop_confirmed": stop_confirmed,
                "end_reason": state["end_reason"] or "telemetry_disconnected",
            }
            return
        if waiting:
            # 首次连接回显或等待 dry/execute 的手柄回中。未建链时不暴露操纵会话编号。
            identity.pop("control_session_id", None)
            snapshot["auv_echo"] = None
            state.update(restart_required=False, stop_confirmed=False)
            snapshot["auv_manual"] = state
            return
        ended = not state["running"] or bool(state["end_reason"])
        if ended:
            # 操纵已终止但遥测仍新鲜：仅在收到停止确认时保留同会话标识与末帧 stopped 供前端核验，
            # 失联或未确认终止撤掉旧 control_session_id 与回显，避免旧会话继续代表可用手柄。
            if stop_confirmed:
                identity["control_session_id"] = manual.control_session
                snapshot["auv_echo"] = echo
            else:
                identity.pop("control_session_id", None)
                snapshot["auv_echo"] = None
            state.update(restart_required=True, stop_confirmed=stop_confirmed,
                         end_reason=state["end_reason"] or "manual_ended")
            snapshot["auv_manual"] = state
            return
        identity["control_session_id"] = manual.control_session
        snapshot["auv_echo"] = echo
        state.update(restart_required=False, stop_confirmed=False)
        snapshot["auv_manual"] = state

    def _run(self):
        peer = f"{self.cfg.host}:{self.cfg.port}"
        self._store.set_link(LinkStatus.WAITING, peer=peer)
        while not self._stop.is_set():
            error = None
            try:
                with socket.create_connection((self.cfg.host, self.cfg.port), timeout=0.5) as sock:
                    self._receive(sock, peer)
            except (OSError, ValueError, RecursionError) as exc:
                error = str(exc) or type(exc).__name__
            finally:
                with self._lock:
                    self._session = self._boot = None
                    manual = self._manual
                # 先撤掉旧会话，停止回执即使晚到也不能赋给下一次连接。
                self._store.set_link(LinkStatus.DISCONNECTED, peer=peer, last_error=error)
                if manual:
                    manual.stop()
            if self._stop.wait(0.5):
                break
        self._store.set_link(LinkStatus.STOPPED)

    def _receive(self, sock, peer):
        session, boot, seq = uuid4().hex, None, 0
        buf = bytearray()
        deadline = monotonic() + 0.5
        while not self._stop.is_set():
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise TimeoutError("艇况帧超时")
            sock.settimeout(remaining)
            packet = sock.recv(MAX_FRAME)
            if not packet:
                raise ConnectionError("艇况连接断开")
            buf.extend(packet)
            while b"\n" in buf:
                line, _, buf = buf.partition(b"\n")
                frame = parse_frame(bytes(line), self.cfg)
                now = monotonic()
                if now >= deadline or frame["seq"] <= seq or (boot and frame["boot_id"] != boot):
                    raise ValueError("艇况超时、序号倒退或艇端重启")
                if boot is None:
                    self._store.set_link(LinkStatus.CONNECTED, session_id=session, peer=peer)
                boot, seq = frame["boot_id"], frame["seq"]
                deadline = now + 0.250
                identity = {"model": "AUV2", "vehicle_id": self.cfg.vehicle_id, "boot_id": boot,
                            "origin": self.cfg.origin, "session_id": session, "sequence": str(seq)}
                if not self._store.publish_auv2(identity, frame["samples"]):
                    raise ValueError("艇况会话已失效")
                with self._lock:
                    if self._power and self._session and now - self._latest >= .150:
                        self._power.request_stop("telemetry_stale")
                    self._settle_locked()
                    self._latest, self._session, self._boot = now, session, boot
                    if (self.cfg.power_button and not self._power and self._manual
                            and not self._manual.shutdown_pending and now >= self._retry_at):
                        self._manual = None
                    if self.cfg.manual != "off" and self._manual is None and not self._stop.is_set():
                        reader = None if self.cfg.manual == "sim" else PadReader(
                            self._preview, self.cfg.index, direct=self.cfg.power_button)
                        self._start_manual_locked(session, reader)
            if len(buf) > MAX_FRAME:
                raise ValueError("艇况行过长")
