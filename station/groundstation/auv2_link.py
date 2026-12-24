"""Jetson 主动推送艇况。URGC 只接收这一条流，操纵走另一条会话。"""
from __future__ import annotations

from dataclasses import dataclass
from ipaddress import IPv4Address
import json
import logging
from math import isfinite
import os
import re
import socket
import ssl
from threading import Event, Lock, Thread
from time import monotonic
from uuid import uuid4

from .auv2_manual import ManualClient, PadReader, U64_MAX
from .models import LinkStatus
from .session_recorder import disabled_recording_snapshot

LOGGER = logging.getLogger(__name__)
TOPICS = {"auv_estimator": 250, "auv_attitude": 250, "auv_pressure": 250, "auv_depth": 250}
MAX_FRAME = 16384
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
        if not 0 <= self.index <= 3 or self.manual_port == self.port or any(
                not 1024 <= port <= 65535 for port in (self.port, self.manual_port)):
            raise ValueError("手柄编号或 TCP 端口配置不合法")

    @classmethod
    def from_env(cls):
        manual = os.getenv("URGC_AUV2_MANUAL", "off")
        return cls(host=os.environ["URGC_AUV2_HOST"], vehicle_id=os.environ["URGC_AUV2_ID"],
                   origin=os.getenv("URGC_AUV2_ORIGIN", "live"),
                   port=int(os.getenv("URGC_AUV2_PORT", "8810")), manual=manual,
                   manual_port=int(os.getenv("URGC_AUV2_MANUAL_PORT",
                                             "17883" if manual in ("dry", "execute") else "17882")),
                   index=int(os.getenv("URGC_AUV2_PAD", "0")))

    def launch_profile(self) -> dict:
        """供本机启动器逐项比对。只返回公开连接参数，不传证书路径或私钥。"""
        return {"vehicle": "auv2", "vehicle_id": self.vehicle_id, "origin": self.origin,
                "host": self.host, "port": self.port, "manual": self.manual,
                "manual_port": self.manual_port, "pad_index": self.index}

    def idle_manual_status(self) -> dict:
        """即使关闭手柄或还没收到艇况，界面也能区分当前选项和操纵链路状态。"""
        transport = {"execute": "live", "dry": "dry", "off": "off"}.get(self.manual, "preview")
        return {"mode": self.manual, "pad_index": self.index, "transport": transport,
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


class Auv2Link:
    """断线自动恢复只读艇况。一次启动至多取一次操纵，重连须人工重新启动操纵端。"""
    def __init__(self, store, cfg: Settings, preview):
        self._store, self.cfg, self._preview = store, cfg, preview
        self._stop = Event()
        self._lock = Lock()
        self._manual = None
        self._session = None
        self._latest = 0.0
        self._thread = Thread(target=self._run, daemon=True, name="auv2-telemetry")
        self._tls = None
        if cfg.manual in ("dry", "execute"):
            # 使用实验室为这艘艇签发的专用证书。任何校验失败都不降级为明文。
            self._tls = ssl.create_default_context(cafile=os.environ["URGC_AUV2_CA"])
            self._tls.minimum_version = ssl.TLSVersion.TLSv1_3
            self._tls.load_cert_chain(os.environ["URGC_AUV2_CERT"], os.environ["URGC_AUV2_KEY"])

    def start(self):
        self._thread.start()

    def stop(self):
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
            return (not self._stop.is_set() and self._session == session
                    and 0 <= monotonic() - self._latest < 0.150)

    def decorate(self, snapshot):
        """只向对应 REST/WS 快照附加同会话回显，防止旧线程把数据串给新连接。"""
        identity = snapshot.get("vehicle")
        manual = self._manual
        if not manual:
            snapshot["auv_manual"] = self.cfg.idle_manual_status()
            snapshot["auv_echo"] = None
            return
        state, waiting = manual.state_snapshot()
        state.update(mode=self.cfg.manual, pad_index=self.cfg.index)
        echo = state.pop("echo")
        stop_confirmed = bool(echo and echo["stop_confirmed"])
        if not identity or identity["session_id"] != manual.session:
            # 可重连的是遥测，禁止将旧操纵会话、旧杆量或任何非零回显挂到新艇况上。
            if identity:
                identity.pop("control_session_id", None)
            snapshot["auv_echo"] = None
            snapshot["auv_manual"] = {
                **self.cfg.idle_manual_status(), "restart_required": True,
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
                    self._session = None
                # 先撤掉旧会话，停止回执即使晚到也不能赋给下一次连接。
                self._store.set_link(LinkStatus.DISCONNECTED, peer=peer, last_error=error)
                if self._manual:
                    self._manual.stop()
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
                    self._latest, self._session = now, session
                if self.cfg.manual != "off" and self._manual is None and not self._stop.is_set():
                    reader = None if self.cfg.manual == "sim" else PadReader(self._preview, self.cfg.index)
                    manual = ManualClient(
                        self.cfg.host, self.cfg.manual_port, session, lambda: self._current(session),
                        reader=reader, tls=self._tls, vehicle_id=self.cfg.vehicle_id, boot_id=boot,
                        target="live" if self.cfg.manual == "execute" else "dry")
                    manual.start()
                    self._manual = manual
            if len(buf) > MAX_FRAME:
                raise ValueError("艇况行过长")
