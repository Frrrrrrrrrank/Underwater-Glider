"""网页控制会话：输入租约、来源互斥及共享手柄状态机的常驻执行者。"""

from __future__ import annotations

import math
import threading
import time
import uuid
from copy import deepcopy
from dataclasses import asdict, replace
from typing import Callable

try:
    from ..gamepad_control import GamepadConfig, GamepadSnapshot
    from ..manual_control import ManualControlSession, neutral_release_packets
except ImportError:
    from gamepad_control import GamepadConfig, GamepadSnapshot
    from manual_control import ManualControlSession, neutral_release_packets

from .models import utc_now_iso


LEASE_S = 0.5
_AXES = ("left_x", "forward", "left_trigger", "right_trigger")
_BUTTONS = ("button_y", "button_a", "dpad_left", "dpad_right", "button_b")


class ControlError(ValueError):
    """可直接交给当前操作者的拒绝原因。"""


class ManualControlService:
    """每个核心一个控制循环；页面只更新最新输入，不排队缓存运动指令。"""

    def __init__(self, store, link, gamepad, *, enabled: bool = False,
                 clock: Callable[[], float] = time.monotonic):
        self.store, self.link, self.gamepad = store, link, gamepad
        self.enabled = bool(enabled and link is not None)
        self.clock = clock
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._revoked = threading.Event()
        self._thread = None
        self._owner = None
        self._device_session = None
        self._control_id = None
        self._session = None
        self._source = None
        self._slot = 0
        self._deadline = 0.0
        self._sequence = -1
        self._input = None
        self._last_command = None
        self._phase = "IDLE"
        self._reason = None
        self._shutdown_error = None
        self._recording_error = None

    def start(self):
        if not self.enabled or self._thread is not None:
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="urgc-manual-control", daemon=True)
        self._thread.start()

    @property
    def shutdown_pending(self):
        return self._thread is not None and self._thread.is_alive()

    @property
    def shutdown_error(self):
        return self._shutdown_error

    def stop(self):
        self._revoked.set()
        self._stop.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(3.0)
        else:
            self.release(None, "核心退出")

    def _sent_summary(self):
        """只解读当前会话确实写出的连续包。显示的是指令，不推断艇端动作。"""
        event = self._last_command
        if (self._phase != "ACTIVE" or self._session is None or not event or
                event.get("success") is not True or event.get("session_id") != self._device_session):
            return None
        context = event.get("context") or {}
        end_ns = event.get("send_end_ns")
        packet = event.get("packet") or {}
        if (context.get("control_id") != self._control_id or context.get("phase") != "ACTIVE"
                or type(end_ns) is not int or end_ns <= 0 or packet.get("eth_control_flag") != 1):
            return None
        config = self._session.config
        # 协议保留了 speed_rpm 这个历史名字，两路推进实际写入的是百分比。
        speeds = []
        for key, direction, forward in (
                ("thrustmotor1se_speed_rpm", "thrustmotor_direction", config.motor1_forward_dir),
                ("thrustmotor2se_speed_rpm", "thrustmotor_direction2", config.motor2_forward_dir)):
            value, bit = packet.get(key), packet.get(direction)
            if type(value) is not int or not 0 <= value <= config.max_percent or bit not in (0, 1):
                return None
            speeds.append(value if bit == forward else -value)
        if not config.motor1_is_left:
            speeds.reverse()
        axes = []
        for name, rpm in (("pitch", config.pitch_rpm), ("roll", config.roll_rpm)):
            value = packet.get(name + "motor_speed_rpm")
            if (type(value) is not int or value not in (-rpm, 0, rpm)
                    or packet.get(name + "motor_enable") != int(value != 0)):
                return None
            axes.append(value)
        rudder = packet.get("rudder_angle_cdeg")
        age_ms = (self.clock() - end_ns / 1e9) * 1000
        if type(rudder) is not int or abs(rudder) > 4500 or age_ms < 0:
            return None
        return {"control_id": self._control_id, "session_id": self._device_session,
                "sent_id": str(end_ns), "age_ms": int(age_ms),
                "left_pct": speeds[0], "right_pct": speeds[1],
                "pitch_rpm": axes[0], "roll_rpm": axes[1], "rudder_deg": rudder / 100}

    def snapshot(self, owner=None):
        with self._lock:
            return {"enabled": self.enabled, "phase": self._phase, "reason": self._reason,
                    "source": self._source, "slot": self._slot,
                    "owned": self._owner is not None and self._owner == owner,
                    "occupied": self._owner is not None,
                    "control_id": self._control_id, "device_session_id": self._device_session,
                    "lease_remaining_ms": max(0, int((self._deadline - self.clock()) * 1000))
                                          if self._owner else 0,
                    "last_command": deepcopy(self._last_command),
                    "sent_summary": self._sent_summary(),
                    "recording_error": self._recording_error}

    def _event(self, kind, **data):
        if self.link is not None and self._device_session:
            try:
                self.link.record_control(self._device_session, {
                    "type": kind, "control_id": self._control_id,
                    "session_id": self._device_session, "source": self._source,
                    "slot": self._slot, "host_iso": utc_now_iso(),
                    "t_ns": time.monotonic_ns(), **data})
            except Exception as exc:
                # 记录是旁路；写盘或注入组件失败不能阻断停止/释放发送。
                self._recording_error = str(exc) or type(exc).__name__

    def _browser_sample(self, value, now):
        if not isinstance(value, dict) or set(value) != set(_AXES + _BUTTONS):
            raise ControlError("点动输入字段不完整")
        for key in _AXES:
            number = value[key]
            low = 0 if "trigger" in key else -1
            if type(number) not in (int, float) or not math.isfinite(number) or not low <= number <= 1:
                raise ControlError("点动输入超出范围")
        if any(type(value[key]) is not bool for key in _BUTTONS):
            raise ControlError("点动按键格式错误")
        # B 短按在核心保存序号，控制循环两拍之间按下再松开也不会丢事件。
        previous = self._input
        center_seq = previous.rudder_center_seq if previous else 0
        if value["button_b"] and (previous is None or not previous.button_b):
            center_seq += 1
        return GamepadSnapshot(index=0, connected=True, sample_time=now,
                               rudder_center_seq=center_seq, **value)

    def handle(self, owner: str, message: dict):
        """WebSocket 顺序号防止旧输入续租；超时后的心跳不能恢复旧会话。"""
        with self._lock:
            now = self.clock()
            if self._owner is not None and now >= self._deadline:
                self._finish("操作者连接超时")
            if not self.enabled:
                raise ControlError("控制未启用")
            if self._stop.is_set() or self._shutdown_error:
                raise ControlError("控制服务已停止")
            if not isinstance(message, dict):
                raise ControlError("控制消息格式错误")
            operation = message.get("op")
            if operation == "release":
                self.release(owner, "操作者退出")
                return self.snapshot(owner)
            sequence = message.get("seq")
            if type(sequence) is not int or not 0 <= sequence <= 0x7FFFFFFF:
                raise ControlError("控制消息序号无效")
            if operation == "acquire":
                if self._owner is not None:
                    raise ControlError("已有操作者接管")
                source, slot = message.get("source"), message.get("slot", 0)
                maximum = message.get("max_percent", 20)
                if source not in {"browser", "gamepad"}:
                    raise ControlError("控制输入源无效")
                if type(slot) is not int or not 0 <= slot <= 3:
                    raise ControlError("手柄槽位无效")
                if type(maximum) not in (int, float) or not math.isfinite(maximum) or not 1 <= maximum <= 100:
                    raise ControlError("推进上限须为1到100%")
                device, _, _ = self.store.control_observation()
                if device["status"] != "connected" or not device["session_id"]:
                    raise ControlError("设备未连接")
                if message.get("device_session_id") != device["session_id"]:
                    raise ControlError("设备连接已变化，请重新接管")
                self._input = None
                if source == "gamepad":
                    sample, alive = self.gamepad.control_sample(slot)
                    if not alive or not sample.connected:
                        raise ControlError("指定手柄未连接")
                else:
                    sample = self._browser_sample(message.get("input"), now)
                    self._input = sample
                config = replace(self.gamepad.config, max_percent=float(maximum))
                self._session = ManualControlSession(sample, config, now=self.clock())
                self._owner, self._source, self._slot = owner, source, slot
                self._device_session = device["session_id"]
                self._control_id = uuid.uuid4().hex
                self._revoked.clear()
                self._phase, self._reason, self._last_command = "WAIT_CENTER", None, None
                self._event("control.acquired", config=asdict(config))
            elif operation == "heartbeat":
                if self._owner != owner or self._session is None:
                    raise ControlError("请重新接管")
                if sequence <= self._sequence:
                    raise ControlError("控制消息已过期")
                if self._source == "browser":
                    self._input = self._browser_sample(message.get("input"), now)
                elif "input" in message:
                    raise ControlError("手柄会话不接受网页运动输入")
            else:
                raise ControlError("不支持的控制操作")
            self._sequence, self._deadline = sequence, self.clock() + LEASE_S
            self._wake.set()
            return self.snapshot(owner)

    def release(self, owner, reason="控制连接已关闭"):
        # 先撤销发送资格，再等待本轮 sendall；停止后没有排队运动包可重放。
        if owner is None or owner == self._owner:
            self._revoked.set()
        with self._lock:
            if self._owner is not None and (owner is None or owner == self._owner):
                self._finish(reason)

    def _finish(self, reason):
        session = self._session
        if session is None or self._owner is None:
            return
        self._revoked.set()
        session.stop(reason)
        self._phase, self._reason = "FINISHED", reason
        self._event("control.finished", reason=reason)
        try:
            if session.control_attempted:
                for index, packet in enumerate(neutral_release_packets()):
                    try:
                        result = self.link.send_manual_packet(
                            self._device_session, packet, latched=True,
                            context={"control_id": self._control_id,
                                     "phase": "NEUTRAL" if index == 0 else "RELEASE"})
                    except Exception as exc:
                        result = {"success": False, "error": str(exc) or type(exc).__name__,
                                  "packet": packet, "send_start_ns": None, "send_end_ns": None}
                    self._last_command = result
                    if not result["success"]:
                        self._reason = reason + "；停止/释放发送失败"
                        if self._stop.is_set():
                            self._shutdown_error = self._reason
                    if index == 0 and result["success"]:
                        time.sleep(0.05)
        finally:
            self._owner, self._input, self._session = None, None, None
            self._deadline = 0

    def tick(self):
        """一拍读取最新输入和反馈；由同一共享状态机决定是否发送。"""
        with self._lock:
            if self._session is None or self._owner is None:
                return
            device, ctl, wrm = self.store.control_observation()
            if self._source == "gamepad":
                sample, alive = self.gamepad.control_sample(self._slot)
            else:
                sample, alive = self._input, True
            now = self.clock()
            if self._revoked.is_set() or self._stop.is_set():
                self._finish("控制已退出")
                return
            if now >= self._deadline:
                self._finish("操作者连接超时")
                return
            if device["session_id"] != self._device_session:
                self._finish("设备连接已变化")
                return
            result = self._session.step(sample, ctl, wrm, now=now,
                        service_alive=alive, link_active=device["status"] == "connected")
            if result.phase != self._phase:
                self._phase = result.phase
                self._event("control.phase", phase=result.phase)
            if result.finished:
                self._finish(result.reason)
                return
            if result.subscribe and not self.link.prepare_manual(self._device_session):
                self._finish("无法订阅控制反馈")
                return
            if result.packet is not None:
                self._session.begin_send()
                sent = self.link.send_manual_packet(
                    self._device_session, result.packet,
                    context={"control_id": self._control_id, "phase": result.phase,
                             "source": self._source, "slot": self._slot,
                             "input": asdict(sample), "rudder": deepcopy(self._session.rudder)},
                    guard=lambda: not self._revoked.is_set() and not self._stop.is_set()
                       and self.clock() < self._deadline
                       and 0 <= self.clock() - sample.sample_time <= self._session.config.input_timeout_s)
                self._last_command = sent
                self._session.complete_send(sent["success"], now=self.clock())
                if not sent["success"]:
                    self._finish(sent.get("error") or "发送失败")

    def _run(self):
        try:
            while not self._stop.is_set():
                try:
                    self.tick()
                except Exception as exc:
                    with self._lock:
                        self._finish("控制异常：" + (str(exc) or type(exc).__name__))
                self._wake.wait(0.02)
                self._wake.clear()
        except Exception as exc:
            self._shutdown_error = "控制线程异常：" + (str(exc) or type(exc).__name__)
        finally:
            self.release(None, "核心退出")
