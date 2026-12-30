"""SXGC 的 AUV2 操纵端。艇端只接收本机采样，网页只能申请或撤销动力会话。"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
import logging
from math import isfinite
import re
import socket
import threading
from time import monotonic, perf_counter_ns
from typing import Callable
from uuid import uuid4


LOGGER = logging.getLogger(__name__)
ZERO = (0, 0, 0, 0)
DEADBAND = 100
LIMIT_S = 0.150
PREVIEW_RETRY_S = 1.0
U64_MAX = (1 << 64) - 1


@dataclass(frozen=True)
class Command:
    """双杆 LX、LY、RX、RY 和独立扳机 LT、RT。艇端完成死区和混控。"""
    action: str
    axes: tuple[int, int, int, int] = ZERO
    triggers: tuple[int, int] = (0, 0)

    def __post_init__(self):
        if self.action not in ("idle", "hold", "lost", "stop", "steer", "both", "shoulder", "disarm") or len(self.axes) != 4:
            raise ValueError("需要合法动作和四轴")
        if any(type(v) is not int or abs(v) > 1000 for v in self.axes):
            raise ValueError("轴值必须是 [-1000, 1000] 的整数")
        if len(self.triggers) != 2 or any(type(v) is not int or not 0 <= v <= 1000 for v in self.triggers):
            raise ValueError("扳机值必须是 [0, 1000] 的整数")
        if self.action in ("lost", "stop", "disarm") and (self.axes != ZERO or any(self.triggers)):
            raise ValueError("停止和丢失输入必须清零")


class PadReader:
    """只读选定槽位。短按停止、短暂拔出和松开使能都留有事件计数。"""
    def __init__(self, preview, index: int = 0, clock=monotonic, *, direct=False, operator=False):
        if type(index) is not int or not 0 <= index <= 3:
            raise ValueError("需要固定的 XInput 槽位 0..3")
        self.preview, self.index, self.clock = preview, index, clock
        self._events = None
        self.last_sample = None
        self.direct, self.operator = direct or operator, operator

    def __call__(self) -> Command:
        sample, running = self.preview.control_sample(self.index)
        # 保留本次询问实际读到的不可变快照。写日志时不再读手柄，避免错记下一拍按键。
        self.last_sample = sample
        events = (sample.exit_seq, sample.loss_seq, sample.release_seq, sample.arm_break_seq)
        old = self._events or events
        self._events = events
        axes = (sample.left_x, sample.forward, sample.right_x, sample.right_y)
        triggers = (sample.left_trigger, sample.right_trigger)
        # 回显可以由短按 X 终止，即使采样同时过期。执行通道遇到失联必须撤销整个会话。
        if not self.direct and (sample.button_x or events[0] != old[0]):
            return Command("stop")
        if (not running or sample.index != self.index or not sample.connected
                or not 0 <= self.clock() - sample.sample_time < 0.100
                or events[1] != old[1]
                or any(type(v) is not bool for v in (sample.left_bumper, sample.right_bumper, sample.button_x))
                or any(type(v) not in (float, int) or not isfinite(v) or abs(v) > 1 for v in axes)
                or any(type(v) not in (float, int) or not 0 <= v <= 1 for v in triggers)):
            return Command("lost")
        if sample.button_x or events[0] != old[0]:
            return Command("disarm" if self.operator else "steer")
        scaled = tuple(round(x * 1000) for x in axes)
        if not self.direct:
            if events[2] != old[2] and sample.left_bumper:
                return Command("lost")
            return Command("hold" if sample.left_bumper else "idle", scaled)
        # 只有动力连接传肩键。回显能够直接显示六轴输入，永远不能解锁。
        action = "steer"
        if self.operator and (sample.left_bumper or sample.right_bumper):
            both = sample.left_bumper and sample.right_bumper
            action = "both" if both and events[3] == old[3] else "shoulder"
        return Command(action, scaled, tuple(round(x * 1000) for x in triggers))


def pad_wait_reason(command: Command, *, reconnect: bool = False) -> str | None:
    """手动重连只检查一次，空跑和执行持续等待。艇端独立检查回中和重新按下使能。"""
    if (command.action in ("idle", "steer") and not any(command.triggers)
            and all(abs(axis) <= DEADBAND for axis in command.axes)):
        return None
    if command.action in ("stop", "disarm"):
        return "请先松开 X"
    if command.action in ("steer", "shoulder", "both"):
        return "请松开 LB、RB 和两扳机，双杆回中"
    if reconnect:
        if command.action == "lost":
            return "请检查本机手柄连接和槽位后重试"
        return "请松开 LB，将两根摇杆回中后重试"
    if command.action == "hold":
        return "等待松开使能并四轴回中"
    if command.action == "idle":
        return "等待手柄四轴回中"
    return "等待手柄上线、双杆回中并松开肩键和扳机"


def demo_input(number: int) -> Command:
    """一段可重复的回显输入。明确使用 sim 标签，永不接入执行连接。"""
    sequence = (Command("idle"), Command("hold"), Command("hold", (0, 450, 0, 0)),
                Command("hold", (-300, 0, 0, 0)), Command("hold", (0, 0, 400, 0)),
                Command("hold", (0, 0, 0, -500)), Command("idle"), Command("lost"))
    return sequence[(number // 10) % len(sequence)]


class LineReader:
    """TCP 没有报文边界，晚于 50 ms 的 ECHO 可以和下一次 POLL 同时到达。"""
    def __init__(self, sock):
        self.sock = sock
        self.buffer = bytearray()

    def read(self, deadline: float, limit: int = 128) -> str:
        while True:
            remaining = deadline - monotonic()
            if remaining <= 0:
                raise TimeoutError("艇端询问或回显超时")
            end = self.buffer.find(b"\n")
            if 0 <= end < limit:
                line = bytes(self.buffer[:end])
                del self.buffer[:end + 1]
                return line.decode("ascii")
            if len(self.buffer) >= limit:
                raise ValueError("艇端应答过长")
            self.sock.settimeout(remaining)
            try:
                packet = self.sock.recv(limit)
            except TimeoutError as exc:
                raise TimeoutError("艇端询问或回显超时") from exc
            if not packet:
                raise ConnectionError("艇端已断开")
            self.buffer.extend(packet)


def sequence_of(line: str, previous: int, version: int) -> str:
    match = re.fullmatch(r"POLL/" + str(version) + r" ([1-9][0-9]{0,19})", line)
    if not match or not previous < int(match[1]) <= U64_MAX:
        raise ValueError("询问格式错误、倒序或重复")
    return match[1]


def parse_echo(line: str, seq: str, sent: Command, version: int) -> dict:
    """只配对，绝不从轴值反推回显。停止确认仅表示艇端撤销了命令。"""
    fields = line.split(" ")
    if version not in (1, 3) or len(fields) != (18 if version == 3 else 11) or (
            fields[:2] != ["ECHO/" + str(version), seq]):
        raise ValueError("回显和发送序号不一致")
    state = fields[2]
    execution = {}
    if version == 3:
        # 仅在动力连接上解析执行状态。首 8 路始终是请求，附加字段单列实际门控
        # 和最近一次交给 ROS 的输入序号与类型。不能用它们推断 PWM 或桨的转速。
        permission, reason, last, kind, lock_state, held, limit = fields[11:]
        if (permission not in ("blocked", "enabled") or not re.fullmatch(r"[a-z_]{1,48}", reason)
                or not re.fullmatch(r"0|[1-9][0-9]{0,19}", last) or int(last) >= int(seq)
                or kind not in ("none", "zero", "drive") or (kind == "none") != (last == "0")
                or lock_state not in ("armed", "disarmed", "unknown")
                or not re.fullmatch(r"0|[1-9][0-9]{0,3}", held) or int(held) > 2000
                or not re.fullmatch(r"[1-9][0-9]?|100", limit)
                or (int(held) and (reason != "holding" or sent.action != "both"))
                or (permission == "enabled" and (state != "active" or lock_state != "armed"
                                                 or sent.action != "steer" or reason != "active"))):
            raise ValueError("执行门控或已发布序号不合法")
        execution = {"output_enabled": permission == "enabled", "output_reason": reason,
                     "published_sequence": last, "published_kind": kind,
                     "lock_state": lock_state, "held_ms": int(held), "limit_percent": int(limit)}
    allowed = {"hold": ("neutral", "active"), "idle": ("neutral", "ready"),
               "steer": ("ready", "active", "neutral"), "shoulder": ("neutral",),
               "both": ("neutral",), "disarm": ("neutral",),
               "stop": ("stopped",), "lost": ("lost",)}
    terminated = version == 3 and state in ("lost", "stopped")
    if (state not in allowed[sent.action] and not (version == 3 and state == "stopped")) or any(
            not re.fullmatch(r"-?(0|[1-9][0-9]{0,3})", v) for v in fields[3:11]):
        raise ValueError("回显状态或通道格式错误")
    values = list(map(int, fields[3:11]))
    if any(abs(x) > 1000 for x in values) or (state != "active" and any(values)):
        raise ValueError("回显越界或撤销时有非零意图")
    if state == "ready" and (any(abs(x) > DEADBAND for x in sent.axes) or any(sent.triggers)):
        raise ValueError("未回中却报告就绪")
    return {"sent_sequence": seq, "sequence": fields[1], "action": sent.action,
            "state": state, "axes": list(sent.axes), "triggers": list(sent.triggers), "thrusters": values,
            "stop_confirmed": sent.action == "stop" and state == "stopped", "terminal": terminated or state == "stopped",
            **execution}


class ManualClient:
    """由已确认的艇况会话拥有。断开或换艇后结束，不自动重新取得操纵。"""
    def __init__(self, host: str, port: int, session: str, current: Callable[[], bool],
                 *, reader: PadReader | None = None, vehicle_id: str = "", boot_id: str = "",
                 simulation=demo_input, target="preview", replace_preview: ManualClient | None = None,
                 recorder=None):
        # preview 只接回显端口。dry 和 live 接动力端口，由本机手柄操纵并核对艇号与启动标识。
        if target not in ("preview", "dry", "live"):
            raise ValueError("连接用途必须是 preview/dry/live")
        self._target, self._operator = target, target != "preview"
        if self._operator and (not isinstance(reader, PadReader) or not vehicle_id or not boot_id):
            raise ValueError("动力连接需要本机手柄、艇号和本次启动标识")
        if replace_preview is not None and (target != "live" or replace_preview._operator):
            raise ValueError("只能从回显切入实艇执行")
        self._previous = replace_preview
        self._from_button = replace_preview is not None
        self.take_sent = False
        self.exit_locked = False
        self._host, self._port, self._current = host, port, current
        self._reader, self._sim = reader, simulation
        self._recorder = recorder
        if self._operator:
            reader.direct = reader.operator = True
        self._vehicle_id, self._boot_id = vehicle_id, boot_id
        self.session, self.control_session = session, uuid4().hex
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True, name="auv2-manual")
        self._last = None
        self._received = 0.0
        self._error = None
        self._end_reason = None
        self._stop_cause = None
        self._waiting = "等待手柄上线、双杆回中并松开肩键和扳机" if self._operator else "正在连接艇端回显"
        self._count = 0
        self._limit_request = 0

    def start(self):
        self._thread.start()

    def set_limit(self, percent: int):
        """操作者在网页新设的限幅，单位 %。只随下一帧发一次，是否生效看艇端回执里的当前值。"""
        if type(percent) is not int or not 1 <= percent <= 100:
            raise ValueError("限幅必须是 1 到 100 的整数")
        with self._lock:
            self._limit_request = percent

    def request_stop(self, cause=None):
        if cause is not None:
            with self._lock:
                self._stop_cause = self._stop_cause or cause
        self._stop.set()

    def stop(self):
        self.request_stop()
        if self._thread.ident is not None:
            self._thread.join(2.8 if self._from_button else 1.5)

    @property
    def shutdown_pending(self):
        return self._thread.is_alive()

    def _terminal_reason(self):
        """艇端主动结束时，动力通道给出原因，回显通道只提供最终状态。"""
        if self._last and self._last["terminal"]:
            return self._last.get("output_reason", self._last["state"])
        return None

    def state_snapshot(self) -> tuple[dict, bool]:
        with self._lock:
            frame = deepcopy(self._last)
            if frame:
                frame["age_ms"] = int((monotonic() - self._received) * 1000)
                if not frame["stop_confirmed"] and (frame["age_ms"] >= 150 or self._error):
                    frame = None
            alive = self._thread.is_alive()
            waiting = self._waiting if alive else None
            end_reason = (self._end_reason or (self._stop_cause if not alive else None)
                          or self._terminal_reason() or self._error)
            return ({"echo": frame, "error": waiting or self._error, "count": self._count,
                     "end_reason": end_reason,
                     "transport": self._target,
                     "running": alive and waiting is None and end_reason is None,
                     "stop_requested": self._stop.is_set()},
                    waiting is not None)

    def snapshot(self):
        return self.state_snapshot()[0]

    def _wait_pad_ready(self) -> bool:
        """dry/live 接管前，等待指定手柄新鲜、松开使能且四轴回中。"""
        while True:
            if self._stop.is_set() or not self._current():
                with self._lock:
                    self._waiting = None
                    if not self._end_reason and not self._stop.is_set():
                        self._end_reason = "telemetry_disconnected"
                return False
            command = self._reader()
            if command.action in ("stop", "disarm"):
                with self._lock:
                    self._waiting = None
                    self._end_reason = "operator_stop"
                self._stop.set()
                LOGGER.info("AUV2 操纵尚未连接，收到手柄停止请求，已取消本轮接管。")
                return False
            reason = pad_wait_reason(command)
            if reason and self._from_button:
                # 操作员点击时已经检查过一次。之后如果掉线、按住使能或离开中位，
                # 取消本次授权，不能等到手柄重新插入或恢复中位就继续执行。
                raise ValueError("接入期间手柄状态已变化，请松开肩键和扳机、双杆回中后重新确认")
            if reason is None:
                if self._stop.is_set() or not self._current():
                    with self._lock:
                        self._waiting = None
                        if not self._end_reason and not self._stop.is_set():
                            self._end_reason = "telemetry_disconnected"
                    return False
                with self._lock:
                    self._waiting = None
                return True
            with self._lock:
                self._waiting = reason
            if self._stop.wait(0.02):
                with self._lock:
                    self._waiting = None
                return False

    def _record(self, kind: str, **values):
        if self._recorder:
            self._recorder.record_auv2(
                self.session, kind, control_session_id=self.control_session,
                source="pad" if self._reader else "sim", transport=self._target, **values)

    def _run(self):
        try:
            address = (self._host, self._port)
            if self._operator:
                if self._previous is not None:
                    # 等待在本线程内完成。艇况接收与网页退出请求不能被 join 阻塞。
                    self._previous.stop()
                    if self._previous.shutdown_pending:
                        raise RuntimeError("旧回显还未退出，本次动力连接已取消")
                    self._previous = None
                # dry / live 始终只试一次。不得在握手、接管或断线后重试。
                if not self._wait_pad_ready():
                    return
                connection = socket.create_connection(address, timeout=0.5)
            else:
                # pad / sim 可能早于艇端回显程序启动。只重试尚未建立的 TCP 连接。
                # 退避期间检查艇况、退出和 X 的事件序号，避免按过停止后又自动连接。
                next_try = 0.
                while True:
                    if self._stop.is_set() or not self._current():
                        with self._lock:
                            self._waiting = None
                            # 超过 150 ms 就不再等回显。此时 250 ms 的艇况连接可能还在。
                            self._end_reason = "telemetry_disconnected" if self._stop.is_set() else "telemetry_stale"
                        return
                    if self._reader and self._reader().action == "stop":
                        with self._lock:
                            self._waiting = None
                            self._end_reason = "operator_stop"
                        self._stop.set()
                        return
                    now = monotonic()
                    if now < next_try:
                        self._stop.wait(min(.02, next_try - now))
                        continue
                    next_try = now + PREVIEW_RETRY_S
                    try:
                        connection = socket.create_connection(address, timeout=0.5)
                    except OSError as exc:
                        with self._lock:
                            self._waiting = f"回显端口 {self._port} 未连通，正在重试。请检查艇端 echo:=true"
                        LOGGER.debug("AUV2 首次连接 %s:%d 失败：%s", *address, exc)
                        continue
                    break

            # 一旦 TCP 建立，即使收不到第一帧，也不能回到上面的重试循环。
            with connection as sock:
                with self._lock:
                    self._waiting = None
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                lines = LineReader(sock)
                if self._operator:
                    # 先核对艇号、这次开机的启动标识和空跑/实桨模式，再发本次操纵会话号接管。
                    hello = lines.read(monotonic() + 0.5, 256)
                    if hello != f"BOAT/3 {self._vehicle_id} {self._boot_id} {self._target}" or lines.buffer:
                        raise ValueError("执行端艇号、启动标识或空跑/实桨模式不符")
                    if self._from_button and not self._wait_pad_ready():
                        return
                    if not self._current() or self._stop.is_set():
                        raise ValueError("操纵握手时艇况会话已失效")
                    # 发送异常也可能已有部分字节送达。此后若没有停止回执，按未确认处理。
                    self.take_sent = True
                    sock.sendall(f"TAKE/3 {self.control_session}\n".encode("ascii"))
                self._record("manual.connected")
                self._exchange(sock, 3 if self._operator else 1, lines)
        except Exception as exc:
            with self._lock:
                self._waiting = None
                self._error = str(exc) or type(exc).__name__
            LOGGER.warning("AUV2 操纵已结束，停止待确认。%s", self._error)
        finally:
            self._record("manual.ended", error=self._error,
                         reason=self._end_reason or self._stop_cause or self._terminal_reason(),
                         stop_confirmed=bool(self._last and self._last["stop_confirmed"]))

    def _exchange(self, sock, version, lines):
        source = "pad" if self._reader else "sim"
        previous = 0
        exiting_at = None
        deadline = monotonic() + LIMIT_S
        while True:
            seq = sequence_of(lines.read(deadline), previous, version)
            if lines.buffer:
                raise ValueError("发送前收到预先生成的应答")
            previous = int(seq)
            request = self._reader() if self._reader else self._sim(self._count)
            telemetry_stale = not self._current()
            if (version == 3 and self._from_button and self._stop.is_set()
                    and not self.exit_locked and not telemetry_stale):
                # 退出先锁再断。只发零输入，最多等一次命令窗口，失败时保留未确认。
                if exiting_at is None:
                    exiting_at = monotonic()
                request = Command("disarm" if monotonic() - exiting_at < 2.1 else "stop")
            elif self._stop.is_set() or telemetry_stale:
                request = Command("stop")
            values = request.axes
            if version == 3 or request.action == "steer":
                values += request.triggers
            if version == 3:
                # 末项是限幅请求，0 表示这帧不改。艇端只在已解锁时采用，没采用的不补发。
                with self._lock:
                    values += (self._limit_request,)
                    self._limit_request = 0
            axes = " ".join(map(str, values))
            # 整帧只有一次应答，X 的 disarm 不结束 TCP。
            payload = f"AUV2/{version} {seq} {source} {request.action} {axes}\n".encode("ascii")
            sent = monotonic()
            if sent >= deadline:
                raise TimeoutError("本地采样超时")
            sock.settimeout(deadline - sent)
            # Windows 某些版本的 monotonic 分辨率低，短回环用高分辨率间隔计时。
            sent_ns = perf_counter_ns()
            sock.sendall(payload)
            # 发送成功就记一行。即使之后超时，也能按操纵会话和序号找到未获回应的指令。
            self._record("control", seq=seq, request=request,
                         limit_request_percent=values[-1] if version == 3 else None,
                         sample=self._reader.last_sample if isinstance(self._reader, PadReader) else None)
            deadline = sent + LIMIT_S
            echo = parse_echo(lines.read(deadline, 192 if version == 3 else 128),
                              seq, request, version)
            if version == 3 and self._target == "dry":
                if echo["published_kind"] != "none":
                    raise ValueError("空跑连接不应回报真实发布")
                # 空跑与执行复用同一个艇端门控。空跑的 enabled 仅是计算结果。
                echo["output_enabled"] = False
            if exiting_at is not None and request.action == "disarm":
                self.exit_locked = echo.get("output_reason") == "disarmed" and echo.get("lock_state") == "disarmed"
            received = monotonic()
            echo.update(source=source, session_id=self.session, control_session_id=self.control_session,
                        response_ms=round((perf_counter_ns() - sent_ns) / 1e6, 3))
            self._record("thrusters", seq=seq, echo=echo)
            with self._lock:
                self._last, self._received = echo, received
                self._count += 1
                # 保留停止确认和它的触发原因。150 ms 艇况中断与操作者主动按 X 分开显示。
                if telemetry_stale and echo["stop_confirmed"]:
                    self._end_reason = "telemetry_stale"
            if echo["terminal"]:
                LOGGER.info("AUV2 已撤销操纵，序号 %s，原因 %s。", seq,
                            echo.get("output_reason", echo["state"]))
                return
