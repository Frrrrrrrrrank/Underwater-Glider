"""URGC 的 AUV2 操纵端。一次显式启动只建立一条会话，网页不负责给艇续期。"""
from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass
import logging
from math import isfinite
import re
import socket
import ssl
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
    """顺序为 LX、LY、RX、RY。输入在艇端只做一次死区和混控。"""
    action: str
    axes: tuple[int, int, int, int] = ZERO

    def __post_init__(self):
        if self.action not in ("idle", "hold", "lost", "stop") or len(self.axes) != 4:
            raise ValueError("需要合法动作和四轴")
        if any(type(v) is not int or abs(v) > 1000 for v in self.axes):
            raise ValueError("轴值必须是 [-1000, 1000] 的整数")
        if self.action in ("lost", "stop") and self.axes != ZERO:
            raise ValueError("停止和丢失输入必须清零")


class PadReader:
    """只读选定槽位。短按停止、短暂拔出和松开使能都留有事件计数。"""
    def __init__(self, preview, index: int = 0, clock=monotonic):
        if type(index) is not int or not 0 <= index <= 3:
            raise ValueError("需要固定的 XInput 槽位 0..3")
        self.preview, self.index, self.clock = preview, index, clock
        self._events = None

    def __call__(self) -> Command:
        sample, running = self.preview.control_sample(self.index)
        events = (sample.exit_seq, sample.loss_seq, sample.release_seq)
        old = self._events or events
        self._events = events
        if sample.button_x or events[0] != old[0]:
            return Command("stop")
        axes = (sample.left_x, sample.forward, sample.right_x, sample.right_y)
        if (not running or sample.index != self.index or not sample.connected
                or not 0 <= self.clock() - sample.sample_time < 0.100
                or events[1] != old[1] or (events[2] != old[2] and sample.left_bumper)
                or any(type(v) not in (float, int) or not isfinite(v) or abs(v) > 1 for v in axes)):
            return Command("lost")
        return Command("hold" if sample.left_bumper else "idle", tuple(round(x * 1000) for x in axes))


def _pad_wait_reason(command: Command) -> str | None:
    """dry/execute 建链前只接受新鲜、松开使能且四轴在死区内的手柄输入。"""
    if command.action == "idle" and all(abs(axis) <= DEADBAND for axis in command.axes):
        return None
    if command.action == "hold":
        return "等待松开使能并四轴回中"
    if command.action == "idle":
        return "等待手柄四轴回中"
    return "等待指定手柄上线并松开使能回中"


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
    if version not in (1, 2) or len(fields) != (15 if version == 2 else 11) or (
            fields[:2] != ["ECHO/" + str(version), seq]):
        raise ValueError("回显和发送序号不一致")
    state = fields[2]
    execution = {}
    if version == 2:
        # 仅在双向证书连接上解析执行状态。首 8 路始终是请求，后四项单列实际门控
        # 和最近一次交给 ROS 的输入序号与类型。不能用它们推断 PWM 或桨的转速。
        permission, reason, last, kind = fields[11:]
        if (permission not in ("blocked", "enabled") or not re.fullmatch(r"[a-z_]{1,48}", reason)
                or not re.fullmatch(r"0|[1-9][0-9]{0,19}", last) or int(last) >= int(seq)
                or kind not in ("none", "zero", "drive") or (kind == "none") != (last == "0")
                or (permission == "enabled" and state != "active")):
            raise ValueError("执行门控或已发布序号不合法")
        execution = {"output_enabled": permission == "enabled", "output_reason": reason,
                     "published_sequence": last, "published_kind": kind}
    allowed = {"hold": ("neutral", "active"), "idle": ("neutral", "ready"),
               "stop": ("stopped",), "lost": ("lost",)}
    terminated = version == 2 and state in ("lost", "stopped")
    if (state not in allowed[sent.action] and not (version == 2 and state == "stopped")) or any(
            not re.fullmatch(r"-?(0|[1-9][0-9]{0,3})", v) for v in fields[3:11]):
        raise ValueError("回显状态或通道格式错误")
    values = list(map(int, fields[3:11]))
    if any(abs(x) > 1000 for x in values) or (state != "active" and any(values)):
        raise ValueError("回显越界或撤销时有非零意图")
    if state == "ready" and any(abs(x) > DEADBAND for x in sent.axes):
        raise ValueError("未回中却报告就绪")
    return {"sent_sequence": seq, "sequence": fields[1], "action": sent.action,
            "state": state, "axes": list(sent.axes), "thrusters": values,
            "stop_confirmed": state == "stopped", "terminal": terminated or state == "stopped",
            **execution}


class ManualClient:
    """由已确认的艇况会话拥有。断开或换艇后结束，不自动重新取得操纵。"""
    def __init__(self, host: str, port: int, session: str, current: Callable[[], bool],
                 *, reader: PadReader | None = None, tls: ssl.SSLContext | None = None,
                 vehicle_id: str = "", boot_id: str = "", simulation=demo_input, target="dry"):
        if target not in ("dry", "live") or (target == "live" and not tls):
            raise ValueError("真实执行必须走显式选择的专用连接")
        self._target = target
        if tls is not None and (not isinstance(reader, PadReader) or not vehicle_id or not boot_id
                                or tls.verify_mode != ssl.CERT_REQUIRED or not tls.check_hostname):
            raise ValueError("执行连接必须校验艇端身份并使用手柄")
        self._host, self._port, self._current = host, port, current
        self._reader, self._tls, self._sim = reader, tls, simulation
        self._vehicle_id, self._boot_id = vehicle_id, boot_id
        self.session, self.control_session = session, uuid4().hex
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._run, daemon=True, name="auv2-manual")
        self._last = None
        self._received = 0.0
        self._error = None
        self._end_reason = None
        self._waiting = "等待指定手柄上线并松开使能回中" if tls is not None else "正在连接艇端回显"
        self._count = 0

    def start(self):
        self._thread.start()

    def request_stop(self):
        self._stop.set()

    def stop(self):
        self.request_stop()
        if self._thread.ident is not None:
            self._thread.join(1.5)

    @property
    def shutdown_pending(self):
        return self._thread.is_alive()

    def state_snapshot(self) -> tuple[dict, bool]:
        with self._lock:
            frame = deepcopy(self._last)
            if frame:
                frame["age_ms"] = int((monotonic() - self._received) * 1000)
                if not frame["stop_confirmed"] and (frame["age_ms"] >= 150 or self._error):
                    frame = None
            alive = self._thread.is_alive()
            waiting = self._waiting if alive else None
            end_reason = self._end_reason or (self._last.get("output_reason", self._last["state"])
                                              if self._last and self._last["terminal"] else self._error)
            return ({"echo": frame, "error": waiting or self._error, "count": self._count,
                     "end_reason": end_reason,
                     "transport": self._target if self._tls else "preview",
                     "running": alive and waiting is None and end_reason is None,
                     "stop_requested": self._stop.is_set()},
                    waiting is not None)

    def snapshot(self):
        return self.state_snapshot()[0]

    def _wait_pad_ready(self) -> bool:
        """dry/execute 建立 TLS 会话前，等待指定手柄新鲜、松开使能且四轴回中。"""
        while True:
            if self._stop.is_set() or not self._current():
                with self._lock:
                    self._waiting = None
                    if not self._end_reason and not self._stop.is_set():
                        self._end_reason = "telemetry_disconnected"
                return False
            command = self._reader()
            if command.action == "stop":
                with self._lock:
                    self._waiting = None
                    self._end_reason = "operator_stop"
                self._stop.set()
                LOGGER.info("AUV2 操纵尚未连接，收到手柄停止请求，已取消本轮接管。")
                return False
            reason = _pad_wait_reason(command)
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

    def _run(self):
        try:
            address = (self._host, self._port)
            if self._tls is not None:
                # dry / execute 始终只试一次。不得在握手、接管或断线后重试。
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
                            self._waiting = f"回显端口 {self._port} 未连通，正在重试。检查 echo:=true，若重启网关也要重启 URGC"
                        LOGGER.debug("AUV2 首次连接 %s:%d 失败：%s", *address, exc)
                        continue
                    break

            # 一旦 TCP 建立，即使收不到第一帧，也不能回到上面的重试循环。
            with connection as sock:
                with self._lock:
                    self._waiting = None
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if self._tls:
                    with self._tls.wrap_socket(sock, server_hostname=self._vehicle_id) as secure:
                        # 证书与艇号对应。握手再绑定这次艇况启动标识和新操纵会话。
                        lines = LineReader(secure)
                        hello = lines.read(monotonic() + 0.5, 256)
                        if hello != f"BOAT/2 {self._vehicle_id} {self._boot_id} {self._target}" or lines.buffer:
                            raise ValueError("执行端和艇况身份不符")
                        if not self._current() or self._stop.is_set():
                            raise ValueError("操纵握手时艇况会话已失效")
                        secure.sendall(f"TAKE/2 {self.control_session}\n".encode("ascii"))
                        self._exchange(secure, 2, lines)
                else:
                    self._exchange(sock, 1, LineReader(sock))
        except Exception as exc:
            with self._lock:
                self._waiting = None
                self._error = str(exc) or type(exc).__name__
            LOGGER.warning("AUV2 操纵已结束，停止待确认。%s", self._error)

    def _exchange(self, sock, version, lines):
        source = "pad" if self._reader else "sim"
        previous = 0
        deadline = monotonic() + LIMIT_S
        while True:
            seq = sequence_of(lines.read(deadline), previous, version)
            if lines.buffer:
                raise ValueError("发送前收到预先生成的应答")
            previous = int(seq)
            request = self._reader() if self._reader else self._sim(self._count)
            telemetry_stale = not self._stop.is_set() and not self._current()
            if self._stop.is_set() or telemetry_stale:
                request = Command("stop")
            axes = " ".join(map(str, request.axes))
            payload = f"AUV2/{version} {seq} {source} {request.action} {axes}\n".encode("ascii")
            sent = monotonic()
            if sent >= deadline:
                raise TimeoutError("本地采样超时")
            sock.settimeout(deadline - sent)
            # Windows 某些版本的 monotonic 分辨率低，短回环用高分辨率间隔计时。
            sent_ns = perf_counter_ns()
            sock.sendall(payload)
            deadline = sent + LIMIT_S
            echo = parse_echo(lines.read(deadline, 192 if version == 2 else 128),
                              seq, request, version)
            if version == 2 and self._target == "dry" and echo["published_kind"] != "none":
                raise ValueError("空跑连接不应回报真实发布")
            received = monotonic()
            echo.update(source=source, session_id=self.session, control_session_id=self.control_session,
                        response_ms=round((perf_counter_ns() - sent_ns) / 1e6, 3))
            with self._lock:
                self._last, self._received = echo, received
                self._count += 1
                # 保留停止确认和它的触发原因。150 ms 艇况中断与操作者主动按 X 分开显示。
                if telemetry_stale and version == 1 and echo["stop_confirmed"]:
                    self._end_reason = "telemetry_stale"
            if echo["terminal"]:
                LOGGER.info("AUV2 已撤销操纵，序号 %s，原因 %s。", seq,
                            echo.get("output_reason", echo["state"]))
                return
