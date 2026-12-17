"""URGC 的板端 Ethernet/TCP 唯一接收者。"""

from __future__ import annotations

import logging
import socket
import threading
import time
import uuid
from typing import Optional, Tuple

from .legacy_telemetry import decode_telemetry_line
from .models import LinkStatus, utc_now_iso
from .state_store import StateStore
from .session_recorder import SessionRecorder, disabled_recording_snapshot

try:
    from ..raw_telemetry import UGRAW_RENEW_S
    from ..ugcp_protocol import (
        MSG_WORM_CALIB,
        pack_worm_calib_payload,
        MSG_STREAM_CONTROL,
        MSG_CONTROL21_STREAM,
        MSG_CONTROL19_LATCHED,
        pack_control21_payload,
        pack_control_payload,
        STREAM_CTL,
        STREAM_EKF,
        STREAM_WRM,
        STREAM_BAT,
        STREAM_RDSS,
        STREAM_RAW,
        SequenceCounter,
        build_frame,
        pack_stream_control_payload,
    )
except ImportError:
    from raw_telemetry import UGRAW_RENEW_S
    from ugcp_protocol import (
        MSG_WORM_CALIB,
        pack_worm_calib_payload,
        MSG_STREAM_CONTROL,
        MSG_CONTROL21_STREAM,
        MSG_CONTROL19_LATCHED,
        pack_control21_payload,
        pack_control_payload,
        STREAM_CTL,
        STREAM_EKF,
        STREAM_WRM,
        STREAM_BAT,
        STREAM_RDSS,
        STREAM_RAW,
        SequenceCounter,
        build_frame,
        pack_stream_control_payload,
    )


LOGGER = logging.getLogger(__name__)
DEFAULT_STREAM_MASK = STREAM_EKF | STREAM_CTL | STREAM_WRM | STREAM_BAT | STREAM_RDSS
MAX_LINE_BUFFER = 64 * 1024


class EthernetRealtimeLink:
    """监听板端 TCP 客户端并把有效遥测发布到 StateStore。

    本类是 socket 的唯一所有者。遥测分级订阅兼容旧固件；手动控制服务使用
    同一发送锁、帧序号与连接身份提交直控目标和一次性双轴校准。不开通 PID 或参数写入。
    """

    def __init__(
        self,
        store: StateStore,
        *,
        host: str = "192.168.57.100",
        port: int = 8800,
        stream_mask: int = DEFAULT_STREAM_MASK,
        retry_delay_s: float = 2.0,
        recorder: Optional[SessionRecorder] = None,
        raw_capture_enabled: bool = False,
    ) -> None:
        self._store = store
        self._recorder = recorder
        self._host = host
        self._port = int(port)
        self._stream_mask = int(stream_mask) | (STREAM_RAW if raw_capture_enabled else 0)
        self._raw_last_renew_s = 0.0
        if self._stream_mask & STREAM_RAW and recorder is None:
            LOGGER.warning("UART7原始采集已启用，但记录器关闭：仅接收转发数据，不落盘")
        self._retry_delay_s = float(retry_delay_s)
        self._sequence = SequenceCounter()
        self._stop_event = threading.Event()
        self._listening_event = threading.Event()
        self._socket_lock = threading.Lock()
        self._send_lock = threading.RLock()
        self._connection_session: Optional[str] = None
        self._listener: Optional[socket.socket] = None
        self._connection: Optional[socket.socket] = None
        self._bound_endpoint: Optional[Tuple[str, int]] = None
        self._thread: Optional[threading.Thread] = None

        # 构造时即校验掩码，避免线程启动后才暴露配置错误。
        pack_stream_control_payload(self._stream_mask)
        if not 0 <= self._port <= 65535:
            raise ValueError("port 必须在 0..65535")
        if self._retry_delay_s <= 0.0:
            raise ValueError("retry_delay_s 必须大于 0")

    @property
    def configured_endpoint(self) -> Tuple[str, int]:
        return self._host, self._port

    def recording_snapshot(self) -> dict:
        return self._recorder.snapshot() if self._recorder else disabled_recording_snapshot()

    @property
    def bound_endpoint(self) -> Optional[Tuple[str, int]]:
        with self._socket_lock:
            return self._bound_endpoint

    def wait_until_listening(self, timeout_s: float) -> bool:
        return self._listening_event.wait(timeout_s)

    @property
    def shutdown_pending(self) -> bool:
        """接收与记录任一线程仍存活时，应用生命周期继续等待收尾。"""
        receiver_alive = self._thread is not None and self._thread.is_alive()
        recorder_alive = (self._recorder is not None
                          and bool(getattr(self._recorder, "shutdown_pending", False)))
        return receiver_alive or recorder_alive

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._listening_event.clear()
        self._thread = threading.Thread(
            target=self._run,
            name="urgc-ethernet-link",
            daemon=True,
        )
        self._thread.start()

    def stop(self, timeout_s: float = 3.0) -> None:
        self._stop_event.set()
        with self._socket_lock:
            listener = self._listener
            connection = self._connection
        deadline = time.monotonic() + max(0.0, timeout_s)
        # 接收者在最多0.5秒的recv超时后自行发全关，避免第二个线程竞争发送。
        if self._stream_mask & STREAM_RAW and self._thread is not None:
            self._thread.join(timeout=min(0.6, max(0.0, timeout_s)))
        self._close_socket(connection)
        self._close_socket(listener)
        if self._thread is not None:
            self._thread.join(timeout=max(0.0, deadline - time.monotonic()))
            if self._thread.is_alive():
                # 保留引用，既不误报收尾完成，也不允许 start 创建第二个接收者。
                LOGGER.warning("设备接收线程仍在退出，继续等待收尾")
            else:
                self._thread = None
        # 活着的接收者还会提交残片和 session.end；由它的 finally 按顺序停记录。
        # 接收者已退出或从未启动时在此补收尾，重复 stop 仍然幂等。
        if self._recorder is not None and self._thread is None:
            self._recorder.stop()

    @staticmethod
    def _close_socket(sock: Optional[socket.socket]) -> None:
        if sock is None:
            return
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass

    def _set_listener(self, listener: Optional[socket.socket]) -> None:
        with self._socket_lock:
            self._listener = listener
            if listener is None:
                self._bound_endpoint = None
            else:
                host, port = listener.getsockname()[:2]
                self._bound_endpoint = str(host), int(port)

    def _set_connection(self, connection: Optional[socket.socket], session_id: Optional[str] = None) -> None:
        with self._send_lock, self._socket_lock:
            self._connection = connection
            self._connection_session = session_id

    def _run(self) -> None:
        try:
            while not self._stop_event.is_set():
                listener: Optional[socket.socket] = None
                try:
                    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    listener.bind((self._host, self._port))
                    listener.listen(1)
                    listener.settimeout(0.5)
                    self._set_listener(listener)
                    self._listening_event.set()
                    self._store.set_link(LinkStatus.WAITING)
                    LOGGER.info("URGC device link listening on %s:%d", *listener.getsockname()[:2])

                    while not self._stop_event.is_set():
                        try:
                            connection, address = listener.accept()
                        except socket.timeout:
                            continue
                        except OSError:
                            if self._stop_event.is_set():
                                break
                            raise
                        self._handle_connection(connection, address)
                except OSError as exc:
                    if not self._stop_event.is_set():
                        LOGGER.warning("URGC device link error: %s", exc)
                        self._store.set_link(LinkStatus.ERROR, last_error=str(exc))
                        self._stop_event.wait(self._retry_delay_s)
                finally:
                    self._set_listener(None)
                    self._close_socket(listener)
        finally:
            self._set_connection(None)
            self._store.set_link(LinkStatus.STOPPED)
            if self._recorder is not None:
                # _handle_connection 已先提交会话结束事件，再关闭记录队列消费者。
                self._recorder.stop()

    def _handle_connection(
        self,
        connection: socket.socket,
        address: Tuple[str, int],
    ) -> None:
        session_id = uuid.uuid4().hex
        peer = "{}:{}".format(address[0], address[1])
        reason = "peer_closed"
        if self._recorder is not None:
            self._recorder.begin_session(session_id, peer)
        self._set_connection(connection, session_id)
        connection.settimeout(0.5)
        self._store.clear_session_telemetry()
        self._store.set_link(
            LinkStatus.CONNECTED,
            peer=peer,
            session_id=session_id,
        )

        try:
            self._send_stream_subscription(connection)
            reason = self._receive_lines(connection, session_id)
        except OSError as exc:
            reason = str(exc)
        finally:
            if self._stream_mask & STREAM_RAW:
                try:
                    self._send_stream_mask(connection, 0)
                except OSError:
                    pass
            self._set_connection(None)
            self._close_socket(connection)
            if self._recorder is not None:
                self._recorder.end_session("station_stopped" if self._stop_event.is_set() else reason)

        if not self._stop_event.is_set():
            self._store.set_link(LinkStatus.DISCONNECTED, last_error=reason)

    def _send_stream_subscription(self, connection: socket.socket, *, renew: bool = False) -> None:
        masks = [self._stream_mask]
        if not renew:
            base = self._stream_mask & ~STREAM_RAW
            # 旧固件会整包拒绝未知位；默认0x0D→0x1D→0x3D逐级兼容。
            # RAW仅在末包启用，续租只发最终掩码，不能插入关闭RAW的包。
            masks = [base & ~(STREAM_BAT | STREAM_RDSS)]
            if base & STREAM_BAT:
                masks.append(base & ~STREAM_RDSS)
            masks.append(base)
            if self._stream_mask & STREAM_RAW:
                masks.append(self._stream_mask)
        for mask in dict.fromkeys(masks):
            self._send_stream_mask(connection, mask)
        if self._stream_mask & STREAM_RAW:
            self._raw_last_renew_s = time.monotonic()

    def _send_stream_mask(self, connection: socket.socket, mask: int) -> None:
        with self._send_lock:
            frame = build_frame(MSG_STREAM_CONTROL, pack_stream_control_payload(mask), self._sequence.next())
            connection.sendall(frame)
            self._store.mark_tx()

    def record_control(self, session_id: str, event: dict) -> None:
        """只把事件写进它绑定的连接会话，重连后的日志不接收旧控制事件。"""
        with self._send_lock:
            if self._recorder is not None and self._connection_session == session_id:
                self._recorder.record_control(event)

    def prepare_manual(self, session_id: str) -> bool:
        """在当前连接上确保控制反馈已订阅，继续复用相同帧序列与发送锁。"""
        with self._send_lock:
            if self._connection is None or self._connection_session != session_id:
                return False
            self._stream_mask |= STREAM_CTL | STREAM_WRM
            try:
                self._send_stream_subscription(self._connection, renew=bool(self._stream_mask & STREAM_RAW))
                return True
            except OSError:
                return False

    def send_manual_packet(self, session_id: str, packet: dict, *, latched: bool = False,
                           context: Optional[dict] = None, guard=None) -> dict:
        """订阅和控制共用发送锁；发送前重新核对连接及租约，不缓存运动包。"""
        payload = pack_control_payload(**packet) if latched else pack_control21_payload(**packet)
        msg_type = MSG_CONTROL19_LATCHED if latched else MSG_CONTROL21_STREAM
        event = {"type": "control.command", "session_id": session_id,
                 "host_iso": utc_now_iso(), "packet": dict(packet),
                 "message_type": msg_type, "context": context or {},
                 "success": False, "error": None, "sequence": None,
                 "send_start_ns": None, "send_end_ns": None}
        with self._send_lock:
            connection = self._connection
            if connection is None or self._connection_session != session_id or self._stop_event.is_set():
                event["error"] = "设备连接已变化"
                return event
            if guard is not None and not guard():
                event["error"] = "发送前控制会话已失效"
                return event
            event["sequence"] = self._sequence.next()
            frame = build_frame(msg_type, payload, event["sequence"])
            try:
                event["send_start_ns"] = time.monotonic_ns()
                connection.sendall(frame)
                event["success"] = True
                self._store.mark_tx()
            except OSError as exc:
                event["error"] = str(exc) or type(exc).__name__
                # 部分发送后协议字节边界未知，关闭本连接并由原接收线程收尾。
                self._close_socket(connection)
            finally:
                event["send_end_ns"] = time.monotonic_ns()
                if self._recorder is not None:
                    try:
                        self._recorder.record_control(event)
                    except Exception as exc:
                        event["recording_error"] = str(exc) or type(exc).__name__
                        LOGGER.error("控制记录失败：%s", event["recording_error"])
        return event

    def send_worm_calibration(self, session_id: str, action: str, request_id: str, *, guard) -> dict:
        """只写一帧 0x06。等待发送锁期间艇端可能已经完成，必须在锁内再判一次。"""
        if action not in ("start", "cancel") or not request_id or not callable(guard):
            raise ValueError("双轴校准请求无效")
        event = {"type": "calibration.command", "session_id": session_id,
                 "request_id": request_id, "action": action, "host_iso": utc_now_iso(),
                 "message_type": MSG_WORM_CALIB, "sequence": None, "success": False,
                 "send_start_ns": None, "send_end_ns": None, "error": None}
        with self._send_lock:
            connection = self._connection
            if (not session_id or connection is None or self._connection_session != session_id
                    or self._stop_event.is_set()):
                event["error"] = "设备连接已变化"
                return event
            if not guard():
                event["error"] = "双轴状态已变化，未发送"
                return event
            event["sequence"] = self._sequence.next()
            payload = pack_worm_calib_payload(action == "start")
            frame = build_frame(MSG_WORM_CALIB, payload, event["sequence"])
            try:
                event["send_start_ns"] = time.monotonic_ns()
                connection.sendall(frame)
                event["success"] = True
                self._store.mark_tx()
            except OSError as exc:
                # 不能确定对端已收到几个字节，关闭这次连接，禁止重发。
                event["error"] = str(exc) or type(exc).__name__
                self._close_socket(connection)
            finally:
                event["send_end_ns"] = time.monotonic_ns()
                try:
                    self.record_control(session_id, event)
                except Exception as exc:
                    event["recording_error"] = str(exc) or type(exc).__name__
                    LOGGER.error("双轴校准记录失败：%s", event["recording_error"])
        return event

    def _renew_raw_subscription(self, connection: socket.socket, now: Optional[float] = None) -> None:
        if (self._stream_mask & STREAM_RAW and
                (time.monotonic() if now is None else now) - self._raw_last_renew_s >= UGRAW_RENEW_S):
            self._send_stream_subscription(connection, renew=True)

    def _receive_lines(self, connection: socket.socket, session_id: str) -> str:
        line_buffer = ""
        received_ns = None
        received_at = None

        def finish(reason: str) -> str:
            # 断线留下的不完整外包也入日志，不能悄悄当成没有收到。
            if line_buffer.startswith("$UGRAW") and self._recorder is not None:
                self._recorder.record(line_buffer, None, received_ns=received_ns, received_at=received_at)
            return reason

        while not self._stop_event.is_set():
            try:
                self._renew_raw_subscription(connection)
                data = connection.recv(4096)
            except socket.timeout:
                continue
            except ConnectionResetError:
                return finish("connection_reset")
            except OSError:
                finish("socket_error")
                raise

            if not data:
                return finish("peer_closed")

            received_ns, received_at = time.monotonic_ns(), utc_now_iso()

            line_buffer += data.decode("ascii", errors="replace")
            if len(line_buffer) > MAX_LINE_BUFFER:
                finish("line_too_long")
                line_buffer = ""
                LOGGER.warning("URGC cleared an oversized device line buffer")
                continue

            while True:
                newline_index = line_buffer.find("\n")
                if newline_index < 0:
                    break
                raw_line = line_buffer[:newline_index + 1]
                line = line_buffer[:newline_index]
                # 只去掉正常 CRLF 的一个 CR，额外 CR 留给解析器判坏帧。
                if line.endswith("\r"):
                    line = line[:-1]
                line_buffer = line_buffer[newline_index + 1:]
                is_raw = line.startswith("$UGRAW")
                decoded = decode_telemetry_line(raw_line if is_raw else line)
                state_sample = None
                duplicate = None
                if decoded is not None and not is_raw:
                    # 发布和提取快照在同一把锁下完成，日志记录与网页采用同一个结果。
                    _generation, state_sample, duplicate = self._store.publish_and_snapshot(
                        decoded.topic,
                        decoded.data,
                        source="ethernet_tcp",
                        device_tick_ms=decoded.device_tick_ms,
                        session_id=session_id,
                        stale_after_ms=decoded.stale_after_ms,
                    )
                if self._recorder is not None:
                    self._recorder.record(
                        raw_line if is_raw else line, decoded,
                        received_ns=received_ns, received_at=received_at,
                        state_sample=state_sample, duplicate=duplicate,
                    )

        return finish("station_stopped")
