"""URGC 的艇端任务会话。只有本机控制网页可以提交命令，后台心跳代表笔记本。"""
from __future__ import annotations

import copy
import hashlib
import json
import os
import re
import socket
import threading
import uuid

from .models import utc_now_iso


class MissionClient:
    def __init__(self, vehicle, origin, port=None):
        if origin not in {"live", "fixture"}:
            raise ValueError("任务来源必须是 live 或 fixture")
        self.vehicle = vehicle
        self.origin = origin
        self.port = port or int(os.getenv("URGC_MISSION_PORT", "8811"))
        station = hashlib.sha256(socket.gethostname().encode()).hexdigest()[:24]
        self.station = os.getenv("URGC_STATION_ID", station)
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,96}", self.station):
            raise ValueError("URGC_STATION_ID 格式有误")
        self._wire = threading.Lock()
        self._view_lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._peer = self._reader = None
        self._boot = self._ticket = None
        self._session_id = None
        self._view = dict(connected=False, origin=origin, mission=None, last_confirmed_at=None,
                          reason="等待艇端任务服务", boot_id=None)

    def snapshot(self):
        with self._view_lock:
            return copy.deepcopy(self._view)

    def session_id(self):
        with self._view_lock:
            return self._session_id

    def _close(self, reason):
        for stream in (self._reader, self._peer):
            if stream:
                stream.close()
        self._reader = self._peer = None
        self._boot = self._ticket = None
        with self._view_lock:
            self._session_id = None
            self._view.update(connected=False, reason=reason)

    def _exchange(self, op, fields=None):
        envelope = dict(v=1, vehicle_id=self.vehicle, origin=self.origin,
                        station_id=self.station, op=op, boot_id=self._boot, ticket=self._ticket)
        envelope.update(fields or {})
        self._peer.sendall(json.dumps(envelope, allow_nan=False).encode() + b"\n")
        raw = self._reader.readline(65537)
        if not raw.endswith(b"\n") or len(raw) > 65536:
            raise OSError("艇端应答不完整")
        reply = json.loads(raw)
        if not isinstance(reply, dict) or type(reply.get("ok")) is not bool:
            raise ValueError("艇端应答格式错误")
        if reply["ok"]:
            if reply.get("vehicle_id") != self.vehicle or reply.get("origin") != self.origin:
                raise ValueError("艇端身份或执行器来源不匹配")
            if op == "query" and reply.get("mission_lookup") == "journal_unavailable":
                return {"ok": False, "reason": "mission_lookup_unavailable"}
            if fields and "request_id" in fields and reply.get("request_id") != fields["request_id"]:
                raise ValueError("艇端应答的请求编号不匹配")
            if op == "hello":
                self._boot = reply["boot_id"]
            elif op in {"heartbeat", "query"} and reply["boot_id"] != self._boot:
                raise ValueError("艇端重新启动")
            if op in {"hello", "heartbeat"}:
                self._ticket = reply["ticket"]
                with self._view_lock:
                    if op == "hello":
                        self._session_id = uuid.uuid4().hex
                    self._view.update(connected=op == "heartbeat", boot_id=self._boot,
                                      mission=reply["mission"], reason=None, last_confirmed_at=utc_now_iso(),
                                      journal_pending=bool(reply.get("journal_pending")))
        return reply

    def _run(self):
        while not self._stop.is_set():
            with self._wire:
                try:
                    if self._peer is None:
                        self._peer = socket.create_connection(("127.0.0.1", self.port), timeout=0.8)
                        self._reader = self._peer.makefile("rb")
                        reply = self._exchange("hello")
                        if not reply["ok"]:
                            raise ValueError(reply["reason"])
                    reply = self._exchange("heartbeat")
                    if not reply["ok"]:
                        raise ValueError(reply["reason"])
                except (OSError, ValueError, KeyError) as exc:
                    self._close(str(exc))
            self._stop.wait(0.5)
        with self._wire:
            self._close("台站退出")

    def start(self):
        self._thread = threading.Thread(target=self._run, name="urgc-mission", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread:
            self._thread.join(3)

    @property
    def shutdown_pending(self):
        return self._thread is not None and self._thread.is_alive()

    def command(self, message, *, expected_session=None):
        """一次发送、一次应答。写入后掉线只报告结果待核，重连从艇端账本查回。"""
        if not isinstance(message, dict):
            return {"ok": False, "reason": "invalid_message"}
        op = message.get("op")
        fields = {"start": {"request_id", "mission_id", "goal"}, "stop": {"request_id", "mission_id"},
                  "stop_active": {"request_id"}, "query": {"mission_id"}}
        if not isinstance(op, str) or op not in fields or set(message) != (fields[op] | {"op"}):
            return {"ok": False, "reason": "invalid_message"}
        if not self._wire.acquire(timeout=0.15):
            return {"ok": False, "reason": "link_busy_retry"}
        try:
            if self._ticket is None or self._stop.is_set():
                return {"ok": False, "reason": "mission_link_offline"}
            if op == "start" and expected_session is not None and expected_session != self.session_id():
                return {"ok": False, "reason": "mission_session_changed"}
            return self._exchange(op, {key: message[key] for key in fields[op]})
        except (OSError, KeyError, ValueError) as exc:
            self._close(str(exc))
            return {"ok": False, "reason": "result_unconfirmed_query_by_id"}
        finally:
            self._wire.release()
