"""不连接硬件。验证 URGC 后台使用的会话、接收时钟、XInput 和 TCP 配对规则。"""
from __future__ import annotations

import asyncio
from dataclasses import replace
import json
import os
from pathlib import Path
import shutil
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
from time import monotonic, sleep
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gamepad_control import GamepadSnapshot, GamepadService  # noqa: E402
from groundstation.auv2_link import Settings, parse_frame, Auv2Link  # noqa: E402
from groundstation.auv2_manual import (  # noqa: E402
    Command, LineReader, ManualClient, PadReader, parse_echo, sequence_of,
)
from groundstation.models import LinkStatus  # noqa: E402
from groundstation.state_store import StateStore  # noqa: E402


def sample():
    groups = {
        "auv_attitude": {"roll_deg": 2.0, "pitch_deg": -3.5, "yaw_deg": None},
        "auv_estimator": {"reset_count": 2, "status_fresh": False, "disarmed": None},
        "auv_depth": {"depth_m": .1, "vertical_speed_m_s": -.24},
        "auv_pressure": {"device_id": 5142033, "pressure_pa": 102281., "surface_pa": 101300.},
    }
    return {"v": 1, "vehicle_type": "auv2", "vehicle_id": "auv2-lab", "origin": "sim",
            "seq": 1, "boot_id": "boot-test",
            "samples": {k: {"ttl_ms": 250, "age_ms": 20, "sample_us": 100000, "valid": True,
                            "reason": "ok", "data": v} for k, v in groups.items()}}


def _read_line(sock: socket.socket, timeout: float = 1.0) -> str:
    sock.settimeout(timeout)
    data = bytearray()
    while not data.endswith(b"\n"):
        chunk = sock.recv(1)
        if not chunk:
            raise ConnectionError("peer closed before newline")
        data.extend(chunk)
    return data[:-1].decode("ascii")


def _wait_until(predicate, timeout: float = 2.0, interval: float = 0.002) -> bool:
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        if predicate():
            return True
        sleep(interval)
    return bool(predicate())


class _LiveHoldPreview:
    def control_sample(self, index):
        return (GamepadSnapshot(index, connected=True, sample_time=monotonic(),
                                left_x=-0.5, forward=0.6, right_x=0.2, right_y=-0.3,
                                left_bumper=True), True)


class Integration(unittest.TestCase):
    def setUp(self):
        self.cfg = Settings("127.0.0.1", "auv2-lab", origin="sim")

    def test_reject_wrong_boat_and_origin(self):
        for changes in ({"origin": "live"}, {"vehicle_id": "other"}, {"seq": 0},
                        {"v": True}, {"vehicle_type": "glider"}, {"boot_id": ""}):
            with self.assertRaises(ValueError):
                parse_frame(json.dumps(sample() | changes).encode(), self.cfg)
        with self.assertRaises(ValueError):
            Settings("127.0.0.1", "auv2-lab", origin="sim", manual="execute", manual_port=17883)
        with self.assertRaises(ValueError):
            ManualClient("127.0.0.1", 17883, "s", lambda: True, target="live")

    def test_bad_measurement_and_unknown_groups(self):
        for data in ({"pitch_deg": float("nan")}, {"roll_deg": 181}, {"pitch_deg": None}):
            frame = sample()
            frame["samples"]["auv_attitude"]["data"].update(data)
            with self.assertRaises(ValueError):
                parse_frame(json.dumps(frame).encode(), self.cfg)
        frame = sample()
        frame["samples"]["future"] = {}
        self.assertNotIn("future", parse_frame(json.dumps(frame).encode(), self.cfg)["samples"])
        with self.assertRaises(ValueError):
            parse_frame(json.dumps(frame).replace('"v": 1', '"v": 1, "v": 1').encode(), self.cfg)

    def test_clock_session_and_immediate_revocation(self):
        t = [10.0]
        store = StateStore(clock=lambda: t[0], required_topics=("auv_attitude",))
        store.set_link(LinkStatus.CONNECTED, session_id="A")
        identity = {"model": "AUV2", "session_id": "A"}
        groups = sample()["samples"]
        self.assertTrue(store.publish_auv2(identity, groups))
        first = store.read()[1]
        self.assertTrue(first["state"]["overall_fresh"])
        self.assertEqual(first["telemetry"]["auv_attitude"]["quality"]["status"], "valid")
        self.assertIsNone(first["telemetry"]["auv_attitude"]["data"]["yaw_deg"])
        t[0] += .24
        store.publish_auv2(identity, groups)
        self.assertFalse(store.read()[1]["telemetry"]["auv_attitude"]["fresh"])
        for g in groups.values():
            g["sample_us"] += 10000
        store.publish_auv2(identity, groups)
        groups["auv_depth"].update(valid=False, reason="reset")
        store.publish_auv2(identity, groups)
        s = store.read()[1]["telemetry"]
        self.assertEqual(s["auv_depth"]["quality"]["status"], "invalid")
        self.assertEqual(s["auv_attitude"]["quality"]["status"], "valid")
        store.set_link(LinkStatus.DISCONNECTED)
        store.set_link(LinkStatus.CONNECTED, session_id="B")
        self.assertFalse(store.publish_auv2(identity, groups))
        self.assertNotIn("vehicle", store.read()[1])
        self.assertFalse(store.read()[1]["telemetry"])

    def test_reconnect_retains_only_stop_reason(self):
        link = Auv2Link(StateStore(), self.cfg, None)
        link._manual = ManualClient("127.0.0.1", 17882, "old", lambda: False)
        snapshot = {"vehicle": {"session_id": "new"}}
        link.decorate(snapshot)
        self.assertNotIn("control_session_id", snapshot["vehicle"])
        self.assertIsNone(snapshot["auv_echo"])
        self.assertTrue(snapshot["auv_manual"]["restart_required"])
        self.assertFalse(snapshot["auv_manual"]["stop_confirmed"])
        self.assertEqual(snapshot["auv_manual"]["end_reason"], "telemetry_disconnected")

        # 同艇况会话下，若操纵以非 stopped 终态（如 v2 lost）退出，也必须撤掉旧控制会话且标记未确认。
        lost_manual = ManualClient("127.0.0.1", 17882, "same", lambda: True)
        lost_echo = parse_echo(
            "ECHO/2 2 lost 0 0 0 0 0 0 0 0 blocked pad_lost 1 zero",
            "2", Command("lost"), 2,
        )
        lost_echo.update(source="pad", session_id="same", control_session_id=lost_manual.control_session)
        lost_manual._last, lost_manual._received = lost_echo, monotonic()
        link._manual = lost_manual
        same_snap = {"vehicle": {"session_id": "same"}}
        link.decorate(same_snap)
        self.assertNotIn("control_session_id", same_snap["vehicle"])
        self.assertIsNone(same_snap["auv_echo"])
        self.assertFalse(same_snap["auv_manual"]["running"])
        self.assertTrue(same_snap["auv_manual"]["restart_required"])
        self.assertFalse(same_snap["auv_manual"]["stop_confirmed"])
        self.assertEqual(same_snap["auv_manual"]["end_reason"], "pad_lost")

    def test_auv2_environment_isolates_h7(self):
        from groundstation.app import create_app
        env = {"URGC_VEHICLE": "auv2", "URGC_AUV2_ID": "auv2-lab",
               "URGC_AUV2_HOST": "127.0.0.1", "URGC_AUV2_ORIGIN": "sim",
               "URGC_AUV2_MANUAL": "sim"}
        with patch.dict(os.environ, env, clear=True):
            app = create_app()
            self.assertIsInstance(app.state.device_link, Auv2Link)
            self.assertFalse(app.state.manual_control.enabled)
            self.assertFalse(app.state.gamepad_preview.enabled)
            with self.assertRaises(ValueError):
                create_app(control_enabled=True)

    def test_windows_entry_reports_selected_input_before_first_frame(self):
        """不启动网络和设备。首帧到达前也应区分关闭手柄、模拟输入和 Windows 手柄。"""
        from fastapi import Response
        from groundstation.app import create_app
        for mode in ("off", "sim", "pad"):
            for link in ("0", "1"):
                env = {"URGC_VEHICLE": "auv2", "URGC_AUV2_ID": "auv2-lab",
                       "URGC_AUV2_HOST": "127.0.0.1", "URGC_AUV2_MANUAL": mode,
                       "URGC_DEVICE_LINK_ENABLED": link, "URGC_AUV2_PAD": "2",
                       "URGC_GAMEPAD_ENABLED": "1"}
                with self.subTest(mode=mode, link=link), patch.dict(os.environ, env, clear=True):
                    app = create_app()
                    routes = {route.path: route for route in app.routes}
                    health = asyncio.run(routes["/api/v1/health"].endpoint())
                    self.assertEqual(health["launch_profile"], Settings.from_env().launch_profile())
                    self.assertEqual(health["device_link_enabled"], link == "1")
                    self.assertEqual(health["gamepad_enabled"], mode == "pad")
                    self.assertFalse(health["manual_restart_required"])
                    state = asyncio.run(routes["/api/v1/state"].endpoint(Response()))
                    self.assertEqual(state["auv_manual"]["mode"], mode)
                    self.assertEqual(state["auv_manual"]["pad_index"], 2)
                    self.assertFalse(state["auv_manual"]["running"])
                    self.assertIsNone(state["auv_echo"])

    def test_pressure_depth_and_attitude_age_independently(self):
        """有姿态且外压一直在更新时，过期深度不能跟着续期。零米属于有效测量。"""
        now = [1.]
        store = StateStore(clock=lambda: now[0], required_topics=("auv_attitude",))
        store.set_link(LinkStatus.CONNECTED, session_id="A")
        identity = {"model": "AUV2", "session_id": "A"}
        frame = sample()
        frame["samples"]["auv_depth"]["data"]["depth_m"] = 0.
        groups = parse_frame(json.dumps(frame).encode(), self.cfg)["samples"]
        self.assertTrue(store.publish_auv2(identity, groups))
        initial = store.read()[1]["telemetry"]
        self.assertTrue(initial["auv_depth"]["fresh"])
        self.assertEqual(initial["auv_depth"]["data"]["depth_m"], 0.)
        self.assertEqual(initial["auv_depth"]["data"]["vertical_speed_m_s"], -.24)
        self.assertEqual(initial["auv_pressure"]["data"]["pressure_pa"], 102281.)
        now[0] += .24
        for topic in ("auv_attitude", "auv_pressure"):
            groups[topic]["sample_us"] += 240000
        self.assertTrue(store.publish_auv2(identity, groups))
        current = store.read()[1]["telemetry"]
        self.assertFalse(current["auv_depth"]["fresh"])
        self.assertTrue(current["auv_pressure"]["fresh"])
        self.assertTrue(current["auv_attitude"]["fresh"])

    def test_pad_peer_drop_after_matched_echo_reports_unconfirmed_and_blocks_takeover(self):
        stop_srv = threading.Event()
        drop_manual = threading.Event()
        drop_telem_1 = threading.Event()
        received_cmds = []
        counts = {"telem": 0, "manual": 0}
        errors = []

        telem_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        telem_srv.bind(("127.0.0.1", 0))
        telem_srv.listen(4)
        telem_srv.settimeout(0.05)

        manual_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        manual_srv.bind(("127.0.0.1", 0))
        manual_srv.listen(4)
        manual_srv.settimeout(0.05)

        def serve_telem():
            try:
                while not stop_srv.is_set():
                    try:
                        conn, _ = telem_srv.accept()
                    except TimeoutError:
                        continue
                    counts["telem"] += 1
                    boot = f"boot-{counts['telem']}"
                    seq = 0
                    with conn:
                        while not stop_srv.is_set():
                            if counts["telem"] == 1 and drop_telem_1.is_set():
                                break
                            seq += 1
                            frame = sample()
                            frame["boot_id"] = boot
                            frame["seq"] = seq
                            for group in frame["samples"].values():
                                group["sample_us"] = 100000 + seq * 20000
                            try:
                                conn.sendall((json.dumps(frame) + "\n").encode("utf-8"))
                            except OSError:
                                break
                            stop_srv.wait(0.02)
            except Exception as exc:
                errors.append(exc)

        def serve_manual():
            try:
                while not stop_srv.is_set():
                    try:
                        conn, _ = manual_srv.accept()
                    except TimeoutError:
                        continue
                    counts["manual"] += 1
                    with conn:
                        if counts["manual"] == 1:
                            conn.sendall(b"POLL/1 1\n")
                            received_cmds.append(_read_line(conn))
                            conn.sendall(b"ECHO/1 1 active 600 600 600 600 0 0 0 0\n")
                            drop_manual.wait(2.0)
            except Exception as exc:
                errors.append(exc)

        t_telem = threading.Thread(target=serve_telem, daemon=True)
        t_manual = threading.Thread(target=serve_manual, daemon=True)
        t_telem.start()
        t_manual.start()

        store = StateStore(required_topics=("auv_estimator", "auv_attitude"))
        cfg = Settings("127.0.0.1", "auv2-lab", origin="sim",
                       port=telem_srv.getsockname()[1], manual="pad",
                       manual_port=manual_srv.getsockname()[1])
        link = Auv2Link(store, cfg, _LiveHoldPreview())

        def read_decorated():
            snap = store.read()[1]
            link.decorate(snap)
            return snap

        try:
            with self.assertLogs("groundstation.auv2_manual", level="WARNING") as logs:
                link.start()
                self.assertTrue(_wait_until(lambda: read_decorated().get("auv_echo") is not None))
                active = read_decorated()
                self.assertEqual(received_cmds, ["AUV2/1 1 pad hold -500 600 200 -300"])
                self.assertEqual(active["auv_echo"]["sequence"], "1")
                self.assertEqual(active["auv_echo"]["sent_sequence"], "1")
                self.assertEqual(active["auv_echo"]["source"], "pad")
                self.assertFalse(active["auv_echo"]["stop_confirmed"])
                self.assertEqual(active["auv_echo"]["control_session_id"],
                                 active["vehicle"]["control_session_id"])
                self.assertTrue(active["auv_manual"]["running"])
                self.assertFalse(active["auv_manual"]["restart_required"])
                self.assertFalse(active["auv_manual"]["stop_confirmed"])
                first_session = active["vehicle"]["session_id"]

                # 收到同序号首帧后对端突然断开，不发 stopped 回执。
                drop_manual.set()
                self.assertTrue(_wait_until(
                    lambda: not read_decorated().get("auv_manual", {}).get("running", True)))
                dropped = read_decorated()
                self.assertEqual(dropped["vehicle"]["session_id"], first_session)
                self.assertNotIn("control_session_id", dropped["vehicle"])
                self.assertIsNone(dropped["auv_echo"])
                self.assertFalse(dropped["auv_manual"]["running"])
                self.assertTrue(dropped["auv_manual"]["restart_required"])
                self.assertFalse(dropped["auv_manual"]["stop_confirmed"])
                self.assertEqual(dropped["auv_manual"]["error"], "艇端已断开")
                self.assertEqual(dropped["auv_manual"]["end_reason"], "艇端已断开")
                self.assertEqual(dropped["auv_manual"]["count"], 1)
                self.assertTrue(any("停止待确认" in msg and "艇端已断开" in msg
                                    for msg in logs.output))

                # 遥测仍在推送期间以及遥测断线重连后，站端都不自动重新接管操纵。
                sleep(0.08)
                self.assertEqual(counts["manual"], 1)
                drop_telem_1.set()
                self.assertTrue(_wait_until(
                    lambda: (read_decorated().get("vehicle") or {}).get("session_id")
                    not in (None, first_session), timeout=2.5))
                reconnected = read_decorated()
                self.assertEqual(reconnected["vehicle"]["boot_id"], "boot-2")
                self.assertNotIn("control_session_id", reconnected["vehicle"])
                self.assertIsNone(reconnected["auv_echo"])
                self.assertFalse(reconnected["auv_manual"]["running"])
                self.assertTrue(reconnected["auv_manual"]["restart_required"])
                self.assertFalse(reconnected["auv_manual"]["stop_confirmed"])
                self.assertEqual(reconnected["auv_manual"]["end_reason"], "艇端已断开")
                self.assertEqual(counts["manual"], 1)
        finally:
            stop_srv.set()
            drop_manual.set()
            drop_telem_1.set()
            link.stop()
            t_telem.join(1.0)
            t_manual.join(1.0)
            telem_srv.close()
            manual_srv.close()
        self.assertEqual(errors, [])

    def test_pad_confirmed_stop_keeps_final_stopped_echo_and_requires_restart(self):
        stop_srv = threading.Event()
        trigger_stop = threading.Event()
        drop_telem_1 = threading.Event()
        received_cmds = []
        counts = {"telem": 0, "manual": 0}
        errors = []

        class _SwitchablePreview:
            def control_sample(self, index):
                if trigger_stop.is_set():
                    return (GamepadSnapshot(index, connected=True, sample_time=monotonic(),
                                            button_x=True, exit_seq=1), True)
                return (GamepadSnapshot(index, connected=True, sample_time=monotonic(),
                                        left_x=-0.5, forward=0.6, right_x=0.2, right_y=-0.3,
                                        left_bumper=True), True)

        telem_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        telem_srv.bind(("127.0.0.1", 0))
        telem_srv.listen(4)
        telem_srv.settimeout(0.05)

        manual_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        manual_srv.bind(("127.0.0.1", 0))
        manual_srv.listen(4)
        manual_srv.settimeout(0.05)

        def serve_telem():
            try:
                while not stop_srv.is_set():
                    try:
                        conn, _ = telem_srv.accept()
                    except TimeoutError:
                        continue
                    counts["telem"] += 1
                    boot = f"boot-{counts['telem']}"
                    seq = 0
                    with conn:
                        while not stop_srv.is_set():
                            if counts["telem"] == 1 and drop_telem_1.is_set():
                                break
                            seq += 1
                            frame = sample()
                            frame["boot_id"] = boot
                            frame["seq"] = seq
                            for group in frame["samples"].values():
                                group["sample_us"] = 100000 + seq * 20000
                            try:
                                conn.sendall((json.dumps(frame) + "\n").encode("utf-8"))
                            except OSError:
                                break
                            stop_srv.wait(0.02)
            except Exception as exc:
                errors.append(exc)

        def serve_manual():
            try:
                while not stop_srv.is_set():
                    try:
                        conn, _ = manual_srv.accept()
                    except TimeoutError:
                        continue
                    counts["manual"] += 1
                    with conn:
                        if counts["manual"] == 1:
                            conn.sendall(b"POLL/1 1\n")
                            received_cmds.append(_read_line(conn))
                            conn.sendall(b"ECHO/1 1 active 600 600 600 600 0 0 0 0\n")
                            if trigger_stop.wait(2.0):
                                conn.sendall(b"POLL/1 2\n")
                                received_cmds.append(_read_line(conn))
                                conn.sendall(b"ECHO/1 2 stopped 0 0 0 0 0 0 0 0\n")
            except Exception as exc:
                errors.append(exc)

        t_telem = threading.Thread(target=serve_telem, daemon=True)
        t_manual = threading.Thread(target=serve_manual, daemon=True)
        t_telem.start()
        t_manual.start()

        store = StateStore(required_topics=("auv_estimator", "auv_attitude"))
        cfg = Settings("127.0.0.1", "auv2-lab", origin="sim",
                       port=telem_srv.getsockname()[1], manual="pad",
                       manual_port=manual_srv.getsockname()[1])
        link = Auv2Link(store, cfg, _SwitchablePreview())

        def read_decorated():
            snap = store.read()[1]
            link.decorate(snap)
            return snap

        try:
            link.start()
            self.assertTrue(_wait_until(lambda: read_decorated().get("auv_echo") is not None))
            active = read_decorated()
            first_session = active["vehicle"]["session_id"]
            first_control = active["vehicle"]["control_session_id"]
            self.assertTrue(active["auv_manual"]["running"])
            self.assertFalse(active["auv_manual"]["restart_required"])
            self.assertFalse(active["auv_manual"]["stop_confirmed"])

            # 触发手柄停止并收到同序号 stopped 确认，艇况仍保持同一会话新鲜。
            trigger_stop.set()
            self.assertTrue(_wait_until(
                lambda: not read_decorated().get("auv_manual", {}).get("running", True)))
            stopped = read_decorated()
            self.assertEqual(received_cmds, [
                "AUV2/1 1 pad hold -500 600 200 -300",
                "AUV2/1 2 pad stop 0 0 0 0",
            ])
            self.assertEqual(stopped["vehicle"]["session_id"], first_session)
            self.assertEqual(stopped["vehicle"]["control_session_id"], first_control)
            self.assertIsNotNone(stopped["auv_echo"])
            self.assertEqual(stopped["auv_echo"]["session_id"], first_session)
            self.assertEqual(stopped["auv_echo"]["control_session_id"], first_control)
            self.assertEqual(stopped["auv_echo"]["sequence"], "2")
            self.assertEqual(stopped["auv_echo"]["sent_sequence"], "2")
            self.assertEqual(stopped["auv_echo"]["action"], "stop")
            self.assertEqual(stopped["auv_echo"]["state"], "stopped")
            self.assertEqual(stopped["auv_echo"]["axes"], [0, 0, 0, 0])
            self.assertEqual(stopped["auv_echo"]["thrusters"], [0] * 8)
            self.assertTrue(stopped["auv_echo"]["stop_confirmed"])
            self.assertFalse(stopped["auv_manual"]["running"])
            self.assertTrue(stopped["auv_manual"]["restart_required"])
            self.assertTrue(stopped["auv_manual"]["stop_confirmed"])
            self.assertEqual(stopped["auv_manual"]["end_reason"], "stopped")
            self.assertIsNone(stopped["auv_manual"]["error"])

            # 超过 150 ms 后同会话仍保留已确认停止末帧，不退回未确认也不自动重连。
            sleep(0.16)
            aged = read_decorated()
            self.assertEqual(aged["vehicle"]["control_session_id"], first_control)
            self.assertIsNotNone(aged["auv_echo"])
            self.assertTrue(aged["auv_echo"]["stop_confirmed"])
            self.assertGreaterEqual(aged["auv_echo"]["age_ms"], 150)
            self.assertTrue(aged["auv_manual"]["restart_required"])
            self.assertTrue(aged["auv_manual"]["stop_confirmed"])
            self.assertEqual(counts["manual"], 1)

            # 艇况断线重连到新会话后，旧 control_session_id 和末帧不再挂到新艇况。
            drop_telem_1.set()
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("vehicle") or {}).get("session_id")
                not in (None, first_session), timeout=2.5))
            reconnected = read_decorated()
            self.assertEqual(reconnected["vehicle"]["boot_id"], "boot-2")
            self.assertNotIn("control_session_id", reconnected["vehicle"])
            self.assertIsNone(reconnected["auv_echo"])
            self.assertFalse(reconnected["auv_manual"]["running"])
            self.assertTrue(reconnected["auv_manual"]["restart_required"])
            self.assertTrue(reconnected["auv_manual"]["stop_confirmed"])
            self.assertEqual(reconnected["auv_manual"]["end_reason"], "stopped")
            self.assertEqual(counts["manual"], 1)
        finally:
            stop_srv.set()
            trigger_stop.set()
            drop_telem_1.set()
            link.stop()
            t_telem.join(1.0)
            t_manual.join(1.0)
            telem_srv.close()
            manual_srv.close()
        self.assertEqual(errors, [])


class PadAndWire(unittest.TestCase):
    def test_preview_retries_only_until_first_tcp_connection(self):
        """首次拒绝后等一秒再连。即使首帧也没收到，已接通过的套接字也不得重建。"""
        with socket.socket() as server:
            server.bind(("127.0.0.1", 0))
            server.listen(1)
            server.settimeout(3.)
            connect = socket.create_connection
            attempts = []

            def connect_late(address, timeout):
                attempts.append(monotonic())
                if len(attempts) == 1:
                    raise ConnectionRefusedError("echo not started")
                return connect(address, timeout=timeout)

            port = server.getsockname()[1]
            client = ManualClient("127.0.0.1", port, "A", lambda: True)
            with patch("groundstation.auv2_manual.socket.create_connection", side_effect=connect_late):
                try:
                    client.start()
                    self.assertTrue(_wait_until(lambda: "echo:=true" in (client.snapshot()["error"] or "")))
                    waiting, pending = client.state_snapshot()
                    self.assertTrue(pending)
                    self.assertIn(str(port), waiting["error"])
                    self.assertFalse(waiting["running"])
                    self.assertIsNone(waiting["echo"])
                    self.assertEqual(waiting["count"], 0)
                    with self.assertLogs("groundstation.auv2_manual", level="WARNING"):
                        peer, _ = server.accept()
                        peer.close()
                        self.assertTrue(_wait_until(lambda: not client.shutdown_pending))
                    self.assertEqual(len(attempts), 2)
                    self.assertGreaterEqual(attempts[1] - attempts[0], .99)
                    self.assertEqual(client.snapshot()["count"], 0)
                    self.assertIsNotNone(client.snapshot()["end_reason"])
                finally:
                    client.stop()

    def test_preview_cancel_while_waiting_never_attempts_takeover(self):
        """X 短按已松开时也有 exit_seq。退避期间失去同一艇况或主动退出均取消。"""
        for reason in ("operator_stop", "telemetry_stale", "exit"):
            with self.subTest(reason=reason), patch(
                    "groundstation.auv2_manual.socket.create_connection",
                    side_effect=ConnectionRefusedError("not ready")) as connect:
                preview = _MutablePreview(GamepadSnapshot(0, connected=True))
                alive = threading.Event()
                alive.set()
                client = ManualClient("127.0.0.1", 17882, "A", alive.is_set, reader=PadReader(preview))
                try:
                    client.start()
                    self.assertTrue(_wait_until(lambda: "echo:=true" in (client.snapshot()["error"] or "")))
                    if reason == "operator_stop":
                        preview.set_state(GamepadSnapshot(0, connected=True, exit_seq=1))
                    elif reason == "exit":
                        client.request_stop()
                    else:
                        alive.clear()
                    self.assertTrue(_wait_until(lambda: not client.shutdown_pending))
                    self.assertEqual(connect.call_count, 1)
                    if reason != "exit":
                        self.assertEqual(client.snapshot()["end_reason"], reason)
                    self.assertIsNone(client.snapshot()["echo"])
                finally:
                    client.stop()

    def test_preview_stop_confirmed_after_stale_telemetry_retains_cause(self):
        with socket.socket() as server:
            server.bind(("127.0.0.1", 0))
            server.listen(1)
            server.settimeout(2.)
            alive = threading.Event()
            alive.set()
            client = ManualClient("127.0.0.1", server.getsockname()[1], "A", alive.is_set)
            try:
                client.start()
                connection, _ = server.accept()
                with connection:
                    alive.clear()
                    connection.sendall(b"POLL/1 1\n")
                    self.assertEqual(_read_line(connection), "AUV2/1 1 sim stop 0 0 0 0")
                    connection.sendall(b"ECHO/1 1 stopped 0 0 0 0 0 0 0 0\n")
                    self.assertTrue(_wait_until(lambda: not client.shutdown_pending))
                    state = client.snapshot()
                    self.assertEqual(state["end_reason"], "telemetry_stale")
                    self.assertTrue(state["echo"]["stop_confirmed"])
            finally:
                client.stop()

    def test_sample_events_and_exact_timeout(self):
        class Fake:
            sample = GamepadSnapshot(0, connected=True, sample_time=10., left_x=-1.,
                                     forward=.601, right_x=.42, right_y=.5, left_bumper=True)

            def control_sample(self, index):
                return self.sample, True

        fake = Fake()
        read = PadReader(fake, clock=lambda: 10.05)
        self.assertEqual(read(), Command("hold", (-1000, 601, 420, 500)))
        fake.sample = replace(fake.sample, release_seq=1)
        self.assertEqual(read(), Command("lost"))
        fake.sample = replace(fake.sample, loss_seq=1)
        self.assertEqual(read(), Command("lost"))
        fake.sample = replace(fake.sample, sample_time=9.)
        self.assertEqual(read(), Command("lost"))
        fake.sample = replace(fake.sample, exit_seq=1)
        self.assertEqual(read(), Command("stop"))

    def test_raw_xinput_both_sticks_and_release(self):
        from gamepad_control import XInputBackend
        backend = object.__new__(XInputBackend)

        def get_state(index, pointer):
            sample = pointer._obj.Gamepad
            sample.sThumbLX, sample.sThumbLY = -32768, 32767
            sample.sThumbRX, sample.sThumbRY = 32767, -32768
            sample.wButtons = self.buttons
            return 0

        self.buttons = 0x0100
        backend._get_state = get_state
        service = GamepadService(backend=backend)
        service.poll_once()
        a = service.snapshot(0)
        self.assertEqual((a.left_x, a.forward, a.right_x, a.right_y), (-1., 1., 1., -1.))
        self.assertTrue(a.left_bumper)
        self.buttons = 0
        service.poll_once()
        self.assertEqual(service.snapshot(0).release_seq, 1)

    def test_fragmentation_and_consecutive_lines(self):
        a, b = socket.socketpair()
        with a, b:
            reader = LineReader(a)
            # 延迟应答时，ECHO 和下一轮 POLL 允许出现在同一 TCP 分段。
            b.sendall(b"ECHO/1 1 ready 0 0 0 0 0 0 0 0\nPOLL/1 2\n")
            echo = parse_echo(reader.read(monotonic()+.1), "1", Command("idle"), 1)
            self.assertEqual(echo["state"], "ready")
            self.assertEqual(sequence_of(reader.read(monotonic()+.1), 1, 1), "2")
            b.sendall(b"POLL/1 ")
            with self.assertRaises(TimeoutError) as ctx:
                reader.read(monotonic()+.01)
            self.assertEqual(str(ctx.exception), "艇端询问或回显超时")

    def test_operator_feedback_is_separate_from_intent(self):
        drive = Command("hold", (0, 1000, 0, 0))
        line = "ECHO/2 3 active 1000 1000 1000 1000 0 0 0 0 blocked prestream 2 zero"
        parsed = parse_echo(line, "3", drive, 2)
        self.assertFalse(parsed["output_enabled"])
        self.assertEqual(parsed["published_kind"], "zero")
        self.assertEqual(parsed["published_sequence"], "2")
        self.assertFalse(parsed["terminal"])
        # 即使笔记本仍在请求非零量，艇端也可以自行撤销。上一次发布和本次响应分开。
        stopped = "ECHO/2 4 stopped 0 0 0 0 0 0 0 0 blocked status_timeout 3 drive"
        parsed = parse_echo(stopped, "4", drive, 2)
        self.assertTrue(parsed["terminal"])
        self.assertEqual(parsed["output_reason"], "status_timeout")
        for bad in (stopped.replace("blocked", "enabled"), stopped.replace("3 drive", "4 drive"),
                    stopped.replace("3 drive", "3 none"), stopped.replace("3 drive", "0 zero"),
                    stopped.replace("stopped 0", "stopped 1")):
            with self.assertRaises(ValueError):
                parse_echo(bad, "4", drive, 2)

    def test_strict_echo_and_stop(self):
        complete = "ECHO/1 3 stopped 0 0 0 0 0 0 0 0"
        self.assertTrue(parse_echo(complete, "3", Command("stop"), 1)["stop_confirmed"])
        for bad in (complete[:-1] + "1", complete.replace(" 3 ", " 4 "),
                    complete.replace("stopped", "active"), complete + " 0"):
            with self.assertRaises(ValueError):
                parse_echo(bad, "3", Command("stop"), 1)
        with self.assertRaises(ValueError):
            sequence_of("POLL/1 18446744073709551616", 0, 1)
        with self.assertRaises(ValueError):
            sequence_of("POLL/1 5", 5, 1)

    def test_manual_client_rejects_stop_poll_out_of_order_echo_pre_echo_and_stale_session(self):
        def run_case(handler, current=lambda: True):
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.bind(("127.0.0.1", 0))
            srv.listen(2)
            srv.settimeout(2.0)
            done = threading.Event()
            seen, errs = [], []

            def server_thread():
                try:
                    conn, _ = srv.accept()
                    with conn:
                        handler(conn, seen, done)
                except Exception as exc:
                    errs.append(exc)

            thread = threading.Thread(target=server_thread, daemon=True)
            thread.start()
            client = ManualClient("127.0.0.1", srv.getsockname()[1], "sess-1",
                                  current, reader=PadReader(_LiveHoldPreview()))
            try:
                with self.assertLogs("groundstation.auv2_manual", level="WARNING") as logs:
                    client.start()
                    self.assertTrue(_wait_until(
                        lambda: not client.shutdown_pending, timeout=2.0))
                snap = client.snapshot()
            finally:
                done.set()
                client.stop()
                thread.join(1.0)
                srv.close()
            self.assertEqual(errs, [])
            self.assertTrue(any("停止待确认" in msg for msg in logs.output))
            return snap, seen

        # 1) 同序号首帧后对端停问，超时后撤掉活跃回显并报失联。
        with self.subTest("silent_after_first_echo"):
            def silent(conn, seen, done):
                conn.sendall(b"POLL/1 1\n")
                seen.append(_read_line(conn))
                conn.sendall(b"ECHO/1 1 active 600 600 600 600 0 0 0 0\n")
                done.wait(1.0)

            snap, seen = run_case(silent)
            self.assertEqual(seen, ["AUV2/1 1 pad hold -500 600 200 -300"])
            self.assertEqual(snap["count"], 1)
            self.assertIsNone(snap["echo"])
            self.assertEqual(snap["error"], "艇端询问或回显超时")
            self.assertEqual(snap["end_reason"], "艇端询问或回显超时")

        # 2) 合法 ECHO+POLL 粘包后收到错序/重放回执，拒绝并清空旧回显。
        with self.subTest("coalesced_poll_then_out_of_order_echo"):
            def out_of_order(conn, seen, _done):
                conn.sendall(b"POLL/1 1\n")
                seen.append(_read_line(conn))
                conn.sendall(b"ECHO/1 1 active 600 600 600 600 0 0 0 0\nPOLL/1 2\n")
                seen.append(_read_line(conn))
                conn.sendall(b"ECHO/1 1 active 600 600 600 600 0 0 0 0\n")

            snap, seen = run_case(out_of_order)
            self.assertEqual(seen, [
                "AUV2/1 1 pad hold -500 600 200 -300",
                "AUV2/1 2 pad hold -500 600 200 -300",
            ])
            self.assertEqual(snap["count"], 1)
            self.assertIsNone(snap["echo"])
            self.assertEqual(snap["error"], "回显和发送序号不一致")

        # 3) 发送请求前同包带入预先生成的应答，立即拒绝且不发控制命令。
        with self.subTest("pre_generated_echo_in_same_segment"):
            def pre_echo(conn, _seen, done):
                conn.sendall(b"POLL/1 1\nECHO/1 1 active 600 600 600 600 0 0 0 0\n")
                done.wait(0.5)

            snap, seen = run_case(pre_echo)
            self.assertEqual(seen, [])
            self.assertEqual(snap["count"], 0)
            self.assertIsNone(snap["echo"])
            self.assertEqual(snap["error"], "发送前收到预先生成的应答")

        # 4) 艇况会话失效后即使手柄仍按住，客户端强制改发 stop 并拒绝非 stopped 回执。
        with self.subTest("stale_session_forces_stop_and_rejects_active_echo"):
            alive = [True]

            def stale_session(conn, seen, _done):
                conn.sendall(b"POLL/1 1\n")
                seen.append(_read_line(conn))
                conn.sendall(b"ECHO/1 1 active 600 600 600 600 0 0 0 0\n")
                alive[0] = False
                conn.sendall(b"POLL/1 2\n")
                seen.append(_read_line(conn))
                conn.sendall(b"ECHO/1 2 active 600 600 600 600 0 0 0 0\n")

            snap, seen = run_case(stale_session, current=lambda: alive[0])
            self.assertEqual(seen, [
                "AUV2/1 1 pad hold -500 600 200 -300",
                "AUV2/1 2 pad stop 0 0 0 0",
            ])
            self.assertEqual(snap["count"], 1)
            self.assertIsNone(snap["echo"])
            self.assertEqual(snap["error"], "回显状态或通道格式错误")


def _find_openssl() -> str:
    candidates = [
        shutil.which("openssl"),
        r"C:\Program Files\Git\mingw64\bin\openssl.exe",
        r"C:\Program Files\Git\usr\bin\openssl.exe",
    ]
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return candidate
    raise RuntimeError("未找到可用的 openssl 可执行文件")


def _make_tls_credentials(folder: Path) -> None:
    """一次性回环测试 CA 与双端证书，测试结束随临时目录回收。"""
    exe = _find_openssl()

    def ssl_tool(*args: str) -> None:
        subprocess.run([exe, *args], cwd=folder, check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)

    ssl_tool("req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256",
             "-nodes", "-days", "1", "-subj", "/CN=Test", "-keyout", "ca.key", "-out", "ca.pem")
    for name, kind in (("auv2-lab", "serverAuth"), ("operator-lab", "clientAuth")):
        ssl_tool("req", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256", "-nodes",
                 "-subj", "/CN=" + name, "-keyout", name + ".key", "-out", name + ".csr")
        (folder / "ext").write_text(
            f"subjectAltName=DNS:{name}\nextendedKeyUsage={kind}\n", encoding="ascii"
        )
        ssl_tool("x509", "-req", "-days", "1", "-in", name + ".csr", "-CA", "ca.pem",
                 "-CAkey", "ca.key", "-CAcreateserial", "-extfile", "ext", "-out", name + ".pem")


class _MutablePreview:
    """可控合成手柄：每次读取刷新 sample_time（除非显式指定为非 None）。"""
    def __init__(self, template: GamepadSnapshot, *, running: bool = True, fresh: bool = True):
        self._lock = threading.Lock()
        self._template = template
        self._running = running
        self._fresh = fresh

    def set_state(self, template: GamepadSnapshot, *, running: bool = True, fresh: bool = True):
        with self._lock:
            self._template = template
            self._running = running
            self._fresh = fresh

    def control_sample(self, index: int):
        with self._lock:
            snap = self._template
            running = self._running
            fresh = self._fresh
        if snap.connected and fresh:
            snap = replace(snap, sample_time=monotonic())
        return snap, running


class DryExecutePreconnect(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls._temp = tempfile.TemporaryDirectory()
        cls.certs = Path(cls._temp.name)
        _make_tls_credentials(cls.certs)

    @classmethod
    def tearDownClass(cls):
        cls._temp.cleanup()

    def _tls_env(self) -> dict[str, str]:
        return {
            "URGC_AUV2_CA": str(self.certs / "ca.pem"),
            "URGC_AUV2_CERT": str(self.certs / "operator-lab.pem"),
            "URGC_AUV2_KEY": str(self.certs / "operator-lab.key"),
        }

    def _server_tls(self) -> ssl.SSLContext:
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.minimum_version = ssl.TLSVersion.TLSv1_3
        ctx.verify_mode = ssl.CERT_REQUIRED
        ctx.load_verify_locations(cafile=str(self.certs / "ca.pem"))
        ctx.load_cert_chain(str(self.certs / "auv2-lab.pem"), str(self.certs / "auv2-lab.key"))
        return ctx

    def _start_harness(self, *, manual: str, origin: str, preview: _MutablePreview,
                       manual_handler):
        stop_srv = threading.Event()
        drop_telem_1 = threading.Event()
        counts = {"telem": 0, "manual": 0}
        errors: list[Exception] = []

        telem_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        telem_srv.bind(("127.0.0.1", 0))
        telem_srv.listen(4)
        telem_srv.settimeout(0.05)

        manual_srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        manual_srv.bind(("127.0.0.1", 0))
        manual_srv.listen(4)
        manual_srv.settimeout(0.05)
        server_tls = self._server_tls()

        def serve_telem():
            try:
                while not stop_srv.is_set():
                    try:
                        conn, _ = telem_srv.accept()
                    except TimeoutError:
                        continue
                    counts["telem"] += 1
                    boot = f"boot-{counts['telem']}"
                    seq = 0
                    with conn:
                        while not stop_srv.is_set():
                            if counts["telem"] == 1 and drop_telem_1.is_set():
                                break
                            seq += 1
                            frame = sample()
                            frame["origin"] = origin
                            frame["boot_id"] = boot
                            frame["seq"] = seq
                            for group in frame["samples"].values():
                                group["sample_us"] = 100000 + seq * 20000
                            try:
                                conn.sendall((json.dumps(frame) + "\n").encode("utf-8"))
                            except OSError:
                                break
                            stop_srv.wait(0.02)
            except Exception as exc:
                errors.append(exc)

        def serve_manual():
            try:
                while not stop_srv.is_set():
                    try:
                        raw_conn, _ = manual_srv.accept()
                    except TimeoutError:
                        continue
                    counts["manual"] += 1
                    with raw_conn:
                        with server_tls.wrap_socket(raw_conn, server_side=True) as tls_conn:
                            manual_handler(tls_conn, counts["manual"])
            except Exception as exc:
                errors.append(exc)

        t_telem = threading.Thread(target=serve_telem, daemon=True)
        t_manual = threading.Thread(target=serve_manual, daemon=True)
        t_telem.start()
        t_manual.start()

        store = StateStore(required_topics=("auv_estimator", "auv_attitude"))
        cfg = Settings("127.0.0.1", "auv2-lab", origin=origin,
                       port=telem_srv.getsockname()[1], manual=manual,
                       manual_port=manual_srv.getsockname()[1])
        with patch.dict(os.environ, self._tls_env(), clear=False):
            link = Auv2Link(store, cfg, preview)

        def read_decorated():
            snap = store.read()[1]
            link.decorate(snap)
            return snap

        def cleanup():
            stop_srv.set()
            drop_telem_1.set()
            link.stop()
            t_telem.join(1.0)
            t_manual.join(1.0)
            telem_srv.close()
            manual_srv.close()

        return link, read_decorated, counts, errors, drop_telem_1, cleanup

    def test_dry_waits_for_late_pad_release_and_center_then_stops_on_session_pad_lost(self):
        pad_drop_ready = threading.Event()
        received_take: list[str] = []
        received_cmds: list[str] = []

        def handle_manual(conn, _index):
            conn.sendall(b"BOAT/2 auv2-lab boot-1 dry\n")
            received_take.append(_read_line(conn))
            conn.sendall(b"POLL/2 1\n")
            received_cmds.append(_read_line(conn))
            conn.sendall(b"ECHO/2 1 ready 0 0 0 0 0 0 0 0 blocked prestream 0 none\n")
            if pad_drop_ready.wait(2.0):
                conn.sendall(b"POLL/2 2\n")
                received_cmds.append(_read_line(conn))
                conn.sendall(b"ECHO/2 2 lost 0 0 0 0 0 0 0 0 blocked pad_lost 0 none\n")

        preview = _MutablePreview(GamepadSnapshot(0, connected=False, loss_seq=1))
        link, read_decorated, counts, errors, drop_telem_1, cleanup = self._start_harness(
            manual="dry", origin="sim", preview=preview, manual_handler=handle_manual
        )
        try:
            link.start()
            # 1) 手柄晚 0.4 秒上线：等待期间不建 TLS 连接，不影响艇况新鲜度。
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("auv_manual") or {}).get("error") is not None))
            waiting = read_decorated()
            self.assertTrue(waiting["state"]["overall_fresh"])
            self.assertEqual(waiting["vehicle"]["boot_id"], "boot-1")
            self.assertNotIn("control_session_id", waiting["vehicle"])
            self.assertIsNone(waiting["auv_echo"])
            self.assertFalse(waiting["auv_manual"]["running"])
            self.assertFalse(waiting["auv_manual"]["restart_required"])
            self.assertFalse(waiting["auv_manual"]["stop_confirmed"])
            self.assertIsNone(waiting["auv_manual"]["end_reason"])
            self.assertEqual(waiting["auv_manual"]["transport"], "dry")
            self.assertEqual(waiting["auv_manual"]["error"], "等待指定手柄上线并松开使能回中")
            sleep(0.42)
            self.assertEqual(counts["manual"], 0)
            self.assertTrue(read_decorated()["state"]["overall_fresh"])

            # 1b) 已连接且四轴回中但样本过期，或槽位不匹配：均不得建链。
            preview.set_state(
                GamepadSnapshot(0, connected=True, sample_time=monotonic() - 0.5, loss_seq=1),
                fresh=False,
            )
            sleep(0.06)
            self.assertEqual(counts["manual"], 0)
            preview.set_state(GamepadSnapshot(1, connected=True, loss_seq=1))
            sleep(0.06)
            self.assertEqual(counts["manual"], 0)

            # 2) 手柄上线但首次已按住 LB：仍不消耗执行会话。
            preview.set_state(GamepadSnapshot(
                0, connected=True, left_bumper=True, loss_seq=1,
            ))
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("auv_manual") or {}).get("error") == "等待松开使能并四轴回中"))
            sleep(0.06)
            self.assertEqual(counts["manual"], 0)
            self.assertFalse(read_decorated()["auv_manual"]["restart_required"])

            # 3) 松开 LB 但右摇杆偏离死区：仍不建立 TLS 连接。
            preview.set_state(GamepadSnapshot(
                0, connected=True, left_bumper=False, right_y=0.25, loss_seq=1, release_seq=1,
            ))
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("auv_manual") or {}).get("error") == "等待手柄四轴回中"))
            sleep(0.06)
            self.assertEqual(counts["manual"], 0)
            self.assertFalse(read_decorated()["auv_manual"]["restart_required"])

            # 4) 四轴全部回中且松开 LB：此刻才建链并消耗唯一 TAKE/2。
            preview.set_state(GamepadSnapshot(
                0, connected=True, left_bumper=False,
                left_x=0.05, forward=-0.08, right_x=0.10, right_y=-0.10,
                loss_seq=1, release_seq=1,
            ))
            self.assertTrue(_wait_until(lambda: read_decorated().get("auv_echo") is not None))
            active = read_decorated()
            first_session = active["vehicle"]["session_id"]
            self.assertEqual(counts["manual"], 1)
            self.assertEqual(received_take, [f"TAKE/2 {active['vehicle']['control_session_id']}"])
            self.assertEqual(received_cmds, ["AUV2/2 1 pad idle 50 -80 100 -100"])
            self.assertTrue(active["auv_manual"]["running"])
            self.assertFalse(active["auv_manual"]["restart_required"])
            self.assertIsNone(active["auv_manual"]["error"])
            self.assertIsNone(active["auv_manual"]["end_reason"])
            self.assertEqual(active["auv_manual"]["count"], 1)

            # 5) 会话中手柄掉线：仍须上报 lost 并终止，后续手柄恢复及遥测重连也不自动接管。
            preview.set_state(GamepadSnapshot(0, connected=False, loss_seq=2, release_seq=1))
            pad_drop_ready.set()
            self.assertTrue(_wait_until(
                lambda: read_decorated().get("auv_manual", {}).get("restart_required") is True))
            ended = read_decorated()
            self.assertEqual(received_cmds[1], "AUV2/2 2 pad lost 0 0 0 0")
            self.assertFalse(ended["auv_manual"]["running"])
            self.assertTrue(ended["auv_manual"]["restart_required"])
            self.assertFalse(ended["auv_manual"]["stop_confirmed"])
            self.assertEqual(ended["auv_manual"]["end_reason"], "pad_lost")
            self.assertNotIn("control_session_id", ended["vehicle"])
            self.assertIsNone(ended["auv_echo"])

            preview.set_state(GamepadSnapshot(0, connected=True, loss_seq=2, release_seq=1))
            drop_telem_1.set()
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("vehicle") or {}).get("session_id")
                not in (None, first_session), timeout=2.5))
            sleep(0.08)
            self.assertEqual(counts["manual"], 1)
        finally:
            pad_drop_ready.set()
            cleanup()
        self.assertEqual(errors, [])

    def test_dry_and_execute_first_x_cancels_takeover_and_release_does_not_connect(self):
        # 1) dry 模式首次即按住 X：立即取消本轮自动接管，松开 X 回中后也不得去建链。
        with self.subTest("dry_initial_button_x"):
            preview = _MutablePreview(GamepadSnapshot(0, connected=True, button_x=True, exit_seq=1))
            link, read_decorated, counts, errors, _drop, cleanup = self._start_harness(
                manual="dry", origin="sim", preview=preview,
                manual_handler=lambda _conn, _i: None,
            )
            try:
                link.start()
                self.assertTrue(_wait_until(
                    lambda: read_decorated().get("auv_manual", {}).get("restart_required") is True))
                cancelled = read_decorated()
                self.assertEqual(counts["manual"], 0)
                self.assertTrue(cancelled["state"]["overall_fresh"])
                self.assertNotIn("control_session_id", cancelled["vehicle"])
                self.assertIsNone(cancelled["auv_echo"])
                self.assertFalse(cancelled["auv_manual"]["running"])
                self.assertTrue(cancelled["auv_manual"]["restart_required"])
                self.assertFalse(cancelled["auv_manual"]["stop_confirmed"])
                self.assertTrue(cancelled["auv_manual"]["stop_requested"])
                self.assertEqual(cancelled["auv_manual"]["end_reason"], "operator_stop")
                self.assertIsNone(cancelled["auv_manual"]["error"])
                self.assertEqual(cancelled["auv_manual"]["transport"], "dry")

                # 松开 X 且四轴回中，不得触发重新接管。
                preview.set_state(GamepadSnapshot(0, connected=True, button_x=False, exit_seq=1))
                sleep(0.12)
                self.assertEqual(counts["manual"], 0)
                still = read_decorated()
                self.assertNotIn("control_session_id", still["vehicle"])
                self.assertTrue(still["auv_manual"]["restart_required"])
                self.assertEqual(still["auv_manual"]["end_reason"], "operator_stop")
            finally:
                cleanup()
            self.assertEqual(errors, [])

        # 2) execute 模式等待期间短按 X（含已松开但 exit_seq 递增）：同样取消，不建链。
        with self.subTest("execute_tap_x_while_waiting"):
            preview = _MutablePreview(GamepadSnapshot(0, connected=False, exit_seq=0))
            link, read_decorated, counts, errors, _drop, cleanup = self._start_harness(
                manual="execute", origin="live", preview=preview,
                manual_handler=lambda _conn, _i: None,
            )
            try:
                link.start()
                self.assertTrue(_wait_until(
                    lambda: (read_decorated().get("auv_manual") or {}).get("error") == "等待指定手柄上线并松开使能回中"))
                waiting = read_decorated()
                self.assertEqual(waiting["auv_manual"]["transport"], "live")
                self.assertFalse(waiting["auv_manual"]["restart_required"])
                self.assertEqual(counts["manual"], 0)

                preview.set_state(GamepadSnapshot(0, connected=True, button_x=False, exit_seq=1))
                self.assertTrue(_wait_until(
                    lambda: read_decorated().get("auv_manual", {}).get("restart_required") is True))
                cancelled = read_decorated()
                self.assertEqual(counts["manual"], 0)
                self.assertFalse(cancelled["auv_manual"]["running"])
                self.assertFalse(cancelled["auv_manual"]["stop_confirmed"])
                self.assertTrue(cancelled["auv_manual"]["stop_requested"])
                self.assertEqual(cancelled["auv_manual"]["end_reason"], "operator_stop")
                self.assertEqual(cancelled["auv_manual"]["transport"], "live")
                self.assertNotIn("control_session_id", cancelled["vehicle"])

                sleep(0.12)
                self.assertEqual(counts["manual"], 0)
            finally:
                cleanup()
            self.assertEqual(errors, [])

    def test_dry_telemetry_disconnect_while_waiting_does_not_takeover_on_reconnect(self):
        preview = _MutablePreview(GamepadSnapshot(0, connected=False, loss_seq=1))
        link, read_decorated, counts, errors, drop_telem_1, cleanup = self._start_harness(
            manual="dry", origin="sim", preview=preview,
            manual_handler=lambda _conn, _i: None,
        )
        try:
            link.start()
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("auv_manual") or {}).get("error") is not None))
            first_session = read_decorated()["vehicle"]["session_id"]
            self.assertEqual(counts["manual"], 0)

            drop_telem_1.set()
            self.assertTrue(_wait_until(
                lambda: (read_decorated().get("vehicle") or {}).get("session_id")
                not in (None, first_session), timeout=2.5))
            # 遥测重连后即使手柄就绪也不得自动接管。
            preview.set_state(GamepadSnapshot(0, connected=True, loss_seq=1))
            sleep(0.12)
            reconnected = read_decorated()
            self.assertEqual(counts["manual"], 0)
            self.assertEqual(reconnected["vehicle"]["boot_id"], "boot-2")
            self.assertTrue(reconnected["state"]["overall_fresh"])
            self.assertNotIn("control_session_id", reconnected["vehicle"])
            self.assertIsNone(reconnected["auv_echo"])
            self.assertFalse(reconnected["auv_manual"]["running"])
            self.assertTrue(reconnected["auv_manual"]["restart_required"])
            self.assertFalse(reconnected["auv_manual"]["stop_confirmed"])
            self.assertEqual(reconnected["auv_manual"]["end_reason"], "telemetry_disconnected")
        finally:
            cleanup()
        self.assertEqual(errors, [])

    def test_dry_control_disconnect_does_not_auto_takeover(self):
        drop_control = threading.Event()

        def handle_manual(conn, index):
            if index == 1:
                conn.sendall(b"BOAT/2 auv2-lab boot-1 dry\n")
                _read_line(conn)
                conn.sendall(b"POLL/2 1\n")
                _read_line(conn)
                conn.sendall(b"ECHO/2 1 ready 0 0 0 0 0 0 0 0 blocked prestream 0 none\n")
                drop_control.wait(2.0)

        preview = _MutablePreview(GamepadSnapshot(0, connected=True))
        link, read_decorated, counts, errors, drop_telem_1, cleanup = self._start_harness(
            manual="dry", origin="sim", preview=preview, manual_handler=handle_manual
        )
        try:
            with self.assertLogs("groundstation.auv2_manual", level="WARNING"):
                link.start()
                self.assertTrue(_wait_until(lambda: read_decorated().get("auv_echo") is not None))
                first_session = read_decorated()["vehicle"]["session_id"]
                self.assertEqual(counts["manual"], 1)

                drop_control.set()
                self.assertTrue(_wait_until(
                    lambda: read_decorated().get("auv_manual", {}).get("restart_required") is True))
                dropped = read_decorated()
                self.assertFalse(dropped["auv_manual"]["running"])
                self.assertTrue(dropped["auv_manual"]["restart_required"])
                self.assertFalse(dropped["auv_manual"]["stop_confirmed"])
                self.assertEqual(dropped["auv_manual"]["end_reason"], "艇端已断开")
                self.assertNotIn("control_session_id", dropped["vehicle"])
                self.assertIsNone(dropped["auv_echo"])

                sleep(0.08)
                self.assertEqual(counts["manual"], 1)
                drop_telem_1.set()
                self.assertTrue(_wait_until(
                    lambda: (read_decorated().get("vehicle") or {}).get("session_id")
                    not in (None, first_session), timeout=2.5))
                sleep(0.08)
                self.assertEqual(counts["manual"], 1)
        finally:
            drop_control.set()
            cleanup()
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
