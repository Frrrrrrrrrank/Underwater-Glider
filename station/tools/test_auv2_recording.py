"""URGC 自动记录。只用本机回环、模拟手柄与临时目录，不向飞控或实艇发送数据。"""
from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

from fastapi.testclient import TestClient

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gamepad_control import GamepadSnapshot
from groundstation.app import create_app
from groundstation.session_recorder import SessionRecorder
from tools.test_auv2_backend import _MutablePreview, _read_line, _wait_until, sample


def rows(path):
    with Path(path).open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def events(path):
    return [json.loads(line) for line in Path(path).read_text(encoding="utf-8").splitlines()]


class Auv2Recording(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name) / "sessions"
        self.boat = self.listener()
        self.env = {
            "URGC_VEHICLE": "auv2", "URGC_AUV2_ID": "auv2-lab", "URGC_AUV2_ORIGIN": "sim",
            "URGC_AUV2_HOST": "127.0.0.1", "URGC_AUV2_PORT": str(self.boat.getsockname()[1]),
            "URGC_LOG_DIR": str(self.root),
        }

    def listener(self):
        sock = socket.socket()
        self.addCleanup(sock.close)
        sock.bind(("127.0.0.1", 0))
        sock.listen()
        sock.settimeout(3)
        return sock

    def make_app(self, preview=None):
        with patch.dict(os.environ, self.env, clear=True):
            return create_app(gamepad_preview=preview)

    def test_first_accepted_frame_records_without_page_or_pad_and_reconnect_splits(self):
        app = self.make_app()
        current = app.state.device_link.recording_snapshot
        with TestClient(app) as page:
            with self.boat.accept()[0] as conn:
                self.assertTrue(current()["enabled"])
                self.assertFalse(self.root.exists())
                first = sample()
                first["samples"]["auv_depth"]["data"]["depth_m"] = 0
                first["samples"]["auv_estimator"]["data"].update(status_fresh=True, disarmed=True)
                first["samples"]["future"] = {"extra": 123}
                second = sample()
                second["seq"] = 2
                second["samples"]["auv_estimator"]["data"].update(status_fresh=True, disarmed=False)
                second["samples"]["auv_pressure"].update(sample_us=110000, valid=False, reason="stale")
                second["samples"]["auv_pressure"]["data"].update(
                    air_device_id=4028193, temperature_c=25.0, error_count=7)
                lines = [json.dumps(obj) for obj in (first, second)]
                conn.sendall(("\n".join(lines) + "\n").encode())
                self.assertTrue(_wait_until(lambda: current()["rows"].get("telemetry") == 2))
                # HTTP 读取不产生额外样本，手柄关闭仍完整保留两帧。
                page.get("/api/v1/state")
                page.get("/api/v1/state")
                snap = page.get("/api/v1/recording").json()
                self.assertEqual(snap["raw_lines"], 2)
                self.assertEqual(snap["rows"], {"telemetry": 2, "control": 0, "thrusters": 0})
                self.assertEqual(snap["status"], "recording")
                directory = Path(snap["directory"])
                self.assertTrue(directory.name.startswith("AUV2_"))
                self.assertEqual({p.name for p in directory.iterdir()},
                                 {"telemetry.csv", "control.csv", "thrusters.csv", "events.jsonl", "raw.log"})
                # 序号倒退的帧不能续写设备会话。
                conn.sendall((lines[0] + "\n").encode())
            self.assertTrue(_wait_until(lambda: current()["status"] == "idle"))
            raw = (directory / "raw.log").read_text(encoding="utf-8").splitlines()
            self.assertEqual([line.split("\t", 1)[1] for line in raw], lines)
            a, b = rows(directory / "telemetry.csv")
            self.assertEqual((a["seq"], b["seq"]), ("1", "2"))
            self.assertEqual(a["received_at"], raw[0].split("\t")[0])
            self.assertEqual((a["depth_m"], a["yaw_deg"], b["pressure_pa"]), ("0", "", ""))
            self.assertEqual((b["pressure_sample_us"], b["depth_sample_us"]), ("110000", "100000"))
            self.assertEqual((b["pressure_valid"], b["pressure_reason"]), ("False", "stale"))
            self.assertEqual((b["device_id"], b["air_device_id"], b["error_count"], b["temperature_c"]),
                             ("5142033", "4028193", "7", ""))
            log = events(directory / "events.jsonl")
            locks = [e for e in log if e["type"] == "lock.changed"]
            self.assertEqual([e["disarmed"] for e in locks], [True, False])
            self.assertEqual([str(e["received_ns"]) for e in locks], [a["received_ns"], b["received_ns"]])
            self.assertIn("倒退", log[-1]["reason"])
            self.assertTrue(log[-1]["complete"])
            with self.boat.accept()[0] as conn:
                conn.sendall((json.dumps(sample() | {"boot_id": "boot-2"}) + "\n").encode())
                self.assertTrue(_wait_until(lambda: current()["rows"].get("telemetry") == 1))
                self.assertNotEqual(current()["session_id"], snap["session_id"])
                new_dir = Path(current()["directory"])
            self.assertTrue(_wait_until(lambda: current()["status"] == "idle"))
            self.assertEqual(rows(new_dir / "telemetry.csv")[0]["boot_id"], "boot-2")
            listing = page.get("/api/v1/sessions").json()["sessions"]
            self.assertEqual({s["name"] for s in listing if s["source"] == "web" and s["status"] == "complete"},
                             {directory.name, new_dir.name})
            url = f"/api/v1/sessions/web/{directory.name}"
            self.assertEqual(len(page.get(url).json()["files"]), 5)
            self.assertEqual(page.get(url + "/files/telemetry.csv").content, (directory / "telemetry.csv").read_bytes())
        self.assertFalse(app.state.device_link.shutdown_pending)

    def test_send_survives_missing_echo_and_delayed_disk(self):
        # 让写盘线程停在第一帧，仍能完成两次手柄轮询。第二帧主动不回，检查收发独立。
        pad = self.listener()
        self.env.update(URGC_AUV2_MANUAL="pad", URGC_AUV2_MANUAL_PORT=str(pad.getsockname()[1]))
        link = self.make_app(_MutablePreview(GamepadSnapshot(0, connected=True, left_bumper=True,
                                                            forward=.4, right_x=-.2))).state.device_link
        writer = link._recorder
        entered, release = threading.Event(), threading.Event()
        write = writer._auv2

        def delayed_write(*args):
            entered.set()
            release.wait(3)
            write(*args)

        with patch.object(writer, "_auv2", side_effect=delayed_write):
            link.start()
            try:
                with self.boat.accept()[0] as conn:
                    conn.sendall((json.dumps(sample()) + "\n").encode())
                    with pad.accept()[0] as sock:
                        self.assertTrue(entered.wait(1))
                        sock.sendall(b"POLL/1 7\n")
                        self.assertEqual(_read_line(sock), "AUV2/1 7 pad hold 0 400 -200 0")
                        sock.sendall(b"ECHO/1 7 active 10 20 30 40 -50 -60 -70 -80\nPOLL/1 8\n")
                        self.assertEqual(_read_line(sock), "AUV2/1 8 pad hold 0 400 -200 0")
            finally:
                release.set()
                link.stop()
        files = link.recording_snapshot()["files"]
        commands = rows(files["control"])
        self.assertEqual([row["seq"] for row in commands], ["7", "8"])
        self.assertEqual((commands[0]["ly"], commands[0]["rx"], commands[0]["left_bumper"]),
                         ("400", "-200", "True"))
        echo, = rows(files["thrusters"])
        self.assertEqual(echo["control_session_id"], commands[0]["control_session_id"])
        self.assertEqual((echo["seq"], echo["T1"], echo["T8"]), ("7", "10", "-80"))
        self.assertTrue(any(e.get("error") for e in events(files["events"]) if e["type"] == "manual.ended"))

    def test_new_session_rejects_a_late_manual_message(self):
        writer = SessionRecorder(self.root)
        writer.begin_session("old", "loopback", vehicle={"model": "AUV2"})
        writer.end_session("disconnected")
        writer.begin_session("new", "loopback", vehicle={"model": "AUV2"})
        writer.record_auv2("old", "manual.ended", reason="late")
        writer.end_session("done")
        writer.stop()
        paths = list(self.root.glob("*/events.jsonl"))
        self.assertEqual(len(paths), 2)
        for path in paths:
            self.assertEqual([e["type"] for e in events(path)], ["session.started", "session.ended"])

    def test_disk_failure_is_reported_without_stopping_telemetry(self):
        self.root.touch()
        app = self.make_app()
        link = app.state.device_link
        with self.assertLogs("groundstation.session_recorder", level="ERROR"):
            link.start()
            try:
                with self.boat.accept()[0] as conn:
                    conn.sendall((json.dumps(sample()) + "\n").encode())
                    self.assertTrue(_wait_until(lambda: link.recording_snapshot()["status"] == "error"))
                    conn.sendall((json.dumps(sample() | {"seq": 2}) + "\n").encode())
                    self.assertTrue(_wait_until(lambda: app.state.station_store.read()[1]["vehicle"]["sequence"] == "2"))
            finally:
                link.stop()
        self.assertTrue(link.recording_snapshot()["last_error"])

    def test_existing_recording_override_is_respected(self):
        self.env.update(URGC_RECORDING_ENABLED="0")
        self.assertFalse(self.make_app().state.device_link.recording_snapshot()["enabled"])
        self.assertFalse(self.root.exists())


if __name__ == "__main__":
    unittest.main()
