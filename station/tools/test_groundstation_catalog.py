#!/usr/bin/env python3
"""历史会话目录范围、有限摘要读取及CLI/Web格式兼容。"""

import json
import os
import stat
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

STATION_DIR = Path(__file__).resolve().parents[1]
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from groundstation.session_catalog import SessionCatalog, _ordinary


class SessionCatalogTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.web = self.root / "web"
        self.cli = self.root / "cli"
        self.web.mkdir()
        self.cli.mkdir()
        self.active = {}
        self.catalog = SessionCatalog({"web": self.web, "cli": self.cli}, lambda: self.active)

    def make_web(self, name="20261204_120000_000000Z_web", *, complete=True):
        directory = self.web / name
        directory.mkdir()
        events = [dict(type="session.started", session_id="web-id", received_at="2026-12-04T12:00:00Z")]
        if complete is not None:
            events.append(dict(type="session.ended", complete=complete,
                               received_at="2026-12-04T12:01:00Z", dropped_records=0,
                               last_error=None))
        (directory / "events.jsonl").write_text(
            "".join(json.dumps(event) + "\n" for event in events), encoding="utf-8")
        return directory

    def test_cli_and_web_summaries_and_paging(self):
        web = self.make_web()
        cli = self.cli / "20261204_110000_000000_cli"
        cli.mkdir()
        (cli / "session.json").write_text(json.dumps(dict(
            session_id="cli-id", started_iso="2026-12-04T11:00:00+08:00",
            stopped_iso="2026-12-04T11:01:00+08:00", complete=False,
            dropped_records=2, last_error="写入失败")), encoding="utf-8")
        first = self.catalog.list(limit=1)
        self.assertEqual((first["total"], first["offset"], first["limit"]), (2, 0, 1))
        self.assertEqual(first["sessions"][0]["name"], web.name)
        self.assertEqual(first["sessions"][0]["status"], "complete")
        second = self.catalog.list(offset=1, limit=1)["sessions"][0]
        self.assertEqual(second["source"], "cli")
        self.assertEqual(second["session_id"], "cli-id")
        self.assertEqual(second["status"], "incomplete")
        self.assertEqual(second["dropped_records"], 2)
        self.assertEqual(second["last_error"], "写入失败")
        self.assertEqual(self.catalog.list(offset=2)["sessions"], [])

    def test_partial_and_wrong_type_summary_falls_back_to_events(self):
        directory = self.make_web()
        (directory / "session.json").write_text(json.dumps(dict(
            format_version=1, complete="yes", started_iso={}, session_id=3,
            dropped_records=True, last_error=[])), encoding="utf-8")
        item = self.catalog.detail("web", directory.name)
        self.assertEqual(item["session_id"], "web-id")
        self.assertEqual(item["status"], "complete")
        self.assertEqual(item["started_at"], "2026-12-04T12:00:00Z")
        self.assertEqual(item["dropped_records"], 0)
        self.assertIsNone(item["last_error"])

    def test_cross_source_sort_uses_real_start_time_not_directory_timezone(self):
        web = self.make_web()
        cli = self.cli / "20261204_190000_000000_cli"
        cli.mkdir()
        (cli / "session.json").write_text(json.dumps({
            "started_iso": "2026-12-04T19:00:00+08:00", "complete": True,
        }), encoding="utf-8")
        # CLI目录19点实际为UTC11点，不能压过UTC12点的Web会话。
        self.assertEqual([row["name"] for row in self.catalog.list()["sessions"]], [web.name, cli.name])

    def test_broken_summary_and_partial_last_event_keep_unknown(self):
        directory = self.make_web(complete=None)
        (directory / "session.json").write_bytes(b'{"complete": fal')
        with (directory / "events.jsonl").open("ab") as handle:
            handle.write(b'{"type": "session.ended", "complete": tru')
        item = self.catalog.detail("web", directory.name)
        self.assertEqual(item["status"], "unknown")
        self.assertIsNone(item["ended_at"])

    def test_active_web_recording_and_failure_use_live_state(self):
        directory = self.make_web(complete=None)
        self.active.update(directory=str(directory), status="recording", dropped_records=0)
        self.assertEqual(self.catalog.detail("web", directory.name)["status"], "recording")
        self.active.update(status="error", dropped_records=4, last_error="磁盘写入失败")
        item = self.catalog.detail("web", directory.name)
        self.assertEqual(item["status"], "incomplete")
        self.assertEqual(item["dropped_records"], 4)
        self.assertEqual(item["last_error"], "磁盘写入失败")

    def test_large_events_read_head_tail_and_ignore_middle(self):
        directory = self.make_web(complete=None)
        with (directory / "events.jsonl").open("ab") as handle:
            handle.write((b'{"type":"rx","raw":"' + b"x" * 1000 + b'"}\n') * 200)
            handle.write(json.dumps(dict(type="session.ended", complete=True,
                                         received_at="2026-12-04T13:00:00Z")).encode() + b"\n")
        item = self.catalog.detail("web", directory.name)
        self.assertEqual(item["status"], "complete")
        self.assertEqual(item["session_id"], "web-id")
        self.assertEqual(item["ended_at"], "2026-12-04T13:00:00Z")

    def test_download_returns_exact_small_file_without_modification(self):
        directory = self.make_web()
        contents = "host_iso,depth\r\n2026-12-04T12:00:00Z,2.5\r\n".encode()
        path = directory / "ekf_20261204_120000.csv"
        path.write_bytes(contents)
        result = self.catalog.file("web", directory.name, path.name)
        self.assertEqual(result, path)
        self.assertEqual(result.read_bytes(), contents)
        (directory / "hidden.exe").write_bytes(b"excluded")
        (directory / "session.json.tmp").write_bytes(b"partial")
        (directory / "nested.csv").mkdir()
        files = self.catalog.detail("web", directory.name)["files"]
        self.assertEqual({file["name"] for file in files}, {"events.jsonl", path.name})
        self.assertEqual(next(file["bytes"] for file in files if file["name"] == path.name), len(contents))

    def test_rejects_source_directory_filename_traversal_and_extensions(self):
        directory = self.make_web()
        (directory / "valid.csv").write_text("x", encoding="utf-8")
        for source, name in (("unknown", directory.name), ("web", ".."),
                             ("web", "../" + directory.name), ("web", "C:\\Windows"),
                             ("web", directory.name + "/..")):
            with self.subTest(source=source, name=name), self.assertRaises(FileNotFoundError):
                self.catalog.detail(source, name)
        for filename in ("../valid.csv", "..\\valid.csv", "C:\\valid.csv", "/valid.csv",
                         "valid.csv:stream", "run.exe", "a" * 161 + ".csv"):
            with self.subTest(filename=filename), self.assertRaises(FileNotFoundError):
                self.catalog.file("web", directory.name, filename)

    def test_link_and_windows_reparse_attributes_are_not_ordinary(self):
        for info in (SimpleNamespace(st_mode=stat.S_IFLNK, st_file_attributes=0),
                     SimpleNamespace(st_mode=stat.S_IFDIR, st_file_attributes=0x400)):
            with patch.object(Path, "lstat", return_value=info):
                self.assertFalse(_ordinary(self.web))

    def test_real_symbolic_directory_and_file_are_excluded(self):
        directory = self.make_web()
        outside = self.root / "outside.csv"
        outside.write_bytes(b"private")
        directory_link = self.web / "20261204_130000_link"
        file_link = directory / "linked.csv"
        try:
            os.symlink(directory, directory_link, target_is_directory=True)
            os.symlink(outside, file_link)
        except OSError as error:
            self.skipTest("当前Windows账号不能创建符号链接：" + str(error))
        self.assertEqual(self.catalog.list()["total"], 1)
        with self.assertRaises(FileNotFoundError):
            self.catalog.detail("web", directory_link.name)
        with self.assertRaises(FileNotFoundError):
            self.catalog.file("web", directory.name, file_link.name)
        self.assertNotIn(file_link.name, [item["name"] for item in
                                         self.catalog.detail("web", directory.name)["files"]])

    def test_invalid_pagination_and_missing_root(self):
        for values in ({"offset": -1}, {"offset": True}, {"limit": 0},
                       {"limit": 101}, {"limit": 1.5}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                self.catalog.list(**values)
        missing = SessionCatalog({"web": self.root / "missing"})
        self.assertEqual(missing.list()["total"], 0)

    def test_http_catalog_and_download_use_only_injected_roots(self):
        # 真实HTTP回环验证路由和文件响应，输入与设备均禁用。
        import socket
        import uvicorn
        from groundstation.app import create_app
        from groundstation.gamepad_preview import GamepadPreview

        directory = self.make_web()
        contents = b"host_iso,depth\nfixture,2.5\n"
        (directory / "sample.csv").write_bytes(contents)
        app = create_app(device_link_enabled=False, gamepad_preview=GamepadPreview(enabled=False),
                         control_enabled=False, session_catalog=self.catalog)
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
        listener.listen(8)
        server = uvicorn.Server(uvicorn.Config(app, log_level="error", access_log=False))
        thread = threading.Thread(target=lambda: server.run(sockets=[listener]), daemon=True)
        thread.start()
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        base = "http://127.0.0.1:{}".format(port)
        try:
            deadline = time.monotonic() + 5
            while not server.started and thread.is_alive() and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertTrue(server.started)
            with opener.open(base + "/api/v1/sessions?offset=0&limit=1", timeout=3) as response:
                page = json.load(response)
            self.assertEqual(page["total"], 1)
            path = "/api/v1/sessions/web/" + directory.name
            with opener.open(base + path, timeout=3) as response:
                self.assertIn("sample.csv", [item["name"] for item in json.load(response)["files"]])
            with opener.open(base + path + "/files/sample.csv", timeout=3) as response:
                self.assertEqual(response.read(), contents)
                self.assertIn("attachment", response.headers["Content-Disposition"])
            for suffix, status in (("/api/v1/sessions?limit=101", 422),
                                   (path + "/files/missing.csv", 404),
                                   (path + "/files/..%5Csample.csv", 404)):
                with self.subTest(suffix=suffix), self.assertRaises(urllib.error.HTTPError) as error:
                    opener.open(base + suffix, timeout=3)
                self.assertEqual(error.exception.code, status)
        finally:
            server.should_exit = True
            thread.join(5)
            listener.close()
        self.assertFalse(thread.is_alive())


if __name__ == "__main__":
    unittest.main()
