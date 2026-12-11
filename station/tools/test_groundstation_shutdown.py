#!/usr/bin/env python3
"""启动器收尾契约：只用可控桩/内存线程，不启动设备监听或 XInput。"""

import asyncio
import json
import socket
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch


STATION_DIR = Path(__file__).resolve().parents[1]
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from groundstation.ethernet_link import EthernetRealtimeLink
from groundstation.gamepad_preview import GamepadPreview
from groundstation.session_recorder import SessionRecorder
from groundstation.state_store import StateStore

try:
    from groundstation.app import create_app
except ModuleNotFoundError as exc:
    if exc.name not in {"fastapi", "starlette"}:
        raise
    create_app = None


class LifecycleStub:
    def __init__(self, *, start_error=None, stop_error=None, pending=False, recording_error=None):
        self.starts = 0
        self.stops = 0
        self.start_error = start_error
        self.stop_error = stop_error
        self.shutdown_pending = pending
        self.recording_error = recording_error

    def start(self):
        self.starts += 1
        if self.start_error:
            raise RuntimeError(self.start_error)

    def stop(self):
        self.stops += 1
        if self.stop_error:
            raise RuntimeError(self.stop_error)

    def recording_snapshot(self):
        return {"status": "error" if self.recording_error else "stopped",
                "last_error": self.recording_error}


class InputServiceStub:
    def __init__(self):
        self.alive = False
        self.stop_error = None

    def start(self):
        self.alive = True

    def stop(self):
        if self.stop_error:
            raise RuntimeError(self.stop_error)

    def is_alive(self):
        return self.alive


class PendingStateTests(unittest.TestCase):
    def test_link_stop_keeps_live_receiver_and_prevents_second_start(self):
        release = threading.Event()
        receiver = threading.Thread(target=lambda: release.wait(3), name="urgc-test-receiver")
        link = EthernetRealtimeLink(StateStore())
        link._thread = receiver
        receiver.start()
        try:
            link.stop(timeout_s=0)
            self.assertIs(link._thread, receiver)
            self.assertTrue(link.shutdown_pending)
            with patch("groundstation.ethernet_link.threading.Thread") as constructor:
                link.start()
            constructor.assert_not_called()
        finally:
            release.set()
            receiver.join(3)
            link.stop()
        self.assertFalse(link.shutdown_pending)
        self.assertIsNone(link._thread)

    def test_link_pending_includes_recorder_after_receiver_stopped(self):
        recorder = LifecycleStub(pending=True)
        link = EthernetRealtimeLink(StateStore(), recorder=recorder)
        link.stop(timeout_s=0)
        self.assertEqual(recorder.stops, 1)
        self.assertTrue(link.shutdown_pending)
        recorder.shutdown_pending = False
        self.assertFalse(link.shutdown_pending)

    def test_delayed_receiver_submits_session_end_before_recorder_stops(self):
        entered, release = threading.Event(), threading.Event()

        def delayed_receive(_connection, _session_id):
            entered.set()
            release.wait(5)
            return "peer_closed"

        with tempfile.TemporaryDirectory(prefix="urgc-shutdown-") as directory:
            recorder = SessionRecorder(Path(directory))
            link = EthernetRealtimeLink(StateStore(), host="127.0.0.1", port=0,
                                        recorder=recorder)
            link._receive_lines = delayed_receive
            client = None
            link.start()
            try:
                self.assertTrue(link.wait_until_listening(2))
                client = socket.create_connection(link.bound_endpoint, timeout=2)
                self.assertTrue(entered.wait(2))
                receiver = link._thread
                with patch.object(recorder, "stop", wraps=recorder.stop) as stop_recording:
                    link.stop(timeout_s=0)
                    self.assertIs(link._thread, receiver)
                    self.assertTrue(link.shutdown_pending)
                    self.assertTrue(recorder.shutdown_pending)
                    stop_recording.assert_not_called()
                    release.set()
                    receiver.join(3)
                    self.assertFalse(receiver.is_alive())
                    self.assertFalse(link.shutdown_pending)
                    self.assertGreaterEqual(stop_recording.call_count, 1)
                # 二次停止不重建日志，也不丢失先前按队列顺序保存的结束事件。
                link.stop()
                link.stop()
                snapshot = recorder.snapshot()
                events = [json.loads(line) for line in
                          Path(snapshot["files"]["events"]).read_text(encoding="utf-8").splitlines()]
                endings = [event for event in events if event["type"] == "session.ended"]
                self.assertEqual(len(endings), 1)
                self.assertEqual(endings[0]["reason"], "station_stopped")
                self.assertTrue(endings[0]["complete"])
                self.assertEqual(snapshot["dropped_records"], 0)
            finally:
                release.set()
                if client is not None:
                    client.close()
                link.stop()

    def test_input_pending_tracks_worker_instead_of_stopped_status(self):
        service = InputServiceStub()
        preview = GamepadPreview(service_factory=lambda _: service)
        preview.start()
        preview.stop()
        self.assertTrue(preview.shutdown_pending)
        self.assertIsNone(preview.shutdown_error)
        service.alive = False
        self.assertFalse(preview.shutdown_pending)
        preview.stop()
        self.assertIsNone(preview.shutdown_error)

    def test_input_stop_error_is_separate_from_startup_error(self):
        def unavailable(_config):
            raise RuntimeError("XInput DLL unavailable")

        missing = GamepadPreview(service_factory=unavailable)
        missing.start()
        self.assertEqual(missing.snapshot()["status"], "error")
        missing.stop()
        self.assertFalse(missing.shutdown_pending)
        self.assertIsNone(missing.shutdown_error)

        service = InputServiceStub()
        preview = GamepadPreview(service_factory=lambda _: service)
        preview.start()
        service.alive = False
        service.stop_error = "stop failed"
        preview.stop()
        self.assertFalse(preview.shutdown_pending)
        self.assertIn("stop failed", preview.shutdown_error)
        service.stop_error = None
        preview.stop()
        self.assertIsNone(preview.shutdown_error)


@unittest.skipIf(create_app is None, "需要 station/.venv 的 Web 依赖")
class LifespanShutdownTests(unittest.TestCase):
    def test_waits_for_actual_link_and_input_completion(self):
        async def scenario():
            link, preview = LifecycleStub(pending=True), LifecycleStub(pending=True)
            app = create_app(link_manager=link, gamepad_preview=preview)
            context = app.router.lifespan_context(app)
            await context.__aenter__()
            closing = asyncio.create_task(context.__aexit__(None, None, None))
            try:
                await asyncio.sleep(0.02)
                self.assertEqual((link.stops, preview.stops), (1, 1))
                self.assertFalse(closing.done())
                link.shutdown_pending = False
                await asyncio.sleep(0.12)
                self.assertFalse(closing.done())
                preview.shutdown_pending = False
                await asyncio.wait_for(closing, 1)
                self.assertEqual(app.state.shutdown_errors, [])
            finally:
                link.shutdown_pending = preview.shutdown_pending = False
                await asyncio.wait_for(closing, 1)

        asyncio.run(scenario())

    def test_stop_error_does_not_skip_other_component_or_hide_recording_error(self):
        async def scenario():
            link = LifecycleStub(stop_error="link stop failed", recording_error="disk full")
            preview = LifecycleStub(stop_error="input stop failed")
            app = create_app(link_manager=link, gamepad_preview=preview)
            async with app.router.lifespan_context(app):
                self.assertEqual(app.state.shutdown_errors, [])
            self.assertEqual((link.stops, preview.stops), (1, 1))
            self.assertEqual(len(app.state.shutdown_errors), 3)
            self.assertTrue(any("link stop failed" in item for item in app.state.shutdown_errors))
            self.assertTrue(any("input stop failed" in item for item in app.state.shutdown_errors))
            self.assertTrue(any("disk full" in item for item in app.state.shutdown_errors))

        asyncio.run(scenario())

    def test_start_failure_preserves_original_exception_and_cleans_both_components(self):
        async def scenario():
            link = LifecycleStub(start_error="start failed", stop_error="stop failed")
            preview = LifecycleStub()
            app = create_app(link_manager=link, gamepad_preview=preview)
            with self.assertRaisesRegex(RuntimeError, "^start failed$"):
                async with app.router.lifespan_context(app):
                    self.fail("启动失败不能进入正常服务")
            self.assertEqual((link.stops, preview.stops), (1, 1))
            self.assertEqual(len(app.state.shutdown_errors), 1)

        asyncio.run(scenario())

    def test_input_start_failure_also_runs_cleanup(self):
        async def scenario():
            link = LifecycleStub()
            preview = LifecycleStub(start_error="input start failed")
            app = create_app(link_manager=link, gamepad_preview=preview)
            with self.assertRaisesRegex(RuntimeError, "^input start failed$"):
                async with app.router.lifespan_context(app):
                    self.fail("输入启动失败不能进入正常服务")
            self.assertEqual(link.starts, 0)
            self.assertEqual((link.stops, preview.stops), (1, 1))

        asyncio.run(scenario())

    def test_old_injected_stub_without_pending_property_still_works(self):
        class OldStub:
            def start(self):
                pass

            def stop(self):
                pass

        async def scenario():
            app = create_app(link_manager=OldStub(), gamepad_preview=OldStub())
            async with app.router.lifespan_context(app):
                pass
            self.assertEqual(app.state.shutdown_errors, [])

        asyncio.run(scenario())

    def test_preview_shutdown_error_is_visible_but_missing_dll_is_not(self):
        async def scenario():
            service = InputServiceStub()
            preview = GamepadPreview(service_factory=lambda _: service)
            app = create_app(device_link_enabled=False, gamepad_preview=preview)
            async with app.router.lifespan_context(app):
                service.alive = False
                service.stop_error = "close failed"
            self.assertEqual(len(app.state.shutdown_errors), 1)
            self.assertIn("close failed", app.state.shutdown_errors[0])

            def unavailable(_config):
                raise RuntimeError("XInput DLL unavailable")

            app = create_app(device_link_enabled=False,
                             gamepad_preview=GamepadPreview(service_factory=unavailable))
            async with app.router.lifespan_context(app):
                pass
            self.assertEqual(app.state.shutdown_errors, [])

        asyncio.run(scenario())


if __name__ == "__main__":
    unittest.main()
