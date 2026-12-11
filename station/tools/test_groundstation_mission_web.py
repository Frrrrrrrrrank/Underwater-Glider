"""本地 Web 控制入口隔离与单操作页验证；不需要 ROS 或真实设备。"""
from pathlib import Path
import json
import os
import socketserver
import sys
import threading
import time
import unittest
from unittest.mock import MagicMock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
try:
    from fastapi.testclient import TestClient
    from starlette.websockets import WebSocketDisconnect
    from groundstation.app import create_app
except (ModuleNotFoundError, RuntimeError):
    TestClient = None
from groundstation.mission_client import MissionClient


class UncertainReplyTest(unittest.TestCase):
    def test_lost_start_reply_is_queried_without_duplicate_execution(self):
        # 模拟艇端已接收 start，恰在回包前断线。重连接受原任务，但不会重放 start。
        starts = []
        class Peer(socketserver.StreamRequestHandler):
            def handle(self):
                for line in self.rfile:
                    msg = json.loads(line)
                    op = msg["op"]
                    if op == "start":
                        starts.append(msg["mission_id"])
                        return
                    reply = dict(ok=True, vehicle_id="auv8", origin="fixture", boot_id="boot",
                                 mission={"mission_id": "m1"} if starts else None, ticket="ticket")
                    self.wfile.write(json.dumps(reply).encode() + b"\n")

        with socketserver.ThreadingTCPServer(("127.0.0.1", 0), Peer) as server:
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            client = MissionClient("auv8", "fixture", server.server_address[1])
            client.start()
            def connected():
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline:
                    if client.snapshot()["connected"]:
                        return client.session_id()
                    time.sleep(0.03)
                self.fail("任务服务未连接")
            try:
                first = connected()
                cmd = dict(op="start", mission_id="m1", request_id="r1",
                           goal=dict(frame_id="home", x_m=1, y_m=0, z_m=0))
                reply = client.command(cmd, expected_session=first)
                self.assertEqual(reply["reason"], "result_unconfirmed_query_by_id")
                self.assertNotEqual(connected(), first)
                self.assertEqual(client.command(cmd, expected_session=first)["reason"], "mission_session_changed")
                self.assertEqual(client.command(dict(op="query", mission_id="m1"))["mission"]["mission_id"], "m1")
                self.assertEqual(starts, ["m1"])
            finally:
                client.stop()
                server.shutdown()
                worker.join()


@unittest.skipUnless(TestClient, "需要 FastAPI TestClient 及 httpx")
class MissionWebTest(unittest.TestCase):
    origin = {"origin": "http://localhost:8000"}
    url = "ws://localhost:8000/api/v1/ws/mission"

    def station(self, source, kind, enabled):
        env = patch.dict(os.environ, URGC_SOURCE=source, URGC_ORIGIN="fixture",
                         URGC_VEHICLE_ID="auv8", URGC_VEHICLE_TYPE=kind,
                         URGC_ROV_HOST="127.0.0.1", URGC_CONTROL_ENABLED="1",
                         URGC_GAMEPAD_ENABLED="0", URGC_MISSION_ENABLED=enabled)
        self.addCleanup(env.stop)
        env.start()
        self.link = MagicMock(kind=kind, vehicle="auv8", origin="fixture", shutdown_pending=False)
        self.link.recording_snapshot.return_value = {}
        return create_app(link_manager=self.link)

    def denied(self, web, headers):
        with self.assertRaises(WebSocketDisconnect) as closed:
            with web.websocket_connect(self.url, headers=headers):
                self.fail("不应接受此会话")
        self.assertEqual(closed.exception.code, 1008)

    def test_read_only_endpoints(self):
        for source, kind, switch in [("contcp", "glider", "1"), ("rov", "hippo4", "1"), ("rov", "auv8", "0")]:
            with self.subTest(source=source, kind=kind):
                app = self.station(source, kind, switch)
                self.assertFalse(app.state.manual_control.enabled)
                with TestClient(app, base_url="http://localhost:8000") as web:
                    self.assertNotIn("mission_link", web.get("/api/v1/state").json())
                    self.denied(web, self.origin)

    def test_local_operator_and_release(self):
        with patch("groundstation.app.MissionClient") as factory:
            mission = factory.return_value
            mission.origin = "fixture"
            mission.shutdown_pending = False
            mission.session_id.return_value = "first-session"
            mission.snapshot.return_value = {"connected": True}
            mission.command.return_value = {"ok": True, "mission": None}
            app = self.station("rov", "auv8", "1")
            with TestClient(app, base_url="http://localhost:8000") as web:
                self.denied(web, {"origin": "http://example.invalid"})
                with web.websocket_connect(self.url, headers=self.origin) as first:
                    self.assertTrue(first.receive_json()["ok"])
                    self.denied(web, self.origin)
                    first.send_json({"op": "query", "mission_id": "m1"})
                    self.assertEqual(first.receive_json(), {"ok": True, "mission": None})
                    mission.command.assert_called_once_with({"op": "query", "mission_id": "m1"},
                                                            expected_session="first-session")
                with web.websocket_connect(self.url, headers=self.origin) as second:
                    self.assertTrue(second.receive_json()["ok"])

    @unittest.skipUnless(os.getenv("URGC_WEB_FIXTURE_PORT"), "需要单独启动的本机任务夹具服务")
    def test_actual_web_app_and_cpp_executor(self):
        from fixture_auv8 import Auv8Fixture
        import tempfile
        import uuid

        port = int(os.environ["URGC_WEB_FIXTURE_PORT"])
        fixture = Auv8Fixture("127.0.0.1", 0, 5, "auv8-test")
        _, telemetry_port = fixture.start()
        self.addCleanup(fixture.stop)
        with tempfile.TemporaryDirectory() as logs, patch.dict(os.environ, URGC_SOURCE="rov",
                URGC_ORIGIN="fixture", URGC_VEHICLE_ID="auv8-test", URGC_VEHICLE_TYPE="auv8",
                URGC_ROV_HOST="127.0.0.1", URGC_ROV_PORT=str(telemetry_port), URGC_MISSION_PORT=str(port),
                URGC_MISSION_ENABLED="1", URGC_LOG_DIR=logs):
            with TestClient(create_app(), base_url="http://localhost:8000") as web:
                def await_state(ready):
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        state = web.get("/api/v1/state").json()
                        if ready(state):
                            return state
                        time.sleep(0.1)
                    self.fail(f"等待台站状态超时 {state['mission_link']}, {state['device_link']}")

                start = await_state(lambda s: s["mission_link"]["connected"] and s["device_link"]["status"] == "connected")
                self.assertEqual(start["vehicle"]["origin"], "fixture")
                self.assertIn("dvl", start["telemetry"])
                self.assertEqual(web.get("/").status_code, 200)
                mission_id = "web-" + uuid.uuid4().hex
                with web.websocket_connect(self.url, headers=self.origin) as writer:
                    self.assertTrue(writer.receive_json()["ok"])
                    writer.send_json(dict(op="start", mission_id=mission_id, request_id=uuid.uuid4().hex,
                                          goal=dict(frame_id="home", x_m=1, y_m=0, z_m=-0.5)))
                    accepted = writer.receive_json()
                    self.assertEqual(accepted["mission"]["state"], "accepted", accepted)
                # 关闭网页控制会话后艇端仍在运行。重新接管并核对任务编号，再请求停止。
                await_state(lambda s: (s["mission_link"]["mission"] or {}).get("state") == "running")
                with web.websocket_connect(self.url, headers=self.origin) as writer:
                    self.assertTrue(writer.receive_json()["ok"])
                    writer.send_json(dict(op="query", mission_id=mission_id))
                    self.assertEqual(writer.receive_json()["mission"]["mission_id"], mission_id)
                    writer.send_json(dict(op="stop", mission_id=mission_id, request_id=uuid.uuid4().hex))
                    self.assertEqual(writer.receive_json()["mission"]["state"], "stopping")
                final = await_state(lambda s: s["mission_link"]["mission"]["state"] == "stopped")
                print("WebSocket → C++ fixture", final["mission_link"]["mission"], flush=True)
