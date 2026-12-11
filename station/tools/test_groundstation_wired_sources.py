"""有线外部数据源回归：H7 CLI 快照一致性、八桨夹具、断链/重连/重启/坏帧与记录查询。

所有测试只用本机回环与 socketpair，不连接实艇或硬件。
"""

import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from unittest import mock


STATION_DIR = Path(__file__).resolve().parents[1]
TOOLS_DIR = Path(__file__).resolve().parent
for directory in (STATION_DIR, TOOLS_DIR):
    if str(directory) not in sys.path:
        sys.path.insert(0, str(directory))

import contcp_t  # noqa: E402
from monitor_bridge import MonitorBridge  # noqa: E402
from groundstation.external_source import ExternalSource  # noqa: E402
from groundstation.session_catalog import SessionCatalog  # noqa: E402
from groundstation.session_recorder import SessionRecorder  # noqa: E402
from groundstation.state_store import StateStore  # noqa: E402
import fixture_auv8  # noqa: E402
from fixture_auv8 import Auv8Fixture  # noqa: E402
from test_monitor_integration import telemetry  # noqa: E402


class ManualClock:
    def __init__(self, now=100.0):
        self.now = now

    def __call__(self):
        return self.now


def wait_for(predicate, timeout=3.0, message="条件未在期限内满足"):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        last = predicate()
        if last:
            return last
        time.sleep(0.01)
    raise AssertionError(message)


def rov_env(port, **extra):
    values = {"URGC_ROV_HOST": "127.0.0.1", "URGC_ROV_PORT": str(port),
              "URGC_VEHICLE_ID": "auv8-test", "URGC_VEHICLE_TYPE": "auv8",
              "URGC_ORIGIN": "fixture"}
    values.update(extra)
    return mock.patch.dict(os.environ, values)


# ---------------------------------------------------------------------------
# StateStore 外部整帧语义（确定时钟）
# ---------------------------------------------------------------------------

class ExternalStoreTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock()
        self.store = StateStore(clock=self.clock)

    def sample(self, age=100, stale=500, fresh=True):
        return {"data": {"x_m": 1.0}, "age_ms": age, "stale_after_ms": stale, "fresh": fresh,
                "invalid_fields": {}, "quality": {"status": "valid", "reasons": []}}

    def test_age_adds_station_elapsed_and_expires(self):
        self.store.replace_external({"id": "a"}, {"status": "connected"},
                                    {"imu": self.sample(100)}, ["imu"])
        state = self.store.read()[1]
        self.assertTrue(state["state"]["overall_fresh"])
        self.clock.now += 0.375
        item = self.store.read()[1]["telemetry"]["imu"]
        self.assertEqual(item["age_ms"], 475)
        self.assertTrue(item["fresh"])
        self.clock.now += 0.25
        state = self.store.read()[1]
        self.assertFalse(state["telemetry"]["imu"]["fresh"])
        self.assertEqual(state["state"]["stale_reason"], "stale_telemetry")

    def test_link_loss_keeps_values_but_never_revives_them(self):
        self.store.replace_external({"id": "a"}, {"status": "connected", "last_rx_at": "T0",
                                                  "session_id": "s1"},
                                    {"imu": self.sample(0)}, ["imu"])
        self.clock.now += 0.25
        self.store.update_external_link({"status": "disconnected", "last_error": "boom"})
        state = self.store.read()[1]
        self.assertEqual(state["state"]["stale_reason"], "device_link_disconnected")
        self.assertEqual(state["telemetry"]["imu"]["data"], {"x_m": 1.0})
        self.assertFalse(state["telemetry"]["imu"]["fresh"])
        # 最后接收时刻和会话保留，年龄从原接收时刻继续增长。
        self.assertEqual(state["device_link"]["last_rx_at"], "T0")
        self.assertEqual(state["device_link"]["session_id"], "s1")
        self.clock.now += 1.0
        self.store.update_external_link({"status": "waiting"})
        self.assertEqual(self.store.read()[1]["telemetry"]["imu"]["age_ms"], 1250)

    def test_reasons_match_core_snapshot(self):
        self.store.replace_external({}, {"status": "connected"}, {}, [])
        self.assertEqual(self.store.read()[1]["state"]["stale_reason"], "no_telemetry")
        self.store.replace_external({}, {"status": "connected"}, {"imu": self.sample()}, ["dvl"])
        self.assertEqual(self.store.read()[1]["state"]["stale_reason"], "missing_telemetry")
        # 空清单时所有样本都参与，与 GroundStationSnapshot 一致。
        self.store.replace_external({}, {"status": "connected"},
                                    {"imu": self.sample(900)}, [])
        self.assertEqual(self.store.read()[1]["state"]["stale_reason"], "stale_telemetry")
        # 非必需传感器过期不阻塞整体有效，但列入 stale_topics。
        self.store.replace_external({}, {"status": "connected"},
                                    {"imu": self.sample(), "gps": self.sample(900)}, ["imu"])
        state = self.store.read()[1]["state"]
        self.assertTrue(state["overall_fresh"])
        self.assertEqual(state["stale_topics"], ["gps"])


# ---------------------------------------------------------------------------
# H7：真实 contcp_t 接收线程 → MonitorBridge HTTP → ExternalSource → StateStore
# ---------------------------------------------------------------------------

class CliSnapshotParityTests(unittest.TestCase):
    TOPICS = ("ugekf", "ugctl", "ugwrm", "ugbat", "ugrds")

    def setUp(self):
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        directory = self.stack.enter_context(tempfile.TemporaryDirectory(prefix="wired_cli_"))
        for setting in ("EKF_LOG_DIR", "CONTROL_LOG_DIR", "BATTERY_LOG_DIR",
                        "EXPERIMENT_LOG_DIR", "RDSS_LOG_DIR"):
            self.stack.enter_context(mock.patch.object(contcp_t, setting, directory))
        self.stack.enter_context(mock.patch.object(contcp_t, "running", True))
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        # 两侧都用冻结时钟：台站新增年龄为 0，逐字段比较可精确相等。
        self.bridge_clock = ManualClock()
        self.bridge = MonitorBridge(port=0, clock=self.bridge_clock)
        self.bridge.start()
        self.bridge.set_link("connected", peer="offline-socketpair")
        self.receiver_socket, self.board_socket = socket.socketpair()
        self.receiver = threading.Thread(
            target=contcp_t.receive_thread,
            args=(self.receiver_socket, contcp_t.UgctlStore(), contcp_t.UgwrmStore(),
                  threading.Event(), self.bridge), daemon=True)
        self.receiver.start()
        self.store = StateStore(clock=ManualClock(50.0))
        with mock.patch.dict(os.environ, {"UG_MONITOR_PORT": str(self.bridge.address[1])}):
            self.source = ExternalSource(self.store, "contcp")
        self.source.start()
        self.addCleanup(self.cleanup)

    def cleanup(self):
        self.source.stop()
        self.board_socket.close()
        self.receiver.join(2)
        self.receiver_socket.close()
        self.bridge.stop()

    def store_matches_bridge(self):
        """等台站至少轮询一次与 CLI 当前快照相同的内容。"""
        bridge = self.bridge.snapshot()
        station = self.store.read()[1]
        if station["telemetry"] == bridge["telemetry"]:
            return bridge, station
        return None

    def assert_no_board_writes(self):
        self.board_socket.settimeout(0.05)
        with self.assertRaises(socket.timeout):
            self.board_socket.recv(4096)

    def test_field_by_field_parity_and_layered_link_state(self):
        self.board_socket.sendall(b"".join(telemetry(topic) for topic in self.TOPICS)
                                  + telemetry("ugwrm", 2, span_valid=0))
        wait_for(lambda: self.bridge.snapshot()["telemetry"].get("ugwrm", {})
                 .get("data", {}).get("seq") == 2)
        bridge, station = wait_for(self.store_matches_bridge, message="台站未取得与 CLI 一致的快照")

        # 逐主题、逐字段：值、单位换算后的数据、无效字段、质量、时间与时效完全一致。
        self.assertEqual(set(station["telemetry"]), set(self.TOPICS))
        for topic in self.TOPICS:
            for key in ("data", "invalid_fields", "quality", "age_ms", "stale_after_ms",
                        "fresh", "received_at", "session_id", "source", "device_tick_ms"):
                self.assertEqual(station["telemetry"][topic][key], bridge["telemetry"][topic][key],
                                 f"{topic}.{key}")
        self.assertIn("mm_from_front", station["telemetry"]["ugwrm"]["invalid_fields"])
        for key in ("overall_fresh", "stale_reason", "stale_topics", "required_topics",
                    "missing_topics"):
            self.assertEqual(station["state"][key], bridge["state"][key], key)
        for key in ("status", "peer", "session_id", "connected_at", "last_rx_at"):
            self.assertEqual(station["device_link"][key], bridge["device_link"][key], key)
        self.assertEqual(station["device_link"]["transport"], "cli_snapshot")
        self.assertEqual(station["device_link"]["source_link"], "connected")
        self.assertEqual(station["vehicle"]["origin"], "live")
        json.dumps(station, allow_nan=False)

        # 板端主题超龄：CLI 判过期，台站同样判过期，链路仍在线。
        self.bridge_clock.now += 0.6
        wait_for(lambda: self.store.read()[1]["state"]["stale_reason"] == "stale_telemetry")
        bridge, station = wait_for(self.store_matches_bridge)
        self.assertEqual(station["state"]["stale_topics"], bridge["state"]["stale_topics"])
        self.assertEqual(station["device_link"]["status"], "connected")

        # 板端断开、CLI 仍在：设备链路断开，但台站到 CLI 的链路仍为 connected。
        self.bridge.set_link("disconnected", last_error="peer_closed")
        wait_for(lambda: self.store.read()[1]["device_link"]["status"] == "disconnected")
        station = self.store.read()[1]
        self.assertEqual(station["device_link"]["source_link"], "connected")
        self.assertEqual(station["state"]["stale_reason"], "device_link_disconnected")
        self.assertIn("ugekf", station["telemetry"])
        self.assertFalse(any(item["fresh"] for item in station["telemetry"].values()))

        # CLI 退出：台站自身到上游的链路断开，旧值保留且不新鲜。
        self.bridge.stop()
        wait_for(lambda: self.store.read()[1]["device_link"]["source_link"] == "disconnected")
        station = self.store.read()[1]
        self.assertIn("ugekf", station["telemetry"])
        self.assertFalse(any(item["fresh"] for item in station["telemetry"].values()))
        self.assert_no_board_writes()

    def test_malformed_cli_link_is_rejected_without_breaking_reads(self):
        with mock.patch("groundstation.external_source.read_cli_snapshot", return_value={
                "schema_version": 1, "telemetry": {}, "device_link": {"status": None},
                "state": {"required_topics": []}}):
            wait_for(lambda: "链路状态无效" in str(
                self.store.read()[1]["device_link"].get("last_error")))
        json.dumps(self.store.read()[1], allow_nan=False)


# ---------------------------------------------------------------------------
# 八桨夹具：纯报文
# ---------------------------------------------------------------------------

class FixtureFrameTests(unittest.TestCase):
    def test_frames_are_deterministic_and_labelled(self):
        first = Auv8Fixture(port=0, boot_id="fixture-a")
        second = Auv8Fixture(port=0, boot_id="fixture-a")
        frames_a = [first.buildFrame() for _ in range(6)]
        frames_b = [second.buildFrame() for _ in range(6)]
        self.assertEqual(frames_a, frames_b)
        frame = frames_a[5]
        self.assertEqual((frame["v"], frame["origin"], frame["vehicle_type"], frame["seq"]),
                         (1, "fixture", "auv8", 5))
        self.assertAlmostEqual(frame["source_time_s"], 1.0)
        self.assertIn("fixture_sim_s", frame["time_base"])
        self.assertEqual(frame["samples"]["thrusters"]["data"]["actuation"], "none_fixture")
        self.assertEqual(frame["samples"]["thrusters"]["data"]["count"], 8)
        # 静水压力：101325 + 1000 * 9.80665 * 1.5 Pa。
        self.assertAlmostEqual(frame["samples"]["pressure"]["data"]["pressure_pa"],
                               101325.0 + 1000.0 * 9.80665 * 1.5, places=3)
        # 绕圆轨迹：t=1 s 时 x = 2 sin(0.15) m。
        import math
        self.assertAlmostEqual(frame["samples"]["pose"]["data"]["x_m"],
                               2.0 * math.sin(0.15), places=5)
        self.assertIn("latitude_deg", frame["samples"]["gps"]["invalid_fields"])
        json.dumps(frame, allow_nan=False)

    def test_stall_ages_frozen_value_and_dvl_unlock_marks_invalid(self):
        fixture = Auv8Fixture(port=0, rate_hz=5.0)
        fixture.buildFrame()
        fixture.stall("dvl")
        fixture.setDvlLock(False)
        frames = [fixture.buildFrame() for _ in range(6)]
        dvl = frames[-1]["samples"]["dvl"]
        self.assertEqual(dvl["age_ms"], 1200)
        self.assertFalse(dvl["fresh"])
        self.assertTrue(dvl["data"]["bottom_lock"])
        fixture.resume("dvl")
        dvl = fixture.buildFrame()["samples"]["dvl"]
        self.assertTrue(dvl["fresh"])
        self.assertEqual(dvl["quality"]["status"], "invalid")
        self.assertIn("velocity_body_mps", dvl["invalid_fields"])
        fixture.omit("imu")
        self.assertNotIn("imu", fixture.buildFrame()["samples"])

    def test_samples_follow_ros_gateway_contract(self):
        """样本字段与 rov_groundstation_bridge SummaryCache/bridge_node 同名同义。"""
        fixture = Auv8Fixture(port=0, rate_hz=5.0, boot_id="fixture-c")
        for _ in range(5):
            frame = fixture.buildFrame()
        self.assertEqual(frame["required"], ["imu", "pressure", "dvl", "navigation"])
        for name, sample in frame["samples"].items():
            # 网关：source_stamp_ns 为十进制纳秒字符串，clock_domain 给时基名。
            self.assertEqual(sample["source_stamp_ns"], "800000000", name)
            self.assertEqual(sample["clock_domain"], "fixture_sim", name)
            self.assertNotIn("source_time_s", sample, name)
            self.assertIn(sample["quality"]["status"], ("valid", "invalid"), name)
        navigation = frame["samples"]["navigation"]
        self.assertEqual(navigation["data"],
                         {"status": "READY", "ready": True, "readiness_blocker": None})
        self.assertEqual(navigation["quality"], {"status": "valid", "reasons": []})
        pose = frame["samples"]["pose"]["data"]
        self.assertEqual(set(pose), {"frame", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"})
        self.assertAlmostEqual(pose["qz"] ** 2 + pose["qw"] ** 2, 1.0, places=5)
        self.assertEqual(set(frame["samples"]["velocity"]["data"]),
                         {"frame", "vx_mps", "vy_mps", "vz_mps"})
        # 未 READY：与网关一致，quality 判无效，原因即诊断 status。
        fixture_auv8.applyCommand(fixture, "nav", "WAIT_DVL")
        navigation = fixture.buildFrame()["samples"]["navigation"]
        self.assertFalse(navigation["data"]["ready"])
        self.assertEqual(navigation["data"]["status"], "WAIT_DVL")
        self.assertEqual(navigation["quality"], {"status": "invalid", "reasons": ["WAIT_DVL"]})
        self.assertTrue(navigation["fresh"])
        fixture_auv8.applyCommand(fixture, "nav", "ready")
        self.assertTrue(fixture.buildFrame()["samples"]["navigation"]["data"]["ready"])

    def test_rejects_non_loopback_and_unknown_commands(self):
        with self.assertRaises(ValueError):
            Auv8Fixture(host="192.168.1.10")
        with self.assertRaises(ValueError):
            fixture_auv8.applyCommand(Auv8Fixture(port=0), "explode")
        with self.assertRaises(ValueError):
            Auv8Fixture(port=0).stall("sonar")


# ---------------------------------------------------------------------------
# 八桨夹具 → ExternalSource(rov) → StateStore（真实回环 TCP）
# ---------------------------------------------------------------------------

class FixtureStationTests(unittest.TestCase):
    RATE_HZ = 20.0

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="wired_rov_")
        self.addCleanup(self.temporary.cleanup)
        self.fixture = Auv8Fixture(port=0, rate_hz=self.RATE_HZ,
                                   stale_after_ms={"dvl": 300})
        self.port = self.fixture.start()[1]
        self.store = StateStore()
        self.recorder = SessionRecorder(Path(self.temporary.name))
        with rov_env(self.port):
            self.source = ExternalSource(self.store, "rov", self.recorder)
        self.source.start()
        self.stopped = False
        self.addCleanup(self.shutdown)

    def shutdown(self):
        if not self.stopped:
            self.source.stop()
            self.fixture.stop()
            self.stopped = True

    def state(self):
        return self.store.read()[1]

    def wait_state(self, predicate, timeout=4.0, message="台站状态未达预期"):
        return wait_for(lambda: (lambda s: s if predicate(s) else None)(self.state()),
                        timeout, message)

    def connected_fresh(self, s):
        return s["device_link"]["status"] == "connected" and s["state"]["overall_fresh"]

    def test_nominal_stall_drop_reconnect_restart_and_no_writes(self):
        s = self.wait_state(self.connected_fresh, message="夹具数据未进入台站")
        self.assertEqual(s["vehicle"]["origin"], "fixture")
        self.assertEqual(s["vehicle"]["type"], "auv8")
        self.assertTrue(s["vehicle"]["boot_id"].startswith("fixture-"))
        self.assertEqual(s["device_link"]["transport"], "wired_tcp")
        self.assertEqual(s["state"]["required_topics"], ["imu", "pressure", "dvl", "navigation"])
        self.assertEqual(s["telemetry"]["dvl"]["source"], "fixture")
        first_session = s["device_link"]["session_id"]
        first_boot = s["vehicle"]["boot_id"]

        # 单个传感器停更：链路在线，DVL 超龄，原因是 stale_telemetry。
        self.fixture.stall("dvl")
        s = self.wait_state(lambda s: s["state"]["stale_reason"] == "stale_telemetry")
        self.assertEqual(s["device_link"]["status"], "connected")
        self.assertIn("dvl", s["state"]["stale_topics"])
        self.assertTrue(s["telemetry"]["imu"]["fresh"])
        self.fixture.resume("dvl")
        self.wait_state(self.connected_fresh)

        # 整条链路断开：原因变成 device_link_*，旧值保留且全部不新鲜。
        self.fixture.dropLink(1.0)
        s = self.wait_state(lambda s: s["device_link"]["status"] == "disconnected")
        self.assertTrue(s["state"]["stale_reason"].startswith("device_link_"))
        self.assertIn("dvl", s["telemetry"])
        self.assertFalse(any(item["fresh"] for item in s["telemetry"].values()))
        # 重连：新会话，同一 boot，旧值不会被标为实时（新帧才使其新鲜）。
        s = self.wait_state(lambda s: self.connected_fresh(s)
                            and s["device_link"]["session_id"] != first_session,
                            timeout=6.0, message="断链后未重连")
        self.assertEqual(s["vehicle"]["boot_id"], first_boot)
        self.assertEqual(s["device_link"]["missed_frames"], 0)

        # 重启：新 boot_id，seq 从 0 重新计数也被接受。
        self.fixture.restart()
        s = self.wait_state(lambda s: self.connected_fresh(s)
                            and s["vehicle"]["boot_id"] != first_boot,
                            timeout=6.0, message="重启后未接受新 boot")
        self.assertLess(s["vehicle"]["seq"], 60)

        # 台站从不向艇端写入。
        self.assertEqual(self.fixture.client_bytes_received, 0)
        json.dumps(self.state(), allow_nan=False)

    def test_duplicates_and_malformed_frames_are_dropped_without_splitting_session(self):
        s = self.wait_state(self.connected_fresh)
        session = s["device_link"]["session_id"]
        self.fixture.duplicateNext(3)
        self.wait_state(lambda s: s["device_link"]["duplicate_frames"] >= 3)
        for kind in ("garbage", "nan", "negative_age", "bad_sample", "bad_seq"):
            self.fixture.injectMalformed(kind)
        s = self.wait_state(lambda s: s["device_link"]["rejected_frames"] >= 5)
        self.assertEqual(s["device_link"]["session_id"], session)
        s = self.wait_state(self.connected_fresh)
        self.assertEqual(s["device_link"]["session_id"], session)
        # 坏帧中的 NaN 未进入快照，REST/WS 序列化仍然安全。
        json.dumps(s, allow_nan=False)
        self.assertEqual(s["device_link"]["missed_frames"], 0)

    def test_identity_mismatch_and_oversize_disconnect(self):
        s = self.wait_state(self.connected_fresh)
        session = s["device_link"]["session_id"]
        self.fixture.injectMalformed("wrong_vehicle")
        self.wait_state(lambda s: "不符" in str(s["device_link"]["last_error"])
                        and s["device_link"]["status"] == "disconnected")
        s = self.wait_state(lambda s: self.connected_fresh(s)
                            and s["device_link"]["session_id"] != session, timeout=6.0)
        self.fixture.injectMalformed("oversize")
        self.wait_state(lambda s: "超长" in str(s["device_link"]["last_error"]))

    def test_heartbeat_timeout_with_tcp_kept_open(self):
        self.wait_state(self.connected_fresh)
        self.fixture.hold(1.6)
        s = self.wait_state(lambda s: s["device_link"]["status"] == "disconnected", timeout=3.0)
        self.assertIn("心跳超时", s["device_link"]["last_error"])
        self.assertEqual(s["device_link"]["source_link"], "disconnected")
        self.wait_state(self.connected_fresh, timeout=6.0)

    def test_recording_and_session_query(self):
        self.wait_state(self.connected_fresh)
        boot = self.state()["vehicle"]["boot_id"]
        self.fixture.dropLink(0.3)
        self.wait_state(lambda s: s["device_link"]["status"] == "disconnected")
        self.wait_state(self.connected_fresh, timeout=6.0)
        time.sleep(0.2)
        self.shutdown()
        root = Path(self.temporary.name)
        catalog = SessionCatalog({"web": root})
        listing = catalog.list()
        self.assertGreaterEqual(listing["total"], 2)
        for entry in listing["sessions"]:
            self.assertEqual(entry["status"], "complete", entry)
            self.assertTrue(entry["session_id"].endswith("-" + boot))
            self.assertIsNotNone(entry["ended_at"])
            detail = catalog.detail("web", entry["name"])
            names = {item["name"] for item in detail["files"]}
            self.assertTrue({"raw.log", "events.jsonl"} <= names)
            raw = (root / entry["name"] / "raw.log").read_text(encoding="utf-8").splitlines()
            self.assertTrue(raw)
            seqs = []
            for line in raw:
                received_at, _, text = line.partition("\t")
                self.assertTrue(received_at.endswith("Z"))
                frame = json.loads(text)
                self.assertEqual((frame["origin"], frame["boot_id"]), ("fixture", boot))
                seqs.append(frame["seq"])
            self.assertEqual(seqs, sorted(set(seqs)), "记录中不应有重复或乱序帧")
            events = [json.loads(line) for line in
                      (root / entry["name"] / "events.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual(events[0]["type"], "session.started")
            self.assertEqual(events[-1]["type"], "session.ended")
        reasons = sorted(json.loads((root / e["name"] / "events.jsonl").read_text(
            encoding="utf-8").splitlines()[-1])["reason"] for e in listing["sessions"])
        self.assertIn("台站退出", reasons)
        self.assertEqual(self.fixture.client_bytes_received, 0)


# ---------------------------------------------------------------------------
# 跨端回归：真实夹具帧 → ExternalSource 接收路径 → StateStore 快照 → 前端判定逻辑
# ---------------------------------------------------------------------------

FRONTEND_DIR = STATION_DIR / "frontend"


@unittest.skipUnless(shutil.which("node") and (FRONTEND_DIR / "node_modules" / "esbuild").is_dir(),
                     "需要 node 与已安装的 frontend/node_modules")
class FixtureFrontendRegression(unittest.TestCase):
    """用确定的夹具帧生成台站快照，交前端 vehicle.ts 判定显示来源、READY、源时与故障层次。"""

    def make_source(self, store):
        with rov_env(8810):
            source = ExternalSource(store, "rov")
        source._connection = "c0"
        source._connected_at = "2026-12-11T00:00:00Z"
        return source

    def feed(self, source, fixture):
        frame = fixture.buildFrame()
        raw = json.dumps(frame, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self.assertTrue(source._accept(raw))
        return frame

    def test_fixture_snapshots_drive_frontend_conditions(self):
        clock = ManualClock()
        store = StateStore(clock=clock)
        source = self.make_source(store)
        fixture = Auv8Fixture(port=0, rate_hz=5.0, boot_id="fixture-frontend")
        scenarios = {}
        for _ in range(6):
            self.feed(source, fixture)
        scenarios["nominal"] = store.read()[1]
        fixture.setDvlLock(False)
        self.feed(source, fixture)
        scenarios["dvl_invalid"] = store.read()[1]
        fixture.setDvlLock(True)
        fixture.stall("dvl")
        for _ in range(6):
            self.feed(source, fixture)
        scenarios["dvl_stale"] = store.read()[1]
        fixture.resume("dvl")
        fixture.setNavigation(False, "WAIT_DVL")
        self.feed(source, fixture)
        scenarios["nav_wait"] = store.read()[1]
        fixture.setNavigation(True)
        self.feed(source, fixture)
        source._lost("有效心跳超时")
        scenarios["vehicle_offline"] = store.read()[1]
        for name, snapshot in scenarios.items():
            json.dumps(snapshot, allow_nan=False)
        with tempfile.TemporaryDirectory(prefix="fixture_frontend_") as directory:
            path = Path(directory) / "snapshots.json"
            path.write_text(json.dumps(scenarios, ensure_ascii=False), encoding="utf-8")
            result = subprocess.run(
                [shutil.which("node"), "tests/fixture_snapshots.test.mjs", str(path)],
                cwd=FRONTEND_DIR, capture_output=True, text=True, encoding="utf-8", timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("passed", result.stdout)


class SourceSafetyTests(unittest.TestCase):
    def test_fixture_origin_requires_loopback(self):
        with rov_env(8810, URGC_ROV_HOST="192.168.2.3"):
            with self.assertRaises(ValueError):
                ExternalSource(StateStore(), "rov")

    def test_external_source_has_no_device_write_interface(self):
        with rov_env(8810):
            source = ExternalSource(StateStore(), "rov")
        for name in ("send_manual_packet", "prepare_manual", "send", "sendall", "write"):
            self.assertFalse(hasattr(source, name), name)

    def test_app_never_enables_manual_control_for_external_sources(self):
        from groundstation.app import create_app
        for mode in ("contcp", "rov"):
            with self.subTest(mode=mode), rov_env(8810, URGC_SOURCE=mode,
                                                  URGC_CONTROL_ENABLED="1",
                                                  URGC_RECORDING_ENABLED="0"):
                application = create_app(store=StateStore())
                self.assertFalse(application.state.manual_control.enabled)
                self.assertIsInstance(application.state.device_link, ExternalSource)


if __name__ == "__main__":
    unittest.main()
