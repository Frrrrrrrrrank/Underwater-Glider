#!/usr/bin/env python3
"""URGC 状态模型与只读 API 路由回归测试。"""

import sys
import unittest
from pathlib import Path


STATION_DIR = Path(__file__).resolve().parents[1]
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from groundstation.models import LinkStatus  # noqa: E402
from groundstation.state_store import StateStore, telemetry_identity  # noqa: E402


class FakeClock:
    def __init__(self) -> None:
        self.value = 100.0

    def __call__(self) -> float:
        return self.value


class StateStoreTests(unittest.TestCase):
    def test_initial_snapshot_is_explicitly_read_only_and_offline(self) -> None:
        store = StateStore()
        generation, snapshot = store.read()

        self.assertEqual(generation, 0)
        self.assertEqual(snapshot["backend"]["name"], "UnderwaterRobotGroundControl")
        self.assertEqual(snapshot["device_link"]["status"], "stopped")
        self.assertFalse(snapshot["state"]["overall_fresh"])
        self.assertEqual(snapshot["state"]["command_capability"], "disabled")
        self.assertTrue(snapshot["state"]["capabilities"]["observe"])
        self.assertFalse(snapshot["state"]["capabilities"]["realtime_control"])
        self.assertFalse(snapshot["state"]["capabilities"]["autonomous_mission"])

    def test_telemetry_freshness_uses_host_monotonic_time(self) -> None:
        clock = FakeClock()
        store = StateStore(clock=clock, required_topics=("ugctl",))
        store.set_link(LinkStatus.CONNECTED, peer="192.0.2.10:8800", session_id="session-1")
        store.publish_telemetry(
            "ugctl",
            {"armed": 0},
            session_id="session-1",
            device_tick_ms=1234,
            stale_after_ms=500,
        )

        _generation, fresh = store.read()
        self.assertTrue(fresh["telemetry"]["ugctl"]["fresh"])
        self.assertTrue(fresh["state"]["overall_fresh"])

        clock.value += 0.501
        _generation, stale = store.read()
        self.assertFalse(stale["telemetry"]["ugctl"]["fresh"])
        self.assertEqual(stale["state"]["stale_reason"], "stale_telemetry")

    def test_input_mapping_is_copied_and_wait_reports_timeout(self) -> None:
        clock = FakeClock()
        store = StateStore(clock=clock)
        payload = {"nested": {"value": 1}}
        generation = store.publish_telemetry("ekf", payload)
        payload["nested"]["value"] = 99

        _generation, snapshot = store.read()
        self.assertEqual(snapshot["telemetry"]["ekf"]["data"]["nested"]["value"], 1)

        waited_generation, _waited_snapshot, changed = store.wait_for_change(generation, 0.0)
        self.assertEqual(waited_generation, generation)
        self.assertFalse(changed)

    def test_every_state_topic_duplicate_keeps_original_age_value_and_generation(self) -> None:
        for topic in ("ugekf", "ugctl", "ugwrm", "ugrds", "ugps", "ugbat"):
            with self.subTest(topic=topic):
                clock = FakeClock()
                store = StateStore(clock=clock)
                row = {"schema": 2, "seq": 12, "t_ms": 1000, "value": 5}
                generation = store.publish_telemetry(topic, row, session_id="one")
                before = store.read()[1]
                clock.value += 0.75
                # 同身份即使载荷变动也不能冒充一个新样本。
                repeated = {**row, "value": 99}
                self.assertEqual(store.publish_telemetry(topic, repeated, session_id="one"), generation)
                after = store.read()[1]
                sample = after["telemetry"][topic]
                self.assertEqual(sample["data"]["value"], 5)
                self.assertEqual(sample["age_ms"], 750)
                self.assertFalse(sample["fresh"])
                self.assertEqual(after["device_link"]["last_rx_at"], before["device_link"]["last_rx_at"])
                self.assertFalse(store.wait_for_change(generation, 0.0)[2])

    def test_incomplete_or_invalid_identity_never_suppresses_samples(self) -> None:
        base = {"seq": 4, "t_ms": 1000}
        bad_rows = ({}, {"seq": 4}, {"t_ms": 1000},
                    *({**base, key: value} for key in ("seq", "t_ms", "schema")
                      for value in (None, True, -1, 0x100000000, 1.5, "2")))
        for row in bad_rows:
            with self.subTest(row=row):
                self.assertIsNone(telemetry_identity("ugekf", row))
                store = StateStore()
                generation = store.publish_telemetry("ugekf", row)
                self.assertGreater(store.publish_telemetry("ugekf", row), generation)
        self.assertEqual(telemetry_identity("ugekf", base), ("ugekf", None, 4, 1000))

    def test_schema_source_session_changes_are_new_samples(self) -> None:
        clock = FakeClock()
        store = StateStore(clock=clock)
        row = {"schema": 1, "seq": 10, "t_ms": 200}
        generation = store.publish_telemetry("ugwrm", row, source="first", session_id="one")
        for schema, source, session in ((2, "first", "one"), (2, "second", "one"),
                                        (2, "second", "two")):
            clock.value += 1.0
            current = store.publish_telemetry("ugwrm", {**row, "schema": schema},
                                              source=source, session_id=session)
            self.assertGreater(current, generation)
            generation = current
            self.assertEqual(store.read()[1]["telemetry"]["ugwrm"]["age_ms"], 0)

    def test_wrap_restart_and_clear_accept_different_identity(self) -> None:
        clock = FakeClock()
        store = StateStore(clock=clock)
        generation = 0
        for sequence, tick in ((0xFFFFFFFF, 0xFFFFFFFF), (0, 0), (1, 100), (0, 1)):
            clock.value += 1.0
            row = {"seq": sequence, "t_ms": tick}
            current = store.publish_telemetry("ugekf", row, session_id="same")
            self.assertGreater(current, generation)
            generation = current
            self.assertEqual(store.read()[1]["telemetry"]["ugekf"]["age_ms"], 0)
        store.clear_session_telemetry()
        clock.value += 1.0
        generation, sample, duplicate = store.publish_and_snapshot("ugekf", row, session_id="same")
        self.assertFalse(duplicate)
        self.assertEqual(sample["age_ms"], 0)

    def test_topics_with_same_numbers_are_independent(self) -> None:
        store = StateStore()
        row = {"schema": 2, "seq": 4, "t_ms": 1000}
        generation = store.publish_telemetry("ugctl", row)
        self.assertGreater(store.publish_telemetry("ugwrm", row), generation)
        self.assertEqual(set(store.read()[1]["telemetry"]), {"ugctl", "ugwrm"})

    def test_atomic_publish_returns_same_quality_as_public_state_and_old_duplicate(self) -> None:
        clock = FakeClock()
        store = StateStore(clock=clock)
        row = {"mode": 0, "depth": 0.0, "seq": 10, "t_ms": 200}
        generation, sample, duplicate = store.publish_and_snapshot("ugctl", row, session_id="one")
        self.assertFalse(duplicate)
        self.assertEqual(sample, store.read()[1]["telemetry"]["ugctl"])
        self.assertEqual(sample["invalid_fields"], {"depth": "pid_off"})
        sample["data"]["depth"] = 99
        self.assertEqual(store.read()[1]["telemetry"]["ugctl"]["data"]["depth"], 0.0)
        clock.value += 0.75
        again, sample, duplicate = store.publish_and_snapshot("ugctl", row, session_id="one")
        self.assertTrue(duplicate)
        self.assertEqual(again, generation)
        self.assertEqual(sample["age_ms"], 750)
        self.assertFalse(sample["fresh"])


class ApiShapeTests(unittest.TestCase):
    def test_app_exposes_no_write_route(self) -> None:
        try:
            from groundstation.app import create_app
        except ModuleNotFoundError as exc:
            if exc.name in {"fastapi", "starlette"}:
                self.skipTest("尚未安装 FastAPI 依赖")
            raise

        # 路由形状测试不需要占用设备端口；链路线程由独立回环测试覆盖。
        app = create_app(StateStore(), device_link_enabled=False)
        http_methods = {
            method
            for route in app.routes
            for method in (getattr(route, "methods", None) or set())
        }
        paths = {route.path for route in app.routes}

        self.assertIn("/api/v1/health", paths)
        self.assertIn("/api/v1/state", paths)
        self.assertIn("/api/v1/ws/state", paths)
        self.assertTrue(http_methods.isdisjoint({"POST", "PUT", "PATCH", "DELETE"}))


if __name__ == "__main__":
    unittest.main()
