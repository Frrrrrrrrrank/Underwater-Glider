#!/usr/bin/env python3
"""电池、北斗及UART7诊断从协议到状态/记录的回归。"""

import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

STATION_DIR = Path(__file__).resolve().parents[1]
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from battery_telemetry import UGBAT_FIELDS
from io_telemetry import UGIO_FIELDS
from groundstation.ethernet_link import EthernetRealtimeLink
from groundstation.legacy_telemetry import decode_telemetry_line
from groundstation.session_recorder import SessionRecorder
from groundstation.state_store import StateStore
from groundstation.telemetry_quality import evaluate_telemetry_quality
from ugcp_protocol import parse_frame


def make_line(topic, fields, values):
    body = topic + "," + ",".join(str(values[name]) for name in fields)
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return "$" + body + "*{:02X}".format(checksum)


def battery_row(**changes):
    row = dict(schema=1, seq=1, t_ms=100, adc_raw=24000,
               battery_mv=24800, filtered_mv=24650, valid=1,
               state=1, sample_age_ms=20, error_count=0)
    row.update(changes)
    return row


class TimedSocket:
    """只推进注入时钟，不开设备端口。"""

    def __init__(self, clock, batches):
        self.clock = clock
        self.batches = iter(batches)

    def recv(self, _size):
        try:
            self.clock[0], result = next(self.batches)
            return result
        except StopIteration:
            return b""


class MonitoringAdapterTests(unittest.TestCase):
    def test_battery_and_io_reuse_strict_schema_and_units(self):
        battery = battery_row()
        io = dict.fromkeys(UGIO_FIELDS, 0)
        io.update(schema=1, seq=9, t_ms=200, uart_drop=123, max_gnss_wait_ms=42)
        for prefix, fields, values, topic, timeout in (
            ("UGBAT", UGBAT_FIELDS, battery, "ugbat", 3000),
            ("UGIO", UGIO_FIELDS, io, "ugio", 2000),
        ):
            for ending in ("", "\n", "\r\n"):
                with self.subTest(topic=topic, ending=ending):
                    decoded = decode_telemetry_line(make_line(prefix, fields, values) + ending)
                    self.assertEqual(decoded.data, values)
                    self.assertEqual(decoded.topic, topic)
                    self.assertEqual(decoded.device_tick_ms, values["t_ms"])
                    self.assertEqual(decoded.stale_after_ms, timeout)

    def test_battery_damaged_line_does_not_get_repaired(self):
        line = make_line("UGBAT", UGBAT_FIELDS, battery_row())
        damaged = [" " + line, line + " ", line + "\r", line + "\r\r\n",
                   line + "\n\n", line[:-2] + ("00" if line[-2:] != "00" else "FF")]
        for value in damaged:
            with self.subTest(value=value):
                self.assertIsNone(decode_telemetry_line(value))

    def test_battery_and_io_invalid_fields_rejected_before_publication(self):
        for change in ({"schema": 2}, {"valid": 2}, {"state": 5},
                       {"battery_mv": 100001}, {"seq": 0x100000000}):
            self.assertIsNone(decode_telemetry_line(make_line(
                "UGBAT", UGBAT_FIELDS, battery_row(**change))))
        io = dict.fromkeys(UGIO_FIELDS, 0)
        io.update(schema=1, seq=0x100000000)
        self.assertIsNone(decode_telemetry_line(make_line("UGIO", UGIO_FIELDS, io)))

    def test_subscription_keeps_newest_supported_subset(self):
        for supported, expected in ((0x0F, 0x0D), (0x1F, 0x1D), (0x3F, 0x3D)):
            with self.subTest(supported=supported):
                accepted = []
                observed = []

                def receive(frame):
                    _, _, payload = parse_frame(frame)
                    observed.append(payload[0])
                    if not payload[0] & ~supported:
                        accepted.append(payload[0])

                socket = Mock()
                socket.sendall.side_effect = receive
                EthernetRealtimeLink(StateStore())._send_stream_subscription(socket)
                self.assertEqual(observed, [0x0D, 0x1D, 0x3D])
                self.assertEqual(accepted[-1], expected)


class MonitoringQualityTests(unittest.TestCase):
    def test_low_voltage_is_valid_measurement_and_keeps_alarm_state(self):
        for state in (1, 2, 3):
            row = battery_row(state=state, filtered_mv=20900, sample_age_ms=500)
            cleaned, invalid, quality = evaluate_telemetry_quality("ugbat", row)
            self.assertEqual(invalid, {})
            self.assertEqual(quality["status"], "valid")
            self.assertEqual(cleaned, row)

    def test_battery_sensor_faults_mark_only_measurements(self):
        cases = (
            ({"state": 0}, "battery_initializing", "unknown"),
            ({"valid": 0}, "battery_invalid", "invalid"),
            ({"state": 4}, "battery_invalid", "invalid"),
            ({"sample_age_ms": 501}, "battery_sample_stale", "invalid"),
            ({"valid": True}, "battery_validity_not_reported", "unknown"),
            ({"sample_age_ms": None}, "battery_validity_not_reported", "unknown"),
        )
        for change, reason, status in cases:
            with self.subTest(change=change):
                row = battery_row(**change)
                cleaned, invalid, quality = evaluate_telemetry_quality("ugbat", row)
                self.assertEqual(cleaned, row)
                self.assertEqual(invalid, dict.fromkeys(
                    ("adc_raw", "battery_mv", "filtered_mv"), reason))
                self.assertEqual(quality["status"], status)

    def test_battery_at_one_hz_stays_available_between_reports(self):
        clock = [0.0]
        store = StateStore(clock=lambda: clock[0])
        store.publish_telemetry("ugbat", battery_row(), stale_after_ms=3000)
        clock[0] = 0.9
        sample = store.read()[1]["telemetry"]["ugbat"]
        self.assertTrue(sample["fresh"])
        self.assertEqual(sample["quality"]["status"], "valid")
        clock[0] = 3.001
        self.assertFalse(store.read()[1]["telemetry"]["ugbat"]["fresh"])

    def test_rdss_cached_and_target_coordinates_have_independent_validity(self):
        row = dict(has_cached_fix=0, target_valid=1,
                   local_latitude_deg_e7=123, local_longitude_deg_e7=456,
                   target_latitude_deg_e7=789, target_longitude_deg_e7=321,
                   signal_good=1, last_result=3)
        cleaned, invalid, _ = evaluate_telemetry_quality("ugrds", row)
        self.assertEqual(cleaned, row)
        self.assertEqual(invalid, dict.fromkeys(
            ("local_latitude_deg_e7", "local_longitude_deg_e7"), "rdss_no_cached_fix"))
        row.update(has_cached_fix=1, target_valid=0)
        self.assertEqual(evaluate_telemetry_quality("ugrds", row)[1], dict.fromkeys(
            ("target_latitude_deg_e7", "target_longitude_deg_e7"), "rdss_no_target"))


class MonitoringRecordingTests(unittest.TestCase):
    def test_receiver_csv_quality_duplicate_timeout_and_recovery(self):
        clock = [0.0]
        initial = make_line("UGBAT", UGBAT_FIELDS, battery_row(state=3, filtered_mv=20900))
        recovery = make_line("UGBAT", UGBAT_FIELDS, battery_row(seq=2, t_ms=3300))
        io = dict.fromkeys(UGIO_FIELDS, 0)
        io.update(schema=1, seq=1, t_ms=100, uart_drop=7)
        io_line = make_line("UGIO", UGIO_FIELDS, io)
        batches = [
            (0.0, (initial + "\r\n" + io_line + "\r\n").encode()),
            (3.1, (initial + "\r\n").encode()),
            (3.2, (recovery + "\r\n").encode()),
            (3.3, (recovery + "\r\r\n").encode()),
        ]
        with tempfile.TemporaryDirectory() as temporary:
            store = StateStore(clock=lambda: clock[0])
            recorder = SessionRecorder(Path(temporary))
            link = EthernetRealtimeLink(store, recorder=recorder)
            recorder.begin_session("monitor-test", "memory")
            try:
                self.assertEqual(link._receive_lines(TimedSocket(clock, batches),
                                                     "monitor-test"), "peer_closed")
            finally:
                recorder.end_session("test_finished")
                recorder.stop()
            recorded = recorder.snapshot()
            self.assertIsNone(recorded["last_error"])
            self.assertEqual(recorded["rows"], {"ugbat": 3, "ugio": 1})
            self.assertEqual(recorded["raw_lines"], 5)
            quality = [json.loads(line) for line in Path(recorded["files"]["quality"])
                       .read_text(encoding="utf-8").splitlines()]
            battery = [row for row in quality if row["topic"] == "ugbat"]
            self.assertEqual([row["state"]["duplicate"] for row in battery], [False, True, False])
            self.assertEqual([row["state"]["fresh"] for row in battery], [True, False, True])
            self.assertEqual(battery[1]["state"]["age_ms"], 3100)
            for topic in ("ugbat", "ugio"):
                with Path(recorded["files"][topic]).open(encoding="utf-8", newline="") as handle:
                    rows = list(csv.DictReader(handle))
                self.assertIn("T", rows[0]["host_iso"])
                if topic == "ugbat":
                    self.assertEqual(rows[0]["filtered_mv"], "20900")
                    self.assertEqual(rows[-1]["seq"], "2")
                else:
                    self.assertEqual(rows[0]["uart_drop"], "7")
            self.assertEqual(store.read()[1]["telemetry"]["ugbat"]["data"]["seq"], 2)


if __name__ == "__main__":
    unittest.main()
