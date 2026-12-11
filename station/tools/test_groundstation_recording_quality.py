#!/usr/bin/env python3
"""验证原始 CSV 与旁路质量记录，以及接收到状态/日志的同源结果。"""

import csv
import json
import sys
import tempfile
import unittest
from pathlib import Path

STATION_DIR = Path(__file__).resolve().parents[1]
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from groundstation.ethernet_link import EthernetRealtimeLink
from groundstation.legacy_telemetry import DecodedTelemetry, EKF_FIELDS, EKF_CSV_HEADER
from groundstation.session_recorder import SessionRecorder
from groundstation.state_store import StateStore
from test_raw_telemetry import raw_frame


def ekf_line(seq=1, tick=10, depth=2.35, flags=2):
    values = dict.fromkeys(EKF_FIELDS, 0)
    values.update(seq=seq, t_ms=tick, depth=depth, fl=flags)
    body = "UGEKF," + ",".join(str(values[key]) for key in EKF_FIELDS)
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return ("$" + body + "*{:02X}\r\n".format(checksum)).encode("ascii")


class TimedInput:
    """仅在内存模拟分批收包；不会打开设备端口。"""

    def __init__(self, clock, batches):
        self.clock = clock
        self.batches = iter(batches)

    def recv(self, _size):
        try:
            instant, data = next(self.batches)
        except StopIteration:
            return b""
        self.clock[0] = instant
        return data


def load_quality(snapshot):
    return [json.loads(line) for line in
            Path(snapshot["files"]["quality"]).read_text(encoding="utf-8").splitlines()]


class RecordingQualityTests(unittest.TestCase):
    def test_receiver_records_duplicate_age_and_new_frame_recovery(self):
        with tempfile.TemporaryDirectory() as temporary:
            clock = [0.0]
            store = StateStore(clock=lambda: clock[0])
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("test-session", "memory")
            link = EthernetRealtimeLink(store, recorder=recorder)
            source = TimedInput(clock, [
                (0.0, ekf_line()), (1.0, ekf_line()),
                (1.1, ekf_line(seq=2, tick=11, depth=2.4)),
            ])
            try:
                self.assertEqual(link._receive_lines(source, "test-session"), "peer_closed")
            finally:
                recorder.end_session("test_finished")
                recorder.stop()
            snapshot = recorder.snapshot()
            self.assertIsNone(snapshot["last_error"])
            rows = load_quality(snapshot)
            self.assertEqual([row["row_index"] for row in rows], [1, 2, 3])
            self.assertEqual([row["state"]["duplicate"] for row in rows], [False, True, False])
            self.assertEqual([row["state"]["fresh"] for row in rows], [True, False, True])
            self.assertEqual(rows[1]["state"]["age_ms"], 1000)
            self.assertTrue(all(isinstance(row["received_ns"], int) for row in rows))
            self.assertEqual(snapshot["rows"]["ugekf"], 3)
            self.assertEqual(store.read()[1]["telemetry"]["ugekf"]["data"]["depth"], 2.4)
            with Path(snapshot["files"]["ugekf"]).open(encoding="utf-8", newline="") as handle:
                csv_rows = list(csv.reader(handle))
            self.assertEqual(csv_rows[0], EKF_CSV_HEADER)
            self.assertEqual(len(csv_rows), 4)
            self.assertTrue(all(row["csv_file"] == Path(snapshot["files"]["ugekf"]).name for row in rows))

    def test_conflicting_duplicate_keeps_frame_and_retained_state_distinct(self):
        with tempfile.TemporaryDirectory() as temporary:
            clock = [0.0]
            store = StateStore(clock=lambda: clock[0])
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("conflicting", "memory")
            link = EthernetRealtimeLink(store, recorder=recorder)
            try:
                link._receive_lines(TimedInput(clock, [
                    (0.0, ekf_line()), (0.1, ekf_line(depth=99, flags=0)),
                ]), "conflicting")
            finally:
                recorder.end_session("test_finished")
                recorder.stop()
            row = load_quality(recorder.snapshot())[1]
            self.assertEqual(row["frame"]["invalid_fields"]["depth"], "ekf_not_valid")
            self.assertNotIn("depth", row["state"]["invalid_fields"])
            self.assertTrue(row["state"]["duplicate"])
            self.assertEqual(store.read()[1]["telemetry"]["ugekf"]["data"]["depth"], 2.35)

    def test_quality_keeps_raw_nan_and_does_not_invent_state_without_publication(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("non-finite", "memory")
            values = dict.fromkeys(EKF_FIELDS, 0)
            values.update(fl=2, depth=float("nan"))
            recorder.record("raw-nan", DecodedTelemetry("ugekf", values, 0, 500),
                            received_ns=123456, received_at="2026-12-04T00:00:00Z")
            recorder.end_session("test_finished")
            recorder.stop()
            snapshot = recorder.snapshot()
            row = load_quality(snapshot)[0]
            self.assertEqual(row["frame"]["invalid_fields"]["depth"], "non_finite")
            self.assertIsNone(row["state"])
            self.assertEqual(row["received_ns"], 123456)
            with Path(snapshot["files"]["ugekf"]).open(encoding="utf-8", newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(rows[0]["depth"].lower(), "nan")
            self.assertEqual(rows[0]["host_iso"], "2026-12-04T00:00:00Z")

    def test_queue_freezes_data_and_publication_metadata(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("frozen", "memory")
            values = dict.fromkeys(EKF_FIELDS, 0)
            values.update(fl=2, depth=2.35)
            sample = {"age_ms": 35, "fresh": True, "stale_after_ms": 500,
                      "invalid_fields": {}, "quality": {"status": "valid", "reasons": []}}
            recorder.record("frozen", DecodedTelemetry("ugekf", values, 0, 500),
                            state_sample=sample, duplicate=False)
            values["fl"] = 0
            sample["invalid_fields"]["depth"] = "changed-later"
            recorder.end_session("test_finished")
            recorder.stop()
            row = load_quality(recorder.snapshot())[0]
            self.assertNotIn("depth", row["frame"]["invalid_fields"])
            self.assertEqual(row["state"]["invalid_fields"], {})
            self.assertEqual(row["state"]["age_ms"], 35)

    def test_bad_frames_only_enter_raw_log(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("bad", "memory")
            recorder.record("bad-checksum", None)
            recorder.end_session("test_finished")
            recorder.stop()
            snapshot = recorder.snapshot()
            self.assertEqual(snapshot["raw_lines"], 1)
            self.assertEqual(load_quality(snapshot), [])
            self.assertEqual(snapshot["rows"], {})

    def test_quality_write_failure_does_not_stop_state_publication(self):
        class FailingWriter:
            def __init__(self, handle):
                self.handle = handle

            def write(self, _text):
                raise OSError("quality-write-failed")

            def close(self):
                self.handle.close()

        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("write-failure", "memory")
            recorder._queue.join()
            recorder._handles["quality"] = FailingWriter(recorder._handles["quality"])
            store = StateStore()
            link = EthernetRealtimeLink(store, recorder=recorder)
            try:
                with self.assertLogs("groundstation.session_recorder", level="ERROR"):
                    link._receive_lines(TimedInput([0.0], [(0.0, ekf_line())]), "write-failure")
                    recorder._queue.join()
                link._receive_lines(TimedInput([0.0], [(0.0, ekf_line(seq=2, depth=3))]), "write-failure")
            finally:
                recorder.end_session("test_finished")
                recorder.stop()
            snapshot = recorder.snapshot()
            self.assertEqual(snapshot["status"], "error")
            self.assertIn("quality-write-failed", snapshot["last_error"])
            self.assertEqual(store.read()[1]["telemetry"]["ugekf"]["data"]["depth"], 3)
            self.assertEqual(snapshot["rows"]["ugekf"], 1)
            self.assertFalse(recorder.shutdown_pending)

    def test_quality_rows_and_directories_are_separate_for_each_session(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder(Path(temporary))
            paths = []
            try:
                for session in ("first", "second"):
                    recorder.begin_session(session, "memory")
                    values = dict.fromkeys(EKF_FIELDS, 0)
                    recorder.record(session, DecodedTelemetry("ugekf", values, 0, 500))
                    recorder.end_session("test_finished")
                    recorder._queue.join()
                    snapshot = recorder.snapshot()
                    rows = load_quality(snapshot)
                    self.assertEqual([row["session_id"] for row in rows], [session])
                    self.assertEqual([row["row_index"] for row in rows], [1])
                    paths.append(snapshot["files"]["quality"])
            finally:
                recorder.stop()
            self.assertNotEqual(*paths)

    def test_raw_mixed_with_telemetry_does_not_create_quality_sample(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = SessionRecorder(Path(temporary))
            recorder.begin_session("mixed", "memory")
            store = StateStore()
            link = EthernetRealtimeLink(store, recorder=recorder)
            try:
                link._receive_lines(TimedInput([0.0], [
                    (0.0, ekf_line() + raw_frame().encode("ascii") + ekf_line(seq=2)),
                ]), "mixed")
            finally:
                recorder.end_session("test_finished")
                recorder.stop()
            snapshot = recorder.snapshot()
            self.assertEqual(snapshot["rows"], {"ugekf": 2, "ugraw": 1})
            self.assertEqual([row["row_index"] for row in load_quality(snapshot)], [1, 2])
            self.assertTrue(all(row["topic"] == "ugekf" for row in load_quality(snapshot)))
            self.assertNotIn("ugraw", store.read()[1]["telemetry"])


if __name__ == "__main__":
    unittest.main()
