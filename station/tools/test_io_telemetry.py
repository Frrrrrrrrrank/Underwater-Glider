"""UART7 诊断报文及真实接收线程到实验 CSV 的回归。"""

import contextlib
import csv
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

STATION = Path(__file__).resolve().parents[1]
if str(STATION) not in sys.path:
    sys.path.insert(0, str(STATION))

import contcp_t as cli
from experiment_recorder import ExperimentRecorder, TELEMETRY_COLUMNS
from io_telemetry import UGIO_FIELDS, ugio_parse


def envelope(body):
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return "$" + body + "*%02X\r\n" % checksum


def frame(**changes):
    row = dict(zip(UGIO_FIELDS, range(len(UGIO_FIELDS))))
    row.update(schema=1, seq=2, t_ms=5000)
    row.update(changes)
    return envelope("UGIO," + ",".join(str(row[name]) for name in UGIO_FIELDS))


class FakeSocket:
    def __init__(self, chunks):
        self.chunks = iter(chunks)
        self.owners = set()

    def recv(self, _size):
        self.owners.add(threading.get_ident())
        return next(self.chunks, b"")

    def settimeout(self, _timeout):
        pass

    def close(self):
        pass


class IoTelemetryTests(unittest.TestCase):
    def test_all_uint32_fields_roundtrip_including_wrap_values(self):
        row = ugio_parse(frame(last_lf_rx_ms=0xFFFFFFFF, last_lf_task_ms=5,
                              last_lf_wait_ms=6, max_lf_wait_ms=6))
        self.assertEqual(list(row), UGIO_FIELDS)
        self.assertEqual(row["last_lf_rx_ms"], 0xFFFFFFFF)
        self.assertEqual(row["last_lf_wait_ms"], 6)
        self.assertEqual(row["ekf_yield_count"], 26)
        self.assertEqual(len(TELEMETRY_COLUMNS), len(set(TELEMETRY_COLUMNS)))

    def test_rejects_damaged_or_partial_frame_without_repair(self):
        valid = frame()
        for bad in (None, valid.encode(), " " + valid, valid + " ", valid[:-3],
                    valid.replace("\r\n", "\r\r\n"), valid.replace(",5000,", ",5001,"),
                    valid.replace("*", "\x00*"), "$UGIO," + "0" * 400):
            with self.subTest(bad=repr(bad)):
                self.assertIsNone(ugio_parse(bad))

    def test_rejects_schema_field_count_and_numeric_boundaries(self):
        body = frame()[1:].split("*")[0]
        invalid = [frame(schema=2), envelope(body + ",0"),
                   envelope(body.rsplit(",", 1)[0])]
        for name in UGIO_FIELDS:
            invalid.extend(frame(**{name: value}) for value in
                           (-1, 0x100000000, "+1", "1.5", "１", "", "00000000000"))
        for wire in invalid:
            with self.subTest(wire=wire):
                self.assertIsNone(ugio_parse(wire))

    def test_fragmented_receive_records_valid_invalid_and_disconnect_tail(self):
        valid = frame(last_gnss_wait_ms=24, rn_request_count=7, rn_reply_count=6)
        invalid = valid.replace(",5000,", ",5001,")
        partial = "$UGIO,1,3"
        conn = FakeSocket([valid[:13].encode(), valid[13:].encode() + invalid.encode(),
                           partial.encode()])
        with tempfile.TemporaryDirectory() as temporary:
            recorder = ExperimentRecorder(Path(temporary))
            recorder.start("test")
            try:
                with patch.multiple(cli, EXPERIMENT_RECORDER=recorder, EXPERIMENT_MANAGED=True,
                                    EXPERIMENT_LAST_ERROR=None, RAW_CAPTURE_REQUESTED=False,
                                    running=True), contextlib.redirect_stdout(io.StringIO()):
                    cli.receive_thread(conn)
            finally:
                recorder.stop()
            state = recorder.snapshot()
            directory = Path(state["directory"])
            with (directory / "telemetry_ugio.csv").open(encoding="utf-8-sig", newline="") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 3)
            self.assertEqual(rows[0]["raw"], valid)
            self.assertEqual(rows[0]["last_gnss_wait_ms"], "24")
            self.assertEqual(rows[0]["rn_request_count"], "7")
            self.assertEqual(rows[0]["rn_reply_count"], "6")
            self.assertEqual(rows[1]["raw"], invalid)
            self.assertEqual(rows[1]["last_gnss_wait_ms"], "")
            self.assertEqual(rows[2]["raw"], partial)
            events = [json.loads(line) for line in (directory / "events.jsonl").read_text("utf-8").splitlines()]
            tail = [event for event in events if event.get("topic") == "ugio"][-1]
            self.assertFalse(tail["complete"])
            self.assertEqual(tail["error"], "truncated_on_disconnect")
            self.assertEqual(state["dropped_records"], 0)
            self.assertTrue(state["complete"])
        self.assertEqual(len(conn.owners), 1)


if __name__ == "__main__":
    unittest.main()
