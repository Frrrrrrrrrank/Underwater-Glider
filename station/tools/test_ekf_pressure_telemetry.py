"""水压遥测的协议、终端显示及 CLI/Web 实际 CSV 落盘回归。"""

import csv
from pathlib import Path
import sys
import tempfile
import unittest


STATION_DIR = Path(__file__).resolve().parents[1]
for directory in (STATION_DIR, STATION_DIR / "tools"):
    if str(directory) not in sys.path:
        sys.path.insert(0, str(directory))

import contcp_t
import ekf_logger
import ekf_telemetry as ekf
import mag_cal_push
import monitor
from experiment_recorder import ExperimentRecorder
from groundstation.legacy_telemetry import decode_telemetry_line
from groundstation.session_recorder import SessionRecorder
from test_ekf_baro_telemetry import baro_line
from test_monitor_panel import snapshot


# 按线上顺序独立构造尾部；解析器字段改错顺序时用例应失败。
WIRE_VALUES = {
    "pressure_sensor_type": 3,
    "pressure_driver_error": 0,
    "pressure_bar": "1.11342",
    "pressure_sample_seq": 125,
    "pressure_sample_age_ms": 204,
    "pressure_valid": 1,
    "pressure_zero_bar": "1.01304",
    "pressure_zero_samples": 30,
    "pressure_zero_valid": 1,
    "pressure_status": 3,
    "pressure_push_count": 92,
}


def pressure_line(**changes):
    values = {**WIRE_VALUES, **changes}
    body = baro_line().split("*", 1)[0][1:] + "," + ",".join(map(str, values.values()))
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    return f"${body}*{checksum:02X}"


def csv_rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


class EkfPressureTelemetryTests(unittest.TestCase):
    def test_pressure_suffix_and_calibration_ack_compatibility(self):
        line = pressure_line()
        expected = dict(WIRE_VALUES, pressure_bar=1.11342, pressure_zero_bar=1.01304)
        row = ekf.ekf_parse(line)
        self.assertEqual({name: row[name] for name in expected}, expected)
        for count in (31, 33, 45, 52):
            old_row = ekf.ekf_parse(baro_line(count))
            self.assertTrue(all(old_row[name] is None for name in expected))
        self.assertEqual(mag_cal_push._parse_ugekf_ack(line), (4000000001, 1))
        self.assertEqual(decode_telemetry_line(line).data, row)

    def test_invalid_metadata_and_nonfinite_sample_handling(self):
        for changes in (
            {"pressure_valid": 2}, {"pressure_zero_valid": -1}, {"pressure_status": 8},
            {"pressure_sample_seq": -1}, {"pressure_driver_error": 0x100000000},
            {"pressure_push_count": "2.5"}, {"pressure_bar": "inf"},
            {"pressure_zero_bar": "-inf"},
        ):
            with self.subTest(changes=changes):
                self.assertIsNone(ekf.ekf_parse(pressure_line(**changes)))
        row = ekf.ekf_parse(pressure_line(
            pressure_bar="nan", pressure_zero_bar="nan", pressure_sample_age_ms=0xFFFFFFFF,
            pressure_valid=0, pressure_zero_valid=0, pressure_status=7))
        self.assertIsNone(row["pressure_bar"])
        self.assertIsNone(row["pressure_zero_bar"])
        self.assertEqual(row["pressure_sample_age_ms"], 0xFFFFFFFF)
        self.assertIn("需水面归零 --", ekf.format_ekf_pressure(row))

    def test_monitor_keeps_water_pressure_separate_and_hides_stale_topic(self):
        sample = snapshot()
        topic = sample["telemetry"]["ugekf"]
        topic["data"] = ekf.ekf_parse(baro_line())
        self.assertNotIn("水压：", monitor.render_panel(sample, width=80))
        topic["data"] = ekf.ekf_parse(pressure_line())
        self.assertIn("水压：可更新 1.11342bar 零点=1.01304bar 龄=204ms 投/收/拒=92/0/0",
                      monitor.render_panel(sample, width=80))
        topic["data"] = ekf.ekf_parse(pressure_line(
            pressure_status=4, pressure_sample_age_ms=601, pressure_driver_error=35))
        self.assertIn("水压：压力过期 1.11342bar(历史)", monitor.render_panel(sample, width=80))
        topic["fresh"] = False
        panel = monitor.render_panel(sample, width=80)
        self.assertIn("水压：数据过期", panel)
        self.assertNotIn("1.11342bar", panel)

    def test_csv_paths_record_new_fields_and_leave_missing_samples_blank(self):
        old, new, missing = baro_line(), pressure_line(), pressure_line(
            pressure_status=7, pressure_zero_valid=0, pressure_zero_bar="nan")
        for header, make_row in (
            (contcp_t.EKF_CSV_HEADER, contcp_t.ekf_csv_row),
            (ekf_logger.CSV_HEADER, lambda row: ekf_logger.make_csv_row("now", 1.0, row)),
        ):
            self.assertEqual(header[-11:], list(WIRE_VALUES))
            rows = [dict(zip(header, make_row(ekf.ekf_parse(line)))) for line in (old, new, missing)]
            self.assertEqual(rows[0]["pressure_bar"], "")
            self.assertEqual(rows[1]["pressure_zero_bar"], 1.01304)
            self.assertEqual(rows[2]["pressure_zero_bar"], "")

        buildtmp = STATION_DIR.parent / ".buildtmp"
        buildtmp.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="ekf_pressure_", dir=buildtmp) as temporary:
            root = Path(temporary)
            cli = ExperimentRecorder(root / "cli")
            cli_dir = Path(cli.start(peer="offline"))
            web = SessionRecorder(root / "web")
            web.begin_session("offline", "loopback")
            try:
                for line in (old, new, missing):
                    decoded = decode_telemetry_line(line)
                    self.assertTrue(cli.record({"kind": "rx", "topic": "ugekf",
                                                "row": decoded.data, "raw": line}))
                    web.record(line, decoded)
            finally:
                cli.stop()
                web.end_session("test_done")
                web.stop()
            for path in (cli_dir / "telemetry_ugekf.csv", Path(web.snapshot()["files"]["ugekf"])):
                rows = csv_rows(path)
                self.assertEqual(len(rows), 3)
                self.assertTrue(all(rows[0][name] == "" for name in WIRE_VALUES))
                self.assertEqual({name: rows[1][name] for name in WIRE_VALUES},
                                 {name: str(value) for name, value in WIRE_VALUES.items()})
                self.assertEqual(rows[2]["pressure_zero_bar"], "")
                self.assertEqual(rows[2]["pressure_status"], "7")


if __name__ == "__main__":
    unittest.main()
