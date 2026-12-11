"""IMU 气压原始值的扩展协议、显示质量、CSV 和既有回执兼容。"""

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
from experiment_recorder import ExperimentRecorder
from groundstation.legacy_telemetry import decode_telemetry_line
from groundstation.telemetry_quality import evaluate_telemetry_quality
from test_ekf_position_telemetry import make_line


def baro_line(count=52, **changes):
    values = dict(imu_baro_height=-4.125, imu_baro_temperature=26.75,
                  imu_baro_pressure=101962.727, imu_baro_pressure_contrast=101903.172,
                  imu_baro_seq=127, imu_baro_age_ms=36, imu_baro_valid=1)
    values.update(changes)
    return make_line(count, **values)


class EkfBaroTelemetryTests(unittest.TestCase):
    def test_all_versions_preserve_gps_and_old_ack_indices(self):
        for count in (31, 33, 45, 52):
            for parser in (contcp_t.ekf_parse, ekf_logger.parse_ugekf):
                row = parser(baro_line(count))
                self.assertEqual(row["pN"], 12.25)
                self.assertEqual(row["gps_lat_e7"], None if count < 45 else 227960471)
                self.assertEqual(row["imu_baro_seq"], 127 if count == 52 else None)
                self.assertEqual(row["imu_baro_pressure"], 101962.727 if count == 52 else None)
                self.assertEqual(row["imu_baro_height"], -4.125 if count == 52 else None)
            self.assertEqual(mag_cal_push._parse_ugekf_ack(baro_line(count)),
                             None if count == 31 else (4000000001, 1))

    def test_invalid_extension_length_unsigned_metadata_and_flag_are_rejected(self):
        for count in (46, 51):
            self.assertIsNone(ekf.ekf_parse(baro_line(count)))
        for changes in ({"imu_baro_seq": -1}, {"imu_baro_seq": 4294967296},
                        {"imu_baro_age_ms": -1}, {"imu_baro_valid": 2},
                        {"imu_baro_seq": "127.0"}):
            self.assertIsNone(ekf.ekf_parse(baro_line(**changes)))
        # 序号自然回绕到0仍可为有效样本，不能据此误判未收到。
        self.assertIn("当前", ekf.format_ekf_baro(ekf.ekf_parse(baro_line(imu_baro_seq=0))))

    def test_raw_values_preserve_pressure_reference_and_do_not_invent_units(self):
        row = ekf.ekf_parse(baro_line())
        self.assertEqual(ekf.ekf_baro_invalid_fields(row), {})
        text = ekf.format_ekf_baro(row)
        self.assertEqual(text, "IMU_BARO(pressure=101962.727,pressure_contrast=101903.172,"
                              "temperature=26.750,height=-4.125,原始值,当前,seq=127,age=36ms)")
        self.assertNotIn("Pa", text)
        self.assertEqual(row["imu_baro_pressure_contrast"], 101903.172)

    def test_unavailable_nonfinite_and_unknown_age_are_not_valid_zero_readings(self):
        rows = [ekf.ekf_parse(baro_line(45)),
                ekf.ekf_parse(baro_line(imu_baro_valid=0, imu_baro_pressure=0)),
                ekf.ekf_parse(baro_line(imu_baro_pressure="nan")),
                ekf.ekf_parse(baro_line(imu_baro_pressure_contrast=0)),
                ekf.ekf_parse(baro_line(imu_baro_age_ms=0xFFFFFFFF))]
        for row in rows:
            self.assertTrue(ekf.ekf_baro_invalid_fields(row))
            self.assertIn("IMU_BARO(N/A,", ekf.format_ekf_baro(row))
        self.assertIn("age=N/A", ekf.format_ekf_baro(rows[-1]))

    def test_sample_age_controls_history_independently_of_ekf_freshness(self):
        for age, expected in ((1000, "当前"), (1001, "历史"), (5000, "历史")):
            decoded = decode_telemetry_line(baro_line(imu_baro_age_ms=age))
            self.assertEqual(decoded.topic, "ugekf")
            self.assertIn(expected, ekf.format_ekf_baro(decoded.data))
            _, invalid, _ = evaluate_telemetry_quality("ugekf", decoded.data)
            self.assertNotIn("pN", invalid)
            self.assertNotIn("gps_lat_e7", invalid)
            if age > 1000:
                self.assertEqual(invalid["imu_baro_pressure"], "imu_baro_stale")
            else:
                self.assertNotIn("imu_baro_pressure", invalid)
        row = ekf.ekf_parse(baro_line(imu_baro_valid=0))
        _, invalid, _ = evaluate_telemetry_quality("ugekf", row)
        self.assertEqual(invalid["imu_baro_pressure"], "imu_baro_unavailable")
        self.assertNotIn("roll_deg", invalid)

    def test_cli_and_logger_csv_append_baro_columns_and_leave_old_rows_blank(self):
        for count in (31, 33, 45, 52):
            row = ekf.ekf_parse(baro_line(count))
            for header, values in ((contcp_t.EKF_CSV_HEADER, contcp_t.ekf_csv_row(row)),
                                   (ekf_logger.CSV_HEADER, ekf_logger.make_csv_row("now", 1.0, row))):
                self.assertEqual(len(header), len(values))
                self.assertEqual(len(header), len(set(header)))
                data = dict(zip(header, values))
                self.assertEqual(data["imu_baro_pressure"], 101962.727 if count == 52 else "")
                self.assertEqual(data["imu_baro_age_ms"], 36 if count == 52 else "")

    def test_experiment_csv_keeps_raw_sensor_values_and_validity(self):
        buildtmp = STATION_DIR.parent / ".buildtmp"
        buildtmp.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="ekf_baro_", dir=buildtmp) as temporary:
            recorder = ExperimentRecorder(temporary)
            directory = Path(recorder.start(peer="offline"))
            try:
                for count in (45, 52):
                    line = baro_line(count)
                    self.assertTrue(recorder.record({"kind": "rx", "topic": "ugekf",
                                                     "row": ekf.ekf_parse(line), "raw": line}))
            finally:
                recorder.stop()
            with (directory / "telemetry_ugekf.csv").open(encoding="utf-8-sig", newline="") as stream:
                reader = csv.DictReader(stream)
                self.assertEqual(len(reader.fieldnames), len(set(reader.fieldnames)))
                rows = list(reader)
            self.assertEqual(rows[0]["imu_baro_pressure"], "")
            self.assertEqual(rows[1]["imu_baro_pressure"], "101962.727")
            self.assertEqual(rows[1]["imu_baro_pressure_contrast"], "101903.172")
            self.assertEqual(rows[1]["imu_baro_seq"], "127")
            self.assertEqual(rows[1]["imu_baro_valid"], "1")


if __name__ == "__main__":
    unittest.main()
