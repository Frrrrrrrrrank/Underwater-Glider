"""EKF 位置扩展的旧帧兼容、显示有效性及 CSV/标定回执回归。"""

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


def make_line(count=45, **changes):
    values = dict.fromkeys(ekf.EKF_FIELDS, 0)
    values.update(status=4, fl=31, pN=12.25, pE=-4.5, cal_crc=4000000001,
                  cal_valid=1, gps_lat_e7=227960471, gps_lon_e7=1140353719,
                  gps_n=12.345, gps_e=-4.321, gps_origin_id=1,
                  gps_origin_lat_e7=227959356, gps_origin_lon_e7=1140353761,
                  gps_state=1, gps_flags=167, gps_sample_seq=42,
                  gps_rx_age_ms=20, gps_fuse_age_ms=80)
    values.update(changes)
    body = "UGEKF," + ",".join(str(values[name]) for name in ekf.EKF_FIELDS[:count])
    checksum = 0
    for char in body:
        checksum ^= ord(char)
    return "$%s*%02X" % (body, checksum)


class EkfPositionTelemetryTests(unittest.TestCase):
    def test_31_33_45_compatibility_and_coordinate_units(self):
        for count in (31, 33, 45):
            for parser in (contcp_t.ekf_parse, ekf_logger.parse_ugekf):
                with self.subTest(count=count, parser=parser):
                    row = parser(make_line(count))
                    self.assertEqual(row["pN"], 12.25)
                    self.assertEqual(row["pE"], -4.5)
                    self.assertEqual(row["cal_crc"], None if count == 31 else 4000000001)
                    if count == 45:
                        self.assertEqual(row["gps_lat_e7"], 227960471)
                        self.assertEqual(row["gps_lon_e7"], 1140353719)
                        self.assertIs(type(row["gps_lon_e7"]), int)
                        self.assertEqual(row["gps_n"], 12.345)
                        self.assertEqual(row["gps_e"], -4.321)
                    else:
                        self.assertTrue(all(row[name] is None for name in ekf.EKF_GPS_FIELDS))

    def test_bad_frame_length_checksum_and_integer_extension_are_rejected(self):
        for count in (30, 32, 34, 44):
            self.assertIsNone(ekf.ekf_parse(make_line(count)))
        line = make_line()
        self.assertIsNone(ekf.ekf_parse(line[:-2] + ("00" if line[-2:] != "00" else "01")))
        for changes in ({"gps_lat_e7": 900000001}, {"gps_lon_e7": -1800000001},
                        {"gps_rx_age_ms": -1}, {"gps_sample_seq": 4294967296},
                        {"gps_lat_e7": "227960471.0"}):
            self.assertIsNone(ekf.ekf_parse(make_line(**changes)))

    def test_display_fresh_position_preserves_precision_and_north_east(self):
        text = ekf.format_ekf_position(ekf.ekf_parse(make_line()))
        self.assertIn("EKF_XY(N=12.250,E=-4.500 m,辅助)", text)
        self.assertIn("GPS(lat=22.7960471,lon=114.0353719,当前)", text)
        self.assertIn("GPS_XY(N=12.345,E=-4.321 m)", text)
        self.assertIn("origin=1(lat=22.7959356,lon=114.0353761)", text)
        self.assertIn("gps=POSITION_ONLY rx=20ms fuse=80ms", text)

    def test_no_fix_and_no_origin_show_unavailable_but_equator_zero_is_valid(self):
        row = ekf.ekf_parse(make_line(gps_flags=0, gps_state=0, gps_rx_age_ms=0xFFFFFFFF,
                                      gps_fuse_age_ms=0xFFFFFFFF, gps_lat_e7=0, gps_lon_e7=0))
        text = ekf.format_ekf_position(row)
        for expected in ("GPS(N/A)", "GPS_XY(N/A)", "origin=N/A", "EKF_XY(N/A,未锚定)", "rx=N/A fuse=N/A"):
            self.assertIn(expected, text)
        row = ekf.ekf_parse(make_line(gps_flags=32, gps_state=5, gps_lat_e7=0, gps_lon_e7=0))
        text = ekf.format_ekf_position(row)
        self.assertIn("lat=0.0000000,lon=0.0000000,当前", text)
        self.assertIn("GPS_XY(N/A)", text)
        self.assertIn("origin=N/A", text)

    def test_stale_coordinates_remain_visible_as_history_and_ekf_dead_reckoning(self):
        row = ekf.ekf_parse(make_line(gps_flags=163, gps_state=3,
                                      gps_rx_age_ms=61000, gps_fuse_age_ms=62000))
        text = ekf.format_ekf_position(row)
        self.assertIn("GPS(lat=22.7960471,lon=114.0353719,历史)", text)
        self.assertIn("EKF_XY(N=12.250,E=-4.500 m,推算)", text)
        self.assertIn("gps=DR_UNTRUSTED rx=61000ms fuse=62000ms", text)
        self.assertIn("GPS_XY(N=12.345,E=-4.321 m)", text)
        # 首个过期边界也必须标历史，不能等接收线程停止才发现 GPS 变旧。
        self.assertIn(",历史)", ekf.format_ekf_position(ekf.ekf_parse(make_line(gps_rx_age_ms=1501))))

    def test_old_frame_and_nan_do_not_display_fake_gps_zero(self):
        text = ekf.format_ekf_position(ekf.ekf_parse(make_line(31)))
        self.assertIn("GPS(N/A)", text)
        self.assertIn("origin=N/A", text)
        text = ekf.format_ekf_position(ekf.ekf_parse(make_line(gps_n="nan", pN="nan")))
        self.assertIn("GPS_XY(N/A)", text)
        self.assertIn("EKF_XY(N/A,", text)

    def test_urgc_reuses_protocol_and_marks_gps_quality_separately(self):
        decoded = decode_telemetry_line(make_line(gps_flags=0, gps_state=0))
        self.assertEqual(decoded.topic, "ugekf")
        _, invalid, _ = evaluate_telemetry_quality(decoded.topic, decoded.data)
        self.assertEqual(invalid["gps_lat_e7"], "gps_measurement_unavailable")
        self.assertEqual(invalid["pN"], "gps_not_anchored")
        self.assertNotIn("roll_deg", invalid)
        row = ekf.ekf_parse(make_line(gps_rx_age_ms=2000))
        _, invalid, _ = evaluate_telemetry_quality("ugekf", row)
        self.assertEqual(invalid["gps_lat_e7"], "gps_measurement_stale")
        self.assertNotIn("gps_origin_lat_e7", invalid)

    def test_cli_and_independent_logger_csv_keep_extension_and_blank_old_fields(self):
        for count in (31, 33, 45):
            row = ekf.ekf_parse(make_line(count))
            for header, values in (
                (contcp_t.EKF_CSV_HEADER, contcp_t.ekf_csv_row(row)),
                (ekf_logger.CSV_HEADER, ekf_logger.make_csv_row("now", 1.0, row)),
            ):
                self.assertEqual(len(header), len(values))
                data = dict(zip(header, values))
                self.assertEqual(data["pN"], 12.25)
                self.assertEqual(data["gps_lon_e7"], 1140353719 if count == 45 else "")
                self.assertEqual(data["gps_e"], -4.321 if count == 45 else "")

    def test_mag_cal_ack_stays_at_original_indices(self):
        for count in (33, 45):
            self.assertEqual(mag_cal_push._parse_ugekf_ack(make_line(count)), (4000000001, 1))
        self.assertIsNone(mag_cal_push._parse_ugekf_ack(make_line(31)))
        self.assertIsNone(mag_cal_push._parse_ugekf_ack(make_line(cal_valid=2, gps_fuse_age_ms=1)))

    def test_experiment_csv_records_both_positions_and_original_geo_integers(self):
        buildtmp = STATION_DIR.parent / ".buildtmp"
        buildtmp.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="ekf_position_", dir=buildtmp) as temporary:
            recorder = ExperimentRecorder(temporary)
            directory = Path(recorder.start(peer="offline"))
            try:
                for count in (31, 45):
                    line = make_line(count)
                    self.assertTrue(recorder.record({"kind": "rx", "topic": "ugekf",
                                                     "row": ekf.ekf_parse(line), "raw": line}))
            finally:
                recorder.stop()
            with (directory / "telemetry_ugekf.csv").open(encoding="utf-8-sig", newline="") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(rows[0]["gps_lon_e7"], "")
            self.assertEqual(rows[1]["gps_lon_e7"], "1140353719")
            self.assertEqual(rows[1]["gps_e"], "-4.321")
            self.assertEqual(rows[1]["pE"], "-4.5")


if __name__ == "__main__":
    unittest.main()
