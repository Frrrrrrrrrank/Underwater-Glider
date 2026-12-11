"""GPS/EKF离线比较的去重、时钟、原点和传感器有效性回归。"""

import csv
import json
import math
from pathlib import Path
import tempfile
import unittest

import pandas as pd

import analyze_gps_ekf as analysis


ROOT = Path(__file__).resolve().parents[2]


def ekf_row(seq=1, sample_seq=1, t_ms=1200, **changes):
    """一条有GPS与气压的有效快照，位置允许合法零值。"""
    row = dict(
        boot_id=0, seq=seq, t_ms=t_ms, event_id=seq,
        host_iso="2026-11-28T10:19:45+08:00", status=4, fl=2,
        pN=12.0, pE=-3.0, depth=0.0, roll_deg=0.0, pitch_deg=0.0,
        yaw_deg=0.0, imuhz=25.0, gps_flags=167, gps_state=2,
        gps_sample_seq=sample_seq, gps_rx_age_ms=200,
        gps_fuse_age_ms=200, gps_origin_id=1,
        gps_origin_lat_e7=220000000, gps_origin_lon_e7=1140000000,
        gps_lat_e7=220000010, gps_lon_e7=1140000010,
        gps_n=10.0, gps_e=-4.0,
        imu_baro_seq=1, imu_baro_age_ms=20, imu_baro_valid=1,
        imu_baro_pressure=101000.0, imu_baro_pressure_contrast=100900.0,
        imu_baro_temperature=0.0, imu_baro_height=0.0,
    )
    row.update(changes)
    return row


def gps_row(seq=1, sample_seq=1, t_ms=1400, **changes):
    row = dict(
        boot_id=0, seq=seq, sample_seq=sample_seq, t_ms=t_ms,
        event_id=seq, host_iso="2026-11-28T10:19:45+08:00", schema=2,
        flags=167, state=2, reason=0, origin_id=1,
        origin_lat_e7=220000000, origin_lon_e7=1140000000,
        lat_e7=220000010, lon_e7=1140000010,
        utc_date=20261128, utc_ms=8000000 + sample_seq * 2000,
        rx_age_ms=400, fuse_age_ms=400,
        meas_n_mm=10000, meas_e_mm=-4000,
        est_n_mm=12500, est_e_mm=-3500,
        innov_n_mm=500, innov_e_mm=600, nis_milli=123,
        accept_count=seq, reject_count=0, reset_count=0,
        reset_age_ms=4294967295, recovery_reason=0,
        reset_valid_mask=0,
        reset_before_n_mm=0, reset_before_e_mm=0,
        reset_after_n_mm=0, reset_after_e_mm=0,
    )
    row.update(changes)
    return row


def prepared(*rows):
    return analysis.prepare_ekf(pd.DataFrame(rows))


class RecordedTopicTests(unittest.TestCase):
    def test_duplicate_rows_and_bad_json_do_not_create_samples_or_boots(self):
        # 真正的板时回退产生新段；相同遥测重发不会产生新段或新数据。
        records = [ekf_row(t_ms=1000), ekf_row(seq=2, t_ms=1100),
                   ekf_row(seq=2, t_ms=1100), None,
                   ekf_row(seq=1, t_ms=100), ekf_row(seq=2, t_ms=200)]
        temporary = ROOT / ".buildtmp"
        temporary.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="gps_analysis_test_", dir=temporary) as name:
            path = Path(name) / "telemetry_ugekf.csv"
            with path.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=["event_id", "t_ns", "host_iso", "row_json", "raw"])
                writer.writeheader()
                for index, record in enumerate(records):
                    writer.writerow(dict(event_id=index + 1, t_ns=1000000 * index,
                                         host_iso="2026-11-28T10:19:45+08:00",
                                         row_json=json.dumps(record), raw=""))
                writer.writerow(dict(event_id=10, t_ns=10000000, host_iso="", row_json="{bad", raw=""))
            frame, audit = analysis.read_topic(path)
        self.assertEqual(frame.t_ms.tolist(), [1000, 1100, 100, 200])
        self.assertEqual(frame.boot_id.tolist(), [0, 0, 1, 1])
        self.assertIsInstance(audit, dict)


class EkfGpsComparisonTests(unittest.TestCase):
    def test_pair_uses_same_snapshot_instead_of_later_diagnostic_estimate(self):
        ekf = prepared(ekf_row(), ekf_row(seq=2, t_ms=1300, pN=99.0))
        epochs = analysis.build_epochs(pd.DataFrame([gps_row(est_n_mm=500000)]), ekf)
        self.assertEqual(len(epochs), 1)
        sample = epochs.iloc[0]
        self.assertTrue(sample.gps_valid)
        self.assertAlmostEqual(sample.ekf_n, 12.0)
        self.assertAlmostEqual(sample.delta_n, 2.0)
        self.assertAlmostEqual(sample.delta_e, 1.0)
        self.assertAlmostEqual(sample.delta_h_m, math.sqrt(5))
        self.assertAlmostEqual(sample.sample_elapsed_s, 1.0)
        self.assertAlmostEqual(sample.pair_age_ms, 200.0)

    def test_cached_measurement_and_repeated_utc_do_not_add_epochs(self):
        rows = [gps_row(), gps_row(seq=2, t_ms=1500, rx_age_ms=500),
                gps_row(seq=3, sample_seq=2, t_ms=1600, utc_ms=8002000)]
        ekf = prepared(ekf_row(), ekf_row(seq=2, sample_seq=2, t_ms=1500))
        epochs = analysis.build_epochs(pd.DataFrame(rows), ekf)
        self.assertEqual(len(epochs), 2)
        self.assertEqual(epochs.epoch_new.tolist(), [True, False])

    def test_no_fix_does_not_reuse_cached_position_as_new_fix(self):
        rows = [gps_row(), gps_row(seq=2, sample_seq=2, t_ms=3400,
                                  flags=135, reason=12, rx_age_ms=2400)]
        ekf = prepared(ekf_row(), ekf_row(seq=2, sample_seq=2, t_ms=3200,
                                        gps_flags=135, gps_rx_age_ms=2200))
        epochs = analysis.build_epochs(pd.DataFrame(rows), ekf)
        self.assertEqual(epochs.gps_valid.tolist(), [True, False])
        self.assertTrue(pd.isna(epochs.iloc[1].delta_h_m))
        # NO_FIX不会刷新固件last_rx_us，所以不能用它的rx_age伪造接收时刻。
        self.assertTrue(pd.isna(epochs.iloc[1].sample_elapsed_s))

    def test_pair_never_crosses_origin_or_boot_and_does_not_use_stale_fix(self):
        for changes in ({"gps_origin_id": 2}, {"boot_id": 1},
                        {"gps_rx_age_ms": 1501}, {"gps_flags": 135}, {"fl": 0}):
            with self.subTest(changes=changes):
                epochs = analysis.build_epochs(pd.DataFrame([gps_row()]), prepared(ekf_row(**changes)))
                self.assertTrue(pd.isna(epochs.iloc[0].delta_h_m))

    def test_missing_candidate_flags_do_not_block_a_later_valid_snapshot(self):
        # 缺值让pandas整列升为float，不能int(NaN)，也不能拒绝后续合法整数标志。
        ekf = prepared(ekf_row(gps_flags=None),
                       ekf_row(seq=2, t_ms=1300, pN=13.0))
        epochs = analysis.build_epochs(pd.DataFrame([gps_row()]), ekf)
        self.assertTrue(epochs.iloc[0].gps_valid)
        self.assertAlmostEqual(epochs.iloc[0].ekf_n, 13.0)
        self.assertAlmostEqual(epochs.iloc[0].delta_n, 3.0)

    def test_nullable_protocol_fields_do_not_invalidate_subsequent_integer_values(self):
        for changes in ({"flags": None}, {"lat_e7": None}, {"lon_e7": None}):
            with self.subTest(changes=changes):
                gps = pd.DataFrame([gps_row(**changes),
                                    gps_row(seq=2, sample_seq=2, t_ms=3400)])
                ekf = prepared(ekf_row(), ekf_row(seq=2, sample_seq=2, t_ms=3200))
                epochs = analysis.build_epochs(gps, ekf)
                self.assertFalse(epochs.iloc[0].gps_valid)
                self.assertTrue(epochs.iloc[1].gps_valid)
                self.assertAlmostEqual(epochs.iloc[1].delta_h_m, math.sqrt(5))

    def test_zero_coordinates_are_valid_and_breaks_do_not_connect_across_origins(self):
        rows = [ekf_row(pN=0.0, pE=0.0, gps_n=0.0, gps_e=0.0,
                        gps_lat_e7=0, gps_lon_e7=0),
                ekf_row(seq=2, t_ms=1300, gps_origin_id=2),
                ekf_row(seq=3, t_ms=1400, boot_id=1)]
        ekf = prepared(*rows)
        self.assertTrue(bool(ekf.iloc[0].horizontal_valid))
        self.assertFalse(bool(ekf.iloc[1].connect))
        self.assertFalse(bool(ekf.iloc[2].connect))

    def test_invalid_or_old_baro_is_not_counted_as_a_fresh_measurement(self):
        rows = [ekf_row(), ekf_row(seq=2, t_ms=1300),
                ekf_row(seq=3, t_ms=1400, imu_baro_seq=2, imu_baro_valid=0),
                ekf_row(seq=4, t_ms=1500, imu_baro_seq=3, imu_baro_age_ms=1001),
                ekf_row(seq=5, t_ms=1600, imu_baro_seq=4, imu_baro_pressure=0.0),
                ekf_row(seq=6, t_ms=1700, imu_baro_seq=5, imu_baro_height=float("nan")),
                ekf_row(seq=7, t_ms=1800, imu_baro_seq=6, imu_baro_age_ms=4294967295),
                ekf_row(seq=8, t_ms=1900, imu_baro_seq=7, imu_baro_temperature=0.0,
                        imu_baro_height=0.0)]
        ekf = prepared(*rows)
        self.assertEqual((ekf.baro_new & ekf.baro_usable).tolist(),
                         [True, False, False, False, False, False, False, True])

    def test_recovery_invalid_mask_does_not_create_a_zero_length_valid_arrow(self):
        rows = [gps_row(reset_count=1, recovery_reason=1, reset_age_ms=100,
                        reset_valid_mask=0x33, reset_before_n_mm=10000,
                        reset_before_e_mm=20000, reset_after_n_mm=0, reset_after_e_mm=0),
                gps_row(seq=2, t_ms=2000, reset_count=1, reset_age_ms=700,
                        recovery_reason=1, reset_valid_mask=0x33),
                gps_row(seq=3, t_ms=3000, reset_count=2, reset_age_ms=100,
                        recovery_reason=2, reset_valid_mask=0x03)]
        for row in rows:
            row["flags"] |= 1024
        recoveries = analysis.build_recoveries(pd.DataFrame(rows))
        self.assertEqual(len(recoveries), 2)
        self.assertAlmostEqual(recoveries.iloc[0].correction_m, math.sqrt(500))
        self.assertTrue(pd.isna(recoveries.iloc[1].correction_m))


if __name__ == "__main__":
    unittest.main()
