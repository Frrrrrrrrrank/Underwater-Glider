"""编译真实 UGEKF 发送函数，交叉验证站端坐标、兼容字段与异步发送。"""

import importlib.util
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

from test_battery_protocol import C_HAL_HEADER, CORE_DIR, SOFTWARE_DIR, extract_function


class EkfFirmwareProtocolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("gcc")
        if compiler is None:
            raise AssertionError("EKF 协议交叉测试需要主机 GCC")
        tmp_root = SOFTWARE_DIR.parent / ".buildtmp"
        tmp_root.mkdir(exist_ok=True)
        cls._tmp = tempfile.TemporaryDirectory(prefix="ekf_protocol_", dir=tmp_root)
        cls.addClassCleanup(cls._tmp.cleanup)
        tmp = Path(cls._tmp.name)
        cls.exe = tmp / ("ekf_protocol.exe" if os.name == "nt" else "ekf_protocol")
        source = (CORE_DIR / "ethernet_uart_driver.c").read_text(encoding="utf-8-sig")
        functions = "\n\n".join(extract_function(source, name) for name in (
            "EthernetUartDriver_SendRaw", "EthernetUartDriver_AppendUint",
            "EthernetUartDriver_AppendFixed", "EthernetUartDriver_AppendPressureBar",
            "EthernetUartDriver_AppendInt32",
            "EthernetUartDriver_SendEkfTelemetry",
        ))
        (tmp / "stm32h7xx_hal.h").write_text(C_HAL_HEADER, encoding="utf-8")
        (tmp / "main.h").write_text('#include "stm32h7xx_hal.h"\n', encoding="utf-8")
        c_path = tmp / "ekf_protocol.c"
        c_path.write_text(C_STUBS + functions + C_SCENARIOS, encoding="utf-8")
        cls.env = {**os.environ, "TMP": str(tmp), "TEMP": str(tmp), "TMPDIR": str(tmp)}
        cls.env["PATH"] = str(Path(compiler).parent) + os.pathsep + os.environ.get("PATH", "")
        includes = [tmp, CORE_DIR, SOFTWARE_DIR / "Glider-App" / "common",
                    SOFTWARE_DIR / "Glider-App" / "estimation",
                    SOFTWARE_DIR / "Glider-App" / "estimation" / "ug_estimation" / "include"]
        args = [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror"]
        for directory in includes:
            args.extend(["-I", str(directory)])
        result = subprocess.run(args + [str(c_path), "-o", str(cls.exe)],
                                capture_output=True, env=cls.env, timeout=120)
        if result.returncode:
            raise AssertionError((result.stdout + result.stderr).decode("utf-8", errors="replace"))
        station_dir = SOFTWARE_DIR.parent / "station"
        sys.path.insert(0, str(station_dir))
        cls.addClassCleanup(sys.path.remove, str(station_dir))
        spec = importlib.util.spec_from_file_location("ekf_protocol_station", station_dir / "ekf_telemetry.py")
        cls.station = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.station)

    def run_scenario(self, scenario):
        result = subprocess.run([str(self.exe), scenario], capture_output=True,
                                env=self.env, timeout=30)
        self.assertEqual(result.returncode, 0,
                         (result.stdout + result.stderr).decode("utf-8", errors="replace"))
        self.frames = result.stdout.splitlines(keepends=True)
        rows = []
        for frame in self.frames:
            self.assertTrue(frame.endswith(b"\r\n"), frame)
            self.assertLess(len(frame), 1024)
            body, suffix = frame[1:].split(b"*", 1)
            checksum = 0
            for byte in body:
                checksum ^= byte
            self.assertEqual(suffix[:2], f"{checksum:02X}".encode("ascii"))
            self.assertEqual(len(body.split(b",")) - 1, 63)
            row = self.station.ekf_parse(frame.decode("ascii"))
            self.assertIsNotNone(row, frame)
            rows.append(row)
        return rows

    def test_actual_frame_preserves_integer_coordinates_and_local_metre_units(self):
        row, = self.run_scenario("normal")
        self.assertEqual((row["gps_lat_e7"], row["gps_lon_e7"]), (227962528, 1140353867))
        self.assertEqual((row["gps_origin_lat_e7"], row["gps_origin_lon_e7"]), (227962500, 1140353800))
        self.assertEqual((row["pN"], row["pE"], row["gps_n"], row["gps_e"]),
                         (1.125, -2.25, 1.25, -2.5))
        self.assertEqual((row["gps_origin_id"], row["gps_sample_seq"], row["gps_state"],
                          row["gps_flags"], row["gps_rx_age_ms"], row["gps_fuse_age_ms"]),
                         (1, 7, 2, 167, 120, 50))
        self.assertEqual(self.station.ekf_gps_invalid_fields(row), {})
        text = self.station.format_ekf_position(row)
        self.assertIn("lat=22.7962528,lon=114.0353867", text)
        self.assertIn("EKF_XY(N=1.125,E=-2.250 m", text)
        self.assertIn("GPS_XY(N=1.250,E=-2.500 m", text)

    def test_old_payload_and_calibration_ack_stay_at_original_positions(self):
        row, = self.run_scenario("normal")
        values = self.frames[0].split(b"*", 1)[0][1:].split(b",")
        self.assertEqual(values[32:34], [b"305419896", b"1"])
        self.assertEqual((row["cal_crc"], row["cal_valid"]), (0x12345678, 1))
        for width in (31, 33, 45, 52):
            body = b",".join(values[:width + 1])
            checksum = 0
            for byte in body:
                checksum ^= byte
            old = self.station.ekf_parse("$" + body.decode("ascii") + f"*{checksum:02X}\r\n")
            self.assertEqual((old["pN"], old["pE"]), (row["pN"], row["pE"]))
            self.assertEqual(old["gps_lat_e7"], row["gps_lat_e7"] if width >= 45 else None)
            self.assertEqual(old["imu_baro_pressure"], row["imu_baro_pressure"] if width == 52 else None)
            self.assertIsNone(old["pressure_bar"])
            self.assertEqual(old["cal_crc"], None if width == 31 else 0x12345678)

    def test_unknown_and_stale_positions_are_not_displayed_as_current_fix(self):
        unknown, stale = self.run_scenario("quality")
        self.assertEqual((unknown["gps_rx_age_ms"], unknown["gps_fuse_age_ms"]), (0xFFFFFFFF,) * 2)
        self.assertIn("GPS(N/A)", self.station.format_ekf_position(unknown))
        self.assertIn("GPS_XY(N/A)", self.station.format_ekf_position(unknown))
        self.assertIn("origin=N/A", self.station.format_ekf_position(unknown))
        self.assertIn("历史", self.station.format_ekf_position(stale))
        self.assertIn("推算", self.station.format_ekf_position(stale))
        self.assertEqual(stale["gps_lat_e7"], 227962528)

    def test_signed_boundaries_and_long_frame_fit_the_transmit_buffer(self):
        row, = self.run_scenario("maximum")
        self.assertEqual((row["gps_lat_e7"], row["gps_lon_e7"],
                          row["gps_origin_lat_e7"], row["gps_origin_lon_e7"]),
                         (-900000000, -1800000000, 900000000, 1800000000))
        self.assertEqual((row["gps_n"], row["gps_e"]), (-1000000.0, 1000000.0))
        self.assertEqual((row["seq"], row["t_ms"], row["gps_origin_id"], row["gps_sample_seq"]),
                         (0xFFFFFFFF,) * 4)
        self.assertEqual((row["pressure_sensor_type"], row["pressure_driver_error"],
                          row["pressure_sample_seq"], row["pressure_sample_age_ms"],
                          row["pressure_zero_samples"], row["pressure_push_count"]), (0xFFFFFFFF,) * 6)
        self.assertEqual((row["pressure_bar"], row["pressure_zero_bar"]), (10000.0, -10000.0))
        self.assertGreater(len(self.frames[0]), 600)

    def test_nonfinite_and_out_of_range_measurements_revoke_validity(self):
        rows = self.run_scenario("invalid")
        self.assertEqual(len(rows), 4)
        for row, key in zip(rows, ("gps_n", "gps_e", "gps_n", "gps_e")):
            self.assertTrue(math.isnan(row[key]))
            self.assertFalse(row["gps_flags"] & 32)
            self.assertIn(key, self.station.ekf_gps_invalid_fields(row))
            self.assertIn("GPS_XY(N/A)", self.station.format_ekf_position(row))

    def test_busy_does_not_overwrite_inflight_frame_and_failure_does_not_count_success(self):
        rows = self.run_scenario("errors")
        self.assertEqual(len(rows), 2)
        self.assertEqual([row["gps_n"] for row in rows], [1.25, 3.75])

    def test_barometer_raw_values_and_age_survive_actual_wire_format(self):
        row, = self.run_scenario("normal")
        self.assertEqual((row["imu_baro_height"], row["imu_baro_temperature"]), (-1.25, 26.5))
        self.assertEqual((row["imu_baro_pressure"], row["imu_baro_pressure_contrast"]),
                         (101962.727, 101903.172))
        self.assertEqual((row["imu_baro_seq"], row["imu_baro_age_ms"], row["imu_baro_valid"]),
                         (123, 40, 1))
        text = self.station.format_ekf_baro(row)
        self.assertIn("101962.727", text)
        self.assertIn("101903.172", text)
        self.assertIn("当前", text)

    def test_barometer_missing_stale_and_wrapped_clock_have_distinct_metadata(self):
        unknown, stale, wrapped = self.run_scenario("baro_age")
        self.assertEqual((unknown["imu_baro_seq"], unknown["imu_baro_age_ms"],
                          unknown["imu_baro_valid"]), (0, 0xFFFFFFFF, 0))
        self.assertTrue(all(math.isnan(unknown[name]) for name in (
            "imu_baro_height", "imu_baro_temperature", "imu_baro_pressure", "imu_baro_pressure_contrast")))
        self.assertEqual((stale["imu_baro_seq"], stale["imu_baro_age_ms"], stale["imu_baro_valid"]),
                         (123, 5000, 1))
        self.assertEqual(stale["imu_baro_pressure"], 101962.727)
        self.assertEqual(wrapped["imu_baro_age_ms"], 40)
        self.assertIn("N/A", self.station.format_ekf_baro(unknown))
        self.assertIn("历史", self.station.format_ekf_baro(stale))

    def test_barometer_invalid_values_cannot_be_transmitted_as_valid_data(self):
        rows = self.run_scenario("baro_invalid")
        self.assertEqual(len(rows), 6)
        for row in rows:
            self.assertEqual(row["imu_baro_valid"], 0)
            self.assertEqual(row["imu_baro_seq"], 123)
            self.assertIn("N/A", self.station.format_ekf_baro(row))
        for row, name in zip(rows[:4], ("imu_baro_height", "imu_baro_temperature",
                                        "imu_baro_pressure", "imu_baro_pressure_contrast")):
            self.assertTrue(math.isnan(row[name]))
        self.assertEqual(rows[4]["imu_baro_pressure"], 0.0)
        self.assertEqual(rows[5]["imu_baro_pressure_contrast"], -1.0)

    def test_water_pressure_tail_contains_driver_zero_and_fusion_diagnostics(self):
        row, = self.run_scenario("normal")
        expected = {
            "pressure_sensor_type": 3, "pressure_driver_error": 0,
            "pressure_bar": 1.12346, "pressure_sample_seq": 59,
            "pressure_sample_age_ms": 201, "pressure_valid": 1,
            "pressure_zero_bar": 1.01235, "pressure_zero_samples": 30,
            "pressure_zero_valid": 1, "pressure_status": 3, "pressure_push_count": 22,
            "dmeas": 0.125, "accD": 20, "rejD": 2,
        }
        self.assertEqual({name: row[name] for name in expected}, expected)
        values = self.frames[0].split(b"*", 1)[0].split(b",")
        self.assertEqual(values[-11:], [b"3", b"0", b"1.12346", b"59", b"201", b"1",
                                       b"1.01235", b"30", b"1", b"3", b"22"])

    def test_water_pressure_tail_preserves_flags_and_masks_unusable_values(self):
        missing, nonfinite, too_large = self.run_scenario("pressure_invalid")
        self.assertEqual((missing["pressure_valid"], missing["pressure_zero_valid"],
                          missing["pressure_status"], missing["pressure_driver_error"],
                          missing["pressure_sample_age_ms"]), (0, 0, 0, 30, 0xFFFFFFFF))
        for row in (nonfinite, too_large):
            self.assertEqual((row["pressure_valid"], row["pressure_zero_valid"]), (1, 1))
        for frame in self.frames:
            values = frame.split(b"*", 1)[0].split(b",")
            self.assertEqual([values[-9], values[-5]], [b"nan", b"nan"])


C_STUBS = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "ethernet_uart_driver.h"
#include "ekf_bridge.h"
#include "imu_core.h"

/* 断言失败直接退出，避免 Windows CRT 弹窗中断自动回归。 */
#undef assert
#define assert(condition) do { if (!(condition)) { \
  fprintf(stderr, "assertion failed: %s at %s:%d\n", #condition, __FILE__, __LINE__); \
  exit(1); \
} } while (0)

/* 只替换 HAL 和快照来源，生产发送/格式化函数及结构体原样编译。 */
volatile EthernetUartState g_ethernet_uart_state;
volatile uint32_t g_ekf_telem_tx_count;
volatile float g_ekf_imu_hz = 25.0f;
volatile uint32_t g_ekf_mag_cal_crc = 0x12345678U;
volatile uint8_t g_ekf_mag_cal_valid = 1U;
static UART_HandleTypeDef fake_uart;
static UART_HandleTypeDef *s_uart = &fake_uart;
static uint8_t s_tx_busy;
static unsigned copies, baro_copies, tx_attempts;
static uint32_t fake_tick = 10000U;
static HAL_StatusTypeDef fake_tx_status = HAL_OK;
static const uint8_t *inflight;
static uint16_t inflight_len;
static StateEstimate fake_state;
static IMU_BaroSnapshot fake_baro;

static uint32_t HAL_GetTick(void) { return fake_tick; }
uint32_t EkfBridge_CopyState(StateEstimate *out)
{
  ++copies;
  *out = fake_state;
  return fake_state.update_seq;
}
uint32_t IMU_Core_CopyBaroSnapshot(IMU_BaroSnapshot *out)
{
  ++baro_copies;
  *out = fake_baro;
  return fake_baro.received;
}
static HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart,
                                              const uint8_t *data, uint16_t size)
{
  assert(uart == &fake_uart && size < 1024U);
  assert(size > 4U && data[size - 2U] == '\r' && data[size - 1U] == '\n');
  ++tx_attempts;
  if (fake_tx_status == HAL_OK)
  {
    inflight = data;
    inflight_len = size;
    assert(fwrite(data, 1U, size, stdout) == size);
  }
  return fake_tx_status;
}
"""

C_SCENARIOS = r"""
static void defaults(void)
{
  memset(&fake_state, 0, sizeof(fake_state));
  fake_state.update_seq = 42U;
  fake_state.out.pN = 1.125f;
  fake_state.out.pE = -2.25f;
  fake_state.out.status = 4;
  fake_state.out.healthy = fake_state.out.finite = fake_state.out.aligned = 1;
  fake_state.out.dt_last = 0.04f;
  fake_state.out.accept_depth = 20U;
  fake_state.out.reject_depth = 2U;
  fake_state.gnss = (GnssNavDiagnostics) {
    .state = GNSS_NAV_TRACKING, .flags = 167U, .origin_id = 1U,
    .sample_seq = 7U, .rx_age_ms = 120U, .fuse_age_ms = 50U,
    .lat_e7 = 227962528, .lon_e7 = 1140353867,
    .origin_lat_e7 = 227962500, .origin_lon_e7 = 1140353800,
    .meas_n = 1.25f, .meas_e = -2.5f,
  };
  fake_state.pressure = (PressureDepthDiagnostics) {
    .sensor_type = 3U, .driver_error = 0U, .pressure_bar = 1.123456f,
    .sample_seq = 59U, .sample_age_ms = 201U, .valid = 1U,
    .zero_bar = 1.0123456f, .zero_samples = 30U, .zero_valid = 1U,
    .status = 3U, .push_count = 22U, .depth_meas_m = 0.125f,
  };
  fake_baro = (IMU_BaroSnapshot) {
    .height = -1.25f, .temperature = 26.5f,
    .pressure = 101962.727f, .pressure_contrast = 101903.172f,
    .update_seq = 123U, .update_tick_ms = 9960U, .received = 1U,
  };
}
static void send_ok(void)
{
  unsigned before = g_ekf_telem_tx_count;
  s_tx_busy = 0U;
  EthernetUartDriver_SendEkfTelemetry();
  assert(g_ekf_telem_tx_count == before + 1U);
}
static void maximum(void)
{
  char text[16] = {0};
  int n = EthernetUartDriver_AppendInt32(text, INT32_MIN);
  assert(n == 11 && strcmp(text, "-2147483648") == 0);
  memset(text, 0, sizeof(text));
  n = EthernetUartDriver_AppendInt32(text, INT32_MAX);
  assert(n == 10 && strcmp(text, "2147483647") == 0);
  fake_state.update_seq = fake_tick = UINT32_MAX;
  fake_state.out.status = UINT8_MAX;
  fake_state.out.roll = fake_state.out.pitch = fake_state.out.yaw = -1000000.0f;
  fake_state.out.pN = fake_state.out.pE = fake_state.out.depth_m = -1000000.0f;
  fake_state.out.vN = fake_state.out.vE = fake_state.out.vD = -1000000.0f;
  for (int i = 0; i < 3; ++i) fake_state.out.b_g[i] = fake_state.out.b_a[i] = -40000.0f;
  fake_state.out.P_trace_pos = fake_state.out.P_trace_vel = fake_state.out.P_trace_att = -1000000.0f;
  fake_state.out.nis_depth = fake_state.out.t_last = -1000000.0f;
  fake_state.out.dt_last = -400000.0f;
  fake_state.out.accept_depth = fake_state.out.reject_depth = UINT32_MAX;
  fake_state.out.depth_reject_streak = fake_state.out.depth_reset_count = UINT32_MAX;
  fake_state.pressure.depth_meas_m = g_ekf_imu_hz = -1000000.0f;
  g_ekf_mag_cal_crc = UINT32_MAX;
  fake_state.gnss.lat_e7 = -900000000;
  fake_state.gnss.lon_e7 = -1800000000;
  fake_state.gnss.origin_lat_e7 = 900000000;
  fake_state.gnss.origin_lon_e7 = 1800000000;
  fake_state.gnss.meas_n = -1000000.0f;
  fake_state.gnss.meas_e = 1000000.0f;
  fake_state.gnss.origin_id = fake_state.gnss.sample_seq = UINT32_MAX;
  fake_state.gnss.state = fake_state.gnss.flags = UINT32_MAX;
  fake_state.gnss.rx_age_ms = fake_state.gnss.fuse_age_ms = UINT32_MAX;
  fake_baro.height = fake_baro.temperature = -1000000.0f;
  fake_baro.pressure = fake_baro.pressure_contrast = 1000000.0f;
  fake_baro.update_seq = UINT32_MAX;
  fake_baro.update_tick_ms = 0U;
  fake_state.pressure.sensor_type = fake_state.pressure.driver_error = UINT32_MAX;
  fake_state.pressure.sample_seq = fake_state.pressure.sample_age_ms = UINT32_MAX;
  fake_state.pressure.zero_samples = fake_state.pressure.push_count = UINT32_MAX;
  fake_state.pressure.pressure_bar = 10000.0f;
  fake_state.pressure.zero_bar = -10000.0f;
  fake_state.pressure.status = 7U;
  send_ok();
}
static void errors(void)
{
  char saved[1024];
  send_ok();
  memcpy(saved, inflight, inflight_len);
  unsigned old_copies = copies;
  unsigned old_baro_copies = baro_copies;
  fake_state.gnss.meas_n = 3.75f;
  EthernetUartDriver_SendEkfTelemetry();
  assert(copies == old_copies && tx_attempts == 1U);
  assert(baro_copies == old_baro_copies);
  assert(memcmp(saved, inflight, inflight_len) == 0);
  assert(g_ethernet_uart_diag.tx_busy_count == 1U);
  s_tx_busy = 0U;
  s_uart = NULL;
  EthernetUartDriver_SendEkfTelemetry();
  assert(copies == old_copies && tx_attempts == 1U);
  assert(baro_copies == old_baro_copies);
  s_uart = &fake_uart;
  fake_tx_status = HAL_ERROR;
  EthernetUartDriver_SendEkfTelemetry();
  assert(g_ekf_telem_tx_count == 1U && s_tx_busy == 0U);
  assert(g_ethernet_uart_diag.tx_fail_count == 1U);
  fake_tx_status = HAL_OK;
  send_ok();
  assert(g_ekf_telem_tx_count == 2U && tx_attempts == 3U);
}
int main(int argc, char **argv)
{
#ifdef _WIN32
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  assert(argc == 2);
  defaults();
  if (strcmp(argv[1], "normal") == 0) send_ok();
  else if (strcmp(argv[1], "quality") == 0)
  {
    fake_state.gnss.flags = 0U;
    fake_state.gnss.state = GNSS_NAV_WAIT_FIX;
    fake_state.gnss.rx_age_ms = fake_state.gnss.fuse_age_ms = UINT32_MAX;
    send_ok();
    defaults();
    fake_state.gnss.flags &= ~GNSS_FLAG_AIDING_VALID;
    fake_state.gnss.state = GNSS_NAV_DR_UNTRUSTED;
    fake_state.gnss.rx_age_ms = fake_state.gnss.fuse_age_ms = 77000U;
    send_ok();
  }
  else if (strcmp(argv[1], "maximum") == 0) maximum();
  else if (strcmp(argv[1], "invalid") == 0)
  {
    fake_state.gnss.meas_n = NAN; send_ok();
    defaults(); fake_state.gnss.meas_e = INFINITY; send_ok();
    defaults(); fake_state.gnss.meas_n = 1000001.0f; send_ok();
    defaults(); fake_state.gnss.meas_e = -1000001.0f; send_ok();
  }
  else if (strcmp(argv[1], "errors") == 0) errors();
  else if (strcmp(argv[1], "baro_age") == 0)
  {
    memset(&fake_baro, 0, sizeof(fake_baro)); send_ok();
    defaults(); fake_baro.update_tick_ms = fake_tick - 5000U; send_ok();
    defaults(); fake_tick = 20U; fake_baro.update_tick_ms = UINT32_MAX - 19U; send_ok();
  }
  else if (strcmp(argv[1], "baro_invalid") == 0)
  {
    fake_baro.height = NAN; send_ok();
    defaults(); fake_baro.temperature = INFINITY; send_ok();
    defaults(); fake_baro.pressure = 1000001.0f; send_ok();
    defaults(); fake_baro.pressure_contrast = -1000001.0f; send_ok();
    defaults(); fake_baro.pressure = 0.0f; send_ok();
    defaults(); fake_baro.pressure_contrast = -1.0f; send_ok();
  }
  else if (strcmp(argv[1], "pressure_invalid") == 0)
  {
    fake_state.pressure.valid = fake_state.pressure.zero_valid = 0U;
    fake_state.pressure.status = 0U;
    fake_state.pressure.driver_error = 30U;
    fake_state.pressure.sample_age_ms = UINT32_MAX;
    send_ok();
    defaults();
    fake_state.pressure.pressure_bar = NAN;
    fake_state.pressure.zero_bar = INFINITY;
    send_ok();
    defaults();
    fake_state.pressure.pressure_bar = 10001.0f;
    fake_state.pressure.zero_bar = -10001.0f;
    send_ok();
  }
  else return 2;
  return 0;
}
"""


if __name__ == "__main__":
    unittest.main()
