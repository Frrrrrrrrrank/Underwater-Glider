"""验证真实压力桥的归零、换算、样本年龄、融合接受时标和压力诊断。"""

from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest

import test_gnss_navigation as gnss_tests


ROOT = Path(__file__).resolve().parents[2]

# 复用 HAL/RTOS 和算法接口桩；只替换两个可观测输入，不复制桥接实现。
STUBS = gnss_tests.HARNESS.split("static GnssSample sample(", 1)[0]
OLD_IMU = """  filter.status = UG_EKF_RUNNING; filter.aligned = 1U;
  filter.horizontal_recovery_ready = 1U;
"""
OLD_DEPTH = """void UgEkf_PushDepth(float d, uint64_t t)
{ (void)d; (void)t; assert(critical_depth == 0U); }
"""
assert STUBS.count(OLD_IMU) == STUBS.count(OLD_DEPTH) == 1
STUBS = STUBS.replace(OLD_IMU, "  /* 对齐状态由测试时序控制，IMU桩不提前结束对齐。 */\n")
STUBS = STUBS.replace(OLD_DEPTH, r"""
static unsigned depth_calls;
static int reject_depth_update;
static float last_depth;
static uint64_t last_depth_us;
void UgEkf_PushDepth(float d, uint64_t t)
{
  assert(critical_depth == 0U && isfinite(d));
  ++depth_calls; last_depth = d; last_depth_us = t;
  if (reject_depth_update) {
    ++filter.reject_depth;
    return;
  }
  filter.depth_m = d;
  ++filter.accept_depth;
}
""")

CASES = r"""
static uint32_t sequence;

static void state(uint8_t status, uint8_t still)
{
  filter.status = status;
  filter.still = still;
  filter.aligned = filter.healthy = filter.finite = filter.valid_for_control =
      (status == UG_EKF_RUNNING);
}

static void begin(uint8_t status, uint64_t start_us)
{
  now_us = start_us;
  EkfBridge_Init();
  state(status, 1U);
}

static void step(uint32_t advance_ms, int fresh_imu)
{
  now_us += (uint64_t)advance_ms * 1000ULL;
  if (fresh_imu)
    EkfBridge_SubmitImu(0,0,0,0,0,9.81f,30,0,0,now_us);
  EkfBridge_Step();
}

static void pressure(float bar, uint32_t age_ms, uint32_t advance_ms, int fresh_imu)
{
  now_us += (uint64_t)advance_ms * 1000ULL;
  g_pressure_sensor_readout.pressure_bar = bar;
  g_pressure_sensor_readout.pressure_valid = 1U;
  g_pressure_sensor_readout.pressure_update_seq = ++sequence;
  g_pressure_sensor_readout.pressure_update_tick = (uint32_t)(now_us / 1000ULL) - age_ms;
  step(0, fresh_imu);
}

static void collect(float bar, unsigned count)
{
  for (unsigned i = 0; i < count; ++i) pressure(bar, 0U, 200U, 1);
}

static void lock_zero(float bar)
{
  collect(bar, 30U);
  state(UG_EKF_RUNNING, 1U);
  step(20U, 1);
  assert(g_ekf_pressure_zero_valid == 1U);
  assert(g_ekf_pressure_zero_sample_count == 30U);
  assert(fabsf(g_ekf_pressure_zero_bar - bar) < 0.00001f);
}

static void request_zero(void)
{
  g_ekf_pressure_zero_request = 1U;
  step(0U, 1);
  assert(g_ekf_pressure_zero_request == 0U);
}

static void expect_delta(float delta_bar)
{
  const float expected = delta_bar * 100000.0f / (1028.0f * 9.81f);
  assert(fabsf(last_depth - expected) < 0.0001f);
  assert(fabsf(g_ekf_depth_meas - expected) < 0.0001f);
}

int main(int argc, char **argv)
{
  assert(argc == 2);
  if (strcmp(argv[1], "absolute") == 0 || strcmp(argv[1], "gauge") == 0) {
    const float base = strcmp(argv[1], "absolute") == 0 ? 1.013f : 0.0f;
    begin(UG_EKF_ALIGNING, 1000000ULL); lock_zero(base);
    const unsigned previous = depth_calls;
    pressure(base + .1f, 120U, 200U, 1);
    assert(depth_calls == previous + 1U); expect_delta(.1f);
    assert(last_depth_us == now_us - 120000ULL);
    StateEstimate saved;
    assert(EkfBridge_CopyState(&saved) != 0U);
    assert(saved.depth_measurement_seq == saved.out.accept_depth);
    assert(saved.depth_measurement_tick_ms == g_pressure_sensor_readout.pressure_update_tick);
    assert(fabsf(saved.out.depth_m - last_depth) < 0.00001f);
  } else if (strcmp(argv[1], "insufficient") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); collect(1.013f, 29U);
    assert(!g_ekf_pressure_zero_valid && depth_calls == 0U);
    state(UG_EKF_RUNNING, 1U); collect(1.013f, 40U);
    assert(!g_ekf_pressure_zero_valid && depth_calls == 0U);
    assert(g_ekf_pressure_status == EKF_PRESSURE_ZERO_REQUIRED);
    request_zero(); collect(1.013f, 29U);
    assert(!g_ekf_pressure_zero_valid && depth_calls == 0U);
    pressure(1.013f, 0U, 200U, 1);
    assert(g_ekf_pressure_zero_valid);
    pressure(1.113f, 0U, 200U, 1); expect_delta(.1f);
  } else if (strcmp(argv[1], "late_sensor") == 0) {
    begin(UG_EKF_RUNNING, 1000000ULL); collect(1.013f, 40U);
    assert(!g_ekf_pressure_zero_valid && depth_calls == 0U);
    assert(g_ekf_pressure_status == EKF_PRESSURE_ZERO_REQUIRED);
    request_zero(); collect(1.013f, 30U);
    assert(g_ekf_pressure_zero_valid);
    pressure(1.113f, 0U, 200U, 1); expect_delta(.1f);
  } else if (strcmp(argv[1], "manual_across_alignment") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); request_zero(); collect(1.013f, 12U);
    state(UG_EKF_RUNNING, 1U); collect(1.013f, 17U);
    assert(!g_ekf_pressure_zero_valid && depth_calls == 0U);
    pressure(1.013f, 0U, 200U, 1);
    assert(g_ekf_pressure_zero_valid);
  } else if (strcmp(argv[1], "duplicates") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); pressure(1.013f, 0U, 200U, 1);
    for (unsigned i = 0; i < 20U; ++i) step(10U, 1);
    assert(g_ekf_pressure_zero_sample_count == 1U && depth_calls == 0U);
    collect(1.013f, 29U); state(UG_EKF_RUNNING, 1U); step(20U, 1);
    assert(g_ekf_pressure_zero_valid);
    pressure(1.113f, 0U, 200U, 1);
    const unsigned accepted = depth_calls;
    for (unsigned i = 0; i < 20U; ++i) step(10U, 1);
    assert(depth_calls == accepted); expect_delta(.1f);
  } else if (strcmp(argv[1], "bad_sample_during_zero") == 0) {
    begin(UG_EKF_RUNNING, 1000000ULL); request_zero(); collect(1.013f, 10U);
    pressure(1.013f, 601U, 200U, 1);
    assert(g_ekf_pressure_zero_sample_count == 0U && !g_ekf_pressure_zero_valid);
    collect(1.013f, 10U); pressure(NAN, 0U, 200U, 1);
    assert(g_ekf_pressure_zero_sample_count == 0U);
    collect(1.013f, 10U); pressure(INFINITY, 0U, 200U, 1);
    assert(g_ekf_pressure_zero_sample_count == 0U);
    collect(1.013f, 10U); g_pressure_sensor_readout.pressure_valid = 0U; step(20U, 1);
    assert(g_ekf_pressure_zero_sample_count == 0U && depth_calls == 0U);
    collect(1.013f, 10U); step(601U, 1);
    assert(g_ekf_pressure_zero_sample_count == 0U && depth_calls == 0U);
    collect(1.013f, 30U); assert(g_ekf_pressure_zero_valid);
  } else if (strcmp(argv[1], "imu_and_motion_during_zero") == 0) {
    begin(UG_EKF_RUNNING, 1000000ULL); request_zero(); collect(1.013f, 10U);
    pressure(1.013f, 0U, 251U, 0);
    assert(g_ekf_pressure_zero_sample_count == 0U && !g_ekf_pressure_zero_valid);
    collect(1.013f, 10U); state(UG_EKF_RUNNING, 0U);
    pressure(1.013f, 0U, 200U, 1);
    assert(g_ekf_pressure_zero_sample_count == 0U && !g_ekf_pressure_zero_valid);
    state(UG_EKF_RUNNING, 1U); collect(1.013f, 29U);
    assert(!g_ekf_pressure_zero_valid && depth_calls == 0U);
    pressure(1.013f, 0U, 200U, 1); assert(g_ekf_pressure_zero_valid);
  } else if (strcmp(argv[1], "rejection_after_zero") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); lock_zero(1.013f);
    const unsigned previous = depth_calls;
    pressure(1.113f, 601U, 1000U, 1);
    assert(depth_calls == previous && g_ekf_pressure_sample_age_ms == 601U);
    assert(g_ekf_pressure_stale_count > 0U);
    assert(g_ekf_pressure_status == EKF_PRESSURE_STALE);
    pressure(NAN, 0U, 200U, 1); pressure(INFINITY, 0U, 200U, 1);
    assert(depth_calls == previous);
    pressure(3.0e38f, 0U, 200U, 1);
    assert(depth_calls == previous && g_ekf_pressure_status == EKF_PRESSURE_INVALID);
    g_pressure_sensor_readout.pressure_valid = 0U; step(20U, 1);
    assert(depth_calls == previous);
    pressure(1.113f, 0U, 251U, 0);
    assert(depth_calls == previous);
    assert(g_ekf_pressure_status == EKF_PRESSURE_WAIT_IMU);
    /* 两个边界值应接受；采样时刻仍用压力自己的旧tick。 */
    pressure(1.113f, 600U, 1000U, 1);
    assert(depth_calls == previous + 1U && last_depth_us == now_us - 600000ULL);
    pressure(1.113f, 0U, 250U, 0);
    assert(depth_calls == previous + 2U); expect_delta(.1f);
    assert(g_ekf_pressure_zero_valid && fabsf(g_ekf_pressure_zero_bar - 1.013f) < .00001f);
  } else if (strcmp(argv[1], "locked_and_recovery") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); lock_zero(1.013f);
    pressure(1.113f, 0U, 200U, 1); expect_delta(.1f);
    const float zero = g_ekf_pressure_zero_bar;
    const unsigned previous = depth_calls;
    state(UG_EKF_RUNNING, 0U);
    step(60000U, 1);
    assert(depth_calls == previous && g_ekf_pressure_zero_valid);
    assert(g_ekf_pressure_zero_bar == zero);
    pressure(1.213f, 0U, 200U, 1);
    assert(depth_calls == previous + 1U); expect_delta(.2f);
    assert(g_ekf_pressure_zero_bar == zero);
    /* EKF重新等待对齐也不能把已经锁定的水面压力换成当前水压。 */
    state(UG_EKF_WAIT_STILL, 0U); pressure(1.213f, 0U, 200U, 1);
    state(UG_EKF_ALIGNING, 1U); collect(1.213f, 30U);
    assert(g_ekf_pressure_zero_valid && g_ekf_pressure_zero_bar == zero);
    assert(depth_calls == previous + 1U);
    state(UG_EKF_RUNNING, 1U); pressure(1.213f, 0U, 200U, 1);
    expect_delta(.2f);
  } else if (strcmp(argv[1], "explicit_rezero") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); lock_zero(1.013f);
    pressure(1.113f, 0U, 200U, 1);
    StateEstimate saved;
    EkfBridge_CopyState(&saved); assert(saved.depth_measurement_seq > 0U);
    const uint32_t previous_accept = saved.depth_measurement_seq;
    const unsigned previous = depth_calls;
    request_zero();
    EkfBridge_CopyState(&saved);
    assert(!g_ekf_pressure_zero_valid && saved.depth_measurement_seq == 0U);
    assert(saved.depth_measurement_tick_ms == 0U);
    assert(g_ekf_pressure_zero_sample_count == 0U);
    collect(1.113f, 29U);
    EkfBridge_CopyState(&saved);
    assert(!g_ekf_pressure_zero_valid && saved.depth_measurement_seq == 0U);
    assert(depth_calls == previous && g_ekf_pressure_status == EKF_PRESSURE_COLLECT_ZERO);
    reject_depth_update = 1;
    pressure(1.113f, 0U, 200U, 1); assert(g_ekf_pressure_zero_valid);
    EkfBridge_CopyState(&saved);
    assert(saved.depth_measurement_seq == 0U && saved.depth_measurement_tick_ms == 0U);
    assert(saved.out.reject_depth == 1U);
    reject_depth_update = 0;
    pressure(1.213f, 0U, 200U, 1); expect_delta(.1f);
    EkfBridge_CopyState(&saved);
    assert(saved.depth_measurement_seq == previous_accept + 1U);
    assert(saved.depth_measurement_tick_ms == g_pressure_sensor_readout.pressure_update_tick);
    assert(g_ekf_pressure_status == EKF_PRESSURE_READY);
  } else if (strcmp(argv[1], "filter_acceptance") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL); lock_zero(1.013f);
    StateEstimate saved;
    reject_depth_update = 1;
    pressure(1.213f, 120U, 200U, 1); expect_delta(.2f);
    assert(EkfBridge_CopyState(&saved) != 0U);
    assert(g_ekf_pressure_push_count == 1U);
    assert(saved.out.accept_depth == 0U && saved.out.reject_depth == 1U);
    assert(saved.depth_measurement_seq == 0U && saved.depth_measurement_tick_ms == 0U);
    reject_depth_update = 0;
    pressure(1.113f, 100U, 200U, 1); expect_delta(.1f);
    assert(EkfBridge_CopyState(&saved) != 0U);
    const uint32_t accepted_tick = g_pressure_sensor_readout.pressure_update_tick;
    assert(saved.depth_measurement_seq == 1U && saved.depth_measurement_tick_ms == accepted_tick);
    assert(saved.out.accept_depth == 1U && saved.out.reject_depth == 1U);
    const float accepted_depth = saved.out.depth_m;
    reject_depth_update = 1;
    pressure(1.213f, 120U, 200U, 1); expect_delta(.2f);
    assert(EkfBridge_CopyState(&saved) != 0U);
    assert(g_ekf_pressure_push_count == 3U);
    assert(saved.out.accept_depth == 1U && saved.out.reject_depth == 2U);
    assert(saved.depth_measurement_seq == 1U && saved.depth_measurement_tick_ms == accepted_tick);
    assert(saved.out.depth_m == accepted_depth);
  } else if (strcmp(argv[1], "diagnostics") == 0) {
    begin(UG_EKF_ALIGNING, 1000000ULL);
    g_pressure_sensor_diag.sensor_type = 3U;
    lock_zero(1.013f);
    pressure(1.113f, 120U, 200U, 1);
    StateEstimate saved;
    assert(EkfBridge_CopyState(&saved) != 0U);
    assert(saved.pressure.sensor_type == 3U && saved.pressure.driver_error == 0U);
    assert(saved.pressure.valid == 1U && saved.pressure.status == EKF_PRESSURE_READY);
    assert(saved.pressure.sample_seq == sequence && saved.pressure.sample_age_ms == 120U);
    assert(saved.pressure.pressure_bar == g_pressure_sensor_readout.pressure_bar);
    assert(saved.pressure.zero_valid == 1U && saved.pressure.zero_samples == 30U);
    assert(saved.pressure.zero_bar == g_ekf_pressure_zero_bar);
    assert(saved.pressure.push_count == 1U);
    assert(saved.pressure.depth_meas_m == last_depth);
    g_pressure_sensor_diag.last_error = 30U;
    g_pressure_sensor_readout.pressure_valid = 0U;
    step(20U, 1);
    assert(EkfBridge_CopyState(&saved) != 0U);
    assert(saved.pressure.sensor_type == 3U && saved.pressure.driver_error == 30U);
    assert(saved.pressure.valid == 0U && saved.pressure.status == EKF_PRESSURE_WAIT_SENSOR);
    assert(saved.pressure.sample_seq == sequence && saved.pressure.sample_age_ms == UINT32_MAX);
    assert(saved.pressure.zero_valid == 1U && saved.pressure.push_count == 1U);
  } else if (strcmp(argv[1], "tick_wrap") == 0) {
    const uint64_t wrap_us = (UINT64_C(1) << 32U) * 1000ULL;
    begin(UG_EKF_ALIGNING, wrap_us - 6500000ULL); lock_zero(1.013f);
    now_us = wrap_us + 100000ULL;
    pressure(1.113f, 300U, 0U, 1);
    expect_delta(.1f);
    assert(last_depth_us == wrap_us - 200000ULL);
    assert(g_ekf_pressure_sample_age_ms == 300U);
    StateEstimate saved;
    EkfBridge_CopyState(&saved);
    assert(saved.depth_measurement_tick_ms == UINT32_MAX - 199U);
    const unsigned previous = depth_calls;
    pressure(1.113f, 601U, 1000U, 1);
    assert(depth_calls == previous);
  } else { assert(0); }
  assert(critical_depth == 0U);
  return 0;
}
"""


class PressureBridgeHostTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("gcc")
        if compiler is None and Path("D:/msys64/mingw64/bin/gcc.exe").is_file():
            compiler = "D:/msys64/mingw64/bin/gcc.exe"
        if compiler is None:
            raise unittest.SkipTest("需要主机 gcc 验证真实压力桥")
        tmp_root = ROOT / ".buildtmp"
        tmp_root.mkdir(exist_ok=True)
        cls.tmp = tempfile.TemporaryDirectory(prefix="pressure_bridge_", dir=tmp_root)
        cls.addClassCleanup(cls.tmp.cleanup)
        work = Path(cls.tmp.name)
        (work / "FreeRTOS.h").write_text("/* 主机不启动调度器。 */\n", encoding="utf-8")
        (work / "task.h").write_text(gnss_tests.TASK_STUB, encoding="utf-8")
        (work / "pressure_sensor_driver.h").write_text(gnss_tests.PRESSURE_STUB, encoding="utf-8")
        (work / "glider_core.h").write_text(
            "#include <stdint.h>\nuint32_t GliderCore_GetGnssRejectedCount(void);\n", encoding="utf-8")
        (work / "harness.c").write_text(STUBS + CASES, encoding="utf-8")
        cls.env = dict(os.environ)
        cls.env["PATH"] = str(Path(compiler).parent) + os.pathsep + cls.env.get("PATH", "")
        cls.env.update(TMP=str(work), TEMP=str(work), TMPDIR=str(work))
        cls.binary = work / ("pressure_bridge.exe" if os.name == "nt" else "pressure_bridge")
        result = subprocess.run(
            [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(work),
             "-I", str(ROOT / "software/Glider-App/common"),
             "-I", str(ROOT / "software/Glider-App/estimation"),
             "-I", str(ROOT / "software/Glider-App/estimation/ug_estimation/include"),
             str(ROOT / "software/Glider-App/estimation/gnss_navigation.c"),
             str(ROOT / "software/Glider-App/estimation/ekf_bridge.c"),
             str(work / "harness.c"), "-lm", "-o", str(cls.binary)],
            capture_output=True, text=True, encoding="utf-8", errors="replace", env=cls.env)
        if result.returncode:
            raise RuntimeError(result.stdout + result.stderr)

    def run_case(self, case):
        result = subprocess.run([str(self.binary), case], capture_output=True, text=True,
                                encoding="utf-8", errors="replace", env=self.env)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_absolute_pressure_surface_reference_and_sample_timestamp(self):
        self.run_case("absolute")

    def test_legacy_gauge_pressure_has_the_same_depth_scale(self):
        self.run_case("gauge")

    def test_fewer_than_thirty_alignment_samples_require_explicit_retry(self):
        self.run_case("insufficient")

    def test_sensor_arriving_after_alignment_requires_explicit_zero(self):
        self.run_case("late_sensor")

    def test_manual_zero_can_continue_after_imu_alignment_completes(self):
        self.run_case("manual_across_alignment")

    def test_repeated_pressure_sequence_neither_collects_nor_fuses_twice(self):
        self.run_case("duplicates")

    def test_bad_or_expired_pressure_restarts_pending_zero_window(self):
        self.run_case("bad_sample_during_zero")

    def test_motion_and_expired_imu_restart_pending_zero_window(self):
        self.run_case("imu_and_motion_during_zero")

    def test_invalid_stale_inputs_are_not_fused_but_age_boundaries_are_accepted(self):
        self.run_case("rejection_after_zero")

    def test_locked_reference_survives_motion_and_pressure_outage(self):
        self.run_case("locked_and_recovery")

    def test_hal_tick_wrap_keeps_age_and_pressure_timestamp_correct(self):
        self.run_case("tick_wrap")

    def test_explicit_rezero_hides_old_depth_sample_until_new_reference_is_ready(self):
        self.run_case("explicit_rezero")

    def test_only_filter_accepted_samples_advance_control_depth_sequence_and_tick(self):
        self.run_case("filter_acceptance")

    def test_pressure_snapshot_reports_sensor_zero_and_driver_error(self):
        self.run_case("diagnostics")


if __name__ == "__main__":
    unittest.main()
