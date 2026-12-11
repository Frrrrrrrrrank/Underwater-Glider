"""执行真实 IMU 气压解析/读取函数，验证消费标志与遥测快照互不干扰。"""

import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

from test_battery_protocol import C_HAL_HEADER, CORE_DIR, SOFTWARE_DIR, extract_function


class ImuBarometerSnapshotTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("gcc")
        if compiler is None:
            raise AssertionError("IMU 气压快照测试需要主机 GCC")
        root = SOFTWARE_DIR.parent / ".buildtmp"
        root.mkdir(exist_ok=True)
        cls._tmp = tempfile.TemporaryDirectory(prefix="imu_baro_", dir=root)
        cls.addClassCleanup(cls._tmp.cleanup)
        tmp = Path(cls._tmp.name)
        cls.exe = tmp / ("imu_baro.exe" if os.name == "nt" else "imu_baro")
        source = (CORE_DIR / "imu_core.c").read_text(encoding="utf-8-sig")
        cache = re.search(r"typedef struct\s*\{[\s\S]*?\}\s*IMU_DataCache;", source)
        if cache is None:
            raise AssertionError("找不到生产 IMU_DataCache 定义")
        functions = "\n\n".join(extract_function(source, name) for name in (
            "to_float", "parse_baro_frame", "IMU_Core_GetBaroData", "IMU_Core_CopyBaroSnapshot",
        ))
        (tmp / "stm32h7xx_hal.h").write_text(C_HAL_HEADER, encoding="utf-8")
        (tmp / "main.h").write_text('#include "stm32h7xx_hal.h"\n', encoding="utf-8")
        c_path = tmp / "imu_baro.c"
        c_path.write_text(C_HEADER + cache.group() + "\nstatic IMU_DataCache imu_cache;\n" +
                          C_STUBS + functions + C_SCENARIOS, encoding="utf-8")
        cls.env = {**os.environ, "TMP": str(tmp), "TEMP": str(tmp), "TMPDIR": str(tmp)}
        cls.env["PATH"] = str(Path(compiler).parent) + os.pathsep + os.environ.get("PATH", "")
        result = subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                                 "-I", str(tmp), "-I", str(CORE_DIR), str(c_path), "-o", str(cls.exe)],
                                capture_output=True, env=cls.env, timeout=120)
        if result.returncode:
            raise AssertionError((result.stdout + result.stderr).decode("utf-8", errors="replace"))

    def check_scenario(self, name):
        result = subprocess.run([str(self.exe), name], capture_output=True, env=self.env, timeout=30)
        self.assertEqual(result.returncode, 0,
                         (result.stdout + result.stderr).decode("utf-8", errors="replace"))

    def test_other_imu_frames_do_not_establish_barometer_reception(self):
        self.check_scenario("missing")

    def test_multiple_telemetry_reads_do_not_consume_debug_update_flag(self):
        self.check_scenario("consumption")

    def test_short_payload_does_not_replace_previous_barometer_snapshot(self):
        self.check_scenario("short")

    def test_sequence_wrap_and_nonfinite_sample_remain_observable(self):
        self.check_scenario("wrap_invalid")


C_HEADER = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "imu_core.h"

/* 断言失败直接退出，避免 Windows CRT 弹窗阻塞自动测试。 */
#undef assert
#define assert(condition) do { if (!(condition)) { \
  fprintf(stderr, "assertion failed: %s at line %d\n", #condition, __LINE__); \
  exit(1); \
} } while (0)
"""

C_STUBS = r"""
static uint32_t fake_tick;
static unsigned critical_depth, critical_entries;
static uint32_t HAL_GetTick(void) { return fake_tick; }
static void enter_critical(void) { ++critical_depth; ++critical_entries; }
static void leave_critical(void) { assert(critical_depth > 0U); --critical_depth; }
#define taskENTER_CRITICAL() enter_critical()
#define taskEXIT_CRITICAL() leave_critical()
"""

C_SCENARIOS = r"""
/* 构造线上小端载荷，真正的 float 解码和缓存发布使用生产函数。 */
static void frame(float height, float temperature, float pressure, float contrast, unsigned len)
{
  uint8_t payload[17] = {0};
  float values[4] = {height, temperature, pressure, contrast};
  for (unsigned i = 0; i < 4; ++i)
  {
    uint32_t bits;
    memcpy(&bits, &values[i], sizeof(bits));
    for (unsigned j = 0; j < 4; ++j) payload[4U * i + j] = (uint8_t)(bits >> (8U * j));
  }
  parse_baro_frame(payload, (uint16_t)len);
  assert(critical_depth == 0U);
}
static void normal_frame(void)
{
  frame(-1.25f, 26.5f, 101962.727f, 101903.172f, 17U);
}
static IMU_BaroSnapshot copy(void)
{
  IMU_BaroSnapshot result;
  unsigned before = critical_entries;
  memset(&result, 0xA5, sizeof(result));
  uint32_t received = IMU_Core_CopyBaroSnapshot(&result);
  assert(received == result.received);
  assert(critical_depth == 0U && critical_entries > before);
  return result;
}
static void check_normal(const IMU_BaroSnapshot *snapshot)
{
  assert(snapshot->height == -1.25f && snapshot->temperature == 26.5f);
  assert(snapshot->pressure == 101962.727f && snapshot->pressure_contrast == 101903.172f);
  assert(snapshot->received == 1U);
}
int main(int argc, char **argv)
{
  assert(argc == 2);
  IMU_BaroData old;
  IMU_BaroSnapshot snapshot, repeated;
  if (strcmp(argv[1], "missing") == 0)
  {
    imu_cache.frame_count = 20U; /* 已经有其他 IMU 帧，尚无 0x32 气压帧。 */
    snapshot = copy();
    assert(snapshot.received == 0U && snapshot.update_seq == 0U);
    assert(snapshot.update_tick_ms == 0U);
    assert(IMU_Core_CopyBaroSnapshot(NULL) == 0U);
    assert(IMU_Core_GetBaroData(&old) == 1U && old.updated == 0U);
    assert(copy().received == 0U);
  }
  else if (strcmp(argv[1], "consumption") == 0)
  {
    imu_cache.frame_count = 1U;
    fake_tick = 1234U;
    normal_frame();
    snapshot = copy(); repeated = copy();
    check_normal(&snapshot); check_normal(&repeated);
    assert(snapshot.update_seq == 1U && snapshot.update_tick_ms == 1234U);
    assert(memcmp(&snapshot, &repeated, sizeof(snapshot)) == 0);
    assert(IMU_Core_GetBaroData(&old) == 1U && old.updated == 1U);
    assert(IMU_Core_GetBaroData(&old) == 1U && old.updated == 0U);
    repeated = copy();
    assert(memcmp(&snapshot, &repeated, sizeof(snapshot)) == 0);
    fake_tick = 1274U;
    frame(2.0f, 27.0f, 101965.0f, 101904.0f, 17U);
    repeated = copy();
    assert(repeated.update_seq == 2U && repeated.update_tick_ms == 1274U);
    assert(repeated.height == 2.0f && repeated.pressure == 101965.0f);
    assert(IMU_Core_GetBaroData(&old) == 1U && old.updated == 1U);
  }
  else if (strcmp(argv[1], "short") == 0)
  {
    fake_tick = 1234U; normal_frame(); snapshot = copy();
    fake_tick = 5000U;
    frame(99.0f, 99.0f, 99999.0f, 99999.0f, 16U);
    repeated = copy();
    assert(memcmp(&snapshot, &repeated, sizeof(snapshot)) == 0);
  }
  else if (strcmp(argv[1], "wrap_invalid") == 0)
  {
    imu_cache.baro_seq = UINT32_MAX;
    fake_tick = 0U; normal_frame(); snapshot = copy();
    assert(snapshot.update_seq == 0U && snapshot.received == 1U);
    assert(snapshot.update_tick_ms == 0U);
    fake_tick = 40U;
    frame(NAN, 26.5f, 101962.727f, 101903.172f, 17U);
    snapshot = copy();
    assert(isnan(snapshot.height));
    assert(snapshot.update_seq == 1U && snapshot.received == 1U && snapshot.update_tick_ms == 40U);
  }
  else return 2;
  return 0;
}
"""


if __name__ == "__main__":
    unittest.main()
