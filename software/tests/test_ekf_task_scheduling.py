"""编译真实 EKF 任务，验证连续事件下仍主动阻塞并继续处理输入。"""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


STUBS = {
    "imu_core.h": """
#include <stdint.h>
typedef struct {
  struct { float gx, gy, gz; } gyro;
  struct { float ax, ay, az; } accel;
  struct { float mx, my, mz; } mag;
} IMU_RawData;
""",
    "cmsis_os2.h": """
#include <stdint.h>
#include <stddef.h>
typedef void *osThreadId_t;
#define osFlagsWaitAny 0U
uint32_t osThreadFlagsSet(osThreadId_t, uint32_t);
uint32_t osThreadFlagsWait(uint32_t, uint32_t, uint32_t);
uint32_t osKernelGetTickCount(void);
uint32_t osKernelGetTickFreq(void);
int osDelay(uint32_t);
""",
    "FreeRTOS.h": "",
    "task.h": "unsigned uxTaskGetStackHighWaterMark(void *);\n",
    "ekf_bridge.h": """
#include "gnss_sample.h"
void EkfBridge_Init(void);
void EkfBridge_Step(void);
void EkfBridge_SubmitGnss(const GnssSample *);
void EkfBridge_SubmitImu(float, float, float, float, float, float,
                         float, float, float, uint64_t);
""",
}

HARNESS = r"""
#include <assert.h>
#include <setjmp.h>
#include <stdlib.h>
#include "ekf_task.h"
#include "cmsis_os2.h"
osThreadId_t ekfTaskHandle = (void *)1;
static jmp_buf done;
static uint32_t tick, tick_hz = 1000U, pending = EKF_FLAG_IMU;
static unsigned steps, releases, waits, inits, scans, low_task_runs;
static unsigned imu_submits, gnss_submits, event_sets, mode;
static uint32_t last_scan, largest_step, last_step;
static IMU_RawData imu;
static GnssSample gnss;

uint32_t osKernelGetTickCount(void) { return tick; }
uint32_t osKernelGetTickFreq(void) { return tick_hz; }
void EkfBridge_Init(void) { inits++; }
void EkfBridge_SubmitGnss(const GnssSample *sample) {
  assert(sample == &gnss);
  gnss_submits++;
}
void EkfBridge_SubmitImu(float gx, float gy, float gz, float ax, float ay,
    float az, float mx, float my, float mz, uint64_t t) {
  (void)gx; (void)gy; (void)gz; (void)ax; (void)ay; (void)az;
  (void)mx; (void)my; (void)mz;
  assert(t == (uint64_t)tick * 1000U);
  imu_submits++;
}
uint32_t osThreadFlagsSet(osThreadId_t handle, uint32_t flags) {
  assert(handle == ekfTaskHandle);
  pending |= flags;
  event_sets++;
  return pending;
}
uint32_t osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout) {
  assert(flags == (EKF_FLAG_IMU | EKF_FLAG_GNSS) && options == osFlagsWaitAny);
  assert(timeout == EKF_TASK_FALLBACK_MS);
  /* 每次进入下一轮之前都必须真正经过阻塞点，包括一直有事件的情况。 */
  assert(releases == steps && g_ekf_yield_count == steps);
  if (steps == 120U) longjmp(done, 1);
  waits++;
  if (mode == 1U) {
    tick += timeout;
    return 0xFFFFFFFEU;
  }
  assert(pending != 0U);
  uint32_t result = pending;
  pending = 0U;
  return result;
}
void EkfBridge_Step(void) {
  steps++;
  const uint32_t elapsed = 13U + steps % 7U;
  tick += elapsed;
  last_step = elapsed * 1000U / tick_hz;
  if (last_step > largest_step) largest_step = last_step;
  if (mode != 1U) {
    /* 计算期间下一帧到达，下一次 FlagsWait 必然立即成功。 */
    EkfTask_PublishImuRaw(&imu, (uint64_t)tick * 1000U);
    if (steps % 5U == 0U) EkfTask_PublishGnss(&gnss);
  }
}
unsigned uxTaskGetStackHighWaterMark(void *handle) {
  assert(handle == NULL);
  if (scans != 0U) assert((uint32_t)(tick - last_scan) >= tick_hz);
  last_scan = tick;
  scans++;
  return 321U;
}
int osDelay(uint32_t ticks) {
  assert(ticks == 2U);
  assert(releases + 1U == steps);
  assert(g_ekf_step_last_ms == last_step);
  assert(g_ekf_step_max_ms == largest_step);
  releases++;
  /* 该替身检查实际任务代码进入了阻塞 API，板端能运行多久仍需实测。 */
  low_task_runs++;
  tick += ticks;
  return 0;
}
int main(int argc, char **argv) {
  assert(argc == 2);
  mode = (unsigned)atoi(argv[1]);
  tick = mode == 2U ? UINT32_MAX - 30U : 123U;
  if (mode == 3U) tick_hz = 100U;
  if (setjmp(done) == 0) StartEkfTask(NULL);
  assert(inits == 1U && steps == 120U && waits == steps);
  assert(g_ekf_task_loop_count == steps && releases == steps);
  assert(low_task_runs == steps && g_ekf_yield_count == steps);
  assert(scans >= 2U && scans < steps && g_ekf_stack_high_water_words == 321U);
  assert(g_ekf_step_last_ms == last_step && g_ekf_step_max_ms == largest_step);
  if (mode == 1U) {
    assert(imu_submits == 0U && gnss_submits == 0U);
  } else {
    assert(imu_submits == steps && gnss_submits == steps / 5U);
    assert(event_sets == imu_submits + gnss_submits);
  }
  return 0;
}
"""


class EkfTaskSchedulingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        software = Path(__file__).resolve().parents[1]
        compiler = shutil.which("gcc")
        if compiler is None and Path("D:/msys64/mingw64/bin/gcc.exe").is_file():
            compiler = "D:/msys64/mingw64/bin/gcc.exe"
        if compiler is None:
            raise unittest.SkipTest("需要主机 GCC")
        temporary_root = software.parents[1] / ".buildtmp"
        temporary_root.mkdir(exist_ok=True)
        cls.tmp = tempfile.TemporaryDirectory(prefix="ekf_task_", dir=temporary_root)
        cls.addClassCleanup(cls.tmp.cleanup)
        work = Path(cls.tmp.name)
        for name, contents in STUBS.items():
            (work / name).write_text(contents, encoding="utf-8")
        (work / "harness.c").write_text(HARNESS, encoding="utf-8")
        cls.env = {**os.environ, "TMP": str(work), "TEMP": str(work), "TMPDIR": str(work)}
        cls.env["PATH"] = str(Path(compiler).parent) + os.pathsep + os.environ.get("PATH", "")
        cls.exe = work / "ekf_task.exe"
        result = subprocess.run([
            compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-I", str(work), "-I", str(software / "Glider-App/tasks"),
            "-I", str(software / "Glider-App/common"),
            str(work / "harness.c"), str(software / "Glider-App/tasks/ekf_task.c"),
            "-o", str(cls.exe),
        ], capture_output=True, env=cls.env, encoding="utf-8", errors="replace")
        if result.returncode != 0:
            raise AssertionError(result.stdout + result.stderr)

    def run_case(self, mode):
        result = subprocess.run([str(self.exe), str(mode)], capture_output=True,
                                env=self.env, encoding="utf-8", errors="replace", timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_continuous_imu_and_gnss_events_always_block_between_steps(self):
        self.run_case(0)

    def test_timeout_heartbeat_still_runs_without_sensor_input(self):
        self.run_case(1)

    def test_tick_wrap_preserves_elapsed_time_and_stack_scan_period(self):
        self.run_case(2)

    def test_elapsed_milliseconds_use_the_kernel_tick_frequency(self):
        self.run_case(3)


if __name__ == "__main__":
    unittest.main()
