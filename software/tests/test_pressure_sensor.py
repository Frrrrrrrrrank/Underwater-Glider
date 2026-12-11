"""执行完整 MS5837 生产驱动，用可控 I2C/HAL 检查补偿、时序和错误恢复。"""

import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
CORE = ROOT / "software" / "Glider-Core"

MAIN_STUB = r"""
#ifndef MAIN_H
#define MAIN_H
#include <stdint.h>
#include <stddef.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef struct { void *Instance; uint32_t ErrorCode; } UART_HandleTypeDef;
typedef struct { uint32_t ErrorCode; } I2C_HandleTypeDef;
#define HAL_I2C_STATE_READY 0U
#define I2C_FLAG_BUSY 1U
#define RESET 0U
#define I2C_ANALOGFILTER_ENABLE 0U
uint32_t HAL_GetTick(void);
uint32_t HAL_I2C_GetState(I2C_HandleTypeDef *);
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *);
uint32_t test_i2c_flag(void);
#define __HAL_I2C_GET_FLAG(handle, flag) test_i2c_flag()
void test_i2c_force_reset(void);
void test_i2c_release_reset(void);
#define __HAL_RCC_I2C2_FORCE_RESET() test_i2c_force_reset()
#define __HAL_RCC_I2C2_RELEASE_RESET() test_i2c_release_reset()
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *);
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *, uint16_t, uint8_t *, uint16_t, uint32_t);
HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef *, uint16_t, uint8_t *, uint16_t, uint32_t);
#endif
"""

RTOS_STUB = r"""
void test_enter_critical(void);
void test_exit_critical(void);
#define taskENTER_CRITICAL() test_enter_critical()
#define taskEXIT_CRITICAL() test_exit_critical()
"""

HARNESS = r"""
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pressure_sensor_driver.c"

/* 失败直接退出，避免 Windows CRT 弹窗挂起回归。 */
#define CHECK(condition) do { if (!(condition)) { \
  fprintf(stderr, "failed: %s at line %d\n", #condition, __LINE__); exit(1); \
} } while (0)

I2C_HandleTypeDef hi2c2;
static uint32_t tick, i2c_state, busy, transfer_count, critical_depth, critical_count;
static uint32_t reinit_stage;
static HAL_StatusTypeDef fail_next = HAL_OK;
static HAL_StatusTypeDef init_result = HAL_OK;
static uint8_t last_command, conversion;
/* 人工构造的校准系数：D2=C5*256 时恰为20℃，D1=4354304时恰为1bar。
 * 固定 CRC=1；回归不使用被测函数生成校准存储器，坏 CRC 会真实被拒绝。 */
static uint16_t calibration[8] = {0x1123,32768,32768,10000,10000,32768,32768,0};
static uint32_t adc_d1 = 4354304U, adc_d2 = 8388608U;

uint32_t HAL_GetTick(void) { return tick; }
uint32_t HAL_I2C_GetState(I2C_HandleTypeDef *h) { CHECK(h == &hi2c2); return i2c_state; }
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *h) { CHECK(h == &hi2c2); return h->ErrorCode; }
uint32_t test_i2c_flag(void) { return busy; }
HAL_StatusTypeDef HAL_I2C_DeInit(I2C_HandleTypeDef *h)
{
  CHECK(h == &hi2c2 && critical_depth == 0U);
  reinit_stage = 1U;
  return HAL_OK;
}
void test_i2c_force_reset(void)
{
  CHECK(reinit_stage++ == 1U);
  busy = 0U;
}
void test_i2c_release_reset(void) { CHECK(reinit_stage++ == 2U); }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *h)
{
  CHECK(h == &hi2c2 && reinit_stage++ == 3U);
  return init_result;
}
HAL_StatusTypeDef HAL_I2CEx_ConfigAnalogFilter(I2C_HandleTypeDef *h, uint32_t filter)
{
  CHECK(h == &hi2c2 && reinit_stage++ == 4U && filter == I2C_ANALOGFILTER_ENABLE);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2CEx_ConfigDigitalFilter(I2C_HandleTypeDef *h, uint32_t filter)
{
  CHECK(h == &hi2c2 && reinit_stage == 5U && filter == 0U);
  reinit_stage = 0U;
  return HAL_OK;
}
void test_enter_critical(void) { CHECK(critical_depth == 0U); ++critical_depth; ++critical_count; }
void test_exit_critical(void)
{
  CHECK(critical_depth == 1U);
  /* 高优先级 EKF 只能在临界区退出后看到数值/序号/有效位一致的一版。 */
  CHECK(g_pressure_sensor_readout.pressure_valid == g_pressure_sensor_readout.temperature_valid);
  CHECK(g_pressure_sensor_readout.pressure_update_seq == g_pressure_sensor_readout.temperature_update_seq);
  --critical_depth;
}
static HAL_StatusTypeDef transfer(I2C_HandleTypeDef *h, uint16_t address, uint32_t timeout)
{
  CHECK(h == &hi2c2 && address == (0x76U << 1U));
  CHECK(reinit_stage == 0U);
  CHECK(timeout == 3U && critical_depth == 0U); /* I2C 等待不在临界区中。 */
  ++transfer_count;
  HAL_StatusTypeDef result = fail_next;
  fail_next = HAL_OK;
  return result;
}
HAL_StatusTypeDef HAL_I2C_Master_Transmit(I2C_HandleTypeDef *h, uint16_t a, uint8_t *data,
                                         uint16_t n, uint32_t timeout)
{
  CHECK(n == 1U);
  HAL_StatusTypeDef result = transfer(h, a, timeout);
  if (result != HAL_OK) return result;
  last_command = data[0];
  if (last_command == 0x4AU || last_command == 0x5AU) conversion = last_command;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Master_Receive(I2C_HandleTypeDef *h, uint16_t a, uint8_t *data,
                                        uint16_t n, uint32_t timeout)
{
  HAL_StatusTypeDef result = transfer(h, a, timeout);
  if (result != HAL_OK) return result;
  if (last_command >= 0xA0U && last_command <= 0xACU)
  {
    CHECK(n == 2U && (last_command & 1U) == 0U);
    uint16_t value = calibration[(last_command - 0xA0U) / 2U];
    data[0] = (uint8_t)(value >> 8U); data[1] = (uint8_t)value;
  }
  else
  {
    CHECK(n == 3U && last_command == 0U && (conversion == 0x4AU || conversion == 0x5AU));
    uint32_t value = conversion == 0x4AU ? adc_d1 : adc_d2;
    data[0] = (uint8_t)(value >> 16U); data[1] = (uint8_t)(value >> 8U); data[2] = (uint8_t)value;
  }
  return HAL_OK;
}
static void poll(void)
{
  PressureSensorDriver_Poll(tick - 100U); /* 模拟调用者缓存了旧时刻。 */
  CHECK(critical_depth == 0U);
}
static void boot_to_d1(void)
{
  PressureSensorDriver_Init(NULL); /* I2C 模式保留原 Init 签名，但不依赖 UART。 */
  CHECK(g_pressure_sensor_diag.sensor_type == PRESSURE_SENSOR_TYPE_MS5837_30BA);
  CHECK(!g_pressure_sensor_diag.initialized && !g_pressure_sensor_readout.pressure_valid);
  for (unsigned i=0; i<12U; ++i)
  {
    poll();
    if (g_pressure_sensor_diag.driver_state == PRESSURE_SENSOR_MS5837_STATE_D1_WAIT) return;
    tick += 100U;
  }
  CHECK(0);
}
static void sample(void) { tick += 100U; poll(); tick += 100U; poll(); }
static void check_fail(uint32_t error)
{
  CHECK(g_pressure_sensor_diag.last_error == error);
  CHECK(g_pressure_sensor_diag.driver_state == PRESSURE_SENSOR_MS5837_STATE_RETRY);
  CHECK(!g_pressure_sensor_readout.pressure_valid && !g_pressure_sensor_readout.temperature_valid);
  CHECK(!g_pressure_sensor_diag.initialized);
}

int main(int argc, char **argv)
{
  CHECK(argc == 2);
  if (!strcmp(argv[1], "compensation"))
  {
    memcpy(s_ms_prom, calibration, sizeof(calibration));
    const uint32_t d2[] = {8388608U,8912896U,7864320U,7471104U};
    const float pressure[] = {1.0000f,1.0222f,0.9912f,0.9982f};
    const float temperature[] = {20.00f,40.44f,-1.44f,-18.78f};
    for (unsigned i=0; i<4U; ++i)
    {
      float p,t;
      CHECK(PressureSensorDriver_MsCompensate(adc_d1,d2[i],&p,&t));
      CHECK(fabsf(p-pressure[i])<0.00002f && fabsf(t-temperature[i])<0.002f);
    }
    float p,t;
    CHECK(!PressureSensorDriver_MsCompensate(0xFFFFFFU,adc_d2,&p,&t));
    CHECK(!PressureSensorDriver_MsCompensate(adc_d1,0xFFFFFFU,&p,&t));
  }
  else if (!strcmp(argv[1], "crc"))
  {
    uint16_t before[8]; memcpy(before,calibration,sizeof(before));
    CHECK(PressureSensorDriver_MsCrc4(calibration)==1U);
    CHECK(!memcmp(before,calibration,sizeof(before)));
    calibration[0] ^= 0xF000U; /* CRC nibble 自身不参与计算。 */
    CHECK(PressureSensorDriver_MsCrc4(calibration)==1U);
    calibration[3] ^= 1U;
    CHECK(PressureSensorDriver_MsCrc4(calibration)!=1U);
  }
  else if (!strcmp(argv[1], "flow"))
  {
    boot_to_d1(); uint32_t started=tick, count=transfer_count;
    CHECK(g_pressure_sensor_diag.prom_crc_expected==1U && g_pressure_sensor_diag.prom_crc_computed==1U);
    tick += 19U; poll(); CHECK(transfer_count==count);
    tick += 1U; poll();
    CHECK(g_pressure_sensor_diag.driver_state==PRESSURE_SENSOR_MS5837_STATE_D2_WAIT);
    CHECK(!g_pressure_sensor_readout.pressure_valid);
    tick += 20U; poll();
    CHECK(g_pressure_sensor_readout.pressure_valid && g_pressure_sensor_readout.temperature_valid);
    CHECK(g_pressure_sensor_readout.pressure_update_seq==1U && critical_count==1U);
    CHECK(g_pressure_sensor_readout.pressure_bar==1.0f && g_pressure_sensor_readout.temperature_c==20.0f);
    CHECK(g_pressure_sensor_readout.pressure_update_tick==started);
    CHECK(g_pressure_sensor_readout.temperature_update_tick==started+20U);
    CHECK(g_pressure_sensor_readout.last_update_tick==started+40U);
    CHECK(g_pressure_sensor_diag.driver_state==PRESSURE_SENSOR_MS5837_STATE_D1_WAIT);
  }
  else if (!strcmp(argv[1], "poll100"))
  {
    boot_to_d1(); uint32_t first=tick;
    sample(); sample();
    CHECK(g_pressure_sensor_readout.pressure_update_seq==2U);
    CHECK(g_pressure_sensor_readout.pressure_update_tick==first+200U);
    CHECK(g_pressure_sensor_readout.last_update_tick==first+400U);
  }
  else if (!strcmp(argv[1], "bad_prom"))
  {
    calibration[3]^=1U; PressureSensorDriver_Init(NULL);
    for (unsigned i=0;i<8U;++i) { poll(); tick+=100U; }
    check_fail(PRESSURE_SENSOR_MS5837_ERROR_PROM_CRC);
    CHECK(g_pressure_sensor_diag.crc_error_count==1U && g_pressure_sensor_readout.pressure_update_seq==0U);
    tick+=1000U; poll(); CHECK(g_pressure_sensor_state.i2c_reinit_count==0U);
  }
  else if (!strcmp(argv[1], "empty_prom"))
  {
    calibration[2]=0U; PressureSensorDriver_Init(NULL);
    for (unsigned i=0;i<8U;++i) { poll(); tick+=100U; }
    check_fail(PRESSURE_SENSOR_MS5837_ERROR_PROM_DATA);
  }
  else if (!strcmp(argv[1], "retry"))
  {
    boot_to_d1(); sample(); uint32_t seq=g_pressure_sensor_readout.pressure_update_seq;
    fail_next=HAL_TIMEOUT; tick+=100U; poll(); check_fail(PRESSURE_SENSOR_MS5837_ERROR_I2C);
    CHECK(g_pressure_sensor_diag.timeout_count==1U && g_pressure_sensor_diag.i2c_fail_count==1U);
    CHECK(g_pressure_sensor_readout.pressure_update_seq==seq);
    uint32_t count=transfer_count;
    tick+=999U; poll(); CHECK(transfer_count==count && g_pressure_sensor_state.i2c_reinit_count==0U);
    tick+=1U; poll(); CHECK(g_pressure_sensor_diag.driver_state==PRESSURE_SENSOR_MS5837_STATE_RESET_WAIT);
    CHECK(g_pressure_sensor_state.i2c_reinit_count==1U);
    for (unsigned i=0;i<11U;++i) { tick+=100U; poll(); }
    CHECK(g_pressure_sensor_readout.pressure_valid && g_pressure_sensor_readout.pressure_update_seq>seq);
  }
  else if (!strcmp(argv[1], "busy"))
  {
    PressureSensorDriver_Init(NULL); busy=1U; poll(); check_fail(PRESSURE_SENSOR_MS5837_ERROR_I2C);
    CHECK(transfer_count==0U && g_pressure_sensor_diag.last_hal_status==HAL_BUSY);
    CHECK(g_pressure_sensor_diag.i2c_fail_count==1U);
    tick+=1000U; poll();
    CHECK(g_pressure_sensor_state.i2c_reinit_count==1U && !busy);
    CHECK(transfer_count==1U && last_command==0x1EU);
    CHECK(g_pressure_sensor_diag.driver_state==PRESSURE_SENSOR_MS5837_STATE_RESET_WAIT);
  }
  else if (!strcmp(argv[1], "reinit_fail"))
  {
    PressureSensorDriver_Init(NULL); busy=1U; poll();
    init_result=HAL_ERROR;
    tick+=1000U; poll(); check_fail(PRESSURE_SENSOR_MS5837_ERROR_I2C_REINIT);
    CHECK(transfer_count==0U && g_pressure_sensor_state.i2c_reinit_count==1U);
    tick+=999U; poll(); CHECK(g_pressure_sensor_state.i2c_reinit_count==1U);
    init_result=HAL_OK;
    tick+=1U; poll();
    CHECK(transfer_count==1U && last_command==0x1EU && g_pressure_sensor_state.i2c_reinit_count==2U);
  }
  else if (!strcmp(argv[1], "invalid_adc"))
  {
    boot_to_d1(); adc_d1=0U; tick+=100U; poll(); check_fail(PRESSURE_SENSOR_MS5837_ERROR_ADC);
    CHECK(g_pressure_sensor_readout.pressure_update_seq==0U);
  }
  else if (!strcmp(argv[1], "stale"))
  {
    boot_to_d1(); sample(); uint32_t seq=g_pressure_sensor_readout.pressure_update_seq;
    tick=g_pressure_sensor_readout.pressure_update_tick+1000U; poll();
    check_fail(PRESSURE_SENSOR_MS5837_ERROR_STALE);
    CHECK(g_pressure_sensor_readout.pressure_update_seq==seq);
  }
  else if (!strcmp(argv[1], "conversion_stale"))
  {
    boot_to_d1(); tick+=1000U; poll(); check_fail(PRESSURE_SENSOR_MS5837_ERROR_STALE);
    CHECK(g_pressure_sensor_readout.pressure_update_seq==0U);
  }
  else if (!strcmp(argv[1], "wrap"))
  {
    tick=UINT32_MAX-850U; boot_to_d1(); uint32_t started=tick;
    sample(); CHECK(tick<200U);
    CHECK(g_pressure_sensor_readout.pressure_valid && g_pressure_sensor_readout.pressure_update_seq==1U);
    CHECK(g_pressure_sensor_readout.pressure_update_tick==started);
    CHECK((uint32_t)(tick-started)==200U);
  }
  else return 2;
  return 0;
}
"""


class PressureSensorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("gcc")
        if not compiler:
            raise AssertionError("压力驱动回归需要主机 GCC")
        temporary_root = ROOT / ".buildtmp"
        temporary_root.mkdir(exist_ok=True)
        cls._tmp = tempfile.TemporaryDirectory(prefix="pressure_driver_", dir=temporary_root)
        cls.addClassCleanup(cls._tmp.cleanup)
        temporary = Path(cls._tmp.name)
        (temporary / "main.h").write_text(MAIN_STUB, encoding="utf-8")
        (temporary / "FreeRTOS.h").write_text(RTOS_STUB, encoding="utf-8")
        (temporary / "task.h").write_text("", encoding="utf-8")
        source = temporary / "pressure_test.c"
        source.write_text(HARNESS, encoding="utf-8")
        cls.exe = temporary / ("pressure_test.exe" if os.name == "nt" else "pressure_test")
        cls.env = dict(os.environ, TMP=str(temporary), TEMP=str(temporary), TMPDIR=str(temporary))
        cls.env["PATH"] = str(Path(compiler).parent) + os.pathsep + os.environ.get("PATH", "")
        result = subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                                 "-I", str(temporary), "-I", str(CORE), str(source), "-lm", "-o", str(cls.exe)],
                                capture_output=True, env=cls.env, timeout=120)
        if result.returncode:
            raise AssertionError((result.stdout + result.stderr).decode("utf-8", errors="replace"))

    def check_scenario(self, name):
        result = subprocess.run([str(self.exe), name], capture_output=True, env=self.env, timeout=15)
        self.assertEqual(result.returncode, 0,
                         (result.stdout + result.stderr).decode("utf-8", errors="replace"))

    def test_compensation_bar_and_temperature_across_three_temperature_ranges(self):
        self.check_scenario("compensation")

    def test_crc_uses_calibration_without_mutation(self):
        self.check_scenario("crc")

    def test_conversion_wait_and_atomic_sample_publish_preserve_acquisition_time(self):
        self.check_scenario("flow")

    def test_100ms_poll_yields_200ms_new_pressure_samples(self):
        self.check_scenario("poll100")

    def test_corrupt_prom_crc_never_publishes_measurement(self):
        self.check_scenario("bad_prom")

    def test_empty_prom_coefficient_is_rejected(self):
        self.check_scenario("empty_prom")

    def test_i2c_error_invalidates_sample_then_recovers_after_retry(self):
        self.check_scenario("retry")

    def test_busy_bus_skips_hal_transfer_and_its_extra_busy_wait(self):
        self.check_scenario("busy")

    def test_reinit_failure_waits_before_retrying_and_skips_sensor_transfer(self):
        self.check_scenario("reinit_fail")

    def test_zero_adc_is_rejected(self):
        self.check_scenario("invalid_adc")

    def test_stale_published_sample_invalidates_without_refreshing_sequence(self):
        self.check_scenario("stale")

    def test_stale_in_progress_conversion_is_rejected(self):
        self.check_scenario("conversion_stale")

    def test_tick_wrap_preserves_conversion_age(self):
        self.check_scenario("wrap")


if __name__ == "__main__":
    unittest.main()
