"""生产 UGIO 发送函数与站端解析器的协议回归。"""
import importlib.util
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

from test_battery_protocol import C_HAL_HEADER, CORE_DIR, SOFTWARE_DIR, extract_function

C_STUB = r'''
#include <assert.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
#include "glider_core.h"
static UART_HandleTypeDef uart;
static UART_HandleTypeDef *s_uart = &uart;
static unsigned s_tx_busy, copies, critical_depth;
static HAL_StatusTypeDef tx_status = HAL_OK;
static GliderIoDiagnostics sample;
static const uint8_t *inflight;
static uint16_t inflight_len;
static uint32_t tick = 10000;
volatile uint32_t g_ekf_step_last_ms = 12, g_ekf_step_max_ms = 19, g_ekf_yield_count = 400;
#define taskENTER_CRITICAL() (++critical_depth)
#define taskEXIT_CRITICAL() (--critical_depth)
uint32_t HAL_GetTick(void) { return tick; }
void GliderCore_CopyIoDiagnostics(GliderIoDiagnostics *out) { copies++; *out = sample; }
HAL_StatusTypeDef EthernetUartDriver_SendRaw(const uint8_t *data, uint16_t length)
{
  assert(critical_depth == 0 && length < 384);
  if (tx_status == HAL_OK) {
    inflight = data;
    inflight_len = length;
    s_tx_busy = 1;
    fwrite(data, 1, length, stdout);
  }
  return tx_status;
}
'''
C_MAIN = r'''
int main(void)
{
#ifdef _WIN32
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  sample.rx_loops = 1U;
  sample.last_rx_task_ms = 2U;
  sample.max_rx_task_gap_ms = 3U;
  sample.rx_lines = 4U;
  sample.last_lf_rx_ms = 5U;
  sample.last_lf_task_ms = 6U;
  sample.last_lf_wait_ms = 7U;
  sample.max_lf_wait_ms = 8U;
  sample.uart_drop = 9U;
  sample.gnss_lines = 10U;
  sample.last_gnss_rx_ms = 11U;
  sample.last_gnss_wait_ms = 12U;
  sample.max_gnss_wait_ms = 13U;
  sample.tx_loops = 14U;
  sample.last_tx_task_ms = 15U;
  sample.max_tx_task_gap_ms = 16U;
  sample.rn_request_count = 17U;
  sample.last_rn_request_ms = 18U;
  sample.rn_reply_count = 19U;
  sample.last_rn_reply_ms = 20U;
  sample.tc_reply_count = 21U;
  assert(EthernetUartDriver_SendIoTelemetry() == HAL_OK);
  char saved[384];
  memcpy(saved, inflight, inflight_len);
  unsigned old_copies = copies;
  memset(&sample, 255, sizeof(sample));
  assert(EthernetUartDriver_SendIoTelemetry() == HAL_BUSY);
  assert(copies == old_copies && memcmp(saved, inflight, inflight_len) == 0);
  s_tx_busy = 0;
  s_uart = NULL;
  assert(EthernetUartDriver_SendIoTelemetry() == HAL_ERROR);
  s_uart = &uart;
  tx_status = HAL_ERROR;
  assert(EthernetUartDriver_SendIoTelemetry() == HAL_ERROR);
  tx_status = HAL_BUSY;
  assert(EthernetUartDriver_SendIoTelemetry() == HAL_BUSY);
  tx_status = HAL_OK;
  tick = g_ekf_step_last_ms = g_ekf_step_max_ms = g_ekf_yield_count = UINT32_MAX;
  assert(EthernetUartDriver_SendIoTelemetry() == HAL_OK);
  return 0;
}
'''

class IoFirmwareProtocolTests(unittest.TestCase):
    def test_actual_sender_roundtrip_limits_busy_and_retry(self):
        compiler = shutil.which("gcc")
        self.assertIsNotNone(compiler, "协议回归需要主机 GCC")
        tmp_root = SOFTWARE_DIR.parent.parent / ".buildtmp"
        tmp_root.mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="io_protocol_", dir=tmp_root) as directory:
            work = Path(directory)
            (work / "stm32h7xx_hal.h").write_text(C_HAL_HEADER, encoding="utf-8")
            (work / "main.h").write_text('#include "stm32h7xx_hal.h"\n', encoding="utf-8")
            production = (CORE_DIR / "ethernet_uart_driver.c").read_text(encoding="utf-8-sig")
            function = extract_function(production, "EthernetUartDriver_SendIoTelemetry")
            source = work / "io_protocol.c"
            source.write_text(C_STUB + function + C_MAIN, encoding="utf-8")
            exe = work / "io_protocol.exe"
            result = subprocess.run([compiler, "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-I", str(work), "-I", str(CORE_DIR),
                "-I", str(SOFTWARE_DIR / "Glider-App/common"),
                str(source), "-o", str(exe)], capture_output=True)
            self.assertEqual(result.returncode, 0, result.stderr.decode(errors="replace"))
            result = subprocess.run([str(exe)], capture_output=True)
            self.assertEqual(result.returncode, 0, result.stderr.decode(errors="replace"))
        spec = importlib.util.spec_from_file_location("io_parser",
            SOFTWARE_DIR.parent / "station/io_telemetry.py")
        parser = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(parser)
        rows = [parser.ugio_parse(line.decode("ascii")) for line in result.stdout.splitlines(keepends=True)]
        self.assertEqual(len(rows), 2)
        self.assertTrue(all(row is not None for row in rows))
        self.assertEqual([row["seq"] for row in rows], [1, 2])
        for value, field in enumerate(["rx_loops","last_rx_task_ms","max_rx_task_gap_ms","rx_lines","last_lf_rx_ms","last_lf_task_ms","last_lf_wait_ms","max_lf_wait_ms","uart_drop","gnss_lines","last_gnss_rx_ms","last_gnss_wait_ms","max_gnss_wait_ms","tx_loops","last_tx_task_ms","max_tx_task_gap_ms","rn_request_count","last_rn_request_ms","rn_reply_count","last_rn_reply_ms","tc_reply_count"], 1):
            self.assertEqual(rows[0][field], value, field)
            self.assertEqual(rows[1][field], 0xFFFFFFFF, field)
        self.assertEqual(rows[0]["ekf_step_last_ms"], 12)
        self.assertEqual(rows[1]["ekf_yield_count"], 0xFFFFFFFF)

if __name__ == "__main__":
    unittest.main()

