"""UART7 短信结束后的定位恢复回归，运行真实 TX/RX 入口与模式解析。"""

from pathlib import Path
import os
import shutil
import subprocess
import tempfile
import unittest

from test_gnss_input import ROOT, write_uart_fixture


HARNESS = r"""
#include "glider_core.c"
#include <assert.h>
#include <setjmp.h>
#include <stdlib.h>
/* Windows 主机直接报告断言失败，避免 CRT 弹窗阻塞无人值守回归。 */
#undef assert
#define assert(condition) do { \
  if (!(condition)) { \
    fprintf(stderr, "line %d: %s\n", __LINE__, #condition); \
    exit(1); \
  } \
} while (0)

static uint32_t tick, run_start, run_duration;
static unsigned critical_depth, command_count, rn_failures;
static uint8_t *rx_byte;
static UART_HandleTypeDef uart = {(void *)1, 0};
static jmp_buf escape_rx, escape_tx;
static char commands[64][100];
static uint32_t sent_at[64];
static int results[64];
static bool recover_card, card_replied, tc_replied, send_replied;
static const char *payload_reply;
static HAL_StatusTypeDef payload_status = HAL_OK;
static void receive(const char *line);
static void receive_body(const char *body);
static unsigned count_command(const char *command);

/* FreeRTOS 支持临界区嵌套；发送失败会在状态提交区内调用统一收尾函数。 */
void test_enter_critical(void) { assert(critical_depth < 2); ++critical_depth; }
void test_exit_critical(void) { assert(critical_depth > 0); --critical_depth; }
uint32_t HAL_GetTick(void) { return tick; }
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *p, uint16_t n)
{ assert(h == &uart && n == 1); rx_byte = p; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, uint8_t *p, uint16_t n, uint32_t timeout)
{
  assert(h == &uart && n < 100 && timeout == 200 && command_count < 64);
  memcpy(commands[command_count], p, n);
  commands[command_count][n] = 0;
  sent_at[command_count] = tick;
  int result = HAL_OK;
  if (strcmp(commands[command_count], GLIDER_POSITION_TEST_CMD) == 0 && rn_failures)
  { --rn_failures; result = HAL_TIMEOUT; }
  if (strncmp(commands[command_count], "LAT=", 4) == 0) result = payload_status;
  const unsigned current = command_count;
  results[command_count++] = result;
  if (strncmp(commands[current], "LAT=", 4) == 0 && payload_reply != NULL)
  {
    assert(critical_depth == 0);
    receive(payload_reply);
    /* 回执清理缓存以后，发送中的载荷必须仍保持完整。 */
    assert(memcmp(p, commands[current], n) == 0);
  }
  return (HAL_StatusTypeDef)result;
}
void osDelay(uint32_t ms)
{
  if (ms == 2) longjmp(escape_rx, 1);
  tick += ms;
  /* 在真实任务休眠时模拟天线应答，覆盖首次卡号查询失败后的恢复。 */
  if (recover_card && !card_replied && count_command(GLIDER_QUERY_LOCAL_CARD_CMD) >= 2U)
  {
    card_replied = true;
    receive_body("BDICI,0952919");
    receive_body("BDPWI,062500.00,0,1,5,40,42");
    receive_body("BDPWI,062501.00,0,1,5,40,42");
  }
  if (recover_card && !tc_replied && count_command(GLIDER_TRANSPARENT_MODE_CMD) > 0U)
  {
    tc_replied = true;
    receive("Tou Chuang mode!");
  }
  if (recover_card && !send_replied && s_shortmsg_waiting_ack != 0U)
  {
    send_replied = true;
    receive("SEND OK");
  }
  if ((uint32_t)(tick - run_start) >= run_duration) longjmp(escape_tx, 1);
}
void PressureSensorDriver_OnRxComplete(UART_HandleTypeDef *h) { (void)h; }
void PressureSensorDriver_OnTxComplete(UART_HandleTypeDef *h) { (void)h; }
void SbusDriver_OnRxComplete(UART_HandleTypeDef *h) { (void)h; }
void EthernetUartDriver_OnRxComplete(UART_HandleTypeDef *h) { (void)h; }
void EthernetUartDriver_OnTxComplete(UART_HandleTypeDef *h) { (void)h; }
void DisplacementSensor_OnRxComplete(UART_HandleTypeDef *h) { (void)h; }
void IMU_OnUART_RxComplete(UART_HandleTypeDef *h) { (void)h; }
static void receive(const char *line)
{
  for (unsigned i = 0; line[i]; ++i)
  { *rx_byte = (uint8_t)line[i]; HAL_UART_RxCpltCallback(&uart); }
  *rx_byte = '\n'; HAL_UART_RxCpltCallback(&uart);
  if (setjmp(escape_rx) == 0) GliderCore_RunRxTask();
}
static void run_tx(uint32_t duration)
{
  run_start = tick;
  run_duration = duration;
  if (setjmp(escape_tx) == 0) GliderCore_RunTxTask();
}
static void receive_body(const char *body)
{
  unsigned char checksum = 0U;
  for (unsigned i = 0; body[i]; ++i) checksum ^= (unsigned char)body[i];
  char sentence[160];
  snprintf(sentence, sizeof(sentence), "$%s*%02X\r", body, checksum);
  receive(sentence);
}
static unsigned count_command(const char *command)
{
  unsigned count = 0;
  for (unsigned i = 0; i < command_count; ++i)
    if (strcmp(commands[i], command) == 0) ++count;
  return count;
}
static int first_command(const char *command, int success_only)
{
  for (unsigned i = 0; i < command_count; ++i)
    if (strcmp(commands[i], command) == 0 && (!success_only || results[i] == HAL_OK)) return (int)i;
  return -1;
}
static void cached_fix(void)
{
  /* 仅预置已从前一轮取得的缓存和卡号，测试仍由真实 TX 任务调度。 */
  s_local_card_id_known = 1;
  s_signal_good = 1;
  s_has_cached_fix = 1;
  s_last_valid_fix_tick = tick;
  strcpy(s_cached_shortmsg_payload, "LAT=+22.7963,LON=+114.0355");
  strcpy(s_pending_shortmsg_payload, s_cached_shortmsg_payload);
  s_send_cycle_started = true;
  s_last_send_cycle_tick = tick - 40000U;
  s_return_to_rn = false;
}
int main(int argc, char **argv)
{
  assert(argc == 2);
  tick = strcmp(argv[1], "wrap") == 0 ? UINT32_MAX - 3500U : 50000U;
  GliderCore_Init(&uart);
  if (strncmp(argv[1], "payload_", 8) == 0)
  {
    cached_fix();
    s_last_send_cycle_tick = tick;
    s_shortmsg_pending = 1U;
    s_tc_mode_active = 1U;
    s_transparent_mode_ready = 1U;
    if (strcmp(argv[1], "payload_ack") == 0) payload_reply = "SEND OK";
    if (strcmp(argv[1], "payload_reject") == 0) payload_reply = "ERROR";
    if (strcmp(argv[1], "payload_fail") == 0) payload_status = HAL_TIMEOUT;
    const bool sent = try_send_pending_shortmsg();
    assert(sent == (payload_status == HAL_OK));
    assert(s_shortmsg_attempt_count == 1U);
    if (strcmp(argv[1], "payload_wait") == 0)
    {
      assert(s_shortmsg_pending == 1U && s_shortmsg_waiting_ack == 1U);
      assert(s_shortmsg_last_result == GLIDER_SHORTMSG_RESULT_WAITING_ACK);
    }
    else
    {
      assert(s_shortmsg_pending == 0U && s_shortmsg_waiting_ack == 0U && s_return_to_rn);
      if (strcmp(argv[1], "payload_ack") == 0)
        assert(s_shortmsg_last_result == GLIDER_SHORTMSG_RESULT_SUCCESS && s_shortmsg_sent_count == 1U);
      if (strcmp(argv[1], "payload_reject") == 0)
        assert(s_shortmsg_last_result == GLIDER_SHORTMSG_RESULT_REJECTED && s_shortmsg_reject_count == 1U);
      if (strcmp(argv[1], "payload_fail") == 0)
        assert(s_shortmsg_last_result == GLIDER_SHORTMSG_RESULT_UART_ERROR && s_shortmsg_uart_fail_count == 1U);
    }
  }
  else if (strcmp(argv[1], "cold_start") == 0)
  {
    /* 卡号未知、RD 信号弱且没有历史坐标，仍持续给天线定位命令。 */
    run_tx(14000U);
    assert(s_local_card_id_known == 0 && s_signal_good == 0 && s_has_cached_fix == 0);
    assert(g_uart7_io_diag.rn_request_count >= 3U);
    assert(first_command(GLIDER_POSITION_TEST_CMD, 1) >= 0);
    assert(first_command(GLIDER_TRANSPARENT_MODE_CMD, 0) == -1);
    assert(count_command(GLIDER_QUERY_LOCAL_CARD_CMD) == 1U);
  }
  else if (strcmp(argv[1], "unknown_card") == 0 || strcmp(argv[1], "card_recovers") == 0)
  {
    receive("$GNRMC,090725.00,A,2247.77709,N,11402.13220,E,0.00,,261126,,,A,V*24\r");
    assert(s_has_cached_fix == 1U && s_local_card_id_known == 0U);
    recover_card = strcmp(argv[1], "card_recovers") == 0;
    run_tx(recover_card ? 14000U : 24000U);
    assert(count_command(GLIDER_QUERY_LOCAL_CARD_CMD) >= 2U);
    const int first_rn = first_command(GLIDER_POSITION_TEST_CMD, 1);
    assert(first_rn >= 0);
    int last_query = -1, last_rn = -1;
    for (unsigned i = 0; i < command_count; ++i)
    {
      if (strcmp(commands[i], GLIDER_QUERY_LOCAL_CARD_CMD) == 0) last_query = (int)i;
      if (strcmp(commands[i], GLIDER_POSITION_TEST_CMD) == 0 && results[i] == HAL_OK) last_rn = (int)i;
    }
    assert(last_query > first_rn && last_rn > last_query);
    assert(s_shortmsg_pending == 0U);
    if (recover_card)
    {
      assert(card_replied && tc_replied && send_replied);
      assert(s_local_card_id_known == 1U && s_shortmsg_sent_count == 1U);
      assert(first_command(GLIDER_TRANSPARENT_MODE_CMD, 1) > first_rn);
      assert(s_shortmsg_timeout_count == 0U);
    }
    else
    {
      assert(s_local_card_id_known == 0U && s_shortmsg_timeout_count == 1U);
      assert(first_command(GLIDER_TRANSPARENT_MODE_CMD, 0) == -1);
    }
  }
  else if (strcmp(argv[1], "queue_during_return") == 0)
  {
    cached_fix();
    finish_shortmsg_and_request_rn();
    try_queue_cached_shortmsg();
    assert(s_shortmsg_pending == 0U && s_return_to_rn);
    run_tx(3500U);
    assert(first_command(GLIDER_POSITION_TEST_CMD, 1) >= 0);
    assert(first_command(GLIDER_TRANSPARENT_MODE_CMD, 0) == -1);
  }
  else if (strcmp(argv[1], "late_tc") == 0)
  {
    receive("TC MODE");
    run_tx(3500U);
    assert(g_uart7_io_diag.tc_reply_count == 1);
    assert(first_command(GLIDER_POSITION_TEST_CMD, 1) >= 0);
    assert(s_tc_mode_active == 0 && s_shortmsg_pending == 0);
  }
  else if (strcmp(argv[1], "prompt") == 0)
  {
    s_shortmsg_pending = 1;
    s_tc_mode_requested = 1;
    receive("Tou Chuang mode!");
    assert(s_tc_mode_active == 1 && s_tc_mode_requested == 0);
    assert(g_uart7_io_diag.tc_reply_count == 1);
    receive("RN mode!");
    assert(g_uart7_io_diag.rn_reply_count == 1);
    assert(g_uart7_io_diag.last_rn_reply_ms == tick);
    assert(g_uart7_io_diag.rn_request_count == 0);
  }
  else if (strcmp(argv[1], "diagnostics") == 0)
  {
    const char *line = "$GNRMC,090725.00,A,2247.77709,N,11402.13220,E,0.00,,261126,,,A,V*24\r";
    for (unsigned i = 0; line[i]; ++i)
    { *rx_byte = (uint8_t)line[i]; HAL_UART_RxCpltCallback(&uart); }
    *rx_byte = '\n'; HAL_UART_RxCpltCallback(&uart);
    tick += 277890U;
    if (setjmp(escape_rx) == 0) GliderCore_RunRxTask();
    GliderIoDiagnostics d;
    GliderCore_CopyIoDiagnostics(&d);
    assert(d.rx_loops == 1 && d.rx_lines == 1 && d.gnss_lines == 1);
    assert(d.last_gnss_rx_ms == 50000U && d.last_gnss_wait_ms == 277890U);
    assert(d.max_lf_wait_ms == 277890U && d.uart_drop == 0);
    tick += 1000U;
    receive("RN mode!");
    GliderCore_CopyIoDiagnostics(&d);
    assert(d.max_rx_task_gap_ms == 1000U && d.rn_reply_count == 1);
    assert(d.last_gnss_wait_ms == 277890U && d.last_lf_wait_ms == 0);
  }
  else
  {
    cached_fix();
    if (strcmp(argv[1], "timeout") == 0)
    { s_shortmsg_pending = 1; s_tc_mode_active = 1; }
    else if (strcmp(argv[1], "success") == 0)
    {
      s_shortmsg_pending = 1;
      s_shortmsg_waiting_ack = 1;
      receive("SEND OK");
      assert(GliderCore_GetShortMsgSentCount() == 1);
    }
    else
    {
      finish_shortmsg_and_request_rn();
      if (strcmp(argv[1], "retry") == 0) rn_failures = 2;
    }
    run_tx(12000U);
    const int rn = first_command(GLIDER_POSITION_TEST_CMD, 1);
    const int tc = first_command(GLIDER_TRANSPARENT_MODE_CMD, 1);
    assert(rn >= 0 && tc > rn);
    assert((uint32_t)(sent_at[tc] - sent_at[rn]) >= GLIDER_RN_WINDOW_MS);
    assert(g_uart7_io_diag.rn_request_count >= 2);
    assert(g_uart7_io_diag.rn_reply_count == 0);
    if (strcmp(argv[1], "retry") == 0)
    { assert(first_command(GLIDER_POSITION_TEST_CMD, 0) < rn && s_tx_fail_count == 2); }
    if (strcmp(argv[1], "timeout") == 0) assert(s_shortmsg_timeout_count == 1);
  }
  assert(critical_depth == 0);
  return 0;
}
"""


class RdssModeRecoveryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = shutil.which("gcc") or "D:/msys64/mingw64/bin/gcc.exe"
        if not Path(compiler).is_file():
            raise unittest.SkipTest("需要主机 gcc 运行 UART7 状态机")
        tmp_root = ROOT.parent / ".buildtmp"
        tmp_root.mkdir(exist_ok=True)
        cls.tmp = tempfile.TemporaryDirectory(prefix="rdss_modes_", dir=tmp_root)
        cls.addClassCleanup(cls.tmp.cleanup)
        work = Path(cls.tmp.name)
        write_uart_fixture(work)
        (work / "harness.c").write_text(HARNESS, encoding="utf-8")
        cls.env = dict(os.environ)
        cls.env["PATH"] = str(Path(compiler).parent) + os.pathsep + cls.env.get("PATH", "")
        cls.env.update(TMP=str(work), TEMP=str(work), TMPDIR=str(work))
        cls.binary = work / ("rdss_modes.exe" if os.name == "nt" else "rdss_modes")
        result = subprocess.run(
            [compiler, "-std=c11", "-Wall", "-Wextra", "-Werror", "-include", str(work / "peers.h"),
             "-I", str(work), "-I", str(ROOT / "software/Glider-Core"),
             "-I", str(ROOT / "software/Glider-App/common"),
             str(ROOT / "software/Glider-Core/glider_rdss_codec.c"),
             str(ROOT / "software/Glider-App/common/glider_time.c"), str(work / "harness.c"),
             "-lm", "-o", str(cls.binary)], capture_output=True, text=True,
            encoding="utf-8", errors="replace", env=cls.env)
        if result.returncode:
            raise RuntimeError(result.stdout + result.stderr)

    def run_case(self, case):
        result = subprocess.run([str(self.binary), case], capture_output=True, text=True,
                                encoding="utf-8", errors="replace", env=self.env, timeout=10)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_late_tc_reply_cannot_trap_transmit_loop(self):
        self.run_case("late_tc")

    def test_real_module_tc_and_rn_prompts_have_separate_counters(self):
        self.run_case("prompt")

    def test_setup_timeout_gives_position_window_before_next_short_message(self):
        self.run_case("timeout")

    def test_successful_short_message_returns_to_position_first(self):
        self.run_case("success")

    def test_failed_rn_send_does_not_start_position_window(self):
        self.run_case("retry")

    def test_position_window_and_retry_cross_tick_wrap(self):
        self.run_case("wrap")

    def test_diagnostics_keep_arrival_and_processing_time_separate(self):
        self.run_case("diagnostics")

    def test_cold_start_gets_position_with_unknown_card_and_weak_rd_signal(self):
        self.run_case("cold_start")

    def test_unknown_card_queries_have_bounded_window_then_return_to_position(self):
        self.run_case("unknown_card")

    def test_card_recovery_allows_short_message_and_returns_to_position(self):
        self.run_case("card_recovers")

    def test_return_to_position_prevents_new_cached_message_from_queuing(self):
        self.run_case("queue_during_return")

    def test_ack_during_hal_send_survives_transmit_completion(self):
        self.run_case("payload_ack")

    def test_rejection_during_hal_send_survives_transmit_completion(self):
        self.run_case("payload_reject")

    def test_payload_send_failure_returns_to_position(self):
        self.run_case("payload_fail")

    def test_payload_send_without_reply_waits_for_ack(self):
        self.run_case("payload_wait")


if __name__ == "__main__":
    unittest.main()
