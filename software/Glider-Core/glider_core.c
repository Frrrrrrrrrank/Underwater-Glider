#include "glider_core.h"
#include "raw_capture.h"

#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "displacement_sensor.h"
#include "ethernet_uart_driver.h"
#include "glider_rdss_codec.h"
#include "glider_time.h"
#include "imu_core.h"
#include "pressure_sensor_driver.h"
#include "sbus_driver.h"

#include <stdio.h>
#include <string.h>

#define GLIDER_RX_RING_SIZE 512U
#define GLIDER_RX_LINE_GAP 0x100U
#define GLIDER_RX_LINE_SIZE 512U
#define GLIDER_RD_MODE_CMD "AT+TESTRD\r\n"
#define GLIDER_POSITION_TEST_CMD "AT+TESTRN\r\n"
#define GLIDER_TRANSPARENT_MODE_CMD "AT+TESTTC\r\n"
#define GLIDER_QUERY_LOCAL_CARD_CMD "$CCICA,0,00*7B\r\n"
#define GLIDER_QUERY_SIGNAL_CMD "$CCRMO,BSI,2,0*26\r\n"
#define GLIDER_QUERY_TARGET_CARD_CMD "AT+SENDTO?\r\n"
#define GLIDER_SET_CARD_CMD_FMT "AT+SENDTO=%s=\r\n"
#define GLIDER_TX_MODE_SIGNAL_POLL 0U
#define GLIDER_TX_MODE_POSITION_TEST 1U
#define GLIDER_TX_MODE_RECEIVE_ONLY 2U
/* Only edit this macro to change the target platform card ID. */
#define GLIDER_TARGET_CARD_ID "1462107"
#define GLIDER_PLATFORM_CARD_ID GLIDER_TARGET_CARD_ID
#define GLIDER_SIGNAL_STABLE_COUNT 2U
#define GLIDER_MODE_SWITCH_COOLDOWN_LINES 3U
#define GLIDER_CARD_QUERY_COOLDOWN_LOOPS 6U
#define GLIDER_RN_REFRESH_INTERVAL_MS 3000U
#define GLIDER_RN_WINDOW_MS 5000U
#define GLIDER_RELOCATE_INTERVAL_MS 180000U
#define GLIDER_SHORTMSG_SEND_INTERVAL_MS 30000U
#define GLIDER_TC_REQUEST_RETRY_MS 3000U
#define GLIDER_TC_ENTER_GRACE_MS 1200U
#define GLIDER_RD_MODE_RETRY_MS 1000U
#define GLIDER_SHORTMSG_ACK_TIMEOUT_MS 8000U
#define GLIDER_SHORTMSG_SETUP_TIMEOUT_MS 10000U

static UART_HandleTypeDef *s_uart = NULL;
/* 低8位保留原始字节。仅在行尾借用第9位，标明此前自上一入环行尾以来丢过字节。 */
static volatile uint16_t s_rx_ring[GLIDER_RX_RING_SIZE];
static volatile uint32_t s_rx_lf_tick_ms[GLIDER_RX_RING_SIZE];
static bool s_rx_gap_pending = false; /* 初始化后仅 UART7 接收中断写。 */
static volatile uint16_t s_rx_head = 0;
static volatile uint16_t s_rx_tail = 0;
static volatile uint8_t s_rx_byte = 0;

static volatile uint32_t s_rx_overflow_count = 0;
static volatile uint32_t s_rx_line_count = 0;
static volatile uint32_t s_rx_line_drop_count = 0;
static volatile uint32_t s_gnss_rejected_count = 0U;
static uint32_t s_gnss_sample_seq = 0U;
static volatile uint32_t s_tx_attempt_count = 0;
static volatile uint32_t s_tx_ok_count = 0;
static volatile uint32_t s_tx_fail_count = 0;
static volatile uint32_t s_tx_last_hal_status = 0;
static volatile uint32_t s_tx_last_uart_error = 0;
static volatile uint32_t s_shortmsg_sent_count = 0;
static volatile uint32_t s_shortmsg_attempt_count = 0;
static volatile uint32_t s_shortmsg_reject_count = 0;
static volatile uint32_t s_shortmsg_timeout_count = 0;
static volatile uint32_t s_shortmsg_uart_fail_count = 0;
static volatile uint32_t s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_IDLE;
static volatile uint32_t s_shortmsg_send_ok_count = 0U;
static volatile int32_t s_local_latitude_deg_e7 = 0;
static volatile int32_t s_local_longitude_deg_e7 = 0;
static volatile uint32_t s_bdpwi_signal_available = 0;
static char s_last_tx_text[32] = {0};
static char s_last_shortmsg_payload[96] = {0};

volatile GliderTargetCoordinate g_target_coordinate = {0};
volatile uint32_t g_rdss_fix_update_count = 0U;
volatile uint32_t g_rdss_rn_request_count = 0U;
volatile GliderIoDiagnostics g_uart7_io_diag = {0};

typedef struct
{
  volatile uint32_t signal_good;
  volatile uint32_t tx_mode;
  char local_card_id[24];
  volatile uint32_t local_card_id_known;
  volatile uint32_t local_card_mismatch;
  volatile uint32_t transparent_mode_ready;
  volatile uint32_t tc_mode_requested;
  volatile uint32_t tc_mode_active;
  volatile uint32_t rn_mode_active;
  volatile uint32_t rd_mode_active;
  volatile uint32_t shortmsg_pending;
  volatile uint32_t shortmsg_waiting_ack;
  char current_target_card[24];
  volatile uint32_t current_target_card_known;
  volatile uint32_t current_target_card_match;
  volatile uint32_t target_card_query_attempted;
  char pending_shortmsg_payload[96];
  volatile uint32_t has_cached_fix;
  char cached_shortmsg_payload[96];
  volatile uint32_t signal_good_streak;
  volatile uint32_t signal_bad_streak;
  volatile uint32_t mode_switch_cooldown;
  volatile uint32_t card_query_cooldown;
} GliderLastState;

static GliderLastState s_last = {
    0U,
    GLIDER_TX_MODE_SIGNAL_POLL,
    {0},
    0U,
    0U,
    0U,
    0U,
    0U,
    0U,
    0U,
    0U,
    0U,
    {0},
    0U,
    0U,
    0U,
    {0},
    0U,
    {0},
    0U,
    0U,
    0U,
    0U};

#define s_signal_good s_last.signal_good
#define s_tx_mode s_last.tx_mode
#define s_local_card_id s_last.local_card_id
#define s_local_card_id_known s_last.local_card_id_known
#define s_local_card_mismatch s_last.local_card_mismatch
#define s_transparent_mode_ready s_last.transparent_mode_ready
#define s_tc_mode_requested s_last.tc_mode_requested
#define s_tc_mode_active s_last.tc_mode_active
#define s_rn_mode_active s_last.rn_mode_active
#define s_rd_mode_active s_last.rd_mode_active
#define s_shortmsg_pending s_last.shortmsg_pending
#define s_shortmsg_waiting_ack s_last.shortmsg_waiting_ack
#define s_current_target_card s_last.current_target_card
#define s_current_target_card_known s_last.current_target_card_known
#define s_current_target_card_match s_last.current_target_card_match
#define s_target_card_query_attempted s_last.target_card_query_attempted
#define s_pending_shortmsg_payload s_last.pending_shortmsg_payload
#define s_has_cached_fix s_last.has_cached_fix
#define s_cached_shortmsg_payload s_last.cached_shortmsg_payload
#define s_signal_good_streak s_last.signal_good_streak
#define s_signal_bad_streak s_last.signal_bad_streak
#define s_mode_switch_cooldown s_last.mode_switch_cooldown
#define s_card_query_cooldown s_last.card_query_cooldown

static volatile uint32_t s_last_valid_fix_tick = 0U;
static volatile uint32_t s_last_rn_request_tick = 0U;
/* 短信结束后先实际发出 RN，再留出有界定位窗口。 */
static volatile bool s_return_to_rn = false;
static volatile bool s_rn_window_started = false;
static uint32_t s_rn_window_start_ms = 0U;
static volatile uint32_t s_last_shortmsg_try_tick = 0U;
static uint32_t s_last_send_cycle_tick = 0U;
static bool s_send_cycle_started = false;
static bool s_payload_attempted = false;
static volatile uint32_t s_last_tc_request_tick = 0U;
static volatile uint32_t s_last_rd_request_tick = 0U;
static char s_line_buffer[GLIDER_RX_LINE_SIZE];
static size_t s_line_len = 0;
static bool s_line_overflowed = false;
/* 原始行独立组装，不改变既有decoder去CR/字符串/超长丢行行为。 */
static uint8_t s_raw_line[RAW_CAPTURE_KEEP_MAX];
static uint32_t s_raw_src_len;
static uint16_t s_raw_kept_len;
static GliderRdssDecodedFrame s_decoded_frame;

static const char *s_boot_test_cmds[] = {
  "AT\r\n",
  "ATI\r\n",
  "AT+CSQ\r\n"
};

static void update_local_card_id(const char *parsed);

static void cache_target_coordinate(const GliderRdssDecodedFrame *frame)
{
  size_t i = 0U;

  if (frame == NULL || !frame->is_bds_command || !frame->bds_command.valid)
  {
    return;
  }

  g_target_coordinate.valid = 0U;
  for (i = 0U; i < sizeof(g_target_coordinate.source_card); i++)
  {
    g_target_coordinate.source_card[i] = frame->bds_command.sender_card[i];
  }
  g_target_coordinate.latitude_deg_e7 = frame->bds_command.latitude_deg_e7;
  g_target_coordinate.longitude_deg_e7 = frame->bds_command.longitude_deg_e7;
  g_target_coordinate.latitude_deg = ((float)frame->bds_command.latitude_deg_e7) / 10000000.0f;
  g_target_coordinate.longitude_deg = ((float)frame->bds_command.longitude_deg_e7) / 10000000.0f;
  g_target_coordinate.last_update_tick = HAL_GetTick();
  g_target_coordinate.update_count++;
  g_target_coordinate.valid = 1U;
}

static void request_rd_mode_soft(uint32_t now)
{
  if (s_rd_mode_active != 0U)
  {
    return;
  }

  if (s_last_rd_request_tick != 0U && (now - s_last_rd_request_tick) < GLIDER_RD_MODE_RETRY_MS)
  {
    return;
  }

  if (GliderCore_SendText(GLIDER_RD_MODE_CMD) == HAL_OK)
  {
    s_last_rd_request_tick = now;
  }
}

static char to_upper_ascii(char ch)
{
  if (ch >= 'a' && ch <= 'z')
  {
    return (char)(ch - ('a' - 'A'));
  }
  return ch;
}

static bool text_contains_token(const char *text, const char *token)
{
  size_t i = 0U;
  size_t j = 0U;

  if (text == NULL || token == NULL || token[0] == '\0')
  {
    return false;
  }

  for (i = 0U; text[i] != '\0'; i++)
  {
    for (j = 0U; token[j] != '\0'; j++)
    {
      if (text[i + j] == '\0')
      {
        return false;
      }
      if (to_upper_ascii(text[i + j]) != to_upper_ascii(token[j]))
      {
        break;
      }
    }
    if (token[j] == '\0')
    {
      return true;
    }
  }

  return false;
}

static bool raw_extract_csv_field(const char *text, uint32_t index, const char **field_start, size_t *field_len)
{
  uint32_t current_index = 0U;
  const char *cursor = NULL;
  const char *field = NULL;

  if (text == NULL || field_start == NULL || field_len == NULL)
  {
    return false;
  }

  cursor = text;
  if (*cursor == '$')
  {
    cursor++;
  }

  while (*cursor != '\0' && *cursor != ',')
  {
    cursor++;
  }

  if (*cursor == ',')
  {
    cursor++;
  }

  field = cursor;
  while (*cursor != '\0' && *cursor != '*')
  {
    if (*cursor == ',')
    {
      if (current_index == index)
      {
        *field_start = field;
        *field_len = (size_t)(cursor - field);
        return true;
      }
      current_index++;
      cursor++;
      field = cursor;
      continue;
    }
    cursor++;
  }

  if (current_index == index)
  {
    *field_start = field;
    *field_len = (size_t)(cursor - field);
    return true;
  }

  return false;
}

static bool try_parse_local_card_from_bdici(const char *line)
{
  const char *field = NULL;
  size_t field_len = 0U;
  char parsed[24] = {0};
  size_t i = 0U;

  if (line == NULL || !text_contains_token(line, "BDICI"))
  {
    return false;
  }

  if (!raw_extract_csv_field(line, 0U, &field, &field_len) || field_len < 6U || field_len > 8U || field_len >= sizeof(parsed))
  {
    return false;
  }

  for (i = 0U; i < field_len; i++)
  {
    if (field[i] < '0' || field[i] > '9')
    {
      return false;
    }
    parsed[i] = field[i];
  }
  parsed[field_len] = '\0';

  if (strcmp(parsed, "2097151") == 0)
  {
    return false;
  }

  update_local_card_id(parsed);
  return true;
}

static bool try_parse_signal_from_bdbsi(const char *line, uint32_t *has_good_signal)
{
  const char *field = NULL;
  size_t field_len = 0U;
  uint32_t index = 0U;
  uint32_t beam_value = 0U;
  uint32_t strong_beam_count = 0U;

  if (has_good_signal == NULL)
  {
    return false;
  }

  *has_good_signal = 0U;
  if (line == NULL || !text_contains_token(line, "BDBSI"))
  {
    return false;
  }

  for (index = 2U; index < 12U; index++)
  {
    if (!raw_extract_csv_field(line, index, &field, &field_len) || field_len != 1U)
    {
      continue;
    }

    if (field[0] < '0' || field[0] > '4')
    {
      continue;
    }

    beam_value = (uint32_t)(field[0] - '0');
    if (beam_value >= 4U)
    {
      strong_beam_count++;
    }
  }

  *has_good_signal = (strong_beam_count > 0U) ? 1U : 0U;
  return true;
}

static void update_signal_state(uint32_t new_signal_good)
{
  if (new_signal_good != 0U)
  {
    s_signal_good_streak++;
    s_signal_bad_streak = 0U;
    if (s_signal_good_streak > GLIDER_SIGNAL_STABLE_COUNT)
    {
      s_signal_good_streak = GLIDER_SIGNAL_STABLE_COUNT;
    }
  }
  else
  {
    s_signal_bad_streak++;
    s_signal_good_streak = 0U;
    if (s_signal_bad_streak > GLIDER_SIGNAL_STABLE_COUNT)
    {
      s_signal_bad_streak = GLIDER_SIGNAL_STABLE_COUNT;
    }
  }

  if (s_signal_good_streak >= GLIDER_SIGNAL_STABLE_COUNT)
  {
    s_signal_good = 1U;
  }
  else if (s_signal_bad_streak >= GLIDER_SIGNAL_STABLE_COUNT)
  {
    s_signal_good = 0U;
  }

  if (s_mode_switch_cooldown == 0U && s_shortmsg_pending == 0U && s_tc_mode_active == 0U && s_tc_mode_requested == 0U)
  {
    if (s_signal_good_streak >= GLIDER_SIGNAL_STABLE_COUNT && s_tx_mode != GLIDER_TX_MODE_POSITION_TEST)
    {
      s_tx_mode = GLIDER_TX_MODE_POSITION_TEST;
      s_mode_switch_cooldown = GLIDER_MODE_SWITCH_COOLDOWN_LINES;
    }
    /* RD 短报文信号弱时仍继续 RN 定位，短信发送窗口独立检查 RD 信号。 */
  }
}

static bool try_parse_target_card_from_sendto(const char *line)
{
  size_t i = 0U;
  size_t start = 0U;
  size_t len = 0U;
  size_t best_start = 0U;
  size_t best_len = 0U;
  char parsed[24] = {0};

  if (line == NULL || !text_contains_token(line, "SENDTO"))
  {
    return false;
  }

  while (line[i] != '\0')
  {
    if (line[i] >= '0' && line[i] <= '9')
    {
      start = i;
      while (line[i] >= '0' && line[i] <= '9')
      {
        i++;
      }
      len = i - start;
      if (len >= 6U && len <= 8U)
      {
        best_start = start;
        best_len = len;
      }
    }
    else
    {
      i++;
    }
  }

  if (best_len == 0U || best_len >= sizeof(parsed))
  {
    return false;
  }

  for (i = 0U; i < best_len; i++)
  {
    parsed[i] = line[best_start + i];
  }
  parsed[best_len] = '\0';

  strncpy(s_current_target_card, parsed, sizeof(s_current_target_card) - 1U);
  s_current_target_card[sizeof(s_current_target_card) - 1U] = '\0';
  s_current_target_card_known = 1U;
  s_current_target_card_match = (strcmp(parsed, GLIDER_PLATFORM_CARD_ID) == 0) ? 1U : 0U;
  return true;
}

static void update_local_card_id(const char *parsed)
{
  if (parsed == NULL || parsed[0] == '\0')
  {
    return;
  }

  if (s_local_card_id_known == 0U)
  {
    strncpy(s_local_card_id, parsed, sizeof(s_local_card_id) - 1U);
    s_local_card_id[sizeof(s_local_card_id) - 1U] = '\0';
    s_local_card_id_known = 1U;
    s_local_card_mismatch = 0U;
    return;
  }

  if (strncmp(parsed, s_local_card_id, sizeof(s_local_card_id)) == 0)
  {
    s_local_card_mismatch = 0U;
  }
  else
  {
    s_local_card_mismatch = 1U;
  }
}

static bool cache_coordinate_shortmsg(const GliderRdssDecodedFrame *frame)
{
  char payload[96] = {0};
  int written = 0;
  int sign_lat = 0;
  int sign_lon = 0;
  uint32_t abs_lat = 0U;
  uint32_t abs_lon = 0U;
  uint32_t lat_ten_thousandths = 0U;
  uint32_t lon_ten_thousandths = 0U;

  if (frame == NULL)
  {
    return false;
  }

  sign_lat = (frame->gnrmc.latitude_deg_e7 >= 0) ? 1 : -1;
  sign_lon = (frame->gnrmc.longitude_deg_e7 >= 0) ? 1 : -1;
  abs_lat = (uint32_t)((sign_lat > 0) ? frame->gnrmc.latitude_deg_e7 : -frame->gnrmc.latitude_deg_e7);
  abs_lon = (uint32_t)((sign_lon > 0) ? frame->gnrmc.longitude_deg_e7 : -frame->gnrmc.longitude_deg_e7);
  lat_ten_thousandths = (abs_lat + 500U) / 1000U;
  lon_ten_thousandths = (abs_lon + 500U) / 1000U;

  written = snprintf(
      payload,
      sizeof(payload),
      "LAT=%c%lu.%04lu,LON=%c%lu.%04lu",
      (sign_lat > 0) ? '+' : '-',
      (unsigned long)(lat_ten_thousandths / 10000U),
      (unsigned long)(lat_ten_thousandths % 10000U),
      (sign_lon > 0) ? '+' : '-',
      (unsigned long)(lon_ten_thousandths / 10000U),
      (unsigned long)(lon_ten_thousandths % 10000U));

  if (written <= 0 || (size_t)written >= sizeof(payload))
  {
    return false;
  }

  strncpy(s_cached_shortmsg_payload, payload, sizeof(s_cached_shortmsg_payload) - 1U);
  s_cached_shortmsg_payload[sizeof(s_cached_shortmsg_payload) - 1U] = '\0';
  s_local_latitude_deg_e7 = frame->gnrmc.latitude_deg_e7;
  s_local_longitude_deg_e7 = frame->gnrmc.longitude_deg_e7;
  s_has_cached_fix = 1U;
  s_last_valid_fix_tick = HAL_GetTick();
  g_rdss_fix_update_count++;
  return true;
}

static bool cached_fix_expired(uint32_t now)
{
  if (s_has_cached_fix == 0U || s_last_valid_fix_tick == 0U)
  {
    return false;
  }

  return ((now - s_last_valid_fix_tick) >= GLIDER_RELOCATE_INTERVAL_MS);
}

static void finish_shortmsg_and_request_rn(void)
{
  taskENTER_CRITICAL();
  s_pending_shortmsg_payload[0] = '\0';
  s_shortmsg_pending = 0U;
  s_shortmsg_waiting_ack = 0U;
  s_transparent_mode_ready = 0U;
  s_tc_mode_active = 0U;
  s_tc_mode_requested = 0U;
  s_rn_mode_active = 0U;
  s_target_card_query_attempted = 0U;
  s_tx_mode = GLIDER_TX_MODE_POSITION_TEST;
  s_last_rn_request_tick = 0U;
  s_return_to_rn = true;
  s_rn_window_started = false;
  taskEXIT_CRITICAL();
}

static void request_rn_mode(uint32_t now)
{
  if (s_last_rn_request_tick != 0U &&
      (now - s_last_rn_request_tick) < GLIDER_RN_REFRESH_INTERVAL_MS)
  {
    return;
  }
  if (GliderCore_SendText(GLIDER_POSITION_TEST_CMD) == HAL_OK)
  {
    const uint32_t sent_ms = HAL_GetTick();
    taskENTER_CRITICAL();
    s_last_rn_request_tick = sent_ms;
    if (s_return_to_rn && !s_rn_window_started)
    {
      s_rn_window_start_ms = sent_ms;
      s_rn_window_started = true;
    }
    g_rdss_rn_request_count++;
    g_uart7_io_diag.rn_request_count = g_rdss_rn_request_count;
    g_uart7_io_diag.last_rn_request_ms = sent_ms;
    taskEXIT_CRITICAL();
  }
}

static void invalidate_cached_fix_and_request_relocate(void)
{
  s_has_cached_fix = 0U;
  s_cached_shortmsg_payload[0] = '\0';
  finish_shortmsg_and_request_rn();
}

static void try_queue_cached_shortmsg(void)
{
  uint32_t now = HAL_GetTick();

  if (s_shortmsg_pending != 0U || s_shortmsg_waiting_ack != 0U)
  {
    return;
  }

  if (cached_fix_expired(now))
  {
    if (s_shortmsg_waiting_ack == 0U)
    {
      invalidate_cached_fix_and_request_relocate();
    }
    return;
  }

  if (s_shortmsg_pending != 0U || s_has_cached_fix == 0U)
  {
    return;
  }

  /* Gate both successful sends and failed setup cycles; subtraction handles wrap. */
  if (s_send_cycle_started &&
      ((now - s_last_send_cycle_tick) < GLIDER_SHORTMSG_SEND_INTERVAL_MS ||
       (s_payload_attempted &&
        (now - s_last_shortmsg_try_tick) < GLIDER_SHORTMSG_SEND_INTERVAL_MS)))
  {
    return;
  }

  /* RX 可以在上述检查之后要求返回 RN；提交短信前再次检查并原子复制缓存。 */
  taskENTER_CRITICAL();
  if (s_return_to_rn || s_shortmsg_pending != 0U || s_has_cached_fix == 0U)
  {
    taskEXIT_CRITICAL();
    return;
  }
  s_last_send_cycle_tick = now;
  s_send_cycle_started = true;
  strncpy(s_pending_shortmsg_payload, s_cached_shortmsg_payload, sizeof(s_pending_shortmsg_payload) - 1U);
  s_pending_shortmsg_payload[sizeof(s_pending_shortmsg_payload) - 1U] = '\0';
  s_shortmsg_pending = 1U;
  s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_PENDING;
  taskEXIT_CRITICAL();
}

static bool try_send_pending_shortmsg(void)
{
  char cmd[48] = {0};
  int written = 0;
  uint32_t now = HAL_GetTick();

  if (s_shortmsg_pending == 0U)
  {
    return false;
  }

  /* ACK timeout must run even if signal or mode flags changed. */
  if (s_shortmsg_waiting_ack != 0U)
  {
    if ((now - s_last_shortmsg_try_tick) >= GLIDER_SHORTMSG_ACK_TIMEOUT_MS)
    {
      s_shortmsg_timeout_count++;
      s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_TIMEOUT;
      finish_shortmsg_and_request_rn();
    }
    return false;
  }
  if ((now - s_last_send_cycle_tick) >= GLIDER_SHORTMSG_SETUP_TIMEOUT_MS)
  {
    s_shortmsg_timeout_count++;
    s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_TIMEOUT;
    finish_shortmsg_and_request_rn();
    return false;
  }

  if (s_signal_good == 0U || s_local_card_id_known == 0U || s_local_card_mismatch != 0U)
  {
    /* RN does not provide RD signal reports: refresh them in the send window. */
    if (s_signal_good == 0U &&
        (now - s_last_rd_request_tick) >= GLIDER_RD_MODE_RETRY_MS)
    {
      (void)GliderCore_SendText(GLIDER_RD_MODE_CMD);
      (void)GliderCore_SendText(GLIDER_QUERY_SIGNAL_CMD);
      s_last_rd_request_tick = now;
    }
    if (s_local_card_id_known == 0U || s_local_card_mismatch != 0U)
    {
      if (s_card_query_cooldown == 0U)
      {
        uint32_t now = HAL_GetTick();
        request_rd_mode_soft(now);
        (void)GliderCore_SendText(GLIDER_QUERY_LOCAL_CARD_CMD);
        s_card_query_cooldown = GLIDER_CARD_QUERY_COOLDOWN_LOOPS;
      }
    }
    return false;
  }

  if (s_tc_mode_active == 0U)
  {
    if (s_tc_mode_requested == 0U)
    {
      if (GliderCore_SendText(GLIDER_TRANSPARENT_MODE_CMD) == HAL_OK)
      {
        s_tc_mode_requested = 1U;
        s_last_tc_request_tick = HAL_GetTick();
      }
    }
    else
    {
      uint32_t now = HAL_GetTick();

      /* Fallback: some modules do not print a stable TC prompt immediately.
       * Keep timed promotion to avoid being stuck forever in requested state. */
      if ((now - s_last_tc_request_tick) >= GLIDER_TC_ENTER_GRACE_MS)
      {
        s_tc_mode_active = 1U;
        s_rn_mode_active = 0U;
        s_rd_mode_active = 0U;
        s_transparent_mode_ready = 0U;
        s_tc_mode_requested = 0U;
        return false;
      }

      if ((now - s_last_tc_request_tick) >= GLIDER_TC_REQUEST_RETRY_MS)
      {
        if (GliderCore_SendText(GLIDER_TRANSPARENT_MODE_CMD) == HAL_OK)
        {
          s_last_tc_request_tick = now;
        }
      }
    }
    return false;
  }

  if (s_transparent_mode_ready == 0U)
  {
    written = snprintf(cmd, sizeof(cmd), GLIDER_SET_CARD_CMD_FMT, GLIDER_PLATFORM_CARD_ID);
    if (written <= 0 || (size_t)written >= sizeof(cmd))
    {
      return false;
    }
    if (GliderCore_SendText(cmd) != HAL_OK)
    {
      return false;
    }

    strncpy(s_current_target_card, GLIDER_PLATFORM_CARD_ID, sizeof(s_current_target_card) - 1U);
    s_current_target_card[sizeof(s_current_target_card) - 1U] = '\0';
    s_current_target_card_known = 1U;
    s_current_target_card_match = 1U;
    s_target_card_query_attempted = 0U;
    s_transparent_mode_ready = 1U;
    return false;
  }

  /* RX 优先级更高，可能在 HAL 发送返回前已经收到确认。
   * 先发布等待状态，并复制本次载荷，防止 RX 收尾清空 HAL 正在读的缓冲。 */
  char payload[sizeof(s_pending_shortmsg_payload)];
  uint32_t send_cycle_tick;
  taskENTER_CRITICAL();
  if (s_shortmsg_pending == 0U || s_return_to_rn ||
      s_tc_mode_active == 0U || s_transparent_mode_ready == 0U)
  {
    taskEXIT_CRITICAL();
    return false;
  }
  memcpy(payload, s_pending_shortmsg_payload, sizeof(payload));
  send_cycle_tick = s_last_send_cycle_tick;
  s_last_shortmsg_try_tick = HAL_GetTick();
  s_payload_attempted = true;
  s_shortmsg_waiting_ack = 1U;
  s_shortmsg_attempt_count++;
  s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_WAITING_ACK;
  taskEXIT_CRITICAL();

  const HAL_StatusTypeDef send_status = GliderCore_SendText(payload);
  taskENTER_CRITICAL();
  if (send_status != HAL_OK) s_shortmsg_uart_fail_count++;
  /* 只更新仍等待本轮应答的状态，RX 已结束的成功或拒绝结果直接保留。 */
  if (s_last_send_cycle_tick == send_cycle_tick &&
      s_shortmsg_pending != 0U && s_shortmsg_waiting_ack != 0U)
  {
    if (send_status == HAL_OK)
    {
      s_last_shortmsg_try_tick = HAL_GetTick();
    }
    else
    {
      s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_UART_ERROR;
      finish_shortmsg_and_request_rn();
    }
  }
  taskEXIT_CRITICAL();
  return send_status == HAL_OK;
}

static bool is_valid_gnrmc_fix(const GliderRdssDecodedFrame *frame)
{
  int32_t lat = 0;
  int32_t lon = 0;

  if (frame == NULL)
  {
    return false;
  }

  if (!frame->is_gnrmc || !frame->gnrmc.status_valid || !frame->gnrmc.latitude_valid || !frame->gnrmc.longitude_valid)
  {
    return false;
  }

  lat = frame->gnrmc.latitude_deg_e7;
  lon = frame->gnrmc.longitude_deg_e7;
  if (lat < -900000000 || lat > 900000000 || lon < -1800000000 || lon > 1800000000)
  {
    return false;
  }

  return !(lat == 0 && lon == 0);
}

static bool ring_pop(uint16_t *out, uint32_t *lf_tick_ms)
{
  uint16_t tail = 0;

  if (out == NULL || lf_tick_ms == NULL)
  {
    return false;
  }

  if (s_rx_tail == s_rx_head)
  {
    return false;
  }

  tail = s_rx_tail;
  *out = s_rx_ring[tail];
  /* 先复制行尾同槽时间，再释放 tail；中断复用此槽也不会覆盖本行时间。 */
  if ((uint8_t)*out == '\n') *lf_tick_ms = s_rx_lf_tick_ms[tail];
  s_rx_tail = (uint16_t)((tail + 1U) % GLIDER_RX_RING_SIZE);
  return true;
}

static void ring_push(const uint8_t data)
{
  uint16_t next = (uint16_t)((s_rx_head + 1U) % GLIDER_RX_RING_SIZE);
  uint16_t entry = data;

  if (next == s_rx_tail)
  {
    s_rx_overflow_count++;
    s_rx_gap_pending = true;
    return;
  }

  if (data == '\n')
  {
    /* ISR 只读 HAL 的32位毫秒 tick，不调用任务时钟。元数据写完才发布 head。 */
    s_rx_lf_tick_ms[s_rx_head] = HAL_GetTick();
    if (s_rx_gap_pending) entry |= GLIDER_RX_LINE_GAP;
    s_rx_gap_pending = false;
  }
  s_rx_ring[s_rx_head] = entry;
  s_rx_head = next;
}

static void process_line(const char *line, uint64_t gnss_rx_us, bool gnss_line_ok)
{
  uint32_t new_signal_good = 0U;
  GnssSample gnss_sample;

  if (line == NULL)
  {
    return;
  }

  if (!GliderRdssCodec_TryDecodeLine(line, &s_decoded_frame))
  {
    return;
  }

  s_rx_line_count++;
  /* 发布本次定位或显式无定位事件，不能把 180 秒短信缓存重新当成新观测。
   * 前缀也覆盖因校验文本畸形而退化成普通文本的 RMC。 */
  if (strncmp(s_decoded_frame.text, "$GNRMC", 6U) == 0 &&
      (s_decoded_frame.text[6] == ',' || s_decoded_frame.text[6] == '*' ||
       s_decoded_frame.text[6] == '\0'))
  {
    if (gnss_line_ok && GliderRdssCodec_TryMakeGnssSample(&s_decoded_frame, gnss_rx_us,
                                                          s_gnss_sample_seq + 1U, &gnss_sample))
    {
      s_gnss_sample_seq = gnss_sample.seq;
      GliderCore_OnGnssSample(&gnss_sample);
    }
    else
    {
      s_gnss_rejected_count++;
    }
  }
  cache_target_coordinate(&s_decoded_frame);
  if (s_mode_switch_cooldown > 0U)
  {
    s_mode_switch_cooldown--;
  }

  if (s_decoded_frame.is_rd_mode)
  {
    s_rd_mode_active = 1U;
    s_rn_mode_active = 0U;
    s_tc_mode_active = 0U;
    s_tc_mode_requested = 0U;
    s_transparent_mode_ready = 0U;
  }

  if (text_contains_token(s_decoded_frame.text, "TC MODE") ||
      text_contains_token(s_decoded_frame.text, "TCMODE") ||
      text_contains_token(s_decoded_frame.text, "TOU CHUANG MODE"))
  {
    taskENTER_CRITICAL();
    g_uart7_io_diag.tc_reply_count++;
    taskEXIT_CRITICAL();
    s_tc_mode_active = 1U;
    s_tc_mode_requested = 0U;
    s_rn_mode_active = 0U;
    s_rd_mode_active = 0U;
    s_transparent_mode_ready = 0U;
    s_target_card_query_attempted = 0U;
  }

  if (s_tc_mode_requested != 0U && s_tc_mode_active == 0U && text_contains_token(s_decoded_frame.text, "OK"))
  {
    s_tc_mode_active = 1U;
    s_tc_mode_requested = 0U;
    s_rn_mode_active = 0U;
    s_rd_mode_active = 0U;
    s_transparent_mode_ready = 0U;
    s_target_card_query_attempted = 0U;
  }

  if (text_contains_token(s_decoded_frame.text, "ERROR"))
  {
    if (s_shortmsg_pending != 0U)
    {
      s_shortmsg_reject_count++;
      s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_REJECTED;
    }
    s_tc_mode_active = 0U;
    s_tc_mode_requested = 0U;
    s_transparent_mode_ready = 0U;
    s_shortmsg_waiting_ack = 0U;
    if (s_shortmsg_pending != 0U)
    {
      finish_shortmsg_and_request_rn();
    }
  }

  if (try_parse_target_card_from_sendto(s_decoded_frame.text))
  {
    s_target_card_query_attempted = 0U;
  }

  if (s_shortmsg_waiting_ack != 0U)
  {
    if (text_contains_token(s_decoded_frame.text, "SEND OK"))
    {
      strncpy(s_last_shortmsg_payload, s_pending_shortmsg_payload, sizeof(s_last_shortmsg_payload) - 1U);
      s_last_shortmsg_payload[sizeof(s_last_shortmsg_payload) - 1U] = '\0';
      s_shortmsg_pending = 0U;
      s_shortmsg_waiting_ack = 0U;
      s_shortmsg_sent_count++;
      s_shortmsg_send_ok_count++;
      s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_SUCCESS;
      finish_shortmsg_and_request_rn();
      if (cached_fix_expired(HAL_GetTick()))
      {
        invalidate_cached_fix_and_request_relocate();
      }
    }
    else if (text_contains_token(s_decoded_frame.text, "BDFKI") && text_contains_token(s_decoded_frame.text, "TXA"))
    {
      s_shortmsg_waiting_ack = 0U;
      if (text_contains_token(s_decoded_frame.text, ",Y,Y,") || text_contains_token(s_decoded_frame.text, ",TXA,Y,"))
      {
        strncpy(s_last_shortmsg_payload, s_pending_shortmsg_payload, sizeof(s_last_shortmsg_payload) - 1U);
        s_last_shortmsg_payload[sizeof(s_last_shortmsg_payload) - 1U] = '\0';
        s_shortmsg_pending = 0U;
        s_shortmsg_sent_count++;
        s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_SUCCESS;
        if (cached_fix_expired(HAL_GetTick()))
        {
          invalidate_cached_fix_and_request_relocate();
        }
      }
      else
      {
        s_shortmsg_reject_count++;
        s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_REJECTED;
        s_transparent_mode_ready = 0U;
      }
      finish_shortmsg_and_request_rn();
    }
  }

  if (try_parse_local_card_from_bdici(s_decoded_frame.text))
  {
    s_rd_mode_active = 1U;
    s_rn_mode_active = 0U;
  }

  if (try_parse_signal_from_bdbsi(s_decoded_frame.text, &new_signal_good))
  {
    s_rd_mode_active = 1U;
    s_rn_mode_active = 0U;
    if (s_bdpwi_signal_available == 0U)
    {
      update_signal_state(new_signal_good);
    }
  }

  if (s_decoded_frame.is_bdpwi)
  {
    s_rd_mode_active = 1U;
    s_rn_mode_active = 0U;
    s_bdpwi_signal_available = 1U;
    update_signal_state(s_decoded_frame.bdpwi.signal_good ? 1U : 0U);
  }

  if (s_decoded_frame.is_rn_mode || s_decoded_frame.is_gnrmc)
  {
    if (s_decoded_frame.is_rn_mode)
    {
      taskENTER_CRITICAL();
      g_uart7_io_diag.rn_reply_count++;
      g_uart7_io_diag.last_rn_reply_ms = g_uart7_io_diag.last_lf_rx_ms;
      taskEXIT_CRITICAL();
    }
    /* Cache fixes even while switching modes, but do not let queued RN
     * output cancel an active send window or its ACK timeout. */
    s_rn_mode_active = 1U;
    s_rd_mode_active = 0U;
    if (s_shortmsg_pending == 0U &&
        (s_tc_mode_active != 0U || s_tc_mode_requested != 0U))
    {
      s_tc_mode_active = 0U;
      s_tc_mode_requested = 0U;
      s_transparent_mode_ready = 0U;
      s_shortmsg_waiting_ack = 0U;
      s_target_card_query_attempted = 0U;
    }
    if (s_decoded_frame.is_rn_mode && s_tx_mode == GLIDER_TX_MODE_SIGNAL_POLL)
    {
      s_tx_mode = GLIDER_TX_MODE_POSITION_TEST;
    }

    if (s_decoded_frame.is_gnrmc)
    {
      if (is_valid_gnrmc_fix(&s_decoded_frame))
      {
        (void)cache_coordinate_shortmsg(&s_decoded_frame);
      }
    }
  }

  /* The TX task owns scheduling; RX only updates decoded state. */

  GliderCore_OnDecodedFrame(&s_decoded_frame);

  if (s_decoded_frame.type == GLIDER_RDSS_FRAME_HEX_BINARY)
  {
    GliderCore_OnBinaryFrame(s_decoded_frame.payload, s_decoded_frame.payload_len);
    return;
  }

  GliderCore_OnTextFrame(s_decoded_frame.text);
}

static void process_rx_byte(uint16_t entry, uint32_t lf_tick_ms)
{
  const uint8_t byte = (uint8_t)entry;
  uint64_t gnss_rx_us = 0U;
  bool gnss_line_ok = false;
  if (byte == '\n')
  {
    const uint64_t assembled_us = GliderTime_NowUs();
    const uint64_t assembled_ms = assembled_us / 1000ULL;
    const uint32_t wait_ms = (uint32_t)assembled_ms - lf_tick_ms;
    taskENTER_CRITICAL();
    g_uart7_io_diag.rx_lines++;
    g_uart7_io_diag.last_lf_rx_ms = lf_tick_ms;
    g_uart7_io_diag.last_lf_task_ms = (uint32_t)assembled_ms;
    g_uart7_io_diag.last_lf_wait_ms = wait_ms;
    if (wait_ms > g_uart7_io_diag.max_lf_wait_ms) g_uart7_io_diag.max_lf_wait_ms = wait_ms;
    /* 包含跨环满缺口的可识别 RMC 行，便于把输入丢失与导航拒绝关联。 */
    if (s_raw_kept_len >= 7U && memcmp(s_raw_line, "$GNRMC,", 7U) == 0)
    {
      g_uart7_io_diag.gnss_lines++;
      g_uart7_io_diag.last_gnss_rx_ms = lf_tick_ms;
      g_uart7_io_diag.last_gnss_wait_ms = wait_ms;
      if (wait_ms > g_uart7_io_diag.max_gnss_wait_ms) g_uart7_io_diag.max_gnss_wait_ms = wait_ms;
    }
    taskEXIT_CRITICAL();
    /* 两个时刻用同一 HAL 毫秒时基；无符号差可跨一次32位回绕。
     * 若等待不能落在本次启动时间内，或行跨过丢字节区间，不作为 GNSS 输入。 */
    if ((entry & GLIDER_RX_LINE_GAP) == 0U && assembled_ms >= wait_ms)
    {
      gnss_rx_us = (assembled_ms - wait_ms) * 1000ULL;
      gnss_line_ok = true;
    }
    /* UGRAW v1 保留原来的组行时刻与原始字节，用于重放历史采集。 */
    GliderCore_OnRawLine(s_raw_line, s_raw_src_len, s_raw_kept_len, assembled_us);
    s_raw_src_len = 0U;
    s_raw_kept_len = 0U;
  }
  else
  {
    if (s_raw_kept_len < RAW_CAPTURE_KEEP_MAX) s_raw_line[s_raw_kept_len++] = byte;
    if (s_raw_src_len != UINT32_MAX) ++s_raw_src_len;
  }
  if (s_line_overflowed)
  {
    if (byte == '\n')
    {
      s_line_len = 0U;
      s_line_overflowed = false;
    }
    return;
  }

  if (byte == '\r')
  {
    return;
  }

  if (byte == '\n')
  {
    if (s_line_len > 0)
    {
      s_line_buffer[s_line_len] = '\0';
      process_line(s_line_buffer, gnss_rx_us, gnss_line_ok);
      s_line_len = 0;
    }
    return;
  }

  if (s_line_len >= (GLIDER_RX_LINE_SIZE - 1U))
  {
    s_line_len = 0U;
    s_line_overflowed = true;
    ++s_rx_line_drop_count;
    return;
  }

  s_line_buffer[s_line_len++] = (char)byte;
}

void GliderCore_Init(UART_HandleTypeDef *uart_handle)
{
  s_uart = uart_handle;
  s_rx_head = 0;
  s_rx_tail = 0;
  s_rx_gap_pending = false;
  s_line_len = 0;
  s_line_overflowed = false;
  s_raw_src_len = 0U;
  s_raw_kept_len = 0U;
  s_rx_line_drop_count = 0U;
  s_rx_overflow_count = 0;
  s_rx_line_count = 0;
  s_gnss_rejected_count = 0U;
  s_gnss_sample_seq = 0U;
  s_tx_attempt_count = 0;
  s_tx_ok_count = 0;
  s_tx_fail_count = 0;
  s_tx_last_hal_status = 0;
  s_tx_last_uart_error = 0;
  s_bdpwi_signal_available = 0U;
  s_signal_good = 0U;
  /* 开机 RD 查询之后进入定位，卡号及短信信号不会阻止首次 GPS 输入。 */
  s_tx_mode = GLIDER_TX_MODE_POSITION_TEST;
  s_shortmsg_sent_count = 0U;
  s_shortmsg_attempt_count = 0U;
  s_shortmsg_reject_count = 0U;
  s_shortmsg_timeout_count = 0U;
  s_shortmsg_uart_fail_count = 0U;
  s_shortmsg_last_result = GLIDER_SHORTMSG_RESULT_IDLE;
  s_shortmsg_send_ok_count = 0U;
  s_local_latitude_deg_e7 = 0;
  s_local_longitude_deg_e7 = 0;
  s_local_card_id_known = 0U;
  s_transparent_mode_ready = 0U;
  s_tc_mode_requested = 0U;
  s_tc_mode_active = 0U;
  s_rn_mode_active = 0U;
  s_rd_mode_active = 0U;
  s_local_card_mismatch = 0U;
  s_shortmsg_pending = 0U;
  s_shortmsg_waiting_ack = 0U;
  s_current_target_card_known = 0U;
  s_current_target_card_match = 0U;
  s_target_card_query_attempted = 0U;
  s_has_cached_fix = 0U;
  s_signal_good_streak = 0U;
  s_signal_bad_streak = 0U;
  s_mode_switch_cooldown = 0U;
  s_card_query_cooldown = 0U;
  s_last_valid_fix_tick = 0U;
  s_last_rn_request_tick = 0U;
  s_return_to_rn = true;
  s_rn_window_started = false;
  s_rn_window_start_ms = 0U;
  s_last_shortmsg_try_tick = 0U;
  s_last_send_cycle_tick = 0U;
  s_send_cycle_started = false;
  s_payload_attempted = false;
  g_rdss_fix_update_count = 0U;
  g_rdss_rn_request_count = 0U;
  memset((void *)&g_uart7_io_diag, 0, sizeof(g_uart7_io_diag));
  s_last_tc_request_tick = 0U;
  s_last_rd_request_tick = 0U;
  s_last_tx_text[0] = '\0';
  s_last_shortmsg_payload[0] = '\0';
  s_pending_shortmsg_payload[0] = '\0';
  s_cached_shortmsg_payload[0] = '\0';
  s_local_card_id[0] = '\0';
  s_current_target_card[0] = '\0';
  memset((void *)&g_target_coordinate, 0, sizeof(g_target_coordinate));

  if (s_uart != NULL)
  {
    (void)HAL_UART_Receive_IT(s_uart, (uint8_t *)&s_rx_byte, 1U);
  }
}

void GliderCore_RunRxTask(void)
{
  uint16_t entry = 0U;
  uint32_t lf_tick_ms = 0U;

  for (;;)
  {
    const uint32_t now = HAL_GetTick();
    taskENTER_CRITICAL();
    const uint32_t gap_ms = now - g_uart7_io_diag.last_rx_task_ms;
    if (g_uart7_io_diag.rx_loops != 0U && gap_ms > g_uart7_io_diag.max_rx_task_gap_ms)
      g_uart7_io_diag.max_rx_task_gap_ms = gap_ms;
    g_uart7_io_diag.rx_loops++;
    g_uart7_io_diag.last_rx_task_ms = now;
    taskEXIT_CRITICAL();
    while (ring_pop(&entry, &lf_tick_ms))
    {
      process_rx_byte(entry, lf_tick_ms);
    }

    osDelay(2U);
  }
}

void GliderCore_RunTxTask(void)
{
  size_t idx = 0;
  uint32_t now = 0U;

  for (idx = 0; idx < (sizeof(s_boot_test_cmds) / sizeof(s_boot_test_cmds[0])); idx++)
  {
    (void)GliderCore_SendText(s_boot_test_cmds[idx]);
    osDelay(500U);
  }

  (void)GliderCore_SendText(GLIDER_RD_MODE_CMD);
  (void)GliderCore_SendText(GLIDER_QUERY_LOCAL_CARD_CMD);
  s_last_rd_request_tick = HAL_GetTick();
  osDelay(500U);

  for (;;)
  {
    now = HAL_GetTick();
    taskENTER_CRITICAL();
    const uint32_t gap_ms = now - g_uart7_io_diag.last_tx_task_ms;
    if (g_uart7_io_diag.tx_loops != 0U && gap_ms > g_uart7_io_diag.max_tx_task_gap_ms)
      g_uart7_io_diag.max_tx_task_gap_ms = gap_ms;
    g_uart7_io_diag.tx_loops++;
    g_uart7_io_diag.last_tx_task_ms = now;
    taskEXIT_CRITICAL();

    /* 迟到的透传回执可以出现在超时之后。此时先回 RN，避免空短信分支持续空转。 */
    if (s_shortmsg_pending == 0U && (s_tc_mode_requested != 0U || s_tc_mode_active != 0U))
    {
      finish_shortmsg_and_request_rn();
    }
    taskENTER_CRITICAL();
    if (s_return_to_rn && s_rn_window_started &&
        (now - s_rn_window_start_ms) >= GLIDER_RN_WINDOW_MS)
    {
      s_return_to_rn = false;
    }
    const bool returning_to_rn = s_return_to_rn;
    taskEXIT_CRITICAL();
    if (returning_to_rn)
    {
      request_rn_mode(now);
      osDelay(500U);
      continue;
    }

    if (s_card_query_cooldown > 0U)
    {
      s_card_query_cooldown--;
    }

    try_queue_cached_shortmsg();

    if (s_shortmsg_pending != 0U)
    {
      (void)try_send_pending_shortmsg();
      osDelay(500U);
      continue;
    }

    if (s_tx_mode == GLIDER_TX_MODE_RECEIVE_ONLY)
    {
      osDelay(1000U);
      continue;
    }

    if (s_tx_mode == GLIDER_TX_MODE_POSITION_TEST)
    {
      request_rn_mode(now);
      osDelay(500U);
      continue;
    }
    else
    {
      request_rd_mode_soft(now);
      (void)GliderCore_SendText(GLIDER_QUERY_SIGNAL_CMD);
    }
    osDelay(5000U);
  }
}

HAL_StatusTypeDef GliderCore_SendText(const char *text)
{
  size_t len = 0;
  size_t copy_len = 0;
  size_t i = 0;
  HAL_StatusTypeDef ret = HAL_ERROR;

  if (s_uart == NULL || text == NULL)
  {
    s_tx_fail_count++;
    s_tx_last_hal_status = (uint32_t)HAL_ERROR;
    return HAL_ERROR;
  }

  len = strlen(text);
  if (len == 0U)
  {
    return HAL_OK;
  }

  copy_len = (len < (sizeof(s_last_tx_text) - 1U)) ? len : (sizeof(s_last_tx_text) - 1U);
  for (i = 0U; i < copy_len; i++)
  {
    if (text[i] == '\r' || text[i] == '\n')
    {
      break;
    }
    s_last_tx_text[i] = text[i];
  }
  s_last_tx_text[i] = '\0';

  s_tx_attempt_count++;
  ret = HAL_UART_Transmit(s_uart, (uint8_t *)text, (uint16_t)len, 200U);
  s_tx_last_hal_status = (uint32_t)ret;
  s_tx_last_uart_error = (uint32_t)s_uart->ErrorCode;

  if (ret == HAL_OK)
  {
    s_tx_ok_count++;
  }
  else
  {
    s_tx_fail_count++;
  }

  return ret;
}

uint32_t GliderCore_GetRxLineCount(void)
{
  return s_rx_line_count;
}

void GliderCore_CopyIoDiagnostics(GliderIoDiagnostics *out)
{
  if (out == NULL) return;
  taskENTER_CRITICAL();
  *out = g_uart7_io_diag;
  out->uart_drop = s_rx_overflow_count;
  taskEXIT_CRITICAL();
}

uint32_t GliderCore_GetRxOverflowCount(void)
{
  return s_rx_overflow_count;
}

uint32_t GliderCore_GetRxLineDropCount(void)
{
  return s_rx_line_drop_count;
}

uint32_t GliderCore_GetTxAttemptCount(void)
{
  return s_tx_attempt_count;
}

uint32_t GliderCore_GetTxOkCount(void)
{
  return s_tx_ok_count;
}

uint32_t GliderCore_GetTxFailCount(void)
{
  return s_tx_fail_count;
}

uint32_t GliderCore_GetLastTxHalStatus(void)
{
  return s_tx_last_hal_status;
}

uint32_t GliderCore_GetLastUartErrorCode(void)
{
  return s_tx_last_uart_error;
}

uint32_t GliderCore_GetSignalGood(void)
{
  return s_signal_good;
}

uint32_t GliderCore_GetTxMode(void)
{
  return s_tx_mode;
}

const char *GliderCore_GetLastTxText(void)
{
  return s_last_tx_text;
}

uint32_t GliderCore_GetShortMsgSentCount(void)
{
  return s_shortmsg_sent_count;
}

const char *GliderCore_GetLastShortMsgPayload(void)
{
  return s_last_shortmsg_payload;
}

const char *GliderCore_GetCardId(void)
{
  return s_local_card_id;
}

uint32_t GliderCore_GetCardIdKnown(void)
{
  return s_local_card_id_known;
}

const char *GliderCore_GetPlatformCardId(void)
{
  return GLIDER_PLATFORM_CARD_ID;
}

uint32_t GliderCore_GetCardMismatch(void)
{
  return s_local_card_mismatch;
}

uint32_t GliderCore_GetHasCachedFix(void)
{
  return s_has_cached_fix;
}

uint32_t GliderCore_GetShortMsgPending(void)
{
  return s_shortmsg_pending;
}

uint32_t GliderCore_GetReadyToSend(void)
{
  return (s_signal_good != 0U && s_local_card_id_known != 0U && s_local_card_mismatch == 0U && s_has_cached_fix != 0U) ? 1U : 0U;
}

void GliderCore_CopyShortMsgStatus(GliderShortMsgStatus *out_status)
{
  if (out_status == NULL)
  {
    return;
  }

  out_status->signal_good = s_signal_good;
  out_status->ready_to_send = GliderCore_GetReadyToSend();
  out_status->pending = s_shortmsg_pending;
  out_status->waiting_ack = s_shortmsg_waiting_ack;
  out_status->last_result = s_shortmsg_last_result;
  out_status->attempt_count = s_shortmsg_attempt_count;
  out_status->sent_count = s_shortmsg_sent_count;
  out_status->reject_count = s_shortmsg_reject_count;
  out_status->timeout_count = s_shortmsg_timeout_count;
  out_status->uart_fail_count = s_shortmsg_uart_fail_count;
  out_status->last_hal_status = s_tx_last_hal_status;
  out_status->last_uart_error = s_tx_last_uart_error;
  out_status->tx_mode = s_tx_mode;
  out_status->card_id_known = s_local_card_id_known;
  out_status->card_mismatch = s_local_card_mismatch;
  out_status->has_cached_fix = s_has_cached_fix;
  out_status->send_ok_count = s_shortmsg_send_ok_count;
  out_status->local_latitude_deg_e7 = s_local_latitude_deg_e7;
  out_status->local_longitude_deg_e7 = s_local_longitude_deg_e7;
  out_status->target_latitude_deg_e7 = g_target_coordinate.latitude_deg_e7;
  out_status->target_longitude_deg_e7 = g_target_coordinate.longitude_deg_e7;
  out_status->goto_received_count = g_target_coordinate.update_count;
  out_status->target_valid = g_target_coordinate.valid;
}

__weak void GliderCore_OnTextFrame(const char *line)
{
  (void)line;
}

__weak void GliderCore_OnBinaryFrame(const uint8_t *payload, size_t payload_len)
{
  (void)payload;
  (void)payload_len;
}

__weak void GliderCore_OnDecodedFrame(const GliderRdssDecodedFrame *frame)
{
  (void)frame;
}

uint32_t GliderCore_GetGnssRejectedCount(void)
{
  return s_gnss_rejected_count;
}

__weak void GliderCore_OnGnssSample(const GnssSample *sample)
{
  (void)sample;
}

__weak void GliderCore_OnRawLine(const uint8_t *data, uint32_t src_len,
                                uint16_t kept_len, uint64_t t_rx_us)
{
  (void)data;
  (void)src_len;
  (void)kept_len;
  (void)t_rx_us;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    return;
  }

  if (s_uart != NULL && huart->Instance == s_uart->Instance)
  {
    ring_push(s_rx_byte);
    (void)HAL_UART_Receive_IT(s_uart, (uint8_t *)&s_rx_byte, 1U);
  }

  PressureSensorDriver_OnRxComplete(huart);
  SbusDriver_OnRxComplete(huart);
  EthernetUartDriver_OnRxComplete(huart);
  DisplacementSensor_OnRxComplete(huart);//??????????

  /* Forward to IMU module if it matches the configured IMU UART. */
  IMU_OnUART_RxComplete(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  PressureSensorDriver_OnTxComplete(huart);
  EthernetUartDriver_OnTxComplete(huart);
}
