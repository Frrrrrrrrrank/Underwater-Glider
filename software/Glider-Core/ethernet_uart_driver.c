#include "ethernet_uart_driver.h"
#include "cmsis_os.h"
#include "displacement_sensor.h"
#include "motor_driver.h"
#include "pressure_sensor_driver.h"
#include "pump_driver.h"
#include "rudder_driver.h"
#include "limit_switch.h"
#include "worm_axis.h"
#include "battery_monitor.h"
#include "glider_core.h"
#include "raw_capture.h"
#include "glider_time.h"
#include "imu_core.h"
#include "ekf_bridge.h"   /* EkfBridge_CopyState / StateEstimate */
#include "ekf_task.h"     /* g_ekf_imu_hz */
#include "pid_control_service.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <math.h>         /* isfinite：定点格式化前剔除 NaN/Inf */

typedef struct
{
  uint32_t frame_count;
  uint32_t crc_error_count;
  uint32_t rx_overflow_count;
  uint32_t rx_irq_count;
  uint32_t rx_byte_count;
  uint32_t rx_poll_byte_count;
  uint32_t rx_rearm_ok_count;
  uint32_t rx_rearm_fail_count;
  uint32_t rx_init_status;
  uint32_t uart4_irq_count;
  uint32_t uart4_error_count;
  uint32_t uart4_last_error;
  uint32_t uart_rxne_flag;
  uint32_t uart_error_flags;
  uint32_t recent_rx_len;
  uint8_t recent_rx_bytes[16];
  uint32_t task_loop_count;
  uint32_t last_function_code;
  uint32_t last_rx_function;
  int32_t last_rx_state;
  float ax, ay, az;
  float gx, gy, gz;
  float mx, my, mz;
  uint32_t raw_updated;
  float roll, pitch, yaw;
  uint32_t euler_updated;
  float q0, q1, q2, q3;
  uint32_t quat_updated;
  float height, temperature;
  float pressure, pressure_contrast;
  uint32_t baro_updated;
  uint8_t version_high;
  uint8_t version_mid;
  uint8_t version_low;
} IMUDebugView;

typedef struct
{
  uint32_t update_count;
  uint32_t frame_type;
  uint32_t checksum_valid;
  uint32_t is_bdpwi;
  uint32_t is_bdepi;
  uint32_t is_gnrmc;
  char sentence[24];
  char utc[16];
  uint32_t mode_code;
  uint32_t status_code;
  float longitude_deg;
  float latitude_deg;
  uint32_t position_valid;
  uint32_t signal_good;
  uint32_t tx_mode;
  uint32_t card_id_known;
  uint32_t card_mismatch;
  uint32_t has_cached_fix;
  uint32_t shortmsg_pending;
  uint32_t ready_to_send;
  char local_card_id[24];
  char target_card_id[24];
  char last_tx_text[32];
  char last_text[96];
} GliderDebugQuickView;

typedef struct
{
  uint32_t boot_stage;
  uint32_t alive_counter;
  uint32_t rtos_tick;
  uint32_t rx_line_count;
  uint32_t rx_overflow_count;
  uint32_t tx_attempt_count;
  uint32_t tx_ok_count;
  uint32_t tx_fail_count;
  uint32_t tx_last_status;
  uint32_t tx_last_uart_error;
  char last_tx_text[32];
  char card_id[24];
  uint32_t card_id_known;
  uint32_t shortmsg_sent_count;
  char last_shortmsg_payload[96];
  uint32_t last_rx_update_count;
  uint32_t last_rx_text_len;
  char last_rx_text[512];
  uint32_t last_rx_bin_len;
  uint8_t last_rx_bin[64];
  uint32_t is_rd_mode;
  uint32_t is_bdpwi;
  char bdpwi_utc[16];
  uint32_t bdpwi_field1;
  uint32_t bdpwi_field2;
  uint32_t bdpwi_field1_valid;
  uint32_t bdpwi_field2_valid;
  char bdpwi_latitude_raw[16];
  char bdpwi_longitude_raw[16];
  char bdpwi_heading_raw[16];
  int32_t bdpwi_latitude_x100;
  int32_t bdpwi_longitude_x100;
  int32_t bdpwi_heading_x100;
  uint32_t bdpwi_latitude_valid;
  uint32_t bdpwi_longitude_valid;
  uint32_t bdpwi_heading_valid;
  char bdpwi_latitude_dm[20];
  char bdpwi_latitude_ns[4];
  char bdpwi_longitude_dm[20];
  char bdpwi_longitude_ew[4];
  int32_t bdpwi_latitude_deg_e7;
  int32_t bdpwi_longitude_deg_e7;
  float bdpwi_latitude_deg;
  float bdpwi_longitude_deg;
  uint32_t bdpwi_latitude_deg_valid;
  uint32_t bdpwi_longitude_deg_valid;
  uint32_t bdpwi_old_beam_count;
  uint32_t bdpwi_new_beam_count;
  uint32_t bdpwi_best_d_cnr;
  uint32_t bdpwi_best_p_cnr;
  uint32_t bdpwi_good_beam_count;
  uint32_t rd_signal_good;
  uint32_t tx_mode;
  uint32_t is_gnrmc;
  char gnrmc_utc[16];
  char gnrmc_status[4];
  char gnrmc_date[16];
  char gnrmc_latitude_dm[20];
  char gnrmc_latitude_ns[4];
  char gnrmc_longitude_dm[20];
  char gnrmc_longitude_ew[4];
  int32_t gnrmc_latitude_deg_e7;
  int32_t gnrmc_longitude_deg_e7;
  float gnrmc_latitude_deg;
  float gnrmc_longitude_deg;
  uint32_t gnrmc_status_valid;
  uint32_t gnrmc_latitude_valid;
  uint32_t gnrmc_longitude_valid;
  uint32_t is_bdepi;
  char bdepi_sender_card[24];
  char bdepi_receiver_card[24];
  char bdepi_utc[16];
  uint32_t bdepi_freq_code;
  uint32_t bdepi_emergency_code;
  uint32_t bdepi_report_mode;
  uint32_t bdepi_freq_valid;
  uint32_t bdepi_emergency_valid;
  uint32_t bdepi_report_mode_valid;
  char bdepi_longitude_dm[20];
  char bdepi_longitude_ew[4];
  char bdepi_latitude_dm[20];
  char bdepi_latitude_ns[4];
  int32_t bdepi_longitude_deg_e7;
  int32_t bdepi_latitude_deg_e7;
  float bdepi_longitude_deg;
  float bdepi_latitude_deg;
  uint32_t bdepi_longitude_valid;
  uint32_t bdepi_latitude_valid;
  char bdepi_altitude_raw[16];
  int32_t bdepi_altitude_x100;
  uint32_t bdepi_altitude_valid;
  char bdepi_altitude_unit[4];
  char bdepi_altitude_abnormal[8];
  char bdepi_altitude_abn_unit[4];
  char bdepi_precision_indicator[8];
  char bdepi_multi_solution[8];
  char bdepi_rescue_subtype[8];
  char bdepi_rescue_center_type[8];
  uint32_t bdepi_data_len;
  uint32_t bdepi_data_len_valid;
  char bdepi_data_payload[48];
} GliderDebugView;

/* EthernetUartSystemSnapshot 定义已上移至 ethernet_uart_driver.h，供以太网上报
 * 与 SD 卡日志任务共用。 */

extern volatile GliderDebugView g_dbg_view;
extern volatile GliderDebugQuickView g_dbg_quick;
extern volatile IMUDebugView g_imu_debug;
extern volatile uint8_t g_limit_switch_states[LIMIT_SWITCH_COUNT];
/* ServoTask 发布的蜗杆命令 RPM，遥测里与实测反馈并列，便于看"发了没执行"。 */
extern volatile int32_t g_rc_worm_cmd_rpm;

/*
 * 快照结构体尺寸的编译期护栏
 * 板端与 station/contcp_t.py 的 ctypes 镜像必须严格同序同大小，否则解码整体错位 ——
 * 以后再往结构体里加字段，这行会立刻编译失败，
 * 同步改 Python 侧并把这里的期望值一起更新
 * 当前布局68 字节 + int16 worm_stroke_percent_x100(偏移 68)
 *           + uint8 worm_span_valid(偏移 70) + 1 字节尾部对齐 = 72。
 */
_Static_assert(sizeof(EthernetUartSystemSnapshot) == 72U,
               "EthernetUartSystemSnapshot 大小变了：请同步 contcp_t.py 的 ctypes 镜像");

volatile EthernetUartSystemSnapshot g_ethernet_system_snapshot = {0};

volatile EthernetUartState g_ethernet_uart_state = {0};
volatile EthernetUartReadoutPack g_ethernet_uart_readout_pack = {0};
volatile uint8_t g_ethernet_rx_message_flag = 0U;
volatile uint32_t g_ethernet_control_last_rx_tick = 0U;
volatile uint8_t g_ethernet_control_policy = ETHERNET_UART_CONTROL_POLICY_NONE;

/* EKF 遥测帧累计成功发送计数（Ozone 观察用） */
volatile uint32_t g_ekf_telem_tx_count = 0U;

static UART_HandleTypeDef *s_uart = NULL;
static volatile uint8_t s_rx_byte = 0U;
static volatile uint8_t s_eth_rx_ring[ETHERNET_UART_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;
static volatile uint32_t s_tx_busy = 0U;
static uint32_t s_last_command_tick = 0U;
/* 遥测分别订阅；默认只发 EKF，电池采样不依赖 BAT 流是否开启。 */
static volatile uint8_t s_ekf_telem_enabled = 1U;
static volatile uint8_t s_mag_telem_enabled = 0U;
static volatile uint8_t s_ctl_telem_enabled = 0U;
static volatile uint8_t s_wrm_telem_enabled = 0U;
static volatile uint8_t s_bat_telem_enabled = 0U;
static volatile uint8_t s_rdss_telem_enabled = 0U;
/* HAL_BUSY 时不篡改 HAL 内部状态，由 Ethernet task 在 READY 后重试挂接。 */
static volatile uint8_t s_rx_rearm_pending = 0U;

#define UGCP_MAGIC_SIZE             ETHERNET_UART_FRAME_MAGIC_SIZE
#define UGCP_FIXED_HEADER_SIZE      ETHERNET_UART_FRAME_HEADER_SIZE
#define UGCP_CRC_SIZE               ETHERNET_UART_FRAME_CRC_SIZE
#define UGCP_MAX_FRAME_SIZE         ETHERNET_UART_FRAME_MAX_SIZE
#define UGCP_CONTROL_PAYLOAD_SIZE  19U
#define UGCP_CONTROL21_PAYLOAD_SIZE 21U
#define UGCP_RUDDER_MAX_ANGLE_CDEG 4500
#define UGCP_CASCADE_PAYLOAD_SIZE  24U
#define UGCP_CASCADE_SCHEMA_V1      1U
#define UGCP_PARAM_GROUP_MAG_CAL    1U
#define UGCP_PARAM_GROUP_PID        2U
#define UGCP_MAG_PARAM_BLOCK_COUNT  4U
#define UGCP_PID_PARAM_BLOCK_COUNT  5U
#define UGCP_PARAM_BLOCK_DATA_SIZE 16U
#define UGCP_PARAM_BLOCK_PAYLOAD_SIZE 19U
#define UGCP_PARAM_COMMIT_PAYLOAD_SIZE 7U

static const uint8_t s_ugcp_magic[UGCP_MAGIC_SIZE] = {'U', 'G', 'C', 'P'};
static uint8_t s_ugcp_parse_buffer[UGCP_MAX_FRAME_SIZE];
static uint16_t s_ugcp_parse_length = 0U;
static uint32_t s_ugcp_last_byte_tick = 0U;
static uint8_t s_ugcp_have_sequence = 0U;
static uint8_t s_snapshot_pending = 0U;

typedef struct
{
  /* PID 表 80 B 大于磁标定表 64 B，暂存区按两者最大值分配。 */
  uint8_t table[PID_CONTROL_PARAM_TABLE_BYTES];
  uint8_t group;
  uint8_t transaction;
  uint8_t received_mask;
} EthernetUartParamStage;

static EthernetUartParamStage s_param_stage;

static void EthernetUartDriver_RearmReceive(void);
static void EthernetUartDriver_RingPush(uint8_t byte);
static bool EthernetUartDriver_RingPop(uint8_t *byte);
static void EthernetUartDriver_ProcessReceivedData(void);
static void EthernetUartDriver_ProcessLine(const char *line);
static void EthernetUartDriver_FeedFrameParser(uint8_t byte);
static void EthernetUartDriver_ProcessFrameParser(void);
/* 完整订阅掩码；raw仅在合法控制帧中续租，坏长度/未知位不能延长租约。 */
static void EthernetUartDriver_HandleTelemetrySubscription(const uint8_t *payload, uint16_t length)
{
  if (payload == NULL || length != 1U ||
      (payload[0] & (uint8_t)(~ETHERNET_UART_STREAM_ALL)) != 0U)
  {
    g_ethernet_uart_diag.frame_length_error_count++;
    g_ethernet_uart_diag.frame_type_error_count++;
    return;
  }
  s_ekf_telem_enabled = (payload[0] & ETHERNET_UART_STREAM_EKF) != 0U;
  s_mag_telem_enabled = (payload[0] & ETHERNET_UART_STREAM_MAG) != 0U;
  s_ctl_telem_enabled = (payload[0] & ETHERNET_UART_STREAM_CTL) != 0U;
  s_wrm_telem_enabled = (payload[0] & ETHERNET_UART_STREAM_WRM) != 0U;
  s_bat_telem_enabled = (payload[0] & ETHERNET_UART_STREAM_BAT) != 0U;
  s_rdss_telem_enabled = (payload[0] & ETHERNET_UART_STREAM_RDSS) != 0U;
  RawCapture_SetEnabled((payload[0] & ETHERNET_UART_STREAM_RAW) != 0U, HAL_GetTick());
  g_ethernet_uart_diag.telemetry_control_count++;
}

static void EthernetUartDriver_DispatchFrame(
    uint8_t message_type, const uint8_t *payload, uint16_t payload_length);
static HAL_StatusTypeDef EthernetUartDriver_SendRaw(const uint8_t *data, uint16_t length);
static uint32_t EthernetUartDriver_ReadLeU32(const uint8_t *bytes);
static int32_t EthernetUartDriver_ReadLeI32(const uint8_t *bytes);
static float EthernetUartDriver_ReadLeFloat(const uint8_t *bytes);
static uint32_t EthernetUartDriver_Crc32(const uint8_t *data, uint16_t length);

static int16_t EthernetUartDriver_ClampI16(int32_t value)
{
  if (value > 32767)
  {
    return 32767;
  }
  if (value < -32768)
  {
    return -32768;
  }
  return (int16_t)value;
}

static int16_t EthernetUartDriver_ScaleFloatToI16(float value, float scale)
{
  float scaled = value * scale;
  if (scaled >= 0.0f)
  {
    scaled += 0.5f;
  }
  else
  {
    scaled -= 0.5f;
  }
  return EthernetUartDriver_ClampI16((int32_t)scaled);
}

static int32_t EthernetUartDriver_ScaleFloatToI32(float value, float scale)
{
  float scaled = value * scale;
  if (scaled >= 0.0f)
  {
    scaled += 0.5f;
  }
  else
  {
    scaled -= 0.5f;
  }
  return (int32_t)scaled;
}

void EthernetUartDriver_UpdateSystemSnapshot(void)
{
  uint32_t alarm = 0U;
  uint8_t limit_bits = 0U;
  uint32_t i;
  StateEstimate ekf_state;

  for (i = 0U; i < 4U; i++)
  {
    if (g_limit_switch_states[i] != 0U)
    {
      limit_bits |= (uint8_t)(1U << i);
    }
  }

  if (g_displacement_diag.last_error != 0U)
  {
    alarm |= (1UL << 0);
  }
  if (g_displacement_diag.timeout_count != 0U)
  {
    alarm |= (1UL << 1);
  }
  if (g_displacement_diag.crc_error_count != 0U)
  {
    alarm |= (1UL << 2);
  }
  if (g_imu_debug.crc_error_count != 0U)
  {
    alarm |= (1UL << 3);
  }
  if (g_imu_debug.rx_overflow_count != 0U)
  {
    alarm |= (1UL << 4);
  }
  if (g_imu_debug.uart4_error_count != 0U)
  {
    alarm |= (1UL << 5);
  }
  if (g_pressure_sensor_state.diag.last_error != 0U)
  {
    alarm |= (1UL << 6);
  }
  if (g_pressure_sensor_state.diag.timeout_count != 0U)
  {
    alarm |= (1UL << 7);
  }
  if (g_pressure_sensor_state.diag.crc_error_count != 0U)
  {
    alarm |= (1UL << 8);
  }
  if (g_pressure_sensor_state.diag.exception_count != 0U)
  {
    alarm |= (1UL << 9);
  }
  if ((g_pump_motor_uart3_diag.last_error != 0U) || (g_pump_motor_uart3_diag.alarm_code != 0U))
  {
    alarm |= (1UL << 10);
  }
  if ((g_pump_driver_status.motor.alarm_code != 0U) || (g_pump_driver_status.motor.last_error != 0U))
  {
    alarm |= (1UL << 11);
  }
  if (g_umotor.bus_diag.last_error != 0U)
  {
    alarm |= (1UL << 12);
  }
  if ((g_umotor.nodes[0].debug.reg_0007_error_code != 0U) ||
      (g_umotor.nodes[0].debug.reg_0194_latest_fault != 0U) ||
      (g_umotor.nodes[1].debug.reg_0007_error_code != 0U) ||
      (g_umotor.nodes[1].debug.reg_0194_latest_fault != 0U))
  {
    alarm |= (1UL << 13);
  }
  if ((g_dbg_view.gnrmc_status_valid == 0U) ||
      (g_dbg_view.gnrmc_latitude_valid == 0U) ||
      (g_dbg_view.gnrmc_longitude_valid == 0U))
  {
    alarm |= (1UL << 14);
  }
  if ((limit_bits & 0x0FU) != 0x0FU)
  {
    alarm |= (1UL << 15);
  }

  g_ethernet_system_snapshot.alive_counter = g_dbg_view.alive_counter;
  g_ethernet_system_snapshot.gnrmc_latitude_e6 =
      EthernetUartDriver_ScaleFloatToI32(g_dbg_view.gnrmc_latitude_deg, 1000000.0f);
  g_ethernet_system_snapshot.gnrmc_longitude_e6 =
      EthernetUartDriver_ScaleFloatToI32(g_dbg_view.gnrmc_longitude_deg, 1000000.0f);
  g_ethernet_system_snapshot.alarm_bits = alarm;

  g_ethernet_system_snapshot.displacement_mm_x10 =
      EthernetUartDriver_ScaleFloatToI16(g_displacement_sensor.displacement_mm, 10.0f);
  g_ethernet_system_snapshot.imu_roll_x10 = EthernetUartDriver_ScaleFloatToI16(g_imu_debug.roll, 10.0f);
  g_ethernet_system_snapshot.imu_pitch_x10 = EthernetUartDriver_ScaleFloatToI16(g_imu_debug.pitch, 10.0f);
  g_ethernet_system_snapshot.imu_yaw_x10 = EthernetUartDriver_ScaleFloatToI16(g_imu_debug.yaw, 10.0f);
  g_ethernet_system_snapshot.imu_height_dm = EthernetUartDriver_ScaleFloatToI16(g_imu_debug.height, 10.0f);
  g_ethernet_system_snapshot.imu_temp_c_x10 =
      EthernetUartDriver_ScaleFloatToI16(g_imu_debug.temperature, 10.0f);
  g_ethernet_system_snapshot.pressure_bar_x100 =
      (uint16_t)EthernetUartDriver_ClampI16((int32_t)(g_pressure_sensor_state.readout.pressure_bar * 100.0f));
  g_ethernet_system_snapshot.pressure_temp_c_x10 =
      EthernetUartDriver_ScaleFloatToI16(g_pressure_sensor_state.readout.temperature_c, 10.0f);
  g_ethernet_system_snapshot.pump_feedback_rpm =
      EthernetUartDriver_ClampI16(g_pump_driver_status.motor.feedback_speed_rpm);
  g_ethernet_system_snapshot.umotor0_feedback_rpm =
      EthernetUartDriver_ClampI16(g_umotor.nodes[0].feedback_speed_rpm);
  g_ethernet_system_snapshot.umotor1_feedback_rpm =
      EthernetUartDriver_ClampI16(g_umotor.nodes[1].feedback_speed_rpm);
  /* 尾舵脉宽和模式读取同一份快照，不再上报旧 DS3120 的静态初值。 */
  {
    RudderState rudder;
    (void)RudderDriver_CopyState(&rudder);
    g_ethernet_system_snapshot.servo_pulse_us = rudder.applied_pulse_us;
    g_ethernet_system_snapshot.servo_mode = (uint8_t)rudder.source;
  }

  g_ethernet_system_snapshot.limit_switch_bits = limit_bits;
  g_ethernet_system_snapshot.displacement_valid = (uint8_t)(g_displacement_sensor.valid != 0U);
  g_ethernet_system_snapshot.gnrmc_valid =
      (uint8_t)((g_dbg_view.gnrmc_status_valid != 0U) &&
                (g_dbg_view.gnrmc_latitude_valid != 0U) &&
                (g_dbg_view.gnrmc_longitude_valid != 0U));
  g_ethernet_system_snapshot.pressure_valid = (uint8_t)(g_pressure_sensor_state.readout.pressure_valid != 0U);
  g_ethernet_system_snapshot.pump_speed_triggered = g_io_pump_debug.speed_triggered;
  g_ethernet_system_snapshot.pump_direction_reversed = g_io_pump_debug.direction_reversed;

  /* 本函数只在 Ethernet task 运行，因此可以整体复制 EKF 快照，避免跨帧撕裂。
     角度 rad→deg×10；位置 m→cm；深度 m→mm。 */
  {
    const UgEkfOutput *eo;
    (void)EkfBridge_CopyState(&ekf_state);
    eo = &ekf_state.out;
    g_ethernet_system_snapshot.ekf_pN_cm =
        EthernetUartDriver_ScaleFloatToI32(eo->pN, 100.0f);
    g_ethernet_system_snapshot.ekf_pE_cm =
        EthernetUartDriver_ScaleFloatToI32(eo->pE, 100.0f);
    g_ethernet_system_snapshot.ekf_depth_mm =
        EthernetUartDriver_ScaleFloatToI32(eo->depth_m, 1000.0f);
    g_ethernet_system_snapshot.ekf_roll_x10 =
        EthernetUartDriver_ScaleFloatToI16(eo->roll * 57.2957795f, 10.0f);
    g_ethernet_system_snapshot.ekf_pitch_x10 =
        EthernetUartDriver_ScaleFloatToI16(eo->pitch * 57.2957795f, 10.0f);
    g_ethernet_system_snapshot.ekf_yaw_x10 =
        EthernetUartDriver_ScaleFloatToI16(eo->yaw * 57.2957795f, 10.0f);
    g_ethernet_system_snapshot.ekf_status = (uint8_t)eo->status;
    g_ethernet_system_snapshot.ekf_valid = (uint8_t)eo->valid_for_control;
  }

  /*
   * 蜗杆行程位置。走 WormAxis_CopyState 取一致快照，不散读 g_worm_axis
   * （ServoTask 每 20ms 整组刷新，散读会拿到"旧 percent 配新 span_valid"）。
   * percent 由 stroke_percent 定点化：×100 后满量程 10000，int16 装得下。
   * span_valid=0 时百分比无意义，但仍照实填 0，由上位机负责显示成"不可用"。
   */
  {
    WormAxisState worm;
    WormAxis_CopyState(&worm);
    g_ethernet_system_snapshot.worm_stroke_percent_x100 =
        EthernetUartDriver_ScaleFloatToI16(worm.stroke_percent, 100.0f);
    g_ethernet_system_snapshot.worm_span_valid = worm.span_valid;
  }
}

static void EthernetUartDriver_RearmReceive(void)
{
  HAL_StatusTypeDef status;

  if (s_uart == NULL)
  {
    return;
  }

  status = HAL_UART_Receive_IT(s_uart, (uint8_t *)&s_rx_byte, 1U);
  g_ethernet_uart_diag.last_hal_status = (uint32_t)status;
  if (status == HAL_OK)
  {
    s_rx_rearm_pending = 0U;
    g_ethernet_uart_diag.rx_armed = 1U;
    g_ethernet_uart_diag.rx_rearm_ok_count++;
    return;
  }

  if (status == HAL_BUSY)
  {
    g_ethernet_uart_diag.rx_rearm_busy_count++;
    s_rx_rearm_pending = 1U;
    return;
  }

  s_rx_rearm_pending = 1U;
  g_ethernet_uart_diag.rx_armed = 0U;
  g_ethernet_uart_diag.rx_rearm_fail_count++;
  g_ethernet_uart_diag.last_error = 1U;
}

//这里记录数据
static void EthernetUartDriver_RingPush(uint8_t byte)
{
  uint16_t next = (uint16_t)(s_rx_head + 1U);
  if (next >= ETHERNET_UART_RX_RING_SIZE)
  {
    next = 0U;
  }

  if (next == s_rx_tail)
  {
    g_ethernet_uart_diag.rx_ring_overflow_count++;
    return;
  }

  s_eth_rx_ring[s_rx_head] = byte;
  s_rx_head = next;
  g_ethernet_uart_diag.rx_byte_count++;
  g_ethernet_uart_diag.ring_available_bytes =
      (s_rx_head >= s_rx_tail)
          ? (uint32_t)(s_rx_head - s_rx_tail)
          : (uint32_t)(ETHERNET_UART_RX_RING_SIZE - s_rx_tail + s_rx_head);
}

//这里读出数据
static bool EthernetUartDriver_RingPop(uint8_t *byte)
{
  if (s_rx_head == s_rx_tail)
  {
    return false;
  }

  *byte = s_eth_rx_ring[s_rx_tail];
  s_rx_tail++;
  if (s_rx_tail >= ETHERNET_UART_RX_RING_SIZE)
  {
    s_rx_tail = 0U;
  }

  g_ethernet_uart_diag.ring_available_bytes =
      (s_rx_head >= s_rx_tail)
          ? (uint32_t)(s_rx_head - s_rx_tail)
          : (uint32_t)(ETHERNET_UART_RX_RING_SIZE - s_rx_tail + s_rx_head);
  return true;
}

static bool EthernetUartDriver_ParseControlPayload(
    const uint8_t *raw, uint16_t length, uint8_t with_rudder,
    EthernetUartReadoutPack *parsed)
{
  const uint16_t expected_length =
      (with_rudder != 0U) ? UGCP_CONTROL21_PAYLOAD_SIZE : UGCP_CONTROL_PAYLOAD_SIZE;
  if (raw == NULL || parsed == NULL || length != expected_length)
  {
    return false;
  }

  /* 旧 19 字节包也覆盖尾舵状态，禁止继承上一帧偏角。 */
  (void)memset(parsed, 0, sizeof(*parsed));
  parsed->pitchmotor_enable = raw[0];
  parsed->pitchmotor_speed_rpm = EthernetUartDriver_ReadLeI32(&raw[1]);
  parsed->rollmotor_enable = raw[5];
  parsed->rollmotor_speed_rpm = EthernetUartDriver_ReadLeI32(&raw[6]);
  parsed->thrustmotor_direction = raw[10];
  parsed->thrustmotor_direction2 = raw[11];
  parsed->thrustmotor1se_speed_rpm = raw[12];
  parsed->thrustmotor2se_speed_rpm = raw[13];
  parsed->backup_for_thrust = raw[14];
  parsed->pump_direction = raw[15];
  parsed->pump_on_off = raw[16];
  parsed->ask_for_status = raw[17];
  parsed->eth_control_flag = raw[18];

  if (with_rudder != 0U)
  {
    uint16_t raw_angle = (uint16_t)((uint16_t)raw[19] | ((uint16_t)raw[20] << 8U));
    int32_t angle = (raw_angle >= 0x8000U) ? ((int32_t)raw_angle - 65536) : (int32_t)raw_angle;
    if (angle < -UGCP_RUDDER_MAX_ANGLE_CDEG || angle > UGCP_RUDDER_MAX_ANGLE_CDEG)
    {
      return false;
    }
    parsed->rudder_angle_cdeg = (int16_t)angle;
    parsed->rudder_valid = parsed->eth_control_flag;
  }

  /* CRC 能发现传输错误；这里再做语义约束，未知枚举一律 fail-closed。 */
  if (parsed->pitchmotor_enable > 1U ||
      parsed->rollmotor_enable > 1U ||
      parsed->thrustmotor_direction > 1U ||
      parsed->thrustmotor_direction2 > 1U ||
      parsed->thrustmotor1se_speed_rpm > 100U ||
      parsed->thrustmotor2se_speed_rpm > 100U ||
      parsed->backup_for_thrust > 1U ||
      parsed->pump_direction > 1U ||
      parsed->pump_on_off > 1U ||
      parsed->ask_for_status > 1U ||
      parsed->eth_control_flag > 1U)
  {
    return false;
  }

  return true;
}
//CRC校验通过后解析控制包
static void EthernetUartDriver_HandleControl(
    const uint8_t *payload, uint16_t payload_length, uint8_t policy,
    uint8_t with_rudder)
{
  EthernetUartReadoutPack parsed;
  PidControlCommand pid_off;
  uint32_t now;

  const uint16_t expected_length =
      (with_rudder != 0U) ? UGCP_CONTROL21_PAYLOAD_SIZE : UGCP_CONTROL_PAYLOAD_SIZE;

  if (!EthernetUartDriver_ParseControlPayload(payload, payload_length, with_rudder, &parsed))
  {
    g_ethernet_uart_diag.control_reject_count++;
    g_ethernet_uart_diag.control_payload_error_count++;
    if (payload_length != expected_length)
    {
      g_ethernet_uart_diag.frame_length_error_count++;
    }
    return;
  }

  now = HAL_GetTick();
  taskENTER_CRITICAL();
  g_ethernet_uart_readout_pack = parsed;
  g_ethernet_control_last_rx_tick = now;
  g_ethernet_rx_message_flag = parsed.eth_control_flag;
  g_ethernet_control_policy =
      (parsed.eth_control_flag != 0U) ? policy : ETHERNET_UART_CONTROL_POLICY_NONE;
  /* 序号与邮箱同时发布，ServoTask 用它确认校准终态后的新中立命令。 */
  g_ethernet_uart_diag.control_packet_count++;
  taskEXIT_CRITICAL();

  /* 最后收到的 Ethernet 控制类型接管：DIRECT 到来时撤销旧 PID 会话。 */
  (void)memset(&pid_off, 0, sizeof(pid_off));
  pid_off.mode = ZIGZAG_MODE_OFF;
  (void)PidControlService_SubmitCommand(&pid_off, now);

  if (parsed.ask_for_status == 1U)
  {
    /* 只置请求，实际构造/异步发送由 Ethernet task 的发送调度完成。 */
    s_snapshot_pending = 1U;
  }
}

static void EthernetUartDriver_HandleCascadeCommand(
    const uint8_t *payload, uint16_t payload_length)
{
  PidControlCommand command;
  uint32_t now;

  if (payload == NULL || payload_length != UGCP_CASCADE_PAYLOAD_SIZE)
  {
    g_ethernet_uart_diag.frame_length_error_count++;
    g_ethernet_uart_diag.control_payload_error_count++;
    g_ethernet_uart_diag.control_reject_count++;
    return;
  }

  if (payload[0] != UGCP_CASCADE_SCHEMA_V1 ||
      payload[1] > (uint8_t)ZIGZAG_MODE_DEPTH_CASCADE ||
      (payload[2] & 0xFEU) != 0U ||
      payload[3] != 0U ||
      payload[6] != 0U ||
      payload[7] != 0U)
  {
    g_ethernet_uart_diag.control_payload_error_count++;
    g_ethernet_uart_diag.control_reject_count++;
    return;
  }

  (void)memset(&command, 0, sizeof(command));
  command.mode = (ZigzagControlMode)payload[1];
  command.armed = payload[2] & 0x01U;
  command.command_id =
      (uint16_t)((uint16_t)payload[4] | ((uint16_t)payload[5] << 8U));
  command.target_depth_m = EthernetUartDriver_ReadLeFloat(&payload[8]);
  command.target_pitch_deg = EthernetUartDriver_ReadLeFloat(&payload[12]);
  command.signed_thrust_percent =
      EthernetUartDriver_ReadLeFloat(&payload[16]);
  command.required_pid_crc = EthernetUartDriver_ReadLeU32(&payload[20]);

  if (!isfinite(command.target_depth_m) ||
      !isfinite(command.target_pitch_deg) ||
      !isfinite(command.signed_thrust_percent))
  {
    g_ethernet_uart_diag.control_payload_error_count++;
    g_ethernet_uart_diag.control_reject_count++;
    return;
  }

  now = HAL_GetTick();
  if (PidControlService_SubmitCommand(&command, now) == 0U)
  {
    g_ethernet_uart_diag.control_payload_error_count++;
    g_ethernet_uart_diag.control_reject_count++;
    return;
  }

  /* PID 命令到来时释放旧 CONTROL19，防止两种 Ethernet 源同时有效。 */
  taskENTER_CRITICAL();
  g_ethernet_rx_message_flag = 0U;
  g_ethernet_uart_readout_pack.eth_control_flag = 0U;
  g_ethernet_control_policy = ETHERNET_UART_CONTROL_POLICY_NONE;
  taskEXIT_CRITICAL();
  g_ethernet_uart_diag.control_packet_count++;
}
//UGCP 参数块处理，分块接收，最后提交
static void EthernetUartDriver_HandleParamBlock(
    const uint8_t *payload, uint16_t payload_length)
{
  uint8_t group;
  uint8_t transaction;
  uint8_t block;
  uint8_t expected_block_count;

  if (payload == NULL || payload_length != UGCP_PARAM_BLOCK_PAYLOAD_SIZE)
  {
    g_ethernet_uart_diag.frame_length_error_count++;
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }

  group = payload[0];
  transaction = payload[1];
  block = payload[2];
  if (group != UGCP_PARAM_GROUP_MAG_CAL &&
      group != UGCP_PARAM_GROUP_PID)
  {
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }
  expected_block_count =
      (group == UGCP_PARAM_GROUP_PID)
          ? UGCP_PID_PARAM_BLOCK_COUNT
          : UGCP_MAG_PARAM_BLOCK_COUNT;
  if (block >= expected_block_count)
  {
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }

  /* block0 明确开启/重启一次事务；TCP 保序，后续块必须带同一 group/transaction。 */
  if (block == 0U)
  {
    (void)memset(&s_param_stage, 0, sizeof(s_param_stage));
    s_param_stage.group = group;
    s_param_stage.transaction = transaction;
  }
  else if (s_param_stage.group != group ||
           s_param_stage.transaction != transaction)
  {
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }

  (void)memcpy(&s_param_stage.table[(uint32_t)block * UGCP_PARAM_BLOCK_DATA_SIZE],
               &payload[3],
               UGCP_PARAM_BLOCK_DATA_SIZE);
  s_param_stage.received_mask |= (uint8_t)(1U << block);
  g_ethernet_uart_diag.parameter_block_count++;
  g_ethernet_uart_diag.parameter_pending_mask = s_param_stage.received_mask;
  g_ethernet_uart_diag.parameter_last_group = group;
  g_ethernet_uart_diag.parameter_last_transaction = transaction;
}

static void EthernetUartDriver_HandleParamCommit(
    const uint8_t *payload, uint16_t payload_length)
{
  uint32_t expected_crc;
  uint8_t expected_block_count;
  uint8_t all_blocks_mask;

  if (payload == NULL || payload_length != UGCP_PARAM_COMMIT_PAYLOAD_SIZE)
  {
    g_ethernet_uart_diag.frame_length_error_count++;
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }

  expected_crc = EthernetUartDriver_ReadLeU32(&payload[3]);
  if (payload[0] != UGCP_PARAM_GROUP_MAG_CAL &&
      payload[0] != UGCP_PARAM_GROUP_PID)
  {
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }
  expected_block_count =
      (payload[0] == UGCP_PARAM_GROUP_PID)
          ? UGCP_PID_PARAM_BLOCK_COUNT
          : UGCP_MAG_PARAM_BLOCK_COUNT;
  all_blocks_mask =
      (uint8_t)((1U << expected_block_count) - 1U);
  if (payload[2] != expected_block_count ||
      s_param_stage.group != payload[0] ||
      s_param_stage.transaction != payload[1] ||
      s_param_stage.received_mask != all_blocks_mask)
  {
    g_ethernet_uart_diag.parameter_reject_count++;
    return;
  }

  if (payload[0] == UGCP_PARAM_GROUP_MAG_CAL)
  {
    if (EkfBridge_SubmitMagCalibration(
            s_param_stage.table, expected_crc) == 0U)
    {
      g_ethernet_uart_diag.parameter_reject_count++;
      return;
    }
  }
  else
  {
    if (PidControlService_SubmitConfigTable(
            s_param_stage.table, expected_crc) == 0U)
    {
      g_ethernet_uart_diag.parameter_reject_count++;
      return;
    }
  }

  g_ethernet_uart_diag.parameter_commit_count++;
  g_ethernet_uart_diag.parameter_last_crc32 = expected_crc;
  s_param_stage.received_mask = 0U;
  g_ethernet_uart_diag.parameter_pending_mask = 0U;
}

static void EthernetUartDriver_DispatchFrame(
    uint8_t message_type, const uint8_t *payload, uint16_t payload_length)
{
  switch (message_type)
  {
    case ETHERNET_UART_MSG_CONTROL19_STREAM:
      EthernetUartDriver_HandleControl(
          payload, payload_length, ETHERNET_UART_CONTROL_POLICY_STREAM, 0U);
      break;

    case ETHERNET_UART_MSG_CONTROL19_LATCHED:
      EthernetUartDriver_HandleControl(
          payload, payload_length, ETHERNET_UART_CONTROL_POLICY_LATCHED, 0U);
      break;

    case ETHERNET_UART_MSG_CONTROL21_STREAM:
      EthernetUartDriver_HandleControl(
          payload, payload_length, ETHERNET_UART_CONTROL_POLICY_STREAM, 1U);
      break;

    case ETHERNET_UART_MSG_CASCADE_COMMAND:
      EthernetUartDriver_HandleCascadeCommand(payload, payload_length);
      break;

    case ETHERNET_UART_MSG_TELEM_CONTROL:
      EthernetUartDriver_HandleTelemetrySubscription(payload, payload_length);
      break;

    case ETHERNET_UART_MSG_SNAPSHOT_REQ:
      if (payload_length != 0U)
      {
        g_ethernet_uart_diag.frame_length_error_count++;
      }
      else
      {
        s_snapshot_pending = 1U;
        g_ethernet_uart_diag.snapshot_request_count++;
      }
      break;

    /*
     * 双轴校准命令。payload 1 字节：1=同时开始 pitch/roll 校准，0=取消两轴。
     * 这里【只置标志】，不做任何动作 —— 真正的状态推进和转速产出都在
     * ServoTask 的 WormAxis_Step() 里，执行器写点仍然只有 StartServoTask 一处。
     * 沿用一次性请求和分段超时；没有校准通信租约，断链本身不等于停止。
     */
    case ETHERNET_UART_MSG_WORM_CALIB:
      if (payload_length != 1U || payload[0] > 1U)
      {
        g_ethernet_uart_diag.frame_length_error_count++;
        g_ethernet_uart_diag.frame_type_error_count++;
      }
      else if (payload[0] != 0U)
      {
        WormAxis_RequestCalibration();
      }
      else
      {
        WormAxis_CancelCalibration();
      }
      break;

    case ETHERNET_UART_MSG_PARAM_BLOCK:
      EthernetUartDriver_HandleParamBlock(payload, payload_length);
      break;

    case ETHERNET_UART_MSG_PARAM_COMMIT:
      EthernetUartDriver_HandleParamCommit(payload, payload_length);
      break;

    default:
      g_ethernet_uart_diag.frame_type_error_count++;
      break;
  }
}

static void EthernetUartDriver_ProcessLine(const char *line)
{
  size_t i;

  if (line == NULL || line[0] == '\0')
  {
    return;
  }

  size_t len = strlen(line);
  if (len >= ETHERNET_UART_RX_LINE_MAX)
  {
    g_ethernet_uart_diag.rx_line_overflow_count++;
    return;
  }

  for (i = 0U; i <= len; i++)
  {
    g_ethernet_uart_readout.last_rx_line[i] = line[i];
  }
  g_ethernet_uart_readout.last_rx_byte = (uint32_t)line[len - 1U];
  g_ethernet_uart_diag.rx_line_count++;
  g_ethernet_uart_diag.last_rx_tick = HAL_GetTick();

  if (strstr(line, "CONNECT") != NULL || strstr(line, "OK") != NULL)
  {
    g_ethernet_uart_diag.last_error = 0U;
  }
  else if (strstr(line, "ERROR") != NULL || strstr(line, "FAIL") != NULL)
  {
    g_ethernet_uart_diag.last_error = 2U;
  }
}

static void EthernetUartDriver_DiscardParserFront(uint16_t count)
{
  if (count >= s_ugcp_parse_length)
  {
    s_ugcp_parse_length = 0U;
    return;
  }

  (void)memmove(s_ugcp_parse_buffer,
                &s_ugcp_parse_buffer[count],
                (size_t)(s_ugcp_parse_length - count));
  s_ugcp_parse_length = (uint16_t)(s_ugcp_parse_length - count);
}

static int32_t EthernetUartDriver_FindMagic(uint16_t start)
{
  uint16_t i;
  if (s_ugcp_parse_length < UGCP_MAGIC_SIZE || start >= s_ugcp_parse_length)
  {
    return -1;
  }

  for (i = start; i + UGCP_MAGIC_SIZE <= s_ugcp_parse_length; i++)
  {
    if (memcmp(&s_ugcp_parse_buffer[i],
               s_ugcp_magic,
               UGCP_MAGIC_SIZE) == 0)
    {
      return (int32_t)i;
    }
  }
  return -1;
}

/* 没找到完整 magic 时，保留末尾可能构成下一帧开头的 U / UG / UGC。 */
static uint16_t EthernetUartDriver_MagicSuffixLength(void)
{
  uint16_t keep =
      (s_ugcp_parse_length < (UGCP_MAGIC_SIZE - 1U))
          ? s_ugcp_parse_length
          : (UGCP_MAGIC_SIZE - 1U);

  while (keep > 0U)
  {
    if (memcmp(&s_ugcp_parse_buffer[s_ugcp_parse_length - keep],
               s_ugcp_magic,
               keep) == 0)
    {
      break;
    }
    keep--;
  }
  return keep;
}

// 逐字节喂入、滑窗找帧。CRC/长度失败只丢一个候选起始字节再搜索，
//因而插字节、丢字节或前置 AT 文本后都能在下一帧自动恢复同步
static void EthernetUartDriver_FeedFrameParser(uint8_t byte)
{
  if (s_ugcp_parse_length >= UGCP_MAX_FRAME_SIZE)
  {
    EthernetUartDriver_DiscardParserFront(1U);
    g_ethernet_uart_diag.frame_resync_discard_count++;
  }
  s_ugcp_parse_buffer[s_ugcp_parse_length++] = byte;
  s_ugcp_last_byte_tick = HAL_GetTick();

  EthernetUartDriver_ProcessFrameParser();
}

//只处理当前解析窗口，不接触 UART/ring；任务上下文可在收字节后或超时重同步后调用
static void EthernetUartDriver_ProcessFrameParser(void)
{
  for (;;)
  {
    int32_t magic_pos;
    uint16_t payload_length;
    uint16_t total_length;
    uint16_t sequence;
    uint32_t expected_crc;
    uint32_t actual_crc;

    if (s_ugcp_parse_length < UGCP_MAGIC_SIZE)
    {
      return;
    }

    magic_pos = EthernetUartDriver_FindMagic(0U);
    if (magic_pos < 0)
    {
      const uint16_t keep = EthernetUartDriver_MagicSuffixLength();
      const uint16_t discard = (uint16_t)(s_ugcp_parse_length - keep);
      if (discard != 0U)
      {
        EthernetUartDriver_DiscardParserFront(discard);
        g_ethernet_uart_diag.frame_resync_discard_count += discard;
      }
      return;
    }
    if (magic_pos > 0)
    {
      EthernetUartDriver_DiscardParserFront((uint16_t)magic_pos);
      g_ethernet_uart_diag.frame_resync_discard_count += (uint32_t)magic_pos;
    }

    if (s_ugcp_parse_length < UGCP_FIXED_HEADER_SIZE)
    {
      return;
    }

    if (s_ugcp_parse_buffer[4] != ETHERNET_UART_FRAME_VERSION)
    {
      g_ethernet_uart_diag.frame_version_error_count++;
      g_ethernet_uart_diag.frame_resync_discard_count++;
      EthernetUartDriver_DiscardParserFront(1U);
      continue;
    }

    payload_length =
        (uint16_t)((uint16_t)s_ugcp_parse_buffer[8] |
                   ((uint16_t)s_ugcp_parse_buffer[9] << 8U));
    if (payload_length > ETHERNET_UART_FRAME_MAX_PAYLOAD)
    {
      g_ethernet_uart_diag.frame_length_error_count++;
      g_ethernet_uart_diag.frame_resync_discard_count++;
      EthernetUartDriver_DiscardParserFront(1U);
      continue;
    }

    total_length =
        (uint16_t)(UGCP_FIXED_HEADER_SIZE + payload_length + UGCP_CRC_SIZE);
    if (s_ugcp_parse_length < total_length)
    {
      return;
    }

    expected_crc =
        EthernetUartDriver_ReadLeU32(
            &s_ugcp_parse_buffer[UGCP_FIXED_HEADER_SIZE + payload_length]);
    actual_crc =
        EthernetUartDriver_Crc32(
            &s_ugcp_parse_buffer[UGCP_MAGIC_SIZE],
            (uint16_t)((UGCP_FIXED_HEADER_SIZE - UGCP_MAGIC_SIZE) +
                       payload_length));
    if (actual_crc != expected_crc)
    {
      g_ethernet_uart_diag.frame_crc_error_count++;
      g_ethernet_uart_diag.frame_resync_discard_count++;
      EthernetUartDriver_DiscardParserFront(1U);
      continue;
    }

    sequence =
        (uint16_t)((uint16_t)s_ugcp_parse_buffer[6] |
                   ((uint16_t)s_ugcp_parse_buffer[7] << 8U));
    if (s_ugcp_have_sequence != 0U &&
        sequence != (uint16_t)(g_ethernet_uart_diag.frame_last_seq + 1U))
    {
      g_ethernet_uart_diag.frame_seq_gap_count++;
    }
    s_ugcp_have_sequence = 1U;
    g_ethernet_uart_diag.frame_last_seq = sequence;
    g_ethernet_uart_diag.frame_ok_count++;

    EthernetUartDriver_DispatchFrame(
        s_ugcp_parse_buffer[5],
        &s_ugcp_parse_buffer[UGCP_FIXED_HEADER_SIZE],
        payload_length);
    EthernetUartDriver_DiscardParserFront(total_length);
  }
}

static void EthernetUartDriver_ProcessReceivedData(void)
{
  uint8_t byte;
  static char line[ETHERNET_UART_RX_LINE_MAX];
  static size_t line_len = 0U;

  while (EthernetUartDriver_RingPop(&byte))
  {
    EthernetUartDriver_FeedFrameParser(byte);

    /* AT 配置回显仍按 ASCII 行保留给诊断；二进制/控制字节会直接打断文本行，
     * 不会再与 UGCP 争抢 ring。 */
    if (byte == '\r' || byte == '\n')
    {
      if (line_len != 0U)
      {
        line[line_len] = '\0';
        EthernetUartDriver_ProcessLine(line);
        line_len = 0U;
      }
      continue;
    }

    if (byte >= 0x20U && byte <= 0x7EU &&
        line_len + 1U < sizeof(line))
    {
      line[line_len++] = (char)byte;
    }
    else if (byte < 0x20U || byte > 0x7EU)
    {
      line_len = 0U;
    }
    else
    {
      g_ethernet_uart_diag.rx_line_overflow_count++;
      line_len = 0U;
    }
  }

  /* 若伪帧头声明了一个尚未攒够的长度，它可能遮住后面已经完整到达的帧。
   * 超时后优先跳到下一个完整 magic 并立即再解析；没有下一个 magic 才清空。 */
  if (s_ugcp_parse_length != 0U &&
      (HAL_GetTick() - s_ugcp_last_byte_tick) >=
          ETHERNET_UART_FRAME_PARTIAL_TIMEOUT_MS)
  {
    const int32_t next_magic = EthernetUartDriver_FindMagic(1U);
    const uint16_t discard =
        (next_magic > 0) ? (uint16_t)next_magic : s_ugcp_parse_length;

    EthernetUartDriver_DiscardParserFront(discard);
    g_ethernet_uart_diag.frame_resync_discard_count += discard;
    g_ethernet_uart_diag.frame_partial_timeout_count++;
    EthernetUartDriver_ProcessFrameParser();
  }
}

static HAL_StatusTypeDef EthernetUartDriver_SendRaw(const uint8_t *data, uint16_t length)
{
  /* 上限放宽到 EKF 遥测行长度；请求应答路径仍按 ≤160 分块，互不影响 */
  if (s_uart == NULL || data == NULL || length == 0U || length > ETHERNET_UART_EKF_LINE_MAX)
  {
    return HAL_ERROR;
  }

  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }

  HAL_StatusTypeDef status = HAL_UART_Transmit_IT(s_uart, data, length);
  if (status == HAL_OK)
  {
    s_tx_busy = 1U;
    g_ethernet_uart_diag.tx_count++;
    g_ethernet_uart_diag.tx_in_flight = 1U;
  }
  else
  {
    g_ethernet_uart_diag.tx_fail_count++;
    g_ethernet_uart_diag.last_hal_status = (uint32_t)status;
  }

  return status;
}

static uint32_t EthernetUartDriver_ReadLeU32(const uint8_t *bytes)
{
  return ((uint32_t)bytes[0]) |
         ((uint32_t)bytes[1] << 8U) |
         ((uint32_t)bytes[2] << 16U) |
         ((uint32_t)bytes[3] << 24U);
}

static int32_t EthernetUartDriver_ReadLeI32(const uint8_t *bytes)
{
  const uint32_t raw = EthernetUartDriver_ReadLeU32(bytes);
  int32_t value;

  /* 原样保留二进制补码位型，避免依赖超出 INT32_MAX 时的整数强转实现。 */
  (void)memcpy(&value, &raw, sizeof(value));
  return value;
}

static float EthernetUartDriver_ReadLeFloat(const uint8_t *bytes)
{
  const uint32_t raw = EthernetUartDriver_ReadLeU32(bytes);
  float value;

  (void)memcpy(&value, &raw, sizeof(value));
  return value;
}

/* CRC-32/ISO-HDLC：poly=0xEDB88320, init/xorout=0xFFFFFFFF，
 * 与 PC 端 zlib.crc32 完全一致。 */
static uint32_t EthernetUartDriver_Crc32(const uint8_t *data, uint16_t length)
{
  uint32_t crc = 0xFFFFFFFFUL;
  uint16_t i;

  for (i = 0U; i < length; i++)
  {
    uint8_t bit;
    crc ^= (uint32_t)data[i];
    for (bit = 0U; bit < 8U; bit++)
    {
      const uint32_t lsb_mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (0xEDB88320UL & lsb_mask);
    }
  }
  return crc ^ 0xFFFFFFFFUL;
}

void EthernetUartDriver_Init(UART_HandleTypeDef *huart)
{
  if (huart == NULL)
  {
    g_ethernet_uart_diag.last_error = 1U;
    return;
  }

  s_uart = huart;

  (void)memset((void *)&g_ethernet_uart_state, 0, sizeof(g_ethernet_uart_state));
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_rx_byte = 0U;
  s_tx_busy = 0U;
  s_rx_rearm_pending = 0U;
  s_last_command_tick = 0U;
  s_ugcp_parse_length = 0U;
  s_ugcp_last_byte_tick = 0U;
  s_ugcp_have_sequence = 0U;
  s_snapshot_pending = 0U;
  s_ekf_telem_enabled = 1U;
  s_mag_telem_enabled = 0U;
  s_ctl_telem_enabled = 0U;
  s_wrm_telem_enabled = 0U;
  s_bat_telem_enabled = 0U;
  s_rdss_telem_enabled = 0U;
  RawCapture_Init();
  (void)memset(s_ugcp_parse_buffer, 0, sizeof(s_ugcp_parse_buffer));
  (void)memset(&s_param_stage, 0, sizeof(s_param_stage));
  (void)memset((void *)&g_ethernet_uart_readout_pack,
               0,
               sizeof(g_ethernet_uart_readout_pack));
  g_ethernet_rx_message_flag = 0U;
  g_ethernet_control_last_rx_tick = 0U;
  g_ethernet_control_policy = ETHERNET_UART_CONTROL_POLICY_NONE;

  EthernetUartDriver_RearmReceive();
  if (g_ethernet_uart_diag.last_error == 0U)
  {
    g_ethernet_uart_diag.initialized = 1U;
  }
}

void EthernetUartDriver_RunTask(void *argument)
{
  (void)argument;
  const uint32_t setup_period = ETHERNET_UART_HEARTBEAT_PERIOD_MS;
  const char *setup_commands[] = {
      "AT\r\n",
      "AT+IPR=115200\r\n",
      "AT+NETP=1,0,12345,0\r\n",
      "AT+ENTM\r\n"
  };
  const size_t setup_count = sizeof(setup_commands) / sizeof(setup_commands[0]);
  static size_t setup_index = 0U;
  static uint32_t s_last_rdss_tx_tick = 0U;
  static uint32_t s_last_gps_tx_tick = 0U;
  static uint32_t s_last_io_tx_tick = 0U;
  static uint32_t s_last_ekf_tx_tick = 0U; /* EKF 遥测上次推送 tick */
  static uint32_t s_last_mag_tx_tick = 0U; /* MAG 遥测有自己的周期，不依赖 EKF */
  static uint32_t s_last_ctl_tx_tick = 0U; /* PID 控制/ACK 独立周期 */
  static uint32_t s_last_wrm_tx_tick = 0U; /* 蜗杆位置遥测独立周期 */
  static uint32_t s_last_bat_tx_tick = 0U; /* 电池低频上报，发送成功才推进周期 */

  for (;;)
  {
    uint32_t now;
    g_ethernet_uart_diag.task_loop_count++;

    EthernetUartDriver_ProcessReceivedData();

    /* ISR 中重挂若短暂遇到 HAL_BUSY，等 HAL 状态回到 READY 后由任务重试，
     * 避免一次竞态让字节接收永久停止。 */
    if (s_rx_rearm_pending != 0U &&
        s_uart != NULL &&
        s_uart->RxState == HAL_UART_STATE_READY)
    {
      EthernetUartDriver_RearmReceive();
    }

    /* 必须在处理 RX 之后取时刻：HandleControl() 也在处理过程中取 tick。
     * 若反过来，跨 1ms 时 now-last_rx 会发生 uint32 下溢并误触发超时。 */
    now = HAL_GetTick();
    /* 即使TX持续忙也要到期停采集/清FIFO，不能把断连后的原始流永久留开。 */
    RawCapture_Poll(now);
    g_ethernet_uart_diag.control_age_ms =
        (g_ethernet_control_last_rx_tick != 0U)
            ? (now - g_ethernet_control_last_rx_tick)
            : 0U;

    /* 仅 STREAM（auto/Xbox）是租约控制；键盘 LATCHED 命令保持到下一帧。
     * STREAM 超时后退回 flag=0 的现有 failsafe/SBUS 分支。 */
    if (g_ethernet_control_policy == ETHERNET_UART_CONTROL_POLICY_STREAM &&
        g_ethernet_rx_message_flag != 0U &&
        (now - g_ethernet_control_last_rx_tick) >
            ETHERNET_UART_CONTROL_TIMEOUT_MS)
    {
      taskENTER_CRITICAL();
      g_ethernet_rx_message_flag = 0U;
      g_ethernet_uart_readout_pack.eth_control_flag = 0U;
      g_ethernet_control_policy = ETHERNET_UART_CONTROL_POLICY_NONE;
      taskEXIT_CRITICAL();
      g_ethernet_uart_diag.control_timeout_count++;
    }

    if (setup_index < setup_count)
    {
      if ((now - s_last_command_tick) >= setup_period)
      {
        EthernetUartDriver_SendText(setup_commands[setup_index]);
        s_last_command_tick = now;
        setup_index++;
      }
    }
    else
    {
      /* 电池帧到期后优先占用下一次空闲 TX，避免高频流/快照饿死低压告警。
       * 每秒只占一次发送机会；链路故障或任务延迟仍须由上位机判过期。 */
      if (s_tx_busy == 0U && s_bat_telem_enabled != 0U &&
          (uint32_t)(now - s_last_bat_tx_tick) >= ETHERNET_UART_BAT_PERIOD_MS)
      {
        if (EthernetUartDriver_SendBatteryTelemetry() == HAL_OK)
        {
          s_last_bat_tx_tick = now;
        }
      }
      else if (s_tx_busy == 0U && s_rdss_telem_enabled != 0U &&
          (uint32_t)(now - s_last_rdss_tx_tick) >= ETHERNET_UART_RDSS_PERIOD_MS)
      {
        if (EthernetUartDriver_SendRdssTelemetry() == HAL_OK)
        {
          s_last_rdss_tx_tick = now;
        }
      }
      else if (s_tx_busy == 0U && s_ekf_telem_enabled != 0U &&
          (uint32_t)(now - s_last_gps_tx_tick) >= ETHERNET_UART_GPS_PERIOD_MS)
      {
        if (EthernetUartDriver_SendGpsTelemetry() == HAL_OK) s_last_gps_tx_tick = now;
      }
      else if (s_snapshot_pending != 0U && s_tx_busy == 0U)
      {
        EthernetUartDriver_SendSystemSnapshot();
        if (s_tx_busy != 0U)
        {
          s_snapshot_pending = 0U;
        }
      }
      else if (s_tx_busy == 0U &&
          (s_ekf_telem_enabled != 0U) &&
          ((now - s_last_ekf_tx_tick) >= ETHERNET_UART_EKF_PERIOD_MS))
      {
        EthernetUartDriver_SendEkfTelemetry();
        s_last_ekf_tx_tick = now;
      }
      else if (s_tx_busy == 0U &&
          (s_mag_telem_enabled != 0U) &&
          ((now - s_last_mag_tx_tick) >= ETHERNET_UART_MAG_PERIOD_MS))
      {
        /* 只有成功占用 TX 才推进周期；HAL_BUSY/失败时下一拍重试。 */
        if (EthernetUartDriver_SendMagTelemetry() == HAL_OK)
        {
          s_last_mag_tx_tick = now;
        }
      }
      else if (s_tx_busy == 0U &&
          (s_ctl_telem_enabled != 0U) &&
          ((now - s_last_ctl_tx_tick) >= ETHERNET_UART_CTL_PERIOD_MS))
      {
        if (EthernetUartDriver_SendControlTelemetry() == HAL_OK)
        {
          s_last_ctl_tx_tick = now;
        }
      }
      else if (s_tx_busy == 0U &&
          (s_wrm_telem_enabled != 0U) &&
          ((now - s_last_wrm_tx_tick) >= ETHERNET_UART_WRM_PERIOD_MS))
      {
        if (EthernetUartDriver_SendWormTelemetry() == HAL_OK)
        {
          s_last_wrm_tx_tick = now;
        }
      }
      else if (s_tx_busy == 0U && s_ekf_telem_enabled != 0U &&
               (uint32_t)(now - s_last_io_tx_tick) >= 1000U)
      {
        if (EthernetUartDriver_SendIoTelemetry() == HAL_OK) s_last_io_tx_tick = now;
      }
      else if (s_tx_busy == 0U)
      {
        /* 原始采集排在全部现有遥测之后，内部另限2048 wire bytes/s。 */
        EthernetUartDriver_SendRawCapture();
      }
      /* 保留原心跳计数（AT 心跳本就注释掉，仅留 liveness 计数） */
      if ((now - g_ethernet_uart_diag.last_tx_tick) >= ETHERNET_UART_HEARTBEAT_PERIOD_MS)
      {
        g_ethernet_uart_diag.heartbeat_count++;
        g_ethernet_uart_diag.last_tx_tick = now;
        //EthernetUartDriver_SendText("AT\r\n");
      }
    }

    g_ethernet_uart_readout.ring_available_bytes = g_ethernet_uart_diag.ring_available_bytes;
    
    osDelay(ETHERNET_UART_TASK_PERIOD_MS);
  }
}

static int raw_capture_send(const uint8_t *data, uint16_t length)
{
  return EthernetUartDriver_SendRaw(data, length) == HAL_OK;
}

void EthernetUartDriver_SendRawCapture(void)
{
  /* HAL IT仍引用s_wire；忙时必须在格式化前退出，关闭/重开采集也不改旧缓冲。 */
  if (s_tx_busy != 0U || s_uart == NULL) return;
  (void)RawCapture_TryTransmit(HAL_GetTick(), GliderTime_NowUs(), raw_capture_send);
}

void EthernetUartDriver_SendText(const char *text)
{
  if (text == NULL)
  {
    return;
  }

  uint16_t length = (uint16_t)strlen(text);
  if (length == 0U || length > ETHERNET_UART_TX_LINE_MAX)
  {
    return;
  }

  (void)EthernetUartDriver_SendRaw((const uint8_t *)text, length);
}

void EthernetUartDriver_SendSystemSnapshot(void)
{
  static const char hex_chars[] = "0123456789ABCDEF";
  uint8_t snapshot_bytes[sizeof(EthernetUartSystemSnapshot)];
  const uint16_t bytes_per_chunk = (uint16_t)((ETHERNET_UART_TX_LINE_MAX - 2U) / 2U);
  uint16_t out_offset = 0U;
  uint16_t i;
  /* HAL_UART_Transmit_IT 返回后仍在读缓冲，必须保持到 TX complete。 */
  static char line[ETHERNET_UART_TX_LINE_MAX + 1U];

  EthernetUartDriver_UpdateSystemSnapshot();

  for (i = 0U; i < (uint16_t)sizeof(EthernetUartSystemSnapshot); i++)
  {
    snapshot_bytes[i] = ((const volatile uint8_t *)&g_ethernet_system_snapshot)[i];
  }

  while (out_offset < (uint16_t)sizeof(EthernetUartSystemSnapshot))
  {
    uint16_t chunk_len = (uint16_t)(sizeof(EthernetUartSystemSnapshot) - out_offset);
    uint16_t chunk_i;
    uint16_t line_i = 0U;

    if (chunk_len > bytes_per_chunk)
    {
      chunk_len = bytes_per_chunk;
    }

    for (chunk_i = 0U; chunk_i < chunk_len; chunk_i++)
    {
      uint8_t b = snapshot_bytes[out_offset + chunk_i];
      line[line_i++] = hex_chars[(b >> 4U) & 0x0FU];
      line[line_i++] = hex_chars[b & 0x0FU];
    }

    line[line_i++] = '\r';
    line[line_i++] = '\n';
    line[line_i] = '\0';
    EthernetUartDriver_SendText(line);

    out_offset = (uint16_t)(out_offset + chunk_len);
  }
}

/*  ===== EKF 状态估计遥测：定点格式化工具 + 单行构帧（$UGEKF,...*HH） =====  */

/* 把无符号整数追加到 p，至少 min_width 位（不足左补 0）。返回写入字符数。
 * 调用方保证缓冲足够（行缓冲已按最坏情况留余量）。 */
static int EthernetUartDriver_AppendUint(char *p, unsigned long val, int min_width)
{
  char tmp[12];
  int n = 0;
  int w = 0;
  int pad;

  do
  {
    tmp[n++] = (char)('0' + (val % 10UL));
    val /= 10UL;
  } while (val != 0UL);

  for (pad = min_width - n; pad > 0; pad--)
  {
    p[w++] = '0';
  }
  while (n > 0)
  {
    p[w++] = tmp[--n];
  }
  return w;
}

/* 把浮点 v 以定点（decimals 位小数）追加到 p。返回写入字符数。
 * 绕开 nano.specs 不支持 %f：手动整数化；非有限值输出 "nan"；
 * 幅值 clamp 到 ±1e6 保证行长有界、不溢出行缓冲。 */
static int EthernetUartDriver_AppendFixed(char *p, float v, int decimals)
{
  int w = 0;
  int neg;
  int k;
  unsigned long scale = 1UL;
  unsigned long scaled;

  if (!isfinite(v))
  {
    p[0] = 'n';
    p[1] = 'a';
    p[2] = 'n';
    return 3;
  }
  if (v > 1.0e6f)
  {
    v = 1.0e6f;
  }
  if (v < -1.0e6f)
  {
    v = -1.0e6f;
  }

  neg = (v < 0.0f);
  if (neg)
  {
    v = -v;
  }
  for (k = 0; k < decimals; k++)
  {
    scale *= 10UL;
  }
  scaled = (unsigned long)((double)v * (double)scale + 0.5);
  if (scaled == 0UL)
  {
    neg = 0; /* 避免 -0.000 */
  }
  if (neg)
  {
    p[w++] = '-';
  }
  w += EthernetUartDriver_AppendUint(p + w, scaled / scale, 1);
  if (decimals > 0)
  {
    p[w++] = '.';
    w += EthernetUartDriver_AppendUint(p + w, scaled % scale, decimals);
  }
  return w;
}

static int EthernetUartDriver_AppendPressureBar(char *p, float bar, uint32_t valid)
{
  /* 覆盖支持的传感器量程，保证 5 位定点小数转换能装入 STM32 的 32 位整数。 */
  const float printable_bar = (valid != 0U && fabsf(bar) <= 10000.0f) ? bar : NAN;
  return EthernetUartDriver_AppendFixed(p, printable_bar, 5);
}

/* 经纬度按有符号 e7 整数传输，避免先转 float 丢失约米级的低位。 */
static int EthernetUartDriver_AppendInt32(char *p, int32_t value)
{
  uint32_t magnitude = (uint32_t)value;
  int n = 0;
  if (value < 0)
  {
    p[n++] = '-';
    magnitude = 0U - magnitude; /* 包含 INT32_MIN，不做有符号取负。 */
  }
  return n + EthernetUartDriver_AppendUint(p + n, (unsigned long)magnitude, 1);
}

void EthernetUartDriver_SendEkfTelemetry(void)
{
  static const char hex_chars[] = "0123456789ABCDEF";
  static char line[ETHERNET_UART_EKF_LINE_MAX]; /* static：IT 发送期间须保持有效 */
  StateEstimate se;
  IMU_BaroSnapshot baro;
  const UgEkfOutput *o;
  const PressureDepthDiagnostics *pressure;
  uint32_t fl;
  uint32_t gps_flags;
  uint32_t telem_tick_ms;
  uint32_t baro_received;
  uint32_t baro_age_ms;
  uint32_t baro_valid;
  float baro_values[4];
  float gps_n;
  float gps_e;
  uint8_t cks = 0U;
  int i = 0;
  int k;

  if (s_uart == NULL)
  {
    return;
  }
  /* 上一帧还在发：跳过本拍，避免改写正在 IT 发送中的静态缓冲 */
  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return;
  }

  (void)EkfBridge_CopyState(&se); /* 防撕裂整体快照 */
  /* 气压是独立传感器遥测，不向 EKF 投喂；读取不消费 IMU 任务的 updated。 */
  baro_received = IMU_Core_CopyBaroSnapshot(&baro);
  telem_tick_ms = HAL_GetTick();
  baro_age_ms = baro_received ? (telem_tick_ms - baro.update_tick_ms) : UINT32_MAX;
  baro_valid = baro_received;
  baro_values[0] = baro.height;
  baro_values[1] = baro.temperature;
  baro_values[2] = baro.pressure;
  baro_values[3] = baro.pressure_contrast;
  for (k = 0; k < 4; k++)
  {
    /* 保留设备原始单位；未知或超格式化范围用 nan，避免变成有效零值/钳位值。 */
    if (!baro_received || !isfinite(baro_values[k]) || fabsf(baro_values[k]) > 1.0e6f)
    {
      baro_values[k] = NAN;
      baro_valid = 0U;
    }
  }
  if (baro.pressure <= 0.0f || baro.pressure_contrast <= 0.0f)
  {
    baro_valid = 0U;
  }
  o = &se.out;
  pressure = &se.pressure;
  gps_flags = se.gnss.flags;
  gps_n = se.gnss.meas_n;
  gps_e = se.gnss.meas_e;
  /* 超格式化范围的 GPS 坐标显示 nan，不能钳成看似有效的边界位置。 */
  if (!isfinite(gps_n) || fabsf(gps_n) > 1.0e6f)
  {
    gps_n = NAN;
    gps_flags &= ~GNSS_FLAG_MEASUREMENT;
  }
  if (!isfinite(gps_e) || fabsf(gps_e) > 1.0e6f)
  {
    gps_e = NAN;
    gps_flags &= ~GNSS_FLAG_MEASUREMENT;
  }

  /* 健康 / 状态位打包：bit0 healthy,1 valid_for_control,2 still,3 finite,4 aligned */
  fl = (o->healthy ? 1UL : 0UL);
  fl |= (o->valid_for_control ? 1UL : 0UL) << 1;
  fl |= (o->still ? 1UL : 0UL) << 2;
  fl |= (o->finite ? 1UL : 0UL) << 3;
  fl |= (o->aligned ? 1UL : 0UL) << 4;

  line[i++] = '$';
  line[i++] = 'U';
  line[i++] = 'G';
  line[i++] = 'E';
  line[i++] = 'K';
  line[i++] = 'F';

  /* 时序 / 状态 */
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)se.update_seq, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)telem_tick_ms, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->status, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)fl, 1);
  /* 姿态 deg */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->roll * 57.2957795f, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pitch * 57.2957795f, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->yaw * 57.2957795f, 2);
  /* 位置 m */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pN, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pE, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->depth_m, 3);
  /* 速度 m/s */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->vN, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->vE, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->vD, 3);
  /* 零偏（陀螺 / 加计） */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->b_g[0], 5);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->b_g[1], 5);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->b_g[2], 5);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->b_a[0], 5);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->b_a[1], 5);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->b_a[2], 5);
  /* 协方差迹（发散指示） */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->P_trace_pos, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->P_trace_vel, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->P_trace_att, 3);
  /* 深度量测一致性 */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->nis_depth, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->accept_depth, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->reject_depth, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->depth_reject_streak, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->depth_reset_count, 1);
  /* 交叉验证 / 时序诊断 */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, pressure->depth_meas_m, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->dt_last, 4);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, g_ekf_imu_hz, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->t_last, 3);
  /* 磁标定参数事务 ACK：PC 以完整表 CRC 对账，valid=1 才代表已在 EKF task 生效。 */
  line[i++] = ','; i += EthernetUartDriver_AppendUint(
      line + i, (unsigned long)g_ekf_mag_cal_crc, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(
      line + i, (unsigned long)g_ekf_mag_cal_valid, 1);

  /* 追加 GPS 坐标与来源，不移动原 33 字段（尤其磁标定 ACK）。
   * XY 对应北/东；GPS 观测与 EKF 的 pN/pE 来自同一个 StateEstimate。
   * 经纬度单位 1e-7 度，局部位置 m，年龄 ms；年龄未知值为 UINT32_MAX。 */
  line[i++] = ','; i += EthernetUartDriver_AppendInt32(line + i, se.gnss.lat_e7);
  line[i++] = ','; i += EthernetUartDriver_AppendInt32(line + i, se.gnss.lon_e7);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, gps_n, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, gps_e, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)se.gnss.origin_id, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendInt32(line + i, se.gnss.origin_lat_e7);
  line[i++] = ','; i += EthernetUartDriver_AppendInt32(line + i, se.gnss.origin_lon_e7);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)se.gnss.state, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)gps_flags, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)se.gnss.sample_seq, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)se.gnss.rx_age_ms, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)se.gnss.fuse_age_ms, 1);

  /* 气压扩展：原始高度/温度/气压/参考气压、帧序号、解析后年龄ms、数值有效位。
   * valid 不代表新鲜；断流时序号不变、年龄增长，PC据此显示历史值。 */
  for (k = 0; k < 4; k++)
  {
    line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, baro_values[k], 3);
  }
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)baro.update_seq, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)baro_age_ms, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)baro_valid, 1);

  /* 外接水压扩展：同一 EKF 快照中的驱动、零点和投喂诊断，前 52 字段索引不变。
   * 压力/零点用 bar，未知年龄传 UINT32_MAX；驱动有效位和桥接状态各自保留。 */
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->sensor_type, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->driver_error, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendPressureBar(line + i, pressure->pressure_bar, pressure->valid);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->sample_seq, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->sample_age_ms, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)(pressure->valid != 0U), 1);
  line[i++] = ','; i += EthernetUartDriver_AppendPressureBar(line + i, pressure->zero_bar, pressure->zero_valid);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->zero_samples, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)(pressure->zero_valid != 0U), 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->status, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)pressure->push_count, 1);

  /* NMEA 异或校验：$ 与 * 之间所有字符 */
  for (k = 1; k < i; k++)
  {
    cks ^= (uint8_t)line[k];
  }
  line[i++] = '*';
  line[i++] = hex_chars[(cks >> 4) & 0x0FU];
  line[i++] = hex_chars[cks & 0x0FU];
  line[i++] = '\r';
  line[i++] = '\n';

  if (EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)i) == HAL_OK)
  {
    g_ekf_telem_tx_count++;
  }
}

/*
 * PID 控制遥测/ACK（schema v2）：
 * $UGCTL,schema,seq,t_ms,mode,phase,armed,output_valid,fault,core_fault,
 * config_reject,command_id,age_ms,pid_valid,required_crc,active_crc,depth_seq,
 * target_depth,depth,depth_error,target_pitch_deg,pitch_sp_deg,pitch_deg,
 * pitch_error_deg,outer_P_mm,outer_I_mm,outer_D_mm,outer_out_mm,outer_sat,
 * target_x_mm,x_mm,x_error_mm,inner_P_rpm,inner_I_rpm,inner_D_rpm,
 * inner_out_rpm,inner_sat,worm_rpm,
 * pump_enable,pump_direction,thrust_pct,config_req,config_apply,config_reject*HH
 */
HAL_StatusTypeDef EthernetUartDriver_SendControlTelemetry(void)
{
  static const char hex_chars[] = "0123456789ABCDEF";
  static char line[ETHERNET_UART_EKF_LINE_MAX];
  PidControlStatus status;
  const ZigzagControlOutput *o;
  const float rad_to_deg = 57.2957795f;
  uint8_t cks = 0U;
  int i = 0;
  int k;

  if (s_uart == NULL)
  {
    return HAL_ERROR;
  }
  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }

  (void)PidControlService_CopyStatus(&status);
  o = &status.control_output;

  line[i++] = '$';
  line[i++] = 'U';
  line[i++] = 'G';
  line[i++] = 'C';
  line[i++] = 'T';
  line[i++] = 'L';

  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, 2UL, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.update_seq, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.update_tick_ms, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.requested_mode, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->phase, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.effectively_armed, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->output_valid, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.fault, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->fault, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.config_reject_reason, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.command_id, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.command_age_ms, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.pid_valid, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.required_pid_crc, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.active_pid_crc, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.depth_measurement_seq, 1);

  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, status.requested_depth_m, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->measured_depth_m, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->depth_outer.error, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, status.requested_pitch_deg, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->desired_pitch_rad * rad_to_deg, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->measured_pitch_rad * rad_to_deg, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pitch_inner.error * rad_to_deg, 2);

  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->depth_outer.p_term, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->depth_outer.i_term, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->depth_outer.d_term, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->depth_outer.output, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->depth_outer.saturated, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->target_displacement_mm, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->measured_displacement_mm, 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->displacement_error_mm, 3);

  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pitch_inner.p_term, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pitch_inner.i_term, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pitch_inner.d_term, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->pitch_inner.output, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->pitch_inner.saturated, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, (float)o->worm_motor_rpm, 0);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->pump_enable, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)o->pump_direction, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, o->signed_thrust_percent, 2);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.config_request_count, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.config_apply_count, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)status.config_reject_count, 1);

  for (k = 1; k < i; k++)
  {
    cks ^= (uint8_t)line[k];
  }
  line[i++] = '*';
  line[i++] = hex_chars[(cks >> 4) & 0x0FU];
  line[i++] = hex_chars[cks & 0x0FU];
  line[i++] = '\r';
  line[i++] = '\n';

  return EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)i);
}

/* GNSS 融合诊断 schema2，33个原字段后追加26个速度/恢复字段。
 * 每秒随EKF订阅发送，坐标mm、速度mm/s、NIS×1000、方差×10000。
 * 静态缓冲在异步UART发送期间保持有效；只由以太网任务调用。 */
HAL_StatusTypeDef EthernetUartDriver_SendGpsTelemetry(void)
{
  static char line[1024];
  static const char hex[] = "0123456789ABCDEF";
  StateEstimate snapshot;
  const GnssNavDiagnostics *d = &snapshot.gnss;
  uint32_t flags, reset_mask;
  int32_t values[28];
  float raw[28];
  int length, extra, i;
  uint8_t checksum = 0U;
  if (s_uart == NULL) return HAL_ERROR;
  if (s_tx_busy != 0U) {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }
  if (EkfBridge_CopyState(&snapshot) == 0U) return HAL_ERROR;
  flags = d->flags;
  reset_mask = d->reset_valid_mask;
  raw[0] = d->meas_n; raw[1] = d->meas_e;
  raw[2] = snapshot.out.pN; raw[3] = snapshot.out.pE;
  raw[4] = d->innov_n; raw[5] = d->innov_e;
  raw[6] = d->nis; raw[7] = d->r_var;
  raw[8] = snapshot.out.Pnn; raw[9] = snapshot.out.Pne; raw[10] = snapshot.out.Pee;
  raw[11] = d->meas_vn; raw[12] = d->meas_ve;
  raw[13] = snapshot.out.vN; raw[14] = snapshot.out.vE;
  raw[15] = d->vel_nis; raw[16] = d->vel_r_var;
  raw[17] = snapshot.out.Pvn; raw[18] = snapshot.out.Pvne; raw[19] = snapshot.out.Pve;
  raw[20] = d->reset_before_n; raw[21] = d->reset_before_e;
  raw[22] = d->reset_before_vn; raw[23] = d->reset_before_ve;
  raw[24] = d->reset_after_n; raw[25] = d->reset_after_e;
  raw[26] = d->reset_after_vn; raw[27] = d->reset_after_ve;
  for (i = 0; i < 28; ++i) {
    const double scale = ((i >= 7 && i <= 10) || (i >= 16 && i <= 19)) ? 10000.0 : 1000.0;
    const double scaled = (double)raw[i] * scale;
    if (!isfinite(scaled) || scaled > 2147483646.0 || scaled < -2147483646.0 ||
        ((i == 6 || i == 7 || i == 8 || i == 10 || i == 15 || i == 16 ||
          i == 17 || i == 19) && scaled < 0.0)) {
      values[i] = 0;
      /* 不把溢出/非有限值伪装成精确的 0；同时撤销对应显示有效位。 */
      if (i < 2) flags &= ~GNSS_FLAG_MEASUREMENT;
      else if (i < 4) flags &= ~(GNSS_FLAG_ANCHORED | GNSS_FLAG_AIDING_VALID);
      else if (i < 7) flags &= ~GNSS_FLAG_INNOVATION;
      else if (i <= 10) flags &= ~(GNSS_FLAG_COVARIANCE | GNSS_FLAG_AIDING_VALID);
      else if (i <= 12) flags &= ~GNSS_FLAG_VELOCITY_MEASUREMENT;
      else if (i <= 14) flags &= ~(GNSS_FLAG_VELOCITY_VALID | GNSS_FLAG_AIDING_VALID);
      else if (i == 15) flags &= ~GNSS_FLAG_VELOCITY_INNOVATION;
      else if (i <= 19) flags &= ~(GNSS_FLAG_VELOCITY_COVARIANCE |
                                 GNSS_FLAG_VELOCITY_VALID | GNSS_FLAG_AIDING_VALID);
      else reset_mask &= ~(1U << (i - 20));
    } else {
      values[i] = (int32_t)(scaled >= 0.0 ? scaled + 0.5 : scaled - 0.5);
    }
  }
  length = snprintf(line, sizeof(line),
      "$UGPS,2,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%lu,%lu,%lu",
      (unsigned long)snapshot.update_seq,
      (unsigned long)snapshot.update_tick_ms,
      (unsigned long)d->state,
      (unsigned long)d->reason,
      (unsigned long)flags,
      (unsigned long)d->sample_seq,
      (unsigned long)d->rx_age_ms,
      (unsigned long)d->fuse_age_ms,
      (unsigned long)d->utc_date,
      (unsigned long)d->utc_ms,
      (long)d->lat_e7,
      (long)d->lon_e7,
      (unsigned long)d->origin_id,
      (long)d->origin_lat_e7,
      (long)d->origin_lon_e7,
      (long)values[0],
      (long)values[1],
      (long)values[2],
      (long)values[3],
      (long)values[4],
      (long)values[5],
      (long)values[6],
      (long)values[7],
      (long)values[8],
      (long)values[9],
      (long)values[10],
      (unsigned long)d->accept_count,
      (unsigned long)d->reject_count,
      (unsigned long)d->reset_count,
      (unsigned long)d->duplicate_count,
      (unsigned long)d->drop_count,
      (unsigned long)d->input_reject_count);
  if (length < 0 || (size_t)length >= sizeof(line)) return HAL_ERROR;
  extra = snprintf(line + length, sizeof(line) - (size_t)length,
      ",%lu,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%lu,%lu",
      (unsigned long)d->quality_source, (unsigned long)d->velocity_source,
      (unsigned long)d->vel_fuse_age_ms, (unsigned long)d->no_fix_count,
      (long)values[11], (long)values[12], (long)values[13], (long)values[14],
      (long)values[15], (long)values[16], (long)values[17], (long)values[18], (long)values[19],
      (unsigned long)d->vel_accept_count, (unsigned long)d->vel_reject_count,
      (unsigned long)d->recovery_reason,
      (long)values[20], (long)values[21], (long)values[22], (long)values[23],
      (long)values[24], (long)values[25], (long)values[26], (long)values[27],
      (unsigned long)d->reset_age_ms, (unsigned long)reset_mask);
  if (extra < 0) return HAL_ERROR;
  length += extra;
  if (length < 0 || (size_t)length + 6U > sizeof(line)) return HAL_ERROR;
  for (i = 1; i < length; ++i) checksum ^= (uint8_t)line[i];
  line[length++] = '*';
  line[length++] = hex[checksum >> 4U];
  line[length++] = hex[checksum & 15U];
  line[length++] = '\r';
  line[length++] = '\n';
  line[length] = '\0';
  return EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)length);
}

/* 电池遥测schema1：毫伏/毫秒；静态缓冲仅以太网任务调用。 */
HAL_StatusTypeDef EthernetUartDriver_SendBatteryTelemetry(void)
{
  static char line[160];
  static uint32_t sequence = 0U;
  static const char hex_chars[] = "0123456789ABCDEF";
  BatteryState battery;
  HAL_StatusTypeDef status;
  uint32_t now;
  uint32_t age;
  uint8_t checksum = 0U;
  int length;
  int i;

  if (s_uart == NULL)
  {
    return HAL_ERROR;
  }
  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }
  if (!BatteryMonitor_CopyState(&battery))
  {
    return HAL_ERROR;
  }
  /* 在快照之后取时间，避免被电池任务抢占后产生新时间戳减旧 now 的下溢。 */
  now = HAL_GetTick();
  age = (battery.sample_count != 0U) ? now - battery.last_sample_ms : UINT32_MAX;
  if (battery.valid != 0U && age > BATTERY_STALE_MS)
  {
    battery.valid = 0U;
    battery.state = BATTERY_STATE_INVALID;
  }
  length = snprintf(line, sizeof(line),
      "$UGBAT,1,%lu,%lu,%lu,%lu,%lu,%u,%u,%lu,%lu",
      (unsigned long)(sequence + 1U), (unsigned long)now,
      (unsigned long)battery.adc_raw, (unsigned long)battery.battery_mv,
      (unsigned long)battery.filtered_mv, (unsigned int)battery.valid,
      (unsigned int)battery.state, (unsigned long)age,
      (unsigned long)battery.error_count);
  if (length < 0 || (size_t)length + 6U > sizeof(line))
  {
    return HAL_ERROR;
  }
  for (i = 1; i < length; ++i)
  {
    checksum ^= (uint8_t)line[i];
  }
  line[length++] = '*';
  line[length++] = hex_chars[checksum >> 4U];
  line[length++] = hex_chars[checksum & 0x0FU];
  line[length++] = '\r';
  line[length++] = '\n';
  line[length] = '\0';
  status = EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)length);
  if (status == HAL_OK)
  {
    sequence++;
  }
  return status;
}

/* UART7 收发与 EKF 调度诊断，所有时间和等待均以毫秒表示。 */
HAL_StatusTypeDef EthernetUartDriver_SendIoTelemetry(void)
{
  static char line[384];
  static uint32_t sequence;
  static const char hex_chars[] = "0123456789ABCDEF";
  GliderIoDiagnostics io;
  uint32_t step_last, step_max, yield_count;
  uint8_t checksum = 0U;
  int length;
  HAL_StatusTypeDef status;

  if (s_uart == NULL) return HAL_ERROR;
  if (s_tx_busy != 0U) return HAL_BUSY;

  GliderCore_CopyIoDiagnostics(&io);
  taskENTER_CRITICAL();
  step_last = g_ekf_step_last_ms;
  step_max = g_ekf_step_max_ms;
  yield_count = g_ekf_yield_count;
  taskEXIT_CRITICAL();
  length = snprintf(line, sizeof(line),
      "$UGIO,1,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu",
      (unsigned long)(sequence + 1U), (unsigned long)HAL_GetTick(),
      (unsigned long)io.rx_loops,
      (unsigned long)io.last_rx_task_ms,
      (unsigned long)io.max_rx_task_gap_ms,
      (unsigned long)io.rx_lines,
      (unsigned long)io.last_lf_rx_ms,
      (unsigned long)io.last_lf_task_ms,
      (unsigned long)io.last_lf_wait_ms,
      (unsigned long)io.max_lf_wait_ms,
      (unsigned long)io.uart_drop,
      (unsigned long)io.gnss_lines,
      (unsigned long)io.last_gnss_rx_ms,
      (unsigned long)io.last_gnss_wait_ms,
      (unsigned long)io.max_gnss_wait_ms,
      (unsigned long)io.tx_loops,
      (unsigned long)io.last_tx_task_ms,
      (unsigned long)io.max_tx_task_gap_ms,
      (unsigned long)io.rn_request_count,
      (unsigned long)io.last_rn_request_ms,
      (unsigned long)io.rn_reply_count,
      (unsigned long)io.last_rn_reply_ms,
      (unsigned long)io.tc_reply_count,
      (unsigned long)step_last, (unsigned long)step_max, (unsigned long)yield_count);
  if (length < 0 || (size_t)length + 6U > sizeof(line)) return HAL_ERROR;
  for (int i = 1; i < length; ++i) checksum ^= (uint8_t)line[i];
  line[length++] = '*';
  line[length++] = hex_chars[checksum >> 4U];
  line[length++] = hex_chars[checksum & 0x0FU];
  line[length++] = '\r';
  line[length++] = '\n';
  line[length] = '\0';
  status = EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)length);
  if (status == HAL_OK) sequence++;
  return status;
}

/* 短报文投递状态 schema 2，经纬度单位为度乘 1e7。 */
HAL_StatusTypeDef EthernetUartDriver_SendRdssTelemetry(void)
{
  static char line[384];
  static uint32_t sequence = 0U;
  static const char hex_chars[] = "0123456789ABCDEF";
  GliderShortMsgStatus rdss;
  HAL_StatusTypeDef status;
  uint8_t checksum = 0U;
  int length;
  int i;

  if (s_uart == NULL)
  {
    return HAL_ERROR;
  }
  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }

  GliderCore_CopyShortMsgStatus(&rdss);
  length = snprintf(line, sizeof(line),
      "$UGRDS,2,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%lu,%lu,%ld,%ld",
      (unsigned long)(sequence + 1U), (unsigned long)HAL_GetTick(),
      (unsigned long)rdss.signal_good, (unsigned long)rdss.ready_to_send,
      (unsigned long)rdss.pending, (unsigned long)rdss.waiting_ack,
      (unsigned long)rdss.last_result, (unsigned long)rdss.attempt_count,
      (unsigned long)rdss.sent_count, (unsigned long)rdss.reject_count,
      (unsigned long)rdss.timeout_count, (unsigned long)rdss.uart_fail_count,
      (unsigned long)rdss.last_hal_status, (unsigned long)rdss.last_uart_error,
      (unsigned long)rdss.tx_mode, (unsigned long)rdss.card_id_known,
      (unsigned long)rdss.card_mismatch, (unsigned long)rdss.has_cached_fix,
      (unsigned long)rdss.send_ok_count,
      (long)rdss.local_latitude_deg_e7, (long)rdss.local_longitude_deg_e7,
      (unsigned long)rdss.target_valid, (unsigned long)rdss.goto_received_count,
      (long)rdss.target_latitude_deg_e7, (long)rdss.target_longitude_deg_e7);
  if (length < 0 || (size_t)length + 6U > sizeof(line))
  {
    return HAL_ERROR;
  }
  for (i = 1; i < length; ++i)
  {
    checksum ^= (uint8_t)line[i];
  }
  line[length++] = '*';
  line[length++] = hex_chars[checksum >> 4U];
  line[length++] = hex_chars[checksum & 0x0FU];
  line[length++] = '\r';
  line[length++] = '\n';
  line[length] = '\0';
  status = EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)length);
  if (status == HAL_OK)
  {
    sequence++;
  }
  return status;
}

/* 双轴位置/校准 $UGWRM schema3：原 schema2 的 30 字段保持顺序，尾加 11 字段。
 * 快照只占短临界区，格式化/发送在区外；整数脉冲不能转 float，以免大坐标失精度。
 * 41 个字段每个最多 11 字符，加逗号、前缀和校验仍小于 512B；snprintf 再检查边界。
 * static 缓冲在异步 UART 发送期间保持不变；发送成功才推进序号。
 */
HAL_StatusTypeDef EthernetUartDriver_SendWormTelemetry(void)
{
  static const char hex_chars[] = "0123456789ABCDEF";
  static char line[ETHERNET_UART_EKF_LINE_MAX];
  static uint32_t sequence;
  WormAxisState w;
  int32_t cmd_rpm, fb_rpm;
  uint32_t now, poll_ok, poll_fail, overrun, resync, last_error;
  unsigned status_word, error_code, error_sub, input_ports, limit_bits = 0U;
  char pitch_percent[24], pitch_mm[24], roll_percent[24];
  uint8_t checksum = 0U;
  unsigned n;
  int length, k;
  HAL_StatusTypeDef status;

  if (s_uart == NULL) return HAL_ERROR;
  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }

  taskENTER_CRITICAL();
  WormAxis_CopyState(&w);
  now = HAL_GetTick();
  cmd_rpm = g_rc_worm_cmd_rpm;
  fb_rpm = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].feedback_speed_rpm;
  status_word = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].status_word;
  error_code = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].debug.reg_0007_error_code;
  error_sub = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].debug.reg_0008_error_subcode;
  input_ports = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].debug.reg_0009_input_ports;
  poll_ok = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].debug.poll_ok_count;
  poll_fail = g_umotor.nodes[WORM_AXIS_MOTOR_SLOT].debug.poll_fail_count;
  overrun = g_umotor.bus_diag.overrun_count;
  resync = g_umotor.bus_diag.enable_resync_count;
  last_error = g_umotor.bus_diag.last_error;
  /* 沿用旧语义：limit_bits 中 1=未触发，与驱动 active_mask 相反。 */
  for (n = 0U; n < LIMIT_SWITCH_COUNT; ++n)
    if (g_limit_switch_states[n] != 0U) limit_bits |= 1U << n;
  taskEXIT_CRITICAL();

  /* 只对真正的浮点量定点格式化；每个临时串最大 11 字符。 */
  pitch_percent[EthernetUartDriver_AppendFixed(pitch_percent, w.stroke_percent, 2)] = '\0';
  pitch_mm[EthernetUartDriver_AppendFixed(pitch_mm, w.mm_from_front, 2)] = '\0';
  roll_percent[EthernetUartDriver_AppendFixed(roll_percent, w.roll.stroke_percent, 2)] = '\0';
  length = snprintf(line, sizeof(line),
      "$UGWRM,3,%lu,%lu,"
      "%ld,%s,%s,%u,%u,%u,%lu,"
      "%ld,%ld,%ld,%u,%u,%u,%u,%ld,"
      "%ld,%ld,%u,%u,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,"
      "%ld,%ld,%ld,%ld,%s,%u,%u,%u,%u,%u,%u",
      (unsigned long)(sequence + 1U), (unsigned long)now,
      (long)w.pulse, pitch_percent, pitch_mm,
      (unsigned)w.span_valid, (unsigned)w.data_fresh, (unsigned)w.reference_kind,
      (unsigned long)w.reference_lost_count,
      (long)w.pulse_min_seen, (long)w.pulse_max_seen, (long)w.span_pulses,
      (unsigned)w.moving, (unsigned)w.alarm, (unsigned)w.home_state,
      (unsigned)w.home_fail, (long)w.pulse_home_front,
      (long)cmd_rpm, (long)fb_rpm, status_word, error_code, error_sub, input_ports, limit_bits,
      (unsigned long)poll_ok, (unsigned long)poll_fail, (unsigned long)overrun,
      (unsigned long)resync, (unsigned long)last_error,
      (long)w.roll.pulse, (long)w.roll.pulse_min, (long)w.roll.pulse_max,
      (long)w.roll.span_pulses, roll_percent, (unsigned)w.roll.valid,
      (unsigned)w.roll.home_state, (unsigned)w.roll.home_fail,
      (unsigned)w.calib_state, (unsigned)w.calib_fail, (unsigned)w.calib_hold);
  if (length < 0 || (size_t)length + 5U >= sizeof(line)) return HAL_ERROR;
  for (k = 1; k < length; ++k) checksum ^= (uint8_t)line[k];
  line[length++] = '*';
  line[length++] = hex_chars[(checksum >> 4) & 0x0FU];
  line[length++] = hex_chars[checksum & 0x0FU];
  line[length++] = '\r';
  line[length++] = '\n';
  line[length] = '\0';
  status = EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)length);
  if (status == HAL_OK) sequence++;
  return status;
}

/* 磁力计原始值遥测（磁标定采集用，$UGMAG,seq,t_ms,mx,my,mz*HH）
 * 目的：硬铁/软铁标定需要在 PC 端记录"模块系原始 mag"(g_ekf_mag_raw, FLU, uT)。
 * 设计：
 *  - 独立语句而非扩展 $UGEKF：contcp_t.py / ekf_logger.py 均按前缀过滤+字段数校验，
 *    新前缀会被它们直接忽略，不破坏队友协议。
 *  - g_ekf_mag_raw 由 IMU 任务 EkfTask_PublishImuRaw() 单写(100Hz)，此处任务上下文散读；
 *    单个 float 读取在 M7 上原子，三分量间最多差一帧(10ms)，对标定(姿态缓变)无影响。
 *  - seq 独立自增，供 PC 端判丢帧。 */
HAL_StatusTypeDef EthernetUartDriver_SendMagTelemetry(void)
{
  static const char hex_chars[] = "0123456789ABCDEF";
  static char line[96];        /* static：IT 发送期间缓冲须保持有效；本行最长 ~70 字节 */
  static uint32_t s_mag_seq = 0U;
  uint8_t cks = 0U;
  int i = 0;
  int k;

  if (s_uart == NULL)
  {
    return HAL_ERROR;
  }
  if (s_tx_busy != 0U)
  {
    g_ethernet_uart_diag.tx_busy_count++;
    return HAL_BUSY;
  }

  line[i++] = '$';
  line[i++] = 'U';
  line[i++] = 'G';
  line[i++] = 'M';
  line[i++] = 'A';
  line[i++] = 'G';

  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)s_mag_seq, 1);
  line[i++] = ','; i += EthernetUartDriver_AppendUint(line + i, (unsigned long)HAL_GetTick(), 1);
  /* 模块系(FLU)原始磁场，uT；3 位小数足够(量化步距 800/32767≈0.024uT) */
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, g_ekf_mag_raw[0], 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, g_ekf_mag_raw[1], 3);
  line[i++] = ','; i += EthernetUartDriver_AppendFixed(line + i, g_ekf_mag_raw[2], 3);

  /* NMEA 异或校验：$ 与 * 之间所有字符 */
  for (k = 1; k < i; k++)
  {
    cks ^= (uint8_t)line[k];
  }
  line[i++] = '*';
  line[i++] = hex_chars[(cks >> 4) & 0x0FU];
  line[i++] = hex_chars[cks & 0x0FU];
  line[i++] = '\r';
  line[i++] = '\n';

  {
    HAL_StatusTypeDef st = EthernetUartDriver_SendRaw((const uint8_t *)line, (uint16_t)i);
    if (st == HAL_OK)
    {
      s_mag_seq++;
    }
    return st;
  }
}

void EthernetUartDriver_ClearRxRing(void)
{
  uint32_t i;

  __disable_irq();
  s_rx_head = 0U;
  s_rx_tail = 0U;
  s_rx_byte = 0U;
  for (i = 0U; i < ETHERNET_UART_RX_RING_SIZE; i++)
  {
    s_eth_rx_ring[i] = 0U;
  }
  __enable_irq();

  g_ethernet_uart_diag.ring_available_bytes = 0U;
  g_ethernet_uart_readout.ring_available_bytes = 0U;
}

bool EthernetUartDriver_CopyControlPack(
    EthernetUartReadoutPack *out_pack,
    uint8_t *out_eth_control_flag)
{
  if (out_pack == NULL || out_eth_control_flag == NULL)
  {
    return false;
  }

  taskENTER_CRITICAL();
  *out_pack = g_ethernet_uart_readout_pack;
  *out_eth_control_flag = g_ethernet_rx_message_flag;
  /* 控制任务读取时再检查尾舵租约，通信任务停顿也不继续保留旧偏角。
   * 在临界区内取 tick，避免新接收时间戳晚于预先取得的 now 造成无符号下溢。 */
  if (*out_eth_control_flag == 0U ||
      g_ethernet_control_policy != ETHERNET_UART_CONTROL_POLICY_STREAM ||
      (uint32_t)(HAL_GetTick() - g_ethernet_control_last_rx_tick) >
          ETHERNET_UART_CONTROL_TIMEOUT_MS)
  {
    out_pack->rudder_valid = 0U;
    out_pack->rudder_angle_cdeg = 0;
  }
  taskEXIT_CRITICAL();
  return true;
}

void EthernetUartDriver_OnRxComplete(UART_HandleTypeDef *huart)
{
  if (huart == NULL || s_uart == NULL || huart->Instance != s_uart->Instance)
  {
    return;
  }
  g_ethernet_uart_diag.rx_irq_count++;
  g_ethernet_uart_diag.rx_armed = 0U;
  EthernetUartDriver_RingPush(s_rx_byte);
//ISR 到此为止：不找帧、不算 CRC、不清 ring、不发 UART
  EthernetUartDriver_RearmReceive();
}

void EthernetUartDriver_OnTxComplete(UART_HandleTypeDef *huart)
{
  if (huart == NULL || s_uart == NULL || huart->Instance != s_uart->Instance)
  {
    return;
  }

  s_tx_busy = 0U;
  g_ethernet_uart_diag.tx_complete_count++;
  g_ethernet_uart_diag.tx_in_flight = 0U;
  g_ethernet_uart_diag.last_tx_tick = HAL_GetTick();
}

void EthernetUartDriver_OnError(UART_HandleTypeDef *huart)
{
  if (huart == NULL || s_uart == NULL || huart->Instance != s_uart->Instance)
  {
    return;
  }

  g_ethernet_uart_diag.uart_error_code = huart->ErrorCode;
  g_ethernet_uart_diag.last_error = 5U;

  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);

  /* Drain receiver data register to clear overrun condition */
  volatile uint32_t dummy = huart->Instance->RDR;
  (void)dummy;

  huart->RxState = HAL_UART_STATE_READY;
  EthernetUartDriver_RearmReceive();
}
