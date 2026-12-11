#ifndef IMU_CORE_H
#define IMU_CORE_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* ============================================================
 * IMU Frame Protocol Definitions
 * ============================================================
 */
#define IMU_FRAME_HEAD1  0x7EU
#define IMU_FRAME_HEAD2  0x23U

/* Function codes for IMU data types (per protocol specification) */
#define IMU_FUNC_RAW_DATA       0x04U  /* Return raw 9-axis data (accel+gyro+mag) */
#define IMU_FUNC_QUATERNION     0x16U  /* Return quaternion (q0,q1,q2,q3) */
#define IMU_FUNC_EULER          0x26U  /* Return Euler angles (roll,pitch,yaw) */
#define IMU_FUNC_BAROMETER      0x32U  /* Return barometer data (height,temp,pressure,pressure_ref) */
#define IMU_FUNC_VERSION        0x01U  /* Return firmware version (major,minor,patch) */
#define IMU_FUNC_RETURN_STATUS  0x81U  /* Return status response */

/* IMU 命令功能码 */
#define IMU_CMD_REQUEST_VERSION 0x80U  /* 请求固件版本 */
#define IMU_CMD_CALIBRATE_IMU   0x70U  /* 校准陀螺仪和加速度计 */
#define IMU_CMD_CALIBRATE_MAG   0x71U  /* 校准磁力计 */
#define IMU_CMD_CALIBRATE_TEMP  0x73U  /* 校准温度 */
#define IMU_CMD_SET_OUTPUT_FREQ 0x60U  /* 设置自动输出频率 */
#define IMU_CMD_SET_ALGO_TYPE   0x61U  /* 设置算法类型 */
#define IMU_CMD_RESET_USER_DATA 0xA0U  /* 重置用户数据 */

/* IMU 串口协议规定的输出频率范围，以及我们要求的目标频率。 */
#define IMU_OUTPUT_FREQ_MIN_HZ       25U    //最低频率
#define IMU_OUTPUT_FREQ_MAX_HZ      25U    //最高频率
#define IMU_OUTPUT_FREQ_TARGET_HZ   25U    //期望频率

/* Frame structure constants */
#define IMU_FRAME_MIN_LENGTH  5U   /* HEAD1 + HEAD2 + LENGTH + FUNCTION + CHECKSUM */
#define IMU_RX_BUFFER_SIZE   256U
#define IMU_FRAME_DATA_MAX    64U
#define IMU_RX_RECENT_DEBUG_SIZE 32U

/* ============================================================
 * IMU Data Structures (Raw sensor values and processed data)
 * ============================================================
 */

/* Accelerometer data (m/s^2) */
typedef struct
{
    float ax;
    float ay;
    float az;
} IMU_AccelData;

/* Gyroscope data (rad/s) */
typedef struct
{
    float gx;
    float gy;
    float gz;
} IMU_GyroData;

/* Magnetometer data (uT) */
typedef struct
{
    float mx;
    float my;
    float mz;
} IMU_MagData;

/* Raw IMU data (9-axis or 10-axis depending on configuration) */
typedef struct
{
    IMU_AccelData accel;
    IMU_GyroData gyro;
    IMU_MagData mag;
    uint32_t updated;  /* Flag indicating data was updated */
} IMU_RawData;

/* Euler angles (degrees) */
typedef struct
{
    float roll;   /* X-axis rotation */
    float pitch;  /* Y-axis rotation */
    float yaw;    /* Z-axis rotation */
    uint32_t updated;
} IMU_EulerAngle;

/* Quaternion representation */
typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
    uint32_t updated;
} IMU_Quaternion;

/* Barometer data (altitude, temperature, pressure) */
typedef struct
{
    float height;
    float temperature;
    float pressure;
    float pressure_contrast;
    uint32_t updated;
} IMU_BaroData;

/* 气压计只读快照：四个 float 保留模块原始单位，不作高度/压力换算。
 * received 表示曾收到 0x32 气压帧，不能由其他 IMU 帧或 updated 推断。
 * update_tick_ms 是该气压帧完成解析的板端毫秒时刻，不是传感器采样时刻。 */
typedef struct
{
    float height;
    float temperature;
    float pressure;
    float pressure_contrast;
    uint32_t update_seq;
    uint32_t update_tick_ms;
    uint32_t received;
} IMU_BaroSnapshot;

/* Version information */
typedef struct
{
    uint8_t version_high;
    uint8_t version_mid;
    uint8_t version_low;
} IMU_Version;

/* ============================================================
 * Module Initialization and Task Functions
 * ============================================================
 */

/**
 * @brief Initialize IMU module with the configured IMU UART handle.
 * @param uart_handle IMU UART handle from STM32 HAL.
 */
void IMU_Core_Init(UART_HandleTypeDef *uart_handle);

/**
 * @brief RX task routine (should be called in FreeRTOS task)
 * Processes incoming UART data from IMU module
 */
void IMU_Core_RunRxTask(void);

/**
 * @brief TX task routine (optional, for querying IMU)
 * Sends configuration or query commands to IMU
 */
void IMU_Core_RunTxTask(void);

/**
 * @brief 设置 IMU 模块的自动输出频率。
 * 协议帧格式：7E 23 07 60 <频率> 5F <校验和>。
 * @param frequency_hz 目标频率，单位 Hz，有效范围为 10～100。
 * @return 本次串口发送的 HAL 状态。
 *
 * 协议规定该命令没有返回帧，因此必须通过实际收到的原始数据帧率
 * 判断模块是否真正应用了新频率。
 */
HAL_StatusTypeDef IMU_Core_SetOutputFrequency(uint8_t frequency_hz);

/**
 * @brief 请求读取 IMU 模块的固件版本。
 * 协议帧格式：7E 23 07 80 01 00 29。
 * @return 本次串口发送的 HAL 状态。
 *
 * 该命令有版本返回帧，可用于验证“STM32 TX → IMU RX”方向是否真正连通。
 */
HAL_StatusTypeDef IMU_Core_RequestVersion(void);

/* ============================================================
 * Data Getter Functions - Access sensor readings
 * ============================================================
 */

/**
 * @brief Get raw 9-axis IMU data (accel, gyro, mag)
 * @param data Pointer to IMU_RawData structure (output)
 * @return 1 if data is valid/updated, 0 otherwise
 */
uint32_t IMU_Core_GetRawData(IMU_RawData *data);

/**
 * @brief Get Euler angles
 * @param euler Pointer to IMU_EulerAngle structure (output)
 * @return 1 if data is valid/updated, 0 otherwise
 */
uint32_t IMU_Core_GetEulerAngle(IMU_EulerAngle *euler);

/**
 * @brief Get quaternion
 * @param quat Pointer to IMU_Quaternion structure (output)
 * @return 1 if data is valid/updated, 0 otherwise
 */
uint32_t IMU_Core_GetQuaternion(IMU_Quaternion *quat);

/**
 * @brief Get barometer data
 * @param baro Pointer to IMU_BaroData structure (output)
 * @return 1 if data is valid/updated, 0 otherwise
 */
uint32_t IMU_Core_GetBaroData(IMU_BaroData *baro);

/* 跨任务一致复制最新气压帧，不清除 GetBaroData 使用的 updated 标志。
 * 返回 received；无气压帧时复制零初始化快照，空指针返回0。仅任务上下文调用。 */
uint32_t IMU_Core_CopyBaroSnapshot(IMU_BaroSnapshot *snapshot);

/**
 * @brief Get IMU version information
 * @param version Pointer to IMU_Version structure (output)
 * @return 1 if version has been read, 0 otherwise
 */
uint32_t IMU_Core_GetVersion(IMU_Version *version);

/* ============================================================
 * Diagnostic and State Functions
 * ============================================================
 */

/**
 * @brief Get number of complete frames received
 * @return Frame count
 */
uint32_t IMU_Core_GetFrameCount(void);

/**
 * @brief Get RX buffer overflow count
 * @return Overflow count
 */
uint32_t IMU_Core_GetRxOverflowCount(void);

/**
 * @brief Get number of CRC error frames
 * @return CRC error count
 */
uint32_t IMU_Core_GetCrcErrorCount(void);

/**
 * @brief Get last received function code
 * @return Function code
 */
uint8_t IMU_Core_GetLastFunctionCode(void);

/**
 * @brief Get return-state payload field: last received function code on IMU side.
 * @return Function code from IMU return-state frame.
 */
uint8_t IMU_Core_GetLastRxFunction(void);

/**
 * @brief Get return-state payload field: last execution state on IMU side.
 * @return State code from IMU return-state frame.
 */
int16_t IMU_Core_GetLastRxState(void);

/**
 * @brief Get UART RX interrupt callback count for IMU UART.
 * @return Number of times IMU UART RX complete callback fired.
 */
uint32_t IMU_Core_GetRxIrqCount(void);

/**
 * @brief Get raw byte count pushed into IMU ring buffer.
 * @return Total received bytes seen by IMU UART callback.
 */
uint32_t IMU_Core_GetRxByteCount(void);

/**
 * @brief Get byte count received by polling fallback path.
 * @return Number of bytes captured via RXNE polling (non-IRQ path).
 */
uint32_t IMU_Core_GetRxPollByteCount(void);

/**
 * @brief Copy recent RX bytes for protocol diagnostics.
 * @param out Destination buffer.
 * @param max_len Maximum bytes to copy.
 * @return Number of bytes copied.
 */
uint32_t IMU_Core_GetRecentRxBytes(uint8_t *out, uint32_t max_len);

/**
 * @brief Get successful RX interrupt re-arm count.
 * @return Number of HAL_OK returns from HAL_UART_Receive_IT re-arm attempts.
 */
uint32_t IMU_Core_GetRxRearmOkCount(void);

/**
 * @brief Get failed RX interrupt re-arm count.
 * @return Number of non-HAL_BUSY and non-HAL_OK re-arm failures.
 */
uint32_t IMU_Core_GetRxRearmFailCount(void);

/**
 * @brief Get initial RX interrupt arm status code.
 * @return HAL_StatusTypeDef value captured during IMU_Core_Init.
 */
uint32_t IMU_Core_GetRxInitStatus(void);

/** @brief 获取输出频率设置命令的发送尝试次数。 */
uint32_t IMU_Core_GetFreqSetAttemptCount(void);

/** @brief 获取输出频率设置命令的串口发送成功次数。 */
uint32_t IMU_Core_GetFreqSetSuccessCount(void);

/** @brief 获取最近一次发送输出频率命令时的 HAL 状态。 */
uint32_t IMU_Core_GetFreqSetLastStatus(void);

/** @brief 获取最近一次请求设置的输出频率，单位 Hz。 */
uint32_t IMU_Core_GetRequestedOutputFreqHz(void);

/** @brief 获取固件版本查询命令的发送尝试次数。 */
uint32_t IMU_Core_GetVersionRequestAttemptCount(void);

/** @brief 获取最近一次发送固件版本查询命令时的 HAL 状态。 */
uint32_t IMU_Core_GetVersionRequestLastStatus(void);

/**
 * @brief Reset all statistics counters
 */
void IMU_Core_ResetStatistics(void);

/* ============================================================
 * Optional: Weak callbacks for custom frame processing
 * ============================================================
 */

/**
 * @brief Get current state of UART RXNE flag
 * @return 1 if RXNE flag is set (data available), 0 otherwise
 */
uint32_t IMU_Core_GetUartRxneFlag(void);

/**
 * @brief Get current UART error flags
 * @return Bitmask: bit0=ORE, bit1=NE, bit2=FE, bit3=PE
 */
uint32_t IMU_Core_GetUartErrorFlags(void);

/**
 * @brief Optional: Weak callbacks for custom frame processing
 * User can override this to add custom processing
 */
void IMU_Core_OnFrameReceived(uint8_t function_code);

/**
 * @brief Callback for raw data updates
 * User can override to react immediately on data arrival
 */
void IMU_Core_OnRawDataUpdate(const IMU_RawData *data);

/**
 * @brief Internal UART RX callback
 * Called by HAL_UART_RxCpltCallback in glider_core.c
 * 
 * @param huart UART handle
 */
void IMU_OnUART_RxComplete(UART_HandleTypeDef *huart);
void IMU_OnUART_Irq(UART_HandleTypeDef *huart);
void IMU_OnUART_Error(UART_HandleTypeDef *huart);

#endif /* IMU_CORE_H */
