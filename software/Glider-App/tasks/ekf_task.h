/* ekf_task.h
 *
 * ESKF 的 FreeRTOS 任务层，事件触发循环 + IMU 输入入口。
 * 估计逻辑在 ekf_bridge；本层只负责 RTOS 调度与唤醒，是唯一碰滤波器单例的任务。
 */
#ifndef EKF_TASK_H
#define EKF_TASK_H

#include "imu_core.h"     /* IMU_RawData */
#include <stdint.h>
#include "gnss_sample.h"

#ifdef __cplusplus
extern "C" {
#endif

#define EKF_FLAG_GNSS        (0x02U)   /* 新自机定位样本 */
#define EKF_FLAG_IMU         (0x01U)   /* osThreadFlags 位，新 IMU 帧就绪 */
#define EKF_TASK_FALLBACK_MS (20U)     /* 无 IMU 帧时的心跳兜底周期 (ms) */
#define EKF_TASK_RELEASE_TICKS (2U)   /* 每轮计算后阻塞两 tick；本项目 1 kHz 时为 2 ms。 */

/* FreeRTOS 任务入口在main.c 用 osThreadNew 注册 */
void StartEkfTask(void *argument);

/* IMU task 拿到新 raw 帧后调用，线程上下文，非 ISR：
 *   先把 gyro/accel 投喂给 bridge; 之后记录 raw mag 调试值，第一阶段不入 EKF，需标定软磁硬磁参数；
 *   然后调用 osThreadFlagsSet 唤醒 EKF task。t_us 用 GliderTime_NowUs() */
void EkfTask_PublishImuRaw(const IMU_RawData *raw, uint64_t t_us);
void EkfTask_PublishGnss(const GnssSample *sample);

/* Ozone 观察量 */
extern volatile uint32_t g_ekf_task_loop_count;
extern volatile uint32_t g_ekf_stack_high_water_words;  /* 任务栈剩余水位 (words) */
extern volatile uint32_t g_ekf_step_last_ms; /* 最近一次 bridge 的墙钟耗时，包含被抢占时间。 */
extern volatile uint32_t g_ekf_step_max_ms;  /* 本次运行 bridge 的最大墙钟耗时。 */
extern volatile uint32_t g_ekf_yield_count;  /* 每轮主动阻塞后返回的累计次数。 */
extern volatile float    g_ekf_mag_raw[3];              /* raw mag(uT)，v1 不入 EKF */
extern volatile float    g_ekf_imu_hz;                  /* 实测 IMU 真实新帧率 (Hz)，每秒刷新 */

#ifdef __cplusplus
}
#endif

#endif /* EKF_TASK_H */
