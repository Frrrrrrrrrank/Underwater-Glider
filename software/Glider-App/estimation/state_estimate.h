/* state_estimate.h
 * EKF 的输出状态快照定义，供控制器/上位机观察。
 * estimation → control / telemetry 的约定：状态估计输出快照。
 * 内嵌 ESKF wrapper 的 UgEkfOutput（姿态/位置/速度/状态/健康/诊断）+ 自增序号。
 *
 * 约定：
 *   - out.valid_for_control 是原有姿态/数值健康；水平位置另看 gnss 有效位和年龄。
 *   - 散读全局 g_state_estimate 仅供 Ozone 观察；闭环必须走 EkfBridge_CopyState()。
 */
#ifndef GLIDER_STATE_ESTIMATE_H
#define GLIDER_STATE_ESTIMATE_H

#include "ug_estimation/embedded/ug_ekf_glider.h"
#include <stdint.h>
#include "gnss_diagnostics.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t sensor_type;
  uint32_t driver_error;
  float    pressure_bar;
  uint32_t sample_seq;
  uint32_t sample_age_ms; /* 生成快照时的采样年龄；未知为 UINT32_MAX */
  uint8_t  valid;         /* 驱动样本有效位；可否用于融合另看 status */
  float    zero_bar;
  uint32_t zero_samples;
  uint8_t  zero_valid;
  uint8_t  status;
  uint32_t push_count;
  float    depth_meas_m;  /* 最近投喂的压力口深度，向下为正 */
} PressureDepthDiagnostics;

typedef struct {
  UgEkfOutput out;          /* 滤波器输出，字段见 ug_ekf_glider.h */
  uint32_t    update_seq;   /* 每次 EKF 刷新自增；读侧判新旧/校验一致性 */
  /* 深度观测被 ESKF 接受时递增；当前水面零点下未接受过观测时为 0。 */
  uint32_t    depth_measurement_seq;
  uint32_t    depth_measurement_tick_ms; /* 最近接受观测的原始压力采样时刻 */
  uint32_t    update_tick_ms; /* 本快照生成时刻；与遥测发送时刻区分 */
  GnssNavDiagnostics gnss;    /* 原点、鲜度、接受/拒绝和重捕获，随 out 一致发布 */
  PressureDepthDiagnostics pressure; /* 压力驱动、归零与投喂诊断，随 out 一致发布 */
} StateEstimate;

#ifdef __cplusplus
}
#endif

#endif /* GLIDER_STATE_ESTIMATE_H */
