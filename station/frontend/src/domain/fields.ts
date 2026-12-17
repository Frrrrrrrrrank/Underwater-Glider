import type { TelemetrySample } from '../types'

export type Topic = 'ugekf' | 'ugctl' | 'ugwrm' | 'ugbat' | 'ugrds' | 'ugps' | 'ugio'
export interface FieldDefinition { key: string; label: string; unit: string; precision: number; values?: Record<number, string> }
const field = (key: string, label: string, unit = '', precision = 0, values?: Record<number, string>): FieldDefinition => ({ key, label, unit, precision, values })
const binary = { 0: '否', 1: '是' }
export const topics: { key: Topic; label: string; description: string }[] = [
  { key: 'ugekf', label: '状态估计', description: 'UGEKF · 姿态、深度与估计质量' },
  { key: 'ugctl', label: 'PID 状态', description: 'UGCTL · 目标、反馈与输出指令' },
  { key: 'ugwrm', label: '双轴与总线', description: 'UGWRM · 俯仰轴与横滚轴的位置和校准' },
  { key: 'ugbat', label: '电池', description: 'UGBAT · 总压、采样与告警' },
  { key: 'ugrds', label: '北斗', description: 'UGRDS · 信号、短信与缓存坐标' },
  { key: 'ugps', label: '定位', description: 'UGPS · GPS 观测与融合诊断' },
  { key: 'ugio', label: '收发调度', description: 'UGIO · UART7 收发与 EKF 调度' },
]

// 显示名称、单位和枚举只有这一份定义，监控与诊断共同使用。
export const fields: Record<Topic, FieldDefinition[]> = {
  ugekf: [
    field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'),
    field('status', '估计器状态', '', 0, { 0: '未初始化', 1: '等待启动', 2: '等待静止', 3: '对齐中', 4: '运行中', 5: '故障' }),
    field('fl', '健康与就绪标志'), field('roll_deg', '横滚', '°', 2), field('pitch_deg', '俯仰', '°', 2), field('yaw_deg', '航向', '°', 2),
    field('pN', '北向相对位置', 'm', 3), field('pE', '东向相对位置', 'm', 3), field('depth', '深度', 'm', 3),
    field('vN', '北向速度', 'm/s', 3), field('vE', '东向速度', 'm/s', 3), field('vD', '下向速度', 'm/s', 3),
    ...['x', 'y', 'z'].map(axis => field('bg' + axis, '陀螺零偏 ' + axis.toUpperCase(), 'rad/s', 5)),
    ...['x', 'y', 'z'].map(axis => field('ba' + axis, '加计零偏 ' + axis.toUpperCase(), 'm/s²', 5)),
    field('Ppos', '位置协方差迹', 'm²', 3), field('Pvel', '速度协方差迹', '(m/s)²', 3), field('Patt', '姿态协方差迹', 'rad²', 3),
    field('nisD', '深度归一化创新', '', 3), field('accD', '深度更新接受次数'), field('rejD', '深度更新拒绝次数'),
    field('dstreak', '深度连续拒绝次数'), field('dreset', '深度重置次数'), field('dmeas', '压力测量深度', 'm', 3),
    field('dt', '传播步长', 's', 4), field('imuhz', 'IMU 更新频率', 'Hz', 2), field('tlast', '最近 IMU 时间', 's', 3),
    field('cal_crc', '磁标定 CRC'), field('cal_valid', '磁标定有效', '', 0, binary),
    field('gps_lat_e7', 'GPS 纬度', '1e-7°'), field('gps_lon_e7', 'GPS 经度', '1e-7°'),
    field('gps_n', 'GPS 北向位置', 'm', 3), field('gps_e', 'GPS 东向位置', 'm', 3),
    field('gps_origin_id', '定位原点 ID'), field('gps_origin_lat_e7', '原点纬度', '1e-7°'), field('gps_origin_lon_e7', '原点经度', '1e-7°'),
    field('gps_state', 'GPS 融合状态'), field('gps_flags', 'GPS 有效位'), field('gps_sample_seq', 'GPS 样本序号'),
    field('gps_rx_age_ms', 'GPS 接收年龄', 'ms'), field('gps_fuse_age_ms', 'GPS 融合年龄', 'ms'),
    field('imu_baro_height', 'IMU 气压高度原值', '', 3), field('imu_baro_temperature', 'IMU 气压温度原值', '', 3),
    field('imu_baro_pressure', 'IMU 气压压力原值', '', 3), field('imu_baro_pressure_contrast', 'IMU 气压参考原值', '', 3),
    field('imu_baro_seq', 'IMU 气压样本序号'), field('imu_baro_age_ms', 'IMU 气压样本年龄', 'ms'), field('imu_baro_valid', 'IMU 气压有效', '', 0, binary),
  ],
  ugctl: [
    field('schema', '协议版本'), field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'),
    field('mode', 'PID 模式', '', 0, { 0: '关闭', 1: '定俯仰', 2: '深度串级' }), field('phase', '航行相位', '', 0, { 0: '下潜', 1: '上浮' }),
    field('armed', '控制器使能', '', 0, binary), field('output_valid', '控制输出有效', '', 0, binary),
    field('fault', 'PID 服务状态', '', 0, { 0: '正常', 1: '未使能', 2: '指令超时', 3: 'PID 无效', 4: '参数 CRC 不匹配', 5: '估计无效', 6: '深度过期', 7: '指令无效', 8: '艇端控制器拒绝', 9: '位移无效' }),
    field('core_fault', '艇端控制器状态', '', 0, { 0: '正常', 1: '未使能', 2: '估计无效', 3: '配置无效', 4: '指令无效', 5: '步长无效', 6: '深度无效', 7: '位移无效' }),
    field('config_reject', '参数拒绝码'), field('command_id', '指令序号'), field('age_ms', '板端指令年龄', 'ms'),
    field('pid_valid', 'PID 参数有效', '', 0, binary), field('required_crc', '期望参数 CRC'), field('active_crc', '当前参数 CRC'), field('depth_seq', '深度采样序号'),
    field('target_depth', '目标深度', 'm', 3), field('depth', '控制器深度', 'm', 3), field('depth_error', '深度误差', 'm', 3),
    field('target_pitch_deg', '指令俯仰目标', '°', 2), field('pitch_sp_deg', '实际俯仰给定', '°', 2), field('pitch_deg', '控制器俯仰', '°', 2), field('pitch_error_deg', '俯仰误差', '°', 2),
    ...['p', 'i', 'd', 'out'].map(part => field('outer_' + part + '_mm', '深度环 ' + part.toUpperCase(), 'mm', 2)), field('outer_sat', '深度环饱和', '', 0, binary),
    field('target_displacement_mm', '目标油囊位移', 'mm', 2), field('displacement_mm', 'PID 油囊位移', 'mm', 2), field('displacement_error_mm', '油囊位移误差', 'mm', 2),
    ...['p', 'i', 'd', 'out'].map(part => field('inner_' + part + '_rpm', '俯仰环 ' + part.toUpperCase(), 'rpm', 1)), field('inner_sat', '俯仰环饱和', '', 0, binary),
    field('worm_rpm', '蜗杆转速指令', 'rpm'), field('pump_enable', '泵启停指令', '', 0, { 0: '停止', 1: '启动' }),
    field('pump_direction', '泵方向指令', '', 0, { 0: '上浮方向', 1: '下潜方向' }), field('thrust_pct', '推进指令', '%', 1),
    field('config_req', '参数请求次数'), field('config_apply', '参数应用次数'), field('config_reject_count', '参数拒绝次数'),
  ],
  ugwrm: [
    field('schema', '协议版本'), field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'), field('pulse', '当前位置脉冲', 'pulse'),
    field('stroke_percent', '蜗杆行程位置', '%', 2), field('mm_from_front', '距前端距离', 'mm', 2), field('span_valid', '行程参考有效', '', 0, binary),
    field('data_fresh', '反馈时效正常', '', 0, binary), field('ref_kind', '位置参考', '', 0, { 0: '无参考', 1: '未校准范围', 2: '校准参考' }), field('ref_lost', '参考丢失次数'),
    field('pulse_min', '最小原始脉冲', 'pulse'), field('pulse_max', '最大原始脉冲', 'pulse'), field('span_pulses', '行程跨度', 'pulse'),
    field('moving', '电机运动', '', 0, binary), field('alarm', '驱动器报警', '', 0, binary),
    field('home_state', '俯仰轴校准阶段', '', 0, { 0: '未校准', 1: '趋近前限位', 2: '慢速退出', 3: '完成', 4: '失败' }),
    field('home_fail', '俯仰轴校准失败原因', '', 0, { 0: '无', 1: '趋近超时', 2: '退出超时', 3: '反馈过期', 4: '已取消', 5: '端点超出脉冲范围', 6: '两端限位同时触发', 7: '横滚轴校准失败，双轴停止' }), field('pulse_home', '俯仰轴零点脉冲', 'pulse'),
    field('cmd_rpm', '电机指令转速', 'rpm'), field('fb_rpm', '电机反馈转速', 'rpm'), field('status_word', '驱动状态字'), field('err', '驱动错误码'), field('err_sub', '驱动错误子码'),
    field('input_ports', '驱动输入位图'), field('limit_bits', '限位输入位图'), field('poll_ok', '总线轮询成功次数'), field('poll_fail', '总线轮询失败次数'),
    field('overrun', '串口溢出次数'), field('enable_resync', '使能重同步次数'), field('last_error', '最近总线错误码'),
    field('roll_pulse', '横滚轴软件计数', 'pulse'), field('roll_pulse_min', '横滚轴 PB3 零端', 'pulse'),
    field('roll_pulse_max', '横滚轴 PB5 满端', 'pulse'), field('roll_span_pulses', '横滚轴实测跨度', 'pulse'),
    field('roll_percent', '横滚轴位置（估算）', '%', 2), field('roll_valid', '横滚轴参考有效', '', 0, binary),
    field('roll_home_state', '横滚轴校准阶段', '', 0, { 0: '未校准', 1: '趋近 PB3', 2: '退出 PB3', 3: '趋近 PB5', 4: '退出 PB5', 5: '返回 50%', 6: '完成', 7: '失败' }),
    field('roll_home_fail', '横滚轴校准失败原因', '', 0, { 0: '无', 1: '寻端超时', 2: '退出超时', 3: '回中超时', 4: '两端限位冲突', 5: '驱动停止或启动失败', 6: '跨度无效', 7: '已取消', 8: '俯仰轴校准失败' }),
    field('calib_state', '双轴校准状态', '', 0, { 0: '未校准', 1: '校准中', 2: '双轴完成', 3: '失败', 4: '已取消' }),
    field('calib_fail', '双轴校准结束原因', '', 0, { 0: '无', 1: '俯仰轴失败', 2: '横滚轴失败', 3: '已取消', 4: 'PID 接管' }), field('calib_hold', '校准保持', '', 0, binary),
  ],
  ugbat: [
    field('schema', '协议版本'), field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'),
    field('adc_raw', 'ADC 原值'), field('battery_mv', '总压原值', 'mV'), field('filtered_mv', '滤波总压', 'mV'),
    field('valid', '采样有效', '', 0, binary), field('state', '电池状态', '', 0, { 0: '初始化', 1: '正常', 2: '低压预警', 3: '严重低压', 4: '采样无效' }),
    field('sample_age_ms', '采样年龄', 'ms'), field('error_count', '采样错误次数'),
  ],
  ugrds: [
    field('schema', '协议版本'), field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'),
    field('signal_good', '信号可用', '', 0, binary), field('ready_to_send', '发送就绪', '', 0, binary),
    field('pending', '待发送', '', 0, binary), field('waiting_ack', '等待模块回执', '', 0, binary),
    field('last_result', '最近短信结果', '', 0, { 0: '空闲', 1: '等待发送', 2: '等待回执', 3: '模块确认', 4: '模块拒绝', 5: '回执超时', 6: '串口错误' }),
    field('attempt_count', '发送尝试'), field('sent_count', '提交次数'), field('send_ok_count', '模块确认次数'),
    field('reject_count', '拒绝次数'), field('timeout_count', '超时次数'), field('uart_fail_count', '串口失败次数'),
    field('last_hal_status', '最近 HAL 状态'), field('last_uart_error', '最近串口错误'),
    field('tx_mode', '任务模式', '', 0, { 0: '信号查询', 1: '定位', 2: '仅接收' }),
    field('card_id_known', '卡号已知', '', 0, binary), field('card_mismatch', '卡号不匹配', '', 0, binary),
    field('has_cached_fix', '已有缓存定位', '', 0, binary), field('local_latitude_deg_e7', '缓存纬度', '1e-7°'), field('local_longitude_deg_e7', '缓存经度', '1e-7°'),
    field('target_valid', '目标有效', '', 0, binary), field('goto_received_count', '目标接收次数'),
    field('target_latitude_deg_e7', '目标纬度', '1e-7°'), field('target_longitude_deg_e7', '目标经度', '1e-7°'),
  ],
  ugps: [
    field('schema', '协议版本'), field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'), field('state', '融合状态'), field('reason', '最近融合原因'),
    field('flags', '有效位'), field('sample_seq', 'GPS 样本序号'), field('rx_age_ms', 'GPS 接收年龄', 'ms'), field('fuse_age_ms', '位置融合年龄', 'ms'),
    field('utc_date', 'UTC 日期'), field('utc_ms', 'UTC 毫秒'), field('lat_e7', 'GPS 纬度', '1e-7°'), field('lon_e7', 'GPS 经度', '1e-7°'),
    field('origin_id', '原点 ID'), field('origin_lat_e7', '原点纬度', '1e-7°'), field('origin_lon_e7', '原点经度', '1e-7°'),
    field('meas_n_mm', 'GPS 北向观测', 'mm'), field('meas_e_mm', 'GPS 东向观测', 'mm'), field('est_n_mm', 'EKF 北向位置', 'mm'), field('est_e_mm', 'EKF 东向位置', 'mm'),
    field('innov_n_mm', '北向创新', 'mm'), field('innov_e_mm', '东向创新', 'mm'), field('nis_milli', '位置 NIS ×1000'), field('r_var_cm2', '位置观测方差', 'cm²'),
    field('pnn_cm2', '北向位置方差', 'cm²'), field('pne_cm2', '位置 NE 协方差', 'cm²'), field('pee_cm2', '东向位置方差', 'cm²'),
    field('accept_count', '位置接受次数'), field('reject_count', '位置拒绝次数'), field('reset_count', '重锚次数'),
    field('duplicate_count', '重复样本次数'), field('drop_count', '丢样次数'), field('input_reject_count', '输入拒绝次数'),
    field('quality_source', '质量来源'), field('velocity_source', '速度来源'), field('vel_fuse_age_ms', '速度融合年龄', 'ms'), field('no_fix_count', '无定位次数'),
    field('meas_vn_mmps', 'GPS 北向速度', 'mm/s'), field('meas_ve_mmps', 'GPS 东向速度', 'mm/s'), field('est_vn_mmps', 'EKF 北向速度', 'mm/s'), field('est_ve_mmps', 'EKF 东向速度', 'mm/s'),
    field('vel_nis_milli', '速度 NIS ×1000'), field('vel_r_var_cm2ps2', '速度观测方差', 'cm²/s²'),
    field('pvn_cm2ps2', '北向速度方差', 'cm²/s²'), field('pvne_cm2ps2', '速度 NE 协方差', 'cm²/s²'), field('pve_cm2ps2', '东向速度方差', 'cm²/s²'),
    field('vel_accept_count', '速度接受次数'), field('vel_reject_count', '速度拒绝次数'), field('recovery_reason', '重锚原因'),
    ...['before', 'after'].flatMap(stage => ['n', 'e'].map(axis => field('reset_' + stage + '_' + axis + '_mm', '重锚' + (stage === 'before' ? '前' : '后') + ' ' + axis.toUpperCase(), 'mm'))),
    ...['before', 'after'].flatMap(stage => ['vn', 've'].map(axis => field('reset_' + stage + '_' + axis + '_mmps', '重锚' + (stage === 'before' ? '前' : '后') + ' ' + axis.toUpperCase(), 'mm/s'))),
    field('reset_age_ms', '距重锚', 'ms'), field('reset_valid_mask', '重锚有效位'),
  ],
  ugio: [
    field('schema', '协议版本'), field('seq', '帧序号'), field('t_ms', '板端时间', 'ms'),
    field('rx_loops', '接收任务轮次'), field('last_rx_task_ms', '最近接收任务', 'ms'), field('max_rx_task_gap_ms', '最大接收任务间隔', 'ms'),
    field('rx_lines', '接收行数'), field('last_lf_rx_ms', '最近换行入环', 'ms'), field('last_lf_task_ms', '最近组行时刻', 'ms'),
    field('last_lf_wait_ms', '最近组行等待', 'ms'), field('max_lf_wait_ms', '最大组行等待', 'ms'), field('uart_drop', 'UART7 丢字节'),
    field('gnss_lines', 'GPS 行数'), field('last_gnss_rx_ms', '最近 GPS 入环', 'ms'), field('last_gnss_wait_ms', '最近 GPS 等待', 'ms'), field('max_gnss_wait_ms', '最大 GPS 等待', 'ms'),
    field('tx_loops', '发送任务轮次'), field('last_tx_task_ms', '最近发送任务', 'ms'), field('max_tx_task_gap_ms', '最大发送任务间隔', 'ms'),
    field('rn_request_count', '定位模式请求次数'), field('last_rn_request_ms', '最近定位请求', 'ms'), field('rn_reply_count', '定位模式回执次数'), field('last_rn_reply_ms', '最近定位回执', 'ms'),
    field('tc_reply_count', '透传回执次数'), field('ekf_step_last_ms', '最近 EKF 单轮耗时', 'ms'), field('ekf_step_max_ms', '最大 EKF 单轮耗时', 'ms'), field('ekf_yield_count', 'EKF 让出次数'),
  ],
}

export const invalidReasonLabels: Record<string, string> = {
  non_finite: '数值无效', ekf_not_valid: '估计未就绪', worm_span_invalid: '行程参考未建立', worm_feedback_stale: '驱动反馈过期',
  ekf_validity_not_reported: '估计有效性未知',
  pid_off: 'PID 已关闭', pid_mode_unknown: 'PID 模式未知', pid_feedback_inactive: 'PID 反馈未更新',
  worm_not_calibrated: '行程未校准', worm_reference_invalid: '校准参考未建立',
  worm_span_validity_not_reported: '行程参考有效性未知', worm_feedback_validity_not_reported: '驱动反馈状态未知',
  roll_reference_invalid: '横滚轴参考未建立', roll_validity_not_reported: '横滚轴参考有效性未知',
  battery_initializing: '电池采样初始化', battery_invalid: '电池采样无效', battery_sample_stale: '电池采样过期', battery_validity_not_reported: '电池有效性未知',
  rdss_no_cached_fix: '无缓存定位', rdss_no_target: '无目标坐标',
  gps_not_reported: '未上报定位扩展', gps_origin_unavailable: '定位原点未建立', gps_not_anchored: '位置未锚定',
  gps_measurement_unavailable: '定位观测不可用', gps_measurement_stale: '历史定位', gps_covariance_unavailable: '位置协方差不可用',
  gps_innovation_unavailable: '位置创新不可用', gps_never_fused: '尚未融合', gps_age_unknown: '年龄未知', coordinate_out_of_range: '坐标超出范围',
  gps_velocity_untrusted: '速度推算', gps_velocity_measurement_unavailable: '速度观测不可用', gps_velocity_covariance_unavailable: '速度协方差不可用',
  gps_velocity_innovation_unavailable: '速度创新不可用', gps_recovery_unavailable: '无重锚记录', gps_recovery_value_unavailable: '重锚字段不可用',
  imu_baro_not_reported: '未上报气压', imu_baro_unavailable: '气压不可用', imu_baro_invalid_value: '气压数值无效', imu_baro_stale: '历史气压', imu_baro_age_unknown: '气压年龄未知',
}
export function definition(topic: Topic, key: string): FieldDefinition {
  return fields[topic].find(item => item.key === key) ?? field(key, key, '', 3)
}
export function fieldIssue(sample: TelemetrySample | undefined, topic: Topic, key: string): string | null {
  if (!sample) return '未收到'
  if (!sample.fresh) return '数据过期'
  const reason = sample.invalid_fields?.[key]
  if (reason) return invalidReasonLabels[reason] ?? reason
  const value = sample.data[key]
  if (value === null || value === undefined || (typeof value === 'number' && !Number.isFinite(value))) return '数值不可用'
  // PID 关闭或提前退出时板端清零计算结果；请求目标与状态字段独立读取。
  if (topic === 'ugctl' && ['depth', 'pitch_deg', 'displacement_mm', 'depth_error', 'pitch_error_deg', 'displacement_error_mm', 'pitch_sp_deg', 'target_displacement_mm'].includes(key)) {
    if (sample.data.mode === 0) return 'PID 已关闭'
    if (sample.data.mode !== 1 && sample.data.mode !== 2) return 'PID 模式未知'
    if (sample.data.armed !== 1 || sample.data.output_valid !== 1 || sample.data.fault !== 0) return 'PID 反馈未更新'
  }
  // 空 invalid_fields 不等于板端有效位存在；关键信息缺失时保守显示未知。
  if (topic === 'ugekf' && ['roll_deg', 'pitch_deg', 'yaw_deg', 'pN', 'pE', 'depth', 'vN', 'vE', 'vD', 'bgx', 'bgy', 'bgz', 'bax', 'bay', 'baz'].includes(key)) {
    const flags = sample.data.fl
    if (typeof flags !== 'number' || !Number.isInteger(flags) || flags < 0 || flags > 0xffffffff) return '估计有效性未知'
    if ((flags & 2) === 0) return '估计未就绪'
  }
  if (topic === 'ugwrm' && key === 'roll_percent') {
    if (sample.data.roll_valid !== 0 && sample.data.roll_valid !== 1) return invalidReasonLabels.roll_validity_not_reported
    if (sample.data.roll_valid !== 1) return invalidReasonLabels.roll_reference_invalid
  }
  if (topic === 'ugwrm' && ['stroke_percent', 'mm_from_front'].includes(key)) {
    if (sample.data.ref_kind !== 2) return sample.data.ref_kind === 1 ? '行程未校准' : '校准参考未建立'
    if (sample.data.span_valid !== 0 && sample.data.span_valid !== 1) return '行程参考有效性未知'
    if (sample.data.span_valid !== 1) return '行程参考未建立'
  }
  if (topic === 'ugwrm' && ['stroke_percent', 'mm_from_front', 'pulse', 'fb_rpm'].includes(key)) {
    if (sample.data.data_fresh !== 0 && sample.data.data_fresh !== 1) return '驱动反馈状态未知'
    if (sample.data.data_fresh !== 1) return '驱动反馈过期'
  }
  if (topic === 'ugbat' && ['adc_raw', 'battery_mv', 'filtered_mv'].includes(key)) {
    if (sample.data.state === 0) return '电池采样初始化'
    if (sample.data.valid === 0 || sample.data.state === 4) return '电池采样无效'
    const age = sample.data.sample_age_ms
    if (sample.data.valid !== 1 || ![1, 2, 3].includes(Number(sample.data.state)) || typeof sample.data.state !== 'number'
        || typeof age !== 'number' || !Number.isInteger(age) || age < 0 || age > 0xffffffff) return '电池有效性未知'
    if (age > 500) return '电池采样过期'
  }
  if (topic === 'ugrds' && ['local_latitude_deg_e7', 'local_longitude_deg_e7'].includes(key) && sample.data.has_cached_fix !== 1) return '无缓存定位'
  if (topic === 'ugrds' && ['target_latitude_deg_e7', 'target_longitude_deg_e7'].includes(key) && sample.data.target_valid !== 1) return '无目标坐标'
  return null
}
// 估计就绪只由当前估计帧判断，与其他主题是否到齐无关。
export function estimateReady(sample: TelemetrySample | undefined): boolean {
  if (fieldIssue(sample, 'ugekf', 'fl')) return false
  const flags = sample?.data.fl
  return typeof flags === 'number' && Number.isInteger(flags) && flags >= 0 && flags <= 0xffffffff && (flags & 2) !== 0
}
export function numeric(sample: TelemetrySample | undefined, topic: Topic, key: string): number | null {
  if (fieldIssue(sample, topic, key)) return null
  const value = sample?.data[key]
  return typeof value === 'number' && Number.isFinite(value) ? value : null
}
// 标定下限为 0%，上限为 100%。越过刻度立即撤下指针，偏离达到全行程的 5% 才报警。
// 使用未舍入的有效读数，不把越界值夹回端点，也不从一根轴的状态推定另一根轴有效。
const travelAlarmPercent = 5
export function travelDisplay(sample: TelemetrySample | undefined, key: 'stroke_percent' | 'roll_percent') {
  const value = numeric(sample, 'ugwrm', key)
  const outside = value !== null && (value < 0 || value > 100)
  const alarm = value !== null && value <= -travelAlarmPercent ? '低于标定下限 ' + (-value).toFixed(2) + '%'
    : value !== null && value >= 100 + travelAlarmPercent ? '高于标定上限 ' + (value - 100).toFixed(2) + '%'
    : null
  return { value, outside, alarm, pointer: outside ? null : value, label: value === null ? '—' : value.toFixed(2) }
}
export function formatField(topic: Topic, key: string, value: unknown): string {
  if (value === null || value === undefined) return '—'
  const meta = definition(topic, key)
  if (typeof value === 'number') {
    if (!Number.isFinite(value)) return '—'
    return meta.values ? meta.values[value] ?? '未知 (' + value + ')' : value.toFixed(meta.precision)
  }
  return typeof value === 'object' ? JSON.stringify(value) : String(value)
}
