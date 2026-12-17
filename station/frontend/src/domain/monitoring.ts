import type { TelemetrySample } from '../types'
import { fieldIssue, numeric, type Topic } from './fields'

export type MonitorTone = 'ok' | 'warn' | 'bad' | 'muted'
export interface BatterySummary { label: string; voltage: string; tone: MonitorTone; notice: string | null }
export interface MonitorRow { key: string; label: string; value: string; tone?: MonitorTone }
export interface Position {
  north: number; east: number; aided: boolean; origin: number | null
  gpsState: number | null; resetCount: number | null
  received: string; session: string | null; source: Topic; staleAfterMs: number
}
export interface NavigationSummary {
  source: string; state: string; measurement: string; estimate: string; rows: MonitorRow[]
  position: Position | null
}
const UNKNOWN_AGE = 0xffffffff
const finite = (value: unknown): value is number => typeof value === 'number' && Number.isFinite(value)
const uint = (value: unknown): value is number => finite(value) && Number.isInteger(value) && value >= 0 && value <= UNKNOWN_AGE

export function batterySummary(sample?: TelemetrySample): BatterySummary {
  if (!sample) return { label: '未收到', voltage: '—', tone: 'muted', notice: null }
  if (!sample.fresh) return { label: '数据过期', voltage: '—', tone: 'warn', notice: '电池遥测超时' }
  const issue = fieldIssue(sample, 'ugbat', 'filtered_mv')
  if (issue) return { label: issue.replace('电池', ''), voltage: '—', tone: sample.data.state === 0 ? 'muted' : 'warn', notice: sample.data.state === 0 ? null : issue }
  const value = numeric(sample, 'ugbat', 'filtered_mv')
  const state = sample.data.state
  const label = state === 1 ? '正常' : state === 2 ? '低压预警' : state === 3 ? '严重低压' : '状态未知'
  const voltage = value === null ? '—' : (value / 1000).toFixed(2) + ' V'
  return { label, voltage, tone: state === 3 ? 'bad' : state === 2 ? 'warn' : state === 1 ? 'ok' : 'muted', notice: state === 2 || state === 3 ? '电池' + label + '（' + voltage + '）' : null }
}

// 接收年龄随浏览器时钟推进；重复遥测不把旧的定位年龄重新清零。
function age(sample: TelemetrySample, key: string): number | null {
  const value = sample.data[key]
  return uint(value) && value !== UNKNOWN_AGE ? value + sample.age_ms : null
}
function ageLabel(value: number | null): string { return value === null ? '—' : (value / 1000).toFixed(1) + ' s' }
function coordinate(value: unknown, latitude: boolean): string {
  return finite(value) && Number.isInteger(value) && Math.abs(value) <= (latitude ? 9e8 : 18e8) ? (value / 1e7).toFixed(7) + '°' : '—'
}
function allowed(sample: TelemetrySample, key: string, historical = false): boolean {
  const reason = sample.invalid_fields?.[key]
  return finite(sample.data[key]) && (!reason || historical && reason === 'gps_measurement_stale')
}
function pair(sample: TelemetrySample, north: string, east: string, divisor: number, historical = false): string {
  return allowed(sample, north, historical) && allowed(sample, east, historical)
    ? (Number(sample.data[north]) / divisor).toFixed(2) + ' / ' + (Number(sample.data[east]) / divisor).toFixed(2) + ' m' : '—'
}

export function navigationSummary(telemetry: Record<string, TelemetrySample>): NavigationSummary {
  const extended = telemetry.ugekf?.data.gps_flags !== undefined && telemetry.ugekf?.data.gps_flags !== null
  // 有扩展就使用同一份 UGEKF 快照；不把新旧主题拼成不存在的一次定位。
  const sample = extended ? telemetry.ugekf : telemetry.ugps
  const topic: Topic = extended ? 'ugekf' : 'ugps'
  const keys = extended
    ? { flags: 'gps_flags', state: 'gps_state', lat: 'gps_lat_e7', lon: 'gps_lon_e7', n: 'gps_n', e: 'gps_e', en: 'pN', ee: 'pE', origin: 'gps_origin_id', rx: 'gps_rx_age_ms', fuse: 'gps_fuse_age_ms' }
    : { flags: 'flags', state: 'state', lat: 'lat_e7', lon: 'lon_e7', n: 'meas_n_mm', e: 'meas_e_mm', en: 'est_n_mm', ee: 'est_e_mm', origin: 'origin_id', rx: 'rx_age_ms', fuse: 'fuse_age_ms' }
  const labels = !extended && sample?.data.schema === 1
    ? ['等待定位', '获取定位', '辅助定位', '惯性推算', '重新定位', '等待估计器']
    : ['等待定位', '仅位置辅助', '跟踪', '惯性推算', '重新定位', '等待估计器']
  const flags = sample && uint(sample.data[keys.flags]) ? Number(sample.data[keys.flags]) : 0
  const stateCode = sample?.data[keys.state]
  const fresh = !!sample?.fresh
  const rxAge = sample && fresh ? age(sample, keys.rx) : null
  const fuseAge = sample && fresh && (flags & 128) !== 0 ? age(sample, keys.fuse) : null
  const gpsAvailable = fresh && (flags & 32) !== 0 && !!sample && allowed(sample, keys.lat, true) && allowed(sample, keys.lon, true)
    && coordinate(sample.data[keys.lat], true) !== '—' && coordinate(sample.data[keys.lon], false) !== '—'
  const current = gpsAvailable && rxAge !== null && rxAge <= 1500 && stateCode !== 3 && stateCode !== 4
  const measurement = !fresh ? sample ? '数据过期' : '未收到' : !gpsAvailable ? '无有效定位' : current ? '当前定位' : '历史定位'
  const estimateValid = fresh && (flags & 2) !== 0 && !!sample && allowed(sample, keys.en) && allowed(sample, keys.ee) &&
    (topic !== 'ugekf' || numeric(sample, 'ugekf', 'pN') !== null && numeric(sample, 'ugekf', 'pE') !== null)
  const aided = estimateValid && (flags & 4) !== 0 && (stateCode === 1 || stateCode === 2) && fuseAge !== null && fuseAge <= 5000
  // 地图、底栏与详情只读同一对估计值。不能从格式化后的字符串取数或混入 GPS 测量。
  const scale = extended ? 1 : 1000
  const origin = sample?.data[keys.origin]
  const position: Position | null = estimateValid && sample ? {
    north: Number(sample.data[keys.en]) / scale, east: Number(sample.data[keys.ee]) / scale,
    aided, origin: (flags & 1) && uint(origin) && origin !== UNKNOWN_AGE ? origin : null,
    gpsState: uint(stateCode) ? stateCode : null,
    // UGEKF 不含重锚计数。只有坐标本身来自 UGPS 时才取该行的 reset_count。
    resetCount: !extended && uint(sample.data.reset_count) ? sample.data.reset_count : null,
    received: sample.received_at, session: sample.session_id, source: topic, staleAfterMs: sample.stale_after_ms,
  } : null
  const estimate = !fresh ? '—' : !estimateValid ? '未锚定' : aided ? 'GPS 辅助' : '惯性推算'
  const state = !fresh ? sample ? '数据过期' : '未收到' : uint(stateCode) ? labels[stateCode] ?? '状态未知' : '状态未知'
  const gpsTone: MonitorTone = current ? 'ok' : gpsAvailable ? 'warn' : 'muted'
  const rows: MonitorRow[] = [
    { key: 'state', label: '融合状态', value: state },
    { key: 'measurement', label: 'GPS', value: measurement, tone: gpsTone },
    { key: 'latitude', label: '纬度', value: gpsAvailable && sample ? coordinate(sample.data[keys.lat], true) : '—', tone: gpsTone },
    { key: 'longitude', label: '经度', value: gpsAvailable && sample ? coordinate(sample.data[keys.lon], false) : '—', tone: gpsTone },
    { key: 'gps-ne', label: 'GPS 北 / 东', value: gpsAvailable && sample && (flags & 1) !== 0 ? pair(sample, keys.n, keys.e, extended ? 1 : 1000, true) : '—', tone: gpsTone },
    { key: 'ekf-ne', label: 'EKF 北 / 东', value: position ? position.north.toFixed(2) + ' / ' + position.east.toFixed(2) + ' m' : '—', tone: aided ? 'ok' : 'muted' },
    { key: 'estimate', label: 'EKF 来源', value: estimate },
    { key: 'origin', label: '原点 ID', value: fresh && sample && (flags & 1) !== 0 && uint(sample.data[keys.origin]) ? String(sample.data[keys.origin]) : '—' },
    { key: 'ages', label: '接收 / 融合年龄', value: ageLabel(rxAge) + ' / ' + ageLabel(fuseAge) },
  ]
  return { source: sample ? topic.toUpperCase() : 'GPS', state, measurement, estimate, rows, position }
}

export function rdssRows(sample?: TelemetrySample): MonitorRow[] {
  function value(key: string): number | null { return numeric(sample, 'ugrds', key) }
  const result = value('last_result')
  const pending = value('waiting_ack') === 1 ? '等待模块回执' : value('pending') === 1 ? '待发送' : value('ready_to_send') === 1 ? '就绪' : sample?.fresh ? '未就绪' : '—'
  const mode = value('tx_mode')
  const cached = sample?.fresh && value('has_cached_fix') === 1
  const target = sample?.fresh && value('target_valid') === 1
  const signal = value('signal_good')
  const count = (key: string) => value(key) === null ? '—' : String(value(key))
  return [
    { key: 'signal', label: '信号', value: signal === null ? '—' : signal === 1 ? '可用' : '弱 / 无信号', tone: signal === 1 ? 'ok' : signal === 0 ? 'warn' : 'muted' },
    { key: 'mode', label: '任务模式', value: mode === null ? '—' : ['信号查询', '定位', '仅接收'][mode] ?? '未知' },
    { key: 'pending', label: '发送状态', value: pending },
    { key: 'result', label: '最近结果', value: result === null ? '—' : ['空闲', '等待发送', '等待回执', '模块确认', '模块拒绝', '回执超时', '串口错误'][result] ?? '未知', tone: result === 3 ? 'ok' : result !== null && result >= 4 ? 'warn' : 'muted' },
    { key: 'counts', label: '尝试 / 模块确认', value: count('attempt_count') + ' / ' + count('send_ok_count') },
    { key: 'cached-lat', label: '缓存纬度', value: cached ? coordinate(value('local_latitude_deg_e7'), true) : '—' },
    { key: 'cached-lon', label: '缓存经度', value: cached ? coordinate(value('local_longitude_deg_e7'), false) : '—' },
    { key: 'target-lat', label: '目标纬度', value: target ? coordinate(value('target_latitude_deg_e7'), true) : '—' },
    { key: 'target-lon', label: '目标经度', value: target ? coordinate(value('target_longitude_deg_e7'), false) : '—' },
  ]
}
