// 外部数据源（contcp 快照、Hippo/八桨 ROS 网关）的身份与样本解读。
// 后台 ExternalSource 在快照顶层加 vehicle；H7 直连旧快照没有该字段。
import type { TelemetrySample } from '../types'

export type VehicleType = 'glider' | 'hippo4' | 'auv8'
export type VehicleOrigin = 'live' | 'sim' | 'bag' | 'fixture'
export type VehicleSource = 'contcp' | 'rov'
export interface VehicleIdentity {
  id: string; type: VehicleType; origin: VehicleOrigin; source: VehicleSource
  seq?: number; boot_id?: string
}
// 视图只由快照决定：同一份构建先后连接三种后台时自动切换。
export type ViewKind = 'glider-direct' | 'glider-contcp' | 'rov'

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === 'object' && value !== null && !Array.isArray(value)

export function parseVehicle(value: unknown): VehicleIdentity | null {
  if (!isRecord(value) || typeof value.id !== 'string' || !value.id) return null
  if (!['glider', 'hippo4', 'auv8'].includes(String(value.type))) return null
  if (!['live', 'sim', 'bag', 'fixture'].includes(String(value.origin))) return null
  if (!['contcp', 'rov'].includes(String(value.source))) return null
  if (value.seq !== undefined && (typeof value.seq !== 'number' || !Number.isInteger(value.seq) || value.seq < 0)) return null
  if (value.boot_id !== undefined && typeof value.boot_id !== 'string') return null
  return value as unknown as VehicleIdentity
}

export function viewKind(vehicle: VehicleIdentity | null): ViewKind {
  if (vehicle?.source === 'rov') return 'rov'
  if (vehicle?.source === 'contcp') return 'glider-contcp'
  return 'glider-direct'
}

export const originLabels: Record<VehicleOrigin, string> = { live: 'LIVE 实艇', sim: 'SIM 仿真', bag: 'BAG 回放', fixture: 'FIXTURE 夹具' }
export const vehicleTypeLabels: Record<VehicleType, string> = { glider: '滑翔机', hippo4: 'Hippo 四桨', auv8: '八桨 AUV' }
// live 用醒目色提醒：此时数据和任务命令都对应真实艇体。
export const originTone = (origin: VehicleOrigin | null) => origin === 'live' ? 'bad' : origin === 'fixture' ? 'warn' : 'ok'

// ---------- 数值单位：按上游字段名后缀推断，不在前端写死字段表 ----------
const UNIT_SUFFIXES: [string, string][] = [
  ['_radps', 'rad/s'], ['_dps', '°/s'], ['_mps', 'm/s'], ['_mps2', 'm/s²'], ['_mm', 'mm'], ['_ms', 'ms'],
  ['_ns', 'ns'], ['_pa', 'Pa'], ['_kpa', 'kPa'], ['_deg', '°'], ['_rad', 'rad'], ['_rpm', 'rpm'],
  ['_pct', '%'], ['_percent', '%'], ['_hz', 'Hz'], ['_m', 'm'], ['_s', 's'], ['_v', 'V'], ['_a', 'A'], ['_n', 'N'], ['_nm', 'N·m'],
]
export function unitOf(key: string): string {
  const lower = key.toLowerCase()
  // 最长后缀优先，避免 _mps 被 _s 截走、_mm 被 _m 截走。
  let best = ''
  let unit = ''
  for (const [suffix, label] of UNIT_SUFFIXES) {
    if (lower.endsWith(suffix) && suffix.length > best.length) { best = suffix; unit = label }
  }
  return unit
}

export function formatValue(key: string, value: unknown): string {
  if (value === null || value === undefined) return '—'
  if (typeof value === 'boolean') return value ? '是' : '否'
  if (typeof value === 'number') {
    if (!Number.isFinite(value)) return '非有限值'
    if (Number.isInteger(value)) return String(value)
    const unit = unitOf(key)
    const digits = unit === 'Pa' ? 0 : ['°', '%'].includes(unit) ? 1 : 3
    return value.toFixed(digits)
  }
  if (typeof value === 'string') return value || '（空）'
  return JSON.stringify(value)
}

// ---------- 源时间：十进制纳秒字符串，按时基显示，不与浏览器墙钟相减 ----------
export function sourceTimeLabel(sample: TelemetrySample | undefined): string {
  if (!sample) return '—'
  const raw: unknown = sample.source_stamp_ns
  const domain: unknown = sample.clock_domain
  const domainText = typeof domain === 'string' && domain ? domain : '未知时基'
  if (typeof raw !== 'string' || !/^-?\d{1,20}$/.test(raw)) return domainText + ' · —'
  // BigInt 保证 19 位纳秒不丢精度；只显示到毫秒。
  const ns = BigInt(raw)
  const negative = ns < 0n
  const abs = negative ? -ns : ns
  const seconds = abs / 1_000_000_000n
  const millis = (abs % 1_000_000_000n) / 1_000_000n
  return `${domainText} · ${negative ? '-' : ''}${seconds}.${String(millis).padStart(3, '0')} s`
}

// ---------- 样本与整艇状态 ----------
export type SampleStatus = 'fresh' | 'invalid' | 'stale' | 'missing'
export function sampleStatus(sample: TelemetrySample | undefined): SampleStatus {
  if (!sample) return 'missing'
  if (!sample.fresh) return 'stale'
  if (sample.quality?.status === 'invalid') return 'invalid'
  return 'fresh'
}
export const sampleStatusLabels: Record<SampleStatus, string> = { fresh: '有效', invalid: '无效', stale: '过期', missing: '未收到' }
export const sampleStatusTone: Record<SampleStatus, string> = { fresh: 'ok', invalid: 'bad', stale: 'warn', missing: 'muted' }

// 四类故障按“从浏览器向艇端”排序：外层断开时，内层结论没有意义。
export type RovConditionKind = 'browser_offline' | 'vehicle_offline' | 'nav_not_ready' | 'sensor_stale' | 'sensor_invalid' | 'ok'
export interface RovCondition { kind: RovConditionKind; title: string; detail: string; tone: 'ok' | 'warn' | 'bad' }

export interface RovConditionInput {
  coreLive: boolean
  linkStatus: string
  linkError: string | null
  telemetry: Record<string, TelemetrySample>
  required: string[]
}

export function rovConditions(input: RovConditionInput): RovCondition[] {
  if (!input.coreLive) {
    return [{ kind: 'browser_offline', title: '浏览器与台站断线', detail: '页面停在最后一次快照，数值不再代表当前艇况', tone: 'bad' }]
  }
  if (input.linkStatus !== 'connected') {
    const detail = input.linkError ? input.linkError : '台站收不到艇端网关心跳'
    return [{ kind: 'vehicle_offline', title: '整艇断联', detail, tone: 'bad' }]
  }
  const result: RovCondition[] = []
  const navigation = input.telemetry.navigation
  if (!navigation) {
    result.push({ kind: 'nav_not_ready', title: '导航未 READY', detail: '尚未收到 navigation 诊断', tone: 'warn' })
  } else if (navigation.data.ready !== true) {
    const status = typeof navigation.data.status === 'string' && navigation.data.status ? navigation.data.status : '诊断未给出原因'
    result.push({ kind: 'nav_not_ready', title: '导航未 READY', detail: status, tone: 'warn' })
  }
  const names = Array.from(new Set([...input.required, ...Object.keys(input.telemetry)]))
  const stale = names.filter(name => sampleStatus(input.telemetry[name]) === 'stale')
  const missing = input.required.filter(name => !input.telemetry[name] && name !== 'navigation')
  if (stale.length || missing.length) {
    const parts = []
    if (stale.length) parts.push('过期：' + stale.join('、'))
    if (missing.length) parts.push('未收到：' + missing.join('、'))
    result.push({ kind: 'sensor_stale', title: '部分观测过期', detail: parts.join('；'), tone: 'warn' })
  }
  // 无效只对必需观测告警，与台站 overall_fresh 一致；非必需诊断（如水下无定位的 gps）
  // 常态无效，只在样本卡片上标“无效”，否则“数据正常”在水下永远无法出现。
  // 清单为空时与台站一致，全部样本都算必需。
  const requiredNames = input.required.length ? input.required : names
  const invalid = requiredNames.filter(name => sampleStatus(input.telemetry[name]) === 'invalid' && name !== 'navigation')
  if (invalid.length) {
    result.push({ kind: 'sensor_invalid', title: '部分观测无效', detail: invalid.join('、'), tone: 'warn' })
  }
  if (!result.length) result.push({ kind: 'ok', title: '数据正常', detail: '导航 READY，所列观测均在时限内，必需观测有效', tone: 'ok' })
  return result
}
