import type {
  AuvEchoFrame,
  AuvManualMode,
  AuvPower,
  GamepadPreview,
  GroundStationSnapshot,
  TelemetrySample,
  VehicleIdentity,
} from '../types'
import { gamepadStatusLabel } from './gamepad'

// 这是现有 POLL/1 联调的帧龄上限，仅用于撤下显示。浏览器不参与艇端停机计时。
export const ECHO_TIMEOUT_MS = 150
// AUV2 艇况各主题的时效上限（与后端 ttl_ms = 250 对齐）；达到或超过 250 ms 立即撤值。
export const AUV_TELEMETRY_TIMEOUT_MS = 250
const gliderTopics = ['ugekf', 'ugctl', 'ugwrm', 'ugbat', 'ugrds', 'ugps', 'ugio', 'ugraw']
const auvTopics = ['auv_attitude', 'auv_depth', 'auv_pressure', 'auv_estimator'] as const
const AUV_MANUAL_MODES: readonly AuvManualMode[] = ['off', 'sim', 'pad', 'dry', 'execute']
const hasId = (id: unknown): id is string => typeof id === 'string' && id.trim().length > 0
const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === 'object' && value !== null && !Array.isArray(value)

/** 只有本连接通过原解析器的主题能标识旧艇。绝不依据端口、序号或字符串前缀猜测。 */
export function identifyVehicle(snapshot: GroundStationSnapshot | null, live: boolean): VehicleIdentity | null {
  if (!live || snapshot?.device_link.status !== 'connected') return null
  const session = snapshot.device_link.session_id
  if (!hasId(session)) return null
  const glider = gliderTopics.some(key => {
    const sample = snapshot.telemetry[key]
    return sample?.session_id === session && ['ethernet_tcp', 'cli_ethernet_tcp'].includes(sample.source)
  })
  const v = snapshot.vehicle?.session_id === session ? snapshot.vehicle : null
  // 禁止双向串艇。AUV2 的数据只能否决冲突的旧艇身份，不能单独赋予新艇身份。
  const echo = snapshot.auv_echo
  const auvSource = auvTopics.some(key => {
    const sample = snapshot.telemetry[key]
    return sample?.source === 'auv2' && sample.session_id === session
  })
    || (echo?.session_id === session && hasId(echo.control_session_id) && (echo.source === 'sim' || echo.source === 'pad'))
  if (auvSource && (glider || v?.model === 'Glider')) return null
  if (v == null) return glider ? { model: 'Glider', session_id: session } : null
  if (v.model === 'Glider') return { model: 'Glider', session_id: session }
  if (v.model !== 'AUV2' || glider) return null
  // 识别设备不依赖手柄或接管状态。操纵连接不明确时仍能显示艇型，不能显示八路。
  return { model: 'AUV2', session_id: session, control_session_id: hasId(v.control_session_id) ? v.control_session_id : null }
}

function validAxis(value: unknown): value is number {
  return typeof value === 'number' && Number.isInteger(value) && Math.abs(value) <= 1000
}

export function formatAxis(value: number | null): string {
  if (!validAxis(value)) return '—'
  if (value === 0) return '0%'
  return (value > 0 ? '+' : '−') + Math.abs(value) / 10 + '%'
}

export function formatAuvNumber(value: number | null | undefined, digits = 2): string {
  if (typeof value !== 'number' || !Number.isFinite(value)) return '—'
  const clean = Math.abs(value) < 0.5 * 10 ** -digits ? 0 : value
  return clean.toFixed(digits)
}

// 不经过 JS Number。合法的 64 位十进制序号在超过 2^53 后仍逐位匹配。
export function validSequence(value: unknown): value is string {
  return typeof value === 'string' && /^(0|[1-9][0-9]{0,19})$/.test(value)
    && (value.length < 20 || value <= '18446744073709551615')
}

function vector(value: unknown, size: number): value is number[] {
  return Array.isArray(value) && value.length === size && Array.from(value).every(validAxis)
}

export interface AuvReceipt {
  sequence: string
  status: 'confirmed' | 'unconfirmed' | 'conflict'
}

export interface AuvEcho {
  status: 'waiting' | 'unknown' | 'lost' | 'stopped' | 'valid'
  label: string
  frame: AuvEchoFrame | null
}

const waiting: AuvEcho = { status: 'waiting', label: '等待艇端回显', frame: null }
const missing = (label: string): AuvEcho => ({ status: 'unknown', label, frame: null })

/** 每次只发布一对已匹配的发送和回显。校验失败时整组撤下，绝不从杆量补算。 */
export function readAuvEcho(identity: VehicleIdentity | null, frame: AuvEchoFrame | null | undefined, elapsed: number): AuvEcho {
  if (identity?.model !== 'AUV2' || frame == null) return waiting
  if (!hasId(identity.session_id) || !hasId(identity.control_session_id) || frame.session_id !== identity.session_id
      || frame.control_session_id !== identity.control_session_id) return missing('回显会话不符')
  if (!validSequence(frame.sequence) || frame.sequence !== frame.sent_sequence) return missing('收发序号不符')
  if ((frame.source !== 'sim' && frame.source !== 'pad') || !vector(frame.axes, 4) || !vector(frame.thrusters, 8)
      || !Number.isFinite(frame.age_ms) || frame.age_ms < 0 || !Number.isFinite(elapsed) || elapsed < 0
      || typeof frame.stop_confirmed !== 'boolean') return missing('回显格式错误')

  const age = frame.age_ms + elapsed
  const six = ['steer', 'both', 'shoulder', 'disarm'].includes(frame.action)
  if ((six || frame.triggers !== undefined) && (!vector(frame.triggers, 2)
      || frame.triggers.some(n => n < 0))) return missing('扳机数据无效')
  const centered = frame.axes.every(n => Math.abs(n) <= 100) && !frame.triggers?.some(Boolean)
  if (six && frame.source !== 'pad') return missing('手柄来源不符')
  const zero = frame.thrusters.every(n => n === 0)
  // 同一操纵连接内，已核验的停止回执是历史事件，不属于需要连续刷新的推力指令。
  if (frame.action === 'stop' && frame.state === 'stopped' && frame.stop_confirmed && zero && frame.axes.every(n => n === 0) && !frame.triggers?.some(Boolean))
    return { status: 'stopped', label: '已收到停止确认', frame: null }
  if (age >= ECHO_TIMEOUT_MS) return missing('回显中断，停止待确认')
  if (frame.action === 'stop') return missing('停止待确认')
  if (frame.stop_confirmed || (frame.state !== 'active' && !zero)) return missing('回显状态冲突')
  let label: string
  if (frame.state === 'active' && frame.action === 'steer' && !centered) label = '已收到混控回显'
  else if (frame.state === 'ready' && frame.action === 'steer' && centered) label = '输入已回中'
  else if (frame.state === 'neutral' && six) label = '本帧输出受限'
  else if (frame.state === 'active' && frame.action === 'hold') label = '使能已按住'
  else if (frame.state === 'ready' && frame.action === 'idle' && frame.axes.every(v => Math.abs(v) <= 100)) label = '已回中，等待使能'
  else if (frame.state === 'neutral' && (frame.action === 'hold' || frame.action === 'idle')) label = '请松开使能并回中'
  else if (frame.state === 'lost' && frame.action === 'lost')
    return { status: 'lost', label: '手柄输入中断，等待重新回中', frame: null }
  else return missing('回显不可用，停止待确认')
  return { status: 'valid', label, frame: { ...frame, age_ms: Math.floor(age) } }
}

function validAuvSample(identity: VehicleIdentity | null, sample: TelemetrySample | undefined): sample is TelemetrySample {
  if (identity?.model !== 'AUV2' || !hasId(identity.session_id) || !sample?.fresh) return false
  if (sample.session_id !== identity.session_id || sample.source !== 'auv2') return false
  if (typeof sample.age_ms !== 'number' || !Number.isFinite(sample.age_ms) || sample.age_ms < 0
      || sample.age_ms >= AUV_TELEMETRY_TIMEOUT_MS) return false
  if (sample.quality?.status !== 'valid' || sample.invalid_fields?.valid) return false
  if ('valid' in sample.data && sample.data.valid !== true) return false
  return true
}

function finiteField(sample: TelemetrySample, key: string, min = -Infinity, max = Infinity): number | null {
  if (sample.invalid_fields?.[key]) return null
  const n = sample.data[key]
  if (typeof n !== 'number' || !Number.isFinite(n) || n < min || n > max) return null
  return n === 0 ? 0 : n
}

// 只读姿态来自独立的站内遥测样本，绝不从摇杆或回显反推。暂不约定艇上的消息格式。
export function readAuvAttitude(identity: VehicleIdentity | null, sample: TelemetrySample | undefined) {
  if (!validAuvSample(identity, sample)) return null
  const roll = finiteField(sample, 'roll_deg', -180, 180)
  const pitch = finiteField(sample, 'pitch_deg', -90, 90)
  return roll === null || pitch === null ? null : { roll, pitch, yaw: finiteField(sample, 'yaw_deg', -360, 360) }
}

export type AuvAttitude = ReturnType<typeof readAuvAttitude>

export interface AuvDepth {
  depth: number | null
  verticalSpeed: number | null
}

// 只读深度与下向速度来自同会话 auv_depth 主题，0 为合法值；两个字段独立展示。
export function readAuvDepth(identity: VehicleIdentity | null, sample: TelemetrySample | undefined): AuvDepth | null {
  if (!validAuvSample(identity, sample)) return null
  const depth = finiteField(sample, 'depth_m', -1000, 1000)
  const verticalSpeed = finiteField(sample, 'vertical_speed_m_s')
  return depth === null && verticalSpeed === null ? null : { depth, verticalSpeed }
}

export interface AuvPressure {
  pressurePa: number
  pressureKpa: number
  surfacePa: number | null
  deviceId: number | null
}

// 只读外部水压来自同会话 auv_pressure 主题；绝不用空气气压或参考表面压代替水压。
export function readAuvPressure(identity: VehicleIdentity | null, sample: TelemetrySample | undefined): AuvPressure | null {
  if (!validAuvSample(identity, sample)) return null
  if ('medium' in sample.data && sample.data.medium !== 'water') return null
  if ('is_water' in sample.data && sample.data.is_water !== true) return null
  let deviceId: number | null = null
  if ('device_id' in sample.data) {
    const id = sample.data.device_id
    if (typeof id !== 'number' || !Number.isInteger(id) || id <= 0 || id === sample.data.air_device_id) return null
    deviceId = id
  }
  const pressurePa = finiteField(sample, 'pressure_pa')
  if (pressurePa === null || pressurePa <= 0 || pressurePa > 4e6) return null
  const rawSurface = finiteField(sample, 'surface_pa')
  const surfacePa = rawSurface !== null && rawSurface > 0 && rawSurface <= 4e6 ? rawSurface : null
  return { pressurePa, pressureKpa: pressurePa / 1000, surfacePa, deviceId }
}

export interface AuvTopicStatus {
  state: 'missing' | 'stale' | 'invalid' | 'valid'
  label: string
  reason: string | null
  ageMs: number | null
}

export function describeAuvTopic(identity: VehicleIdentity | null, sample: TelemetrySample | undefined): AuvTopicStatus {
  if (identity?.model !== 'AUV2' || !hasId(identity.session_id) || !sample
      || sample.session_id !== identity.session_id || sample.source !== 'auv2') {
    return { state: 'missing', label: '未收到数据', reason: null, ageMs: null }
  }
  const ageMs = typeof sample.age_ms === 'number' && Number.isFinite(sample.age_ms) && sample.age_ms >= 0 ? Math.floor(sample.age_ms) : null
  if (!sample.fresh || ageMs === null || ageMs >= AUV_TELEMETRY_TIMEOUT_MS) {
    return { state: 'stale', label: '已过期', reason: null, ageMs }
  }
  if (sample.quality?.status !== 'valid' || sample.invalid_fields?.valid
      || ('valid' in sample.data && sample.data.valid !== true)) {
    const rawReason = typeof sample.data.reason === 'string' && sample.data.reason.trim()
      ? sample.data.reason.trim() : sample.invalid_fields?.valid ?? null
    return { state: 'invalid', label: '数据无效', reason: rawReason, ageMs }
  }
  return { state: 'valid', label: '正常', reason: null, ageMs }
}

export interface ParsedAuvManual {
  valid: boolean
  attempt: number | null
  canConnect: boolean
  mode: AuvManualMode | null
  padIndex: number | null
  running: boolean
  restartRequired: boolean
  stopConfirmed: boolean
  endReason: string | null
  error: string | null
  transport: string | null
  stopRequested: boolean
}

export function parseAuvManual(raw: unknown): ParsedAuvManual | null {
  if (raw === undefined || raw === null) return null
  if (!isRecord(raw)) {
    return {
      valid: false, mode: null, attempt: null, canConnect: false, padIndex: null, running: false, restartRequired: false,
      stopConfirmed: false, endReason: null, error: null, transport: null, stopRequested: false,
    }
  }
  let valid = true
  let mode: AuvManualMode | null = null
  if (raw.mode !== undefined && raw.mode !== null) {
    if (typeof raw.mode === 'string' && (AUV_MANUAL_MODES as readonly string[]).includes(raw.mode)) {
      mode = raw.mode as AuvManualMode
    } else {
      valid = false
    }
  }
  let padIndex: number | null = null
  if (raw.pad_index !== undefined && raw.pad_index !== null) {
    if (typeof raw.pad_index === 'number' && Number.isInteger(raw.pad_index) && raw.pad_index >= 0 && raw.pad_index <= 3) {
      padIndex = raw.pad_index
    } else {
      valid = false
    }
  }
  const running = typeof raw.running === 'boolean' ? raw.running : (valid = false, false)
  const restartRequired = typeof raw.restart_required === 'boolean' ? raw.restart_required : (valid = false, false)
  const stopConfirmed = typeof raw.stop_confirmed === 'boolean' ? raw.stop_confirmed : (valid = false, false)
  let endReason: string | null = null
  if (raw.end_reason !== undefined && raw.end_reason !== null) {
    if (typeof raw.end_reason === 'string') endReason = raw.end_reason.trim() || null
    else valid = false
  }
  let error: string | null = null
  if (raw.error !== undefined && raw.error !== null) {
    if (typeof raw.error === 'string') error = raw.error.trim() || null
    else valid = false
  }
  let transport: string | null = null
  if (raw.transport !== undefined && raw.transport !== null) {
    if (typeof raw.transport === 'string') transport = raw.transport.trim() || null
    else valid = false
  }
  let stopRequested = false
  if (raw.stop_requested !== undefined && raw.stop_requested !== null) {
    if (typeof raw.stop_requested === 'boolean') stopRequested = raw.stop_requested
    else valid = false
  }
  // 老版本没有 attempt。即使旧会话已结束，也不能向不支持该操作的核心发送请求。
  const attempt = typeof raw.attempt === 'number' && Number.isSafeInteger(raw.attempt) && raw.attempt > 0
    && (mode === 'pad' || mode === 'sim') && transport === 'preview' ? raw.attempt : null
  const canConnect = valid && attempt !== null && restartRequired && !running && raw.can_connect === true
  return { valid, mode, padIndex, attempt, canConnect, running, restartRequired, stopConfirmed, endReason, error, transport, stopRequested }
}

const manualReasonLabels: Record<string, string> = {
  telemetry_disconnected: '艇况遥测曾断开',
  telemetry_stale: '艇况超过 150 ms 未更新',
  manual_ended: '操纵线程已退出',
  operator_stop: '操作员取消操纵',
  pad_lost: '手柄输入丢失',
  stopped: '艇端已停止',
  timeout: '艇端响应超时',
  lost: '输入丢失',
}

function formatManualReason(reason: string | null): string | null {
  if (!reason) return null
  return manualReasonLabels[reason] ?? reason
}

export type AuvManualPhase =
  | 'legacy'
  | 'invalid'
  | 'off'
  | 'echo_live'
  | 'echo_stopped'
  | 'echo_lost'
  | 'echo_error'
  | 'restart_required'
  | 'gamepad_disabled'
  | 'gamepad_missing'
  | 'gamepad_wrong_slot'
  | 'gamepad_unready'
  | 'handshake_waiting'
  | 'waiting_echo'

export interface AuvManualSummary {
  phase: AuvManualPhase
  modeLabel: string
  modeDetail: string
  canActuate: boolean
  topbarLabel: string
  topbarWarn: boolean
  statusLabel: string
  statusDetail: string
  statusWarn: boolean
  sourceLabel: string
  localPadLabel: string
  manual: ParsedAuvManual | null
}

// 握手/后台操纵配置与真实艇端回显分开表达：未回显时解释关闭、未识别/槽位错误、握手或需重启；
// 有真回显或异常/lost/stopped 时保留既有回显校验，绝不从本机手柄补算桨量，也不在执行态暗示无输出。
export function describeAuvManual(
  identity: VehicleIdentity | null,
  echo: AuvEcho,
  rawManual: unknown,
  gamepad: GamepadPreview | null,
  gamepadIssue: string | null,
): AuvManualSummary {
  const manual = identity?.model === 'AUV2' ? parseAuvManual(rawManual) : null
  const executeEcho = echo.frame?.output_enabled === true

  let modeLabel = '仅回显'
  let modeDetail = '仅回显（无推进器输出）'
  let canActuate = false

  if (manual === null) {
    if (executeEcho) {
      canActuate = true
      modeLabel = '执行模式'
      modeDetail = '实艇执行（艇端输出已使能）'
    }
  } else if (!manual.valid) {
    canActuate = true
    modeLabel = '模式未知'
    modeDetail = '操纵模式未知（请核对艇端输出状态）'
  } else if (executeEcho || manual.mode === 'execute' || manual.transport === 'live') {
    canActuate = true
    modeLabel = '执行模式'
    modeDetail = executeEcho ? '实艇执行（艇端输出已使能）' : '实艇执行（艇端可驱动推进器）'
  } else if (manual.mode === 'off' || (manual.mode === null && manual.transport === 'off')) {
    modeLabel = '操纵已关闭'
    modeDetail = '操纵已关闭（仅遥测）'
  } else if (manual.mode === 'dry' || (manual.mode === null && manual.transport === 'dry')) {
    modeLabel = '空跑回显'
    modeDetail = '空跑回显（无推进器输出）'
  } else if (manual.mode === 'sim' || manual.mode === 'pad' || (manual.mode === null && manual.transport === 'preview')) {
    modeLabel = '仅回显'
    modeDetail = '仅回显（无推进器输出）'
  } else {
    canActuate = true
    modeLabel = '模式未知'
    modeDetail = '操纵模式未知（请核对艇端输出状态）'
  }

  const isOff = !!(manual?.valid && (manual.mode === 'off' || (manual.mode === null && manual.transport === 'off')))
  const isSim = !!(manual?.valid && manual.mode === 'sim')
  const reconnectable = manual?.valid && manual.attempt != null && !canActuate
  // 收到停止确认只能说明本次停止请求得到了应答。艇况超时触发的停止仍要提示查线。
  const staleStop = manual?.valid && manual.endReason === 'telemetry_stale'
  const reconnectHint = isSim ? '点击「连接模拟输入」重新开始回显' : '松开 X 和 LB，摇杆回中后点击「恢复回显」'
  const reasonText = manual?.valid ? formatManualReason(manual.endReason ?? manual.error) : null
  const reconnectReason = staleStop ? '艇况超过 150 ms 未更新，请检查网线和网关。'
    : reasonText && manual?.endReason !== 'stopped' && manual?.endReason !== 'operator_stop'
      ? reasonText + '。' : ''
  const usesPad = !!(manual?.valid && (
    manual.mode === 'pad' || manual.mode === 'dry' || manual.mode === 'execute'
    || (manual.mode === null && (manual.transport === 'dry' || manual.transport === 'live'))
  ))
  const padIndex = manual?.valid ? manual.padIndex : null
  const slots = gamepad?.slots ?? []
  const connectedIndices = slots.filter(slot => slot.connected).map(slot => slot.index)
  const targetSlot = padIndex !== null ? slots.find(slot => slot.index === padIndex) ?? null : null
  // AUV2 与 Windows 入口的 URGC_AUV2_PAD 共用 XInput 原始槽号 0..3。
  const connectedText = connectedIndices.join('、')

  let sourceLabel = '来源待定'
  if (echo.frame) {
    sourceLabel = echo.frame.source === 'sim' ? '模拟输入' : padIndex !== null ? '手柄输入（槽位 ' + padIndex + '）' : '手柄输入'
  } else if (isOff) {
    sourceLabel = '未启用（off）'
  } else if (isSim) {
    sourceLabel = '模拟输入'
  } else if (usesPad) {
    sourceLabel = padIndex !== null ? '手柄（槽位 ' + padIndex + '）' : '手柄输入'
  }

  let localPadLabel = '—'
  if (isOff) {
    localPadLabel = gamepad?.status === 'running' && connectedIndices.length > 0
      ? '已检测到手柄 ' + connectedText + '（操纵未启用）' : '未启用'
  } else if (isSim) {
    localPadLabel = '模拟输入（不用本机手柄）'
  } else if (usesPad) {
    if (!gamepad || gamepad.status !== 'running') {
      localPadLabel = gamepadIssue ?? '本机手柄采样未运行'
    } else if (padIndex === null) {
      localPadLabel = connectedIndices.length > 0 ? '已检测到手柄 ' + connectedText : '未识别到手柄'
    } else if (targetSlot?.fresh) {
      localPadLabel = '槽位 ' + padIndex + ' 输入正常'
    } else if (targetSlot?.connected) {
      localPadLabel = '槽位 ' + padIndex + ' ' + gamepadStatusLabel[targetSlot.status]
    } else if (connectedIndices.length > 0) {
      localPadLabel = '槽位 ' + padIndex + ' 未连接，手柄在槽位 ' + connectedText
    } else {
      localPadLabel = '未识别到手柄（配置槽位 ' + padIndex + '）'
    }
  } else if (connectedIndices.length > 0) {
    localPadLabel = '检测到手柄 ' + connectedText
  }

  // 1. 已有真实回显或明确安全态（stopped / lost / unknown）时，保留原有回显验证语义。
  if (echo.status === 'valid' && echo.frame) {
    const src = echo.frame.source === 'sim' ? '模拟' : '手柄'
    return {
      phase: 'echo_live', modeLabel, modeDetail, canActuate,
      topbarLabel: src + ' · ' + modeLabel, topbarWarn: canActuate,
      statusLabel: echo.label, statusDetail: '', statusWarn: false,
      sourceLabel, localPadLabel, manual,
    }
  }
  if (echo.status === 'stopped') {
    return {
      phase: 'echo_stopped', modeLabel, modeDetail, canActuate,
      topbarLabel: staleStop ? '艇况超时 · 已收停止确认' : '已收停止确认', topbarWarn: !!staleStop,
      statusLabel: staleStop ? '艇况超时，已收到停止确认' : echo.label,
      statusDetail: reconnectable ? reconnectReason + reconnectHint : staleStop
        ? '艇况超过 150 ms 未更新，回显已停止。请检查网线并重启后台'
        : manual?.valid && manual.restartRequired ? '操纵已结束，如需再次操纵请重启后台' : '新的操纵需要重新建立连接',
      statusWarn: !!staleStop, sourceLabel, localPadLabel, manual,
    }
  }
  if (echo.status === 'lost') {
    return {
      phase: 'echo_lost', modeLabel, modeDetail, canActuate,
      topbarLabel: canActuate ? '输入中断 · ' + modeLabel : isSim ? modeLabel : '手柄输入中断', topbarWarn: !isSim || canActuate,
      statusLabel: echo.label, statusDetail: localPadLabel !== '—' ? localPadLabel : '',
      statusWarn: true, sourceLabel, localPadLabel, manual,
    }
  }
  if (echo.status === 'unknown') {
    const detail = reconnectable && manual.restartRequired
      ? reconnectReason + '未收到艇端停止确认。' + reconnectHint
      : manual?.valid && manual.restartRequired
      ? (reasonText ? '原因：' + reasonText + '；需重启后台重新建立操纵' : '操纵已中断，需重启后台重新建立操纵')
      : ''
    return {
      phase: 'echo_error', modeLabel, modeDetail, canActuate,
      topbarLabel: canActuate ? '回显异常 · ' + modeLabel : '回显异常', topbarWarn: true,
      statusLabel: echo.label, statusDetail: detail, statusWarn: true,
      sourceLabel, localPadLabel, manual,
    }
  }

  // 2. 尚未收到真实回显（echo.status === 'waiting'）：结合同快照 auv_manual 与本机手柄区分原因。
  if (manual === null) {
    return {
      phase: 'legacy', modeLabel, modeDetail, canActuate,
      topbarLabel: '等待回显', topbarWarn: false,
      statusLabel: echo.label, statusDetail: '等待同一序号的已发输入与艇端回显',
      statusWarn: false, sourceLabel, localPadLabel, manual,
    }
  }
  if (!manual.valid) {
    return {
      phase: 'invalid', modeLabel, modeDetail, canActuate,
      topbarLabel: '操纵状态异常', topbarWarn: true,
      statusLabel: '操纵状态格式错误', statusDetail: '无法确认后台操纵模式，请核对艇端输出状态',
      statusWarn: true, sourceLabel, localPadLabel, manual,
    }
  }
  if (isOff) {
    return {
      phase: 'off', modeLabel, modeDetail, canActuate,
      topbarLabel: '操纵已关闭', topbarWarn: false,
      statusLabel: 'AUV2 操纵已关闭（off）',
      statusDetail: (connectedIndices.length > 0 ? '已检测到手柄 ' + connectedText + '。' : '')
        + '仅接收艇况。请退出核心，双击 URGC-AUV2.cmd 开启手柄回显',
      statusWarn: false, sourceLabel, localPadLabel, manual,
    }
  }
  if (manual.restartRequired) {
    if (reconnectable) {
      const cancelled = manual.endReason === 'operator_stop'
      return {
        phase: 'restart_required', modeLabel, modeDetail, canActuate,
        topbarLabel: '回显已结束', topbarWarn: !cancelled,
        statusLabel: cancelled ? '已取消连接' : '回显已中断',
        statusDetail: reconnectReason + (cancelled || manual.stopConfirmed ? '' : '未收到艇端停止确认。') + reconnectHint,
        statusWarn: !cancelled, sourceLabel, localPadLabel, manual,
      }
    }
    const label = manual.endReason === 'operator_stop'
      ? '已取消操纵，需重启后台'
      : manual.endReason === 'telemetry_disconnected'
        ? '遥测曾断开，操纵已终止，需重启后台'
        : '无回显 / 操纵已中断，需重启后台'
    const detail = reasonText
      ? '原因：' + reasonText + (manual.stopConfirmed ? '（本轮不会自动重连）' : '（未收到艇端停止确认，本轮不会自动重连）')
      : '本轮操纵会话已结束，不会自动重连，请重启后台'
    return {
      phase: 'restart_required', modeLabel, modeDetail, canActuate,
      topbarLabel: canActuate ? '操纵中断 · 需重启' : '需重启操纵', topbarWarn: true,
      statusLabel: label, statusDetail: detail, statusWarn: true,
      sourceLabel, localPadLabel, manual,
    }
  }
  if (usesPad) {
    if (!gamepad || gamepad.status !== 'running') {
      return {
        phase: 'gamepad_disabled', modeLabel, modeDetail, canActuate,
        topbarLabel: canActuate ? '手柄不可用 · ' + modeLabel : '手柄不可用', topbarWarn: true,
        statusLabel: '本机手柄采样未运行',
        statusDetail: (gamepadIssue ?? '后台未开启 XInput 手柄采样') + '；未收到艇端回显',
        statusWarn: true, sourceLabel, localPadLabel, manual,
      }
    }
    if (padIndex !== null && targetSlot && !targetSlot.connected && connectedIndices.length > 0) {
      return {
        phase: 'gamepad_wrong_slot', modeLabel, modeDetail, canActuate,
        topbarLabel: '手柄槽位错误', topbarWarn: true,
        statusLabel: '手柄槽位不匹配（配置槽位 ' + padIndex + '）',
        statusDetail: '手柄在槽位 ' + connectedText + '。请将 URGC_AUV2_PAD 设为对应槽号并重启后台',
        statusWarn: true, sourceLabel, localPadLabel, manual,
      }
    }
    if (connectedIndices.length === 0) {
      return {
        phase: 'gamepad_missing', modeLabel, modeDetail, canActuate,
        topbarLabel: canActuate ? '未识别手柄 · ' + modeLabel : '未识别手柄', topbarWarn: true,
        statusLabel: padIndex !== null ? '未识别到手柄（槽位 ' + padIndex + '）' : '未识别到本机手柄',
        statusDetail: '请确认 XInput 手柄已接入运行 URGC 的电脑' + (manual.error ? '；后台提示：' + manual.error : ''),
        statusWarn: true, sourceLabel, localPadLabel, manual,
      }
    }
    if (targetSlot && targetSlot.connected && !targetSlot.fresh) {
      return {
        phase: 'gamepad_unready', modeLabel, modeDetail, canActuate,
        topbarLabel: '手柄未就绪', topbarWarn: true,
        statusLabel: '槽位 ' + padIndex + ' ' + gamepadStatusLabel[targetSlot.status],
        statusDetail: (targetSlot.reason ?? '等待本机手柄有效采样') + '；未收到艇端回显',
        statusWarn: true, sourceLabel, localPadLabel, manual,
      }
    }
    if (!manual.running) {
      return {
        phase: 'handshake_waiting', modeLabel, modeDetail, canActuate,
        topbarLabel: canActuate ? '等待握手 · ' + modeLabel : '等待握手', topbarWarn: canActuate,
        statusLabel: manual.error ?? '等待操纵握手',
        statusDetail: (padIndex !== null ? '本机槽位 ' + padIndex + ' 已识别，' : '') + '握手尚未完成，暂未收到艇端回显',
        statusWarn: canActuate, sourceLabel, localPadLabel, manual,
      }
    }
    return {
      phase: 'waiting_echo', modeLabel, modeDetail, canActuate,
      topbarLabel: canActuate ? '等待回显 · ' + modeLabel : '等待回显', topbarWarn: canActuate,
      statusLabel: padIndex !== null ? '槽位 ' + padIndex + ' 已识别，等待艇端回显' : '手柄已识别，等待艇端回显',
      statusDetail: manual.error ? '后台提示：' + manual.error : '尚未收到同一序号的艇端回显，不显示推力映射',
      statusWarn: false, sourceLabel, localPadLabel, manual,
    }
  }
  if (!manual.running && manual.error) {
    return {
      phase: 'handshake_waiting', modeLabel, modeDetail, canActuate,
      topbarLabel: '等待回显', topbarWarn: true,
      statusLabel: manual.error, statusDetail: '尚未收到艇端回显',
      statusWarn: true, sourceLabel, localPadLabel, manual,
    }
  }
  return {
    phase: 'waiting_echo', modeLabel, modeDetail, canActuate,
    topbarLabel: '等待回显', topbarWarn: false,
    statusLabel: isSim ? '模拟输入已启动，等待艇端回显' : '等待艇端回显',
    statusDetail: manual.error ? '后台提示：' + manual.error : '等待同一序号的已发输入与艇端回显',
    statusWarn: false, sourceLabel, localPadLabel, manual,
  }
}

export const axisNames = [
  { key: 'LX', stick: '左杆左右', axis: '偏航', positive: '右转', negative: '左转' },
  { key: 'LY', stick: '左杆前后', axis: '进退', positive: '前进', negative: '后退' },
  { key: 'RX', stick: '右杆左右', axis: '横滚', positive: '右舷下沉', negative: '左舷下沉' },
  { key: 'RY', stick: '右杆前后', axis: '俯仰', positive: '机头下压', negative: '机头上抬' },
] as const

// 只解释发出的操纵意图，不根据它判断哪些桨有回显。10% 来自现有回显程序的单轴死区。
export function describeInput(echo: AuvEcho) {
  const frame = echo.frame
  if (!frame || frame.state !== 'active') return { label: echo.label, detail: '', note: '' }
  const active = frame.axes.flatMap((value, i) => {
    if (Math.abs(value) <= 100) return []
    const direction = i % 2 ? (value > 0 ? '前推' : '后拉') : (value > 0 ? '右推' : '左推')
    return [{ axis: axisNames[i], value, detail: (i < 2 ? '左杆' : '右杆') + direction + ' ' + formatAxis(Math.abs(value)).slice(1) }]
  })
  const [lt, rt] = frame.triggers ?? [0, 0]
  const labels: string[] = active.map(({ axis, value }) => value > 0 ? axis.positive : axis.negative)
  const details = active.map(a => a.detail)
  if (lt || rt) {
    labels.push(rt > lt ? '上升' : rt < lt ? '下潜' : '升沉抵消')
    details.push('RT − LT ' + formatAxis(rt - lt))
  }
  if (!labels.length) return { label: frame.axes.every(n => n === 0) ? '双杆回中' : '死区内', detail: '四轴均在死区内', note: '艇端死区 10%' }
  return { label: labels.join(' · '), detail: details.join('，'), note: lt || rt ? '扳机行程按比例混控' : active.length === 1 ? '艇端死区 10%' : '各通道读数以艇端回显为准' }
}

export const validLimit = (n: unknown): n is number => typeof n === 'number' && Number.isInteger(n) && n >= 1 && n <= 100

/** 本次连接已解锁并接管。由别处解锁、等待回执或正在上锁都不算，艇端也不会采用此时的限幅。 */
export const powerUnlocked = (p: AuvPower) => p.phase === 'connected' && p.lock_state === 'armed'
  && ['release_and_center', 'armed_ready', 'active'].includes(p.reason ?? '')

export function readPower(value: unknown): AuvPower | null {
  if (!isRecord(value) || !['preview', 'connecting', 'connected', 'stopping'].includes(String(value.phase))
      || !['armed', 'disarmed', 'unknown'].includes(String(value.lock_state))
      || !(value.outcome === null || ['locked', 'not_connected', 'unconfirmed'].includes(String(value.outcome)))
      || typeof value.can_start !== 'boolean' || (value.can_start && value.phase !== 'preview')
      || typeof value.attempt !== 'number' || !Number.isSafeInteger(value.attempt) || value.attempt < 0
      || typeof value.held_ms !== 'number' || !Number.isInteger(value.held_ms) || value.held_ms < 0 || value.held_ms > 2000
      || !(value.limit_percent == null || validLimit(value.limit_percent))
      || ![value.reason, value.last_reason].every(v => v === null || typeof v === 'string')) return null
  return value as unknown as AuvPower
}

// 只将本艇、本次操纵的新鲜执行回执解释为飞控状态。网页不计时，也不推断解锁成功。
export function powerHint(p: AuvPower, echo: AuvEcho): string {
  if (p.phase === 'preview') {
    if (p.outcome === 'unconfirmed') {
      const fault: Record<string, string> = {
        flight_disarmed: '飞控自行上锁，动力会话已结束，请核对当前锁态',
        disarm_timeout: '上锁超时，请检查飞控',
        flight_state_lost: '飞控退出控制或进入保护，上锁未确认',
        flight_epoch_changed: '飞控重新解锁或改变模式，上锁未确认',
        status_source_invalid: '飞控状态源变化，上锁未确认',
        command_timeout: '飞控未及时确认命令，请核对锁态',
        mode_rejected: '飞控拒绝 Offboard，请核对锁态',
        arm_rejected: '飞控拒绝解锁，请核对锁态',
      }
      return fault[p.last_reason || ''] || '上锁未确认，请检查飞控'
    }
    if (p.reason) return p.reason
    if (p.outcome === 'not_connected') return '动力未连接，请检查 Jetson 动力服务'
    return p.outcome === 'locked' ? '已上锁，动力已断开' : '输入自动回显'
  }
  if (p.phase === 'stopping') return '正在上锁并退出'
  if (p.phase === 'connecting') return '正在连接动力'
  const f = echo.frame
  if (!f || f.lock_state !== p.lock_state || f.output_reason !== p.reason) return '等待飞控确认'
  if (p.reason === 'holding' && f.lock_state === 'disarmed')
    return '双肩按住 ' + (p.held_ms / 1000).toFixed(1) + ' / 2.0 秒'
  if (p.reason === 'selecting_mode') return '等待 Offboard 确认'
  if (p.reason === 'arming') return '等待解锁确认'
  if (p.reason === 'disarming') return '正在上锁'
  if (p.reason === 'disarm_rejected') return '飞控拒绝上锁，正在重试'
  if (p.reason === 'flight_failsafe') return '飞控保护中'
  if (p.reason === 'prestream') return '零指令准备中'
  if (p.reason === 'release_and_center') return (p.lock_state === 'armed' ? '已解锁，' : '') + '请松开双肩和扳机并回中'
  if (p.reason === 'disarmed' && p.lock_state === 'disarmed') return '已上锁，LB + RB 同按 2 秒解锁'
  if (p.lock_state === 'armed' && (p.reason === 'armed_ready' || (p.reason === 'active' && f.output_enabled)))
    return p.reason === 'active' ? '已解锁，输出已使能' : '已解锁，可操纵'
  return p.reason === 'need_disarmed' ? '未接管，按 X 请求上锁' : '等待飞控确认'
}
