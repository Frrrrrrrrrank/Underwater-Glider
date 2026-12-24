import type { AuvEchoFrame, GroundStationSnapshot, TelemetrySample, VehicleIdentity } from '../types'

// 这是现有 POLL/1 联调的帧龄上限，仅用于撤下显示。浏览器不参与艇端停机计时。
export const ECHO_TIMEOUT_MS = 150
const gliderTopics = ['ugekf', 'ugctl', 'ugwrm', 'ugbat', 'ugrds', 'ugps', 'ugio', 'ugraw']
const hasId = (id: unknown): id is string => typeof id === 'string' && id.trim().length > 0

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
  const pose = snapshot.telemetry.auv_attitude
  const echo = snapshot.auv_echo
  const auvSource = (pose?.source === 'auv2' && pose.session_id === session)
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
  const zero = frame.thrusters.every(n => n === 0)
  // 同一操纵连接内，已核验的停止回执是历史事件，不属于需要连续刷新的推力指令。
  if (frame.action === 'stop' && frame.state === 'stopped' && frame.stop_confirmed && zero && frame.axes.every(n => n === 0))
    return { status: 'stopped', label: '已收到停止确认', frame: null }
  if (age >= ECHO_TIMEOUT_MS) return missing('回显中断，停止待确认')
  if (frame.action === 'stop') return missing('停止待确认')
  if (frame.stop_confirmed || (frame.state !== 'active' && !zero)) return missing('回显状态冲突')
  let label: string
  if (frame.state === 'active' && frame.action === 'hold') label = '使能已按住'
  else if (frame.state === 'ready' && frame.action === 'idle' && frame.axes.every(v => Math.abs(v) <= 100)) label = '已回中，等待使能'
  else if (frame.state === 'neutral' && (frame.action === 'hold' || frame.action === 'idle')) label = '请松开使能并回中'
  else if (frame.state === 'lost' && frame.action === 'lost')
    return { status: 'lost', label: '手柄输入中断，等待重新回中', frame: null }
  else return missing('回显不可用，停止待确认')
  return { status: 'valid', label, frame: { ...frame, age_ms: Math.floor(age) } }
}

// 只读姿态来自独立的站内遥测样本，绝不从摇杆或回显反推。暂不约定艇上的消息格式。
export function readAuvAttitude(identity: VehicleIdentity | null, sample: TelemetrySample | undefined) {
  if (identity?.model !== 'AUV2' || !hasId(identity.session_id) || !sample?.fresh || sample.session_id !== identity.session_id
      || sample.source !== 'auv2' || sample.quality?.status !== 'valid') return null
  function angle(key: string, limit: number) {
    const n = sample?.data[key]
    return typeof n === 'number' && Number.isFinite(n) && Math.abs(n) <= limit && !sample?.invalid_fields?.[key] ? n : null
  }
  const roll = angle('roll_deg', 180)
  const pitch = angle('pitch_deg', 90)
  return roll === null || pitch === null ? null : { roll, pitch, yaw: angle('yaw_deg', 360) }
}

export type AuvAttitude = ReturnType<typeof readAuvAttitude>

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
  if (!active.length) return { label: frame.axes.every(n => n === 0) ? '双杆回中' : '死区内', detail: '四轴均在死区内', note: '艇端死区 10%' }
  const label = active.map(({ axis, value }) => value > 0 ? axis.positive : axis.negative).join(' · ')
  return { label, detail: active.map(a => a.detail).join('，'), note: active.length === 1 ? '艇端死区 10%' : '各通道读数以艇端回显为准' }
}
