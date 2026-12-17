// 控制状态只描述请求和实际发送；板端状态继续取遥测。
export interface ManualInput {
  left_x: number; forward: number; left_trigger: number; right_trigger: number
  button_y: boolean; button_a: boolean; dpad_left: boolean; dpad_right: boolean; button_b: boolean
}
export interface SentSummary {
  control_id: string; session_id: string; sent_id: string; age_ms: number
  left_pct: number; right_pct: number; pitch_rpm: number; roll_rpm: number; rudder_deg: number
}
export interface CalibrationStatus {
  enabled: boolean; device_session_id: string | null; revision: string; request_id: string | null
  phase: 'idle' | 'pending' | 'running' | 'cancelling' | 'unconfirmed' | 'cancel_unconfirmed' | 'reported'
  fresh: boolean; busy: boolean; can_start: boolean; can_cancel: boolean; reason: string | null
}

// 老后台或未知字段不能赋予动作权限。其余控制和只读遥测仍然可用。
function calibrationStatus(raw: unknown): CalibrationStatus | null {
  if (!raw || typeof raw !== 'object') return null
  const c = raw as CalibrationStatus
  const id = (v: unknown) => typeof v === 'string' && /^[0-9a-f]{32}$/.test(v)
  if (!id(c.revision) || (c.request_id !== null && !id(c.request_id))
      || (c.device_session_id !== null && typeof c.device_session_id !== 'string')
      || (c.reason !== null && typeof c.reason !== 'string')
      || !['idle','pending','running','cancelling','unconfirmed','cancel_unconfirmed','reported'].includes(c.phase)
      || ![c.enabled,c.fresh,c.busy,c.can_start,c.can_cancel].every(v => typeof v === 'boolean')
      || ((c.can_start || c.can_cancel) && (!c.enabled || !c.device_session_id))
      || (c.can_start && (!c.fresh || c.busy || c.reason !== null))
      || (c.can_cancel && (!c.busy || c.phase === 'cancelling'))) return null
  return c
}
export interface ControlSnapshot {
  enabled: boolean; phase: string; reason: string | null; source: string | null
  slot: number; occupied: boolean; owned: boolean; control_id: string | null
  device_session_id: string | null; lease_remaining_ms: number
  recording_error?: string | null
  sent_summary?: SentSummary | null
  calibration?: CalibrationStatus | null
  last_command: { success: boolean; error: string | null; packet: Record<string, number>; host_iso?: string } | null
}
export const neutralInput = (): ManualInput => ({ left_x: 0, forward: 0, left_trigger: 0, right_trigger: 0,
  button_y: false, button_a: false, dpad_left: false, dpad_right: false, button_b: false })
export function parseControl(value: unknown): ControlSnapshot | null {
  if (!value || typeof value !== 'object') return null
  const item = value as Record<string, unknown>
  if (!['enabled', 'owned', 'occupied'].every(key => typeof item[key] === 'boolean')
    || !['IDLE', 'WAIT_CENTER', 'PREPARING', 'ACTIVE', 'FINISHED'].includes(String(item.phase))
    || typeof item.slot !== 'number' || !Number.isInteger(item.slot) || item.slot < 0 || item.slot > 3
    || typeof item.lease_remaining_ms !== 'number' || !Number.isFinite(item.lease_remaining_ms) || item.lease_remaining_ms < 0
    || (item.recording_error !== undefined && item.recording_error !== null && typeof item.recording_error !== 'string')
    || !['reason', 'source', 'control_id', 'device_session_id'].every(key => item[key] === null || typeof item[key] === 'string')) return null
  if (item.last_command !== null) {
    if (!item.last_command || typeof item.last_command !== 'object') return null
    const command = item.last_command as Record<string, unknown>
    if (typeof command.success !== 'boolean' || !command.packet || typeof command.packet !== 'object' || Array.isArray(command.packet)
      || !Object.values(command.packet).every(value => typeof value === 'number' && Number.isFinite(value))
      || (command.error !== null && typeof command.error !== 'string')) return null
  }
  // 旧后台没有摘要。可选只读字段异常时丢弃该字段，不能借此推断已发送。
  const state = { ...value as ControlSnapshot, calibration: calibrationStatus(item.calibration) }
  const sent = item.sent_summary as Partial<SentSummary> | null | undefined
  if (sent != null && (typeof sent !== 'object' || typeof sent.sent_id !== 'string' || !sent.sent_id
      || typeof sent.control_id !== 'string' || typeof sent.session_id !== 'string'
      || !Number.isFinite(sent.age_ms) || sent.age_ms! < 0
      || ![sent.left_pct, sent.right_pct].every(n => Number.isInteger(n) && Math.abs(n!) <= 100)
      || !Number.isInteger(sent.pitch_rpm) || !Number.isInteger(sent.roll_rpm)
      || !Number.isFinite(sent.rudder_deg) || Math.abs(sent.rudder_deg!) > 45)) {
    return { ...state, sent_summary: null }
  }
  return state
}

// 同一控制包再次出现在快照里也不能让年龄归零。只在本机拥有本次接管时读出。
export function commandReadout(state: ControlSnapshot | null, session: string | null, elapsedMs: number) {
  const sent = state?.sent_summary
  if (!state?.owned || !state.occupied || state.phase !== 'ACTIVE' || !session
      || session !== state.device_session_id || state.last_command?.success !== true
      || !sent || sent.control_id !== state.control_id || sent.session_id !== session
      || !Number.isFinite(elapsedMs)) return null
  const age = Math.max(sent.age_ms, elapsedMs)
  if (age >= 500) return { stale: true, age, values: [] }
  const signed = (value: number, decimals = 0) => (value > 0 ? '+' : '') + value.toFixed(decimals)
  const values = [
    signed(sent.left_pct) + '%', signed(sent.right_pct) + '%',
    sent.pitch_rpm === 0 ? '停止' : sent.pitch_rpm < 0 ? '向前' : '向后',
    sent.roll_rpm === 0 ? '停止' : sent.roll_rpm > 0 ? '正向' : '负向',
    signed(sent.rudder_deg, 1) + '°',
  ]
  return { stale: false, age, values }
}
