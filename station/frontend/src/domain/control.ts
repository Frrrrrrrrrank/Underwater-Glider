// 控制状态只描述请求和实际发送；板端状态继续取遥测。
export interface ManualInput {
  left_x: number; forward: number; left_trigger: number; right_trigger: number
  button_y: boolean; button_a: boolean; dpad_left: boolean; dpad_right: boolean; button_b: boolean
}
export interface ControlSnapshot {
  enabled: boolean; phase: string; reason: string | null; source: string | null
  slot: number; occupied: boolean; owned: boolean; control_id: string | null
  device_session_id: string | null; lease_remaining_ms: number
  recording_error?: string | null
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
  return value as ControlSnapshot
}
