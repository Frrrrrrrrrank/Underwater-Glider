// 八桨任务：快照中的 mission_link、命令报文构造与艇端应答分类。
// 字段与状态名对照控制仓 rov_mission_manager/src/mission_manager.cpp 和台站 mission_client.py。

const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === 'object' && value !== null && !Array.isArray(value)
const IDENTIFIER = /^[A-Za-z0-9_-]{1,96}$/
export const isIdentifier = (value: unknown): value is string => typeof value === 'string' && IDENTIFIER.test(value)

export interface MissionGoal { frame_id: 'home'; x_m: number; y_m: number; z_m: number }
export interface MissionRecord {
  mission_id: string
  state: string
  recovery?: string
  stop_ack?: string
  recovery_ack?: string
  reason?: string
  revision?: number
  goal?: MissionGoal
  vehicle_id?: string
  origin?: string
  boot_id?: string
}
export interface MissionLink {
  connected: boolean
  origin: string
  mission: MissionRecord | null
  boot_id: string | null
  last_confirmed_at: string | null
  reason: string | null
  // 艇端内存中有尚未写入 SQLite 账本的状态变化（mission_manager status().journal_pending）。
  journal_pending: boolean
}

export function parseMissionRecord(value: unknown): MissionRecord | null | undefined {
  // null 表示艇端账本没有任务；undefined 表示格式不对。
  if (value === null) return null
  if (!isRecord(value) || typeof value.mission_id !== 'string' || typeof value.state !== 'string') return undefined
  return value as unknown as MissionRecord
}

export function parseMissionLink(value: unknown): MissionLink | null {
  if (!isRecord(value) || typeof value.connected !== 'boolean' || typeof value.origin !== 'string') return null
  if (!['boot_id', 'last_confirmed_at', 'reason'].every(key => value[key] === null || typeof value[key] === 'string')) return null
  const mission = parseMissionRecord(value.mission ?? null)
  if (mission === undefined) return null
  // 台站首次握手前没有该字段，视为 false；出现时必须是布尔。
  if (value.journal_pending !== undefined && typeof value.journal_pending !== 'boolean') return null
  return { connected: value.connected, origin: value.origin, mission, boot_id: value.boot_id as string | null,
    last_confirmed_at: value.last_confirmed_at as string | null, reason: value.reason as string | null,
    journal_pending: value.journal_pending === true }
}

// ---------- 任务状态 ----------
export const ACTIVE_STATES = ['accepted', 'running', 'stopping']
export const TERMINAL_STATES = ['succeeded', 'stopped', 'terminated']
export const missionStateLabels: Record<string, string> = {
  accepted: '已受理', running: '执行中', stopping: '停止中', succeeded: '已到达', stopped: '已停止',
  terminated: '已终止', unknown_after_restart: '重启后待核',
}
export const recoveryLabels: Record<string, string> = {
  none: '无', requested: '断联停止已请求', surfacing: '上浮已请求，待执行器确认', surfaced: '已上浮', unconfirmed: '待核',
}
export const ackLabels: Record<string, string> = {
  none: '尚无请求', pending: '等待回报', confirmed: '执行器已确认', executor_unavailable: '执行器不可用',
}
export const isTerminal = (state: string | undefined) => !!state && TERMINAL_STATES.includes(state)
export const isActive = (state: string | undefined) => !!state && ACTIVE_STATES.includes(state)

export const rejectionLabels: Record<string, string> = {
  invalid_message: '台站判定报文格式不符',
  link_busy_retry: '任务链路正忙，稍后再试',
  mission_link_offline: '台站与艇端任务服务未连通',
  mission_session_changed: '接管后任务链路已重连，请释放并重新接管再开始任务',
  result_unconfirmed_query_by_id: '命令已写出但应答丢失，结果待核，请按任务 ID 查询',
  // mission_server 捕获处理异常时的统一应答：可能已部分执行（如已交执行器停止），只能查回核对。
  request_or_storage_error: '艇端处理请求或写账本时出错，结果待核，请按任务 ID 查询',
  journal_unavailable: '艇端任务账本不可用，本命令未执行',
  wrong_vehicle_origin_or_schema: '艇号、来源或协议版本不符',
  another_station_owns_control: '另一台站持有任务控制权',
  expired_session: '会话票据过期',
  invalid_operation_or_id: '操作或请求 ID 无效',
  request_id_conflict: '请求 ID 与已有记录冲突',
  executor_unavailable: '执行器不可用',
  invalid_goal_or_frame: '目标或坐标系无效',
  navigation_not_ready: '导航未 READY，拒绝开始',
  busy_or_unreconciled: '已有任务执行中或旧任务待核',
  mission_id_conflict: '任务 ID 已存在',
  wrong_mission: '任务 ID 与当前任务不符',
}
export const reasonLabel = (reason: string | null | undefined) => reason ? rejectionLabels[reason] ?? reason : '未给出原因'
// 这些拒绝不代表“未执行”，前端按结果待核处理，不提示可直接重发。
const UNCONFIRMED_REASONS = ['result_unconfirmed_query_by_id', 'request_or_storage_error']

// ---------- 命令：key 集严格对应 MissionClient.command ----------
export type MissionOp = 'start' | 'stop' | 'stop_active' | 'query'
export type MissionCommand =
  | { op: 'start'; request_id: string; mission_id: string; goal: MissionGoal }
  | { op: 'stop'; request_id: string; mission_id: string }
  | { op: 'stop_active'; request_id: string }
  | { op: 'query'; mission_id: string }
export const COMMAND_KEYS: Record<MissionOp, string[]> = {
  start: ['op', 'request_id', 'mission_id', 'goal'],
  stop: ['op', 'request_id', 'mission_id'],
  stop_active: ['op', 'request_id'],
  query: ['op', 'mission_id'],
}

// 只用浏览器的安全随机源；拿不到就报错，不退回 Math.random。
export function secureId(prefix: string): string {
  const source = globalThis.crypto
  if (!source) throw new Error('浏览器缺少安全随机源')
  let body: string
  if (typeof source.randomUUID === 'function') {
    body = source.randomUUID()
  } else {
    const bytes = new Uint8Array(16)
    source.getRandomValues(bytes)
    bytes[6] = (bytes[6] & 0x0f) | 0x40
    bytes[8] = (bytes[8] & 0x3f) | 0x80
    const hex = Array.from(bytes, byte => byte.toString(16).padStart(2, '0')).join('')
    body = `${hex.slice(0, 8)}-${hex.slice(8, 12)}-${hex.slice(12, 16)}-${hex.slice(16, 20)}-${hex.slice(20)}`
  }
  const id = `${prefix}-${body}`
  if (!isIdentifier(id)) throw new Error('生成的标识不符合格式')
  return id
}

export function parseGoal(x: string, y: string, z: string): MissionGoal | null {
  const values = [x, y, z].map(text => text.trim() === '' ? Number.NaN : Number(text))
  if (!values.every(Number.isFinite)) return null
  return { frame_id: 'home', x_m: values[0], y_m: values[1], z_m: values[2] }
}

export function buildCommand(op: MissionOp, fields: { mission_id?: string; goal?: MissionGoal }): MissionCommand {
  if (op === 'query') {
    if (!isIdentifier(fields.mission_id)) throw new Error('任务 ID 格式无效')
    return { op, mission_id: fields.mission_id }
  }
  const request_id = secureId('req')
  if (op === 'stop_active') return { op, request_id }
  if (!isIdentifier(fields.mission_id)) throw new Error('任务 ID 格式无效')
  if (op === 'stop') return { op, request_id, mission_id: fields.mission_id }
  if (!fields.goal) throw new Error('目标无效')
  const goal = fields.goal
  // 重新组装，保证 goal 恰好四个键（艇端 validGoal 要求 size()==4）。
  return { op, request_id, mission_id: fields.mission_id, goal: { frame_id: 'home', x_m: goal.x_m, y_m: goal.y_m, z_m: goal.z_m } }
}

// ---------- 应答分类 ----------
export interface MissionReply {
  ok: boolean; reason?: string; mission?: MissionRecord | null; request_id?: string
  recorded?: boolean; executor_stop_sent?: boolean
}
export function parseReply(value: unknown): MissionReply | null {
  if (!isRecord(value) || typeof value.ok !== 'boolean') return null
  if (value.reason !== undefined && typeof value.reason !== 'string') return null
  if (value.request_id !== undefined && typeof value.request_id !== 'string') return null
  if (value.mission !== undefined && parseMissionRecord(value.mission) === undefined) return null
  return value as unknown as MissionReply
}

// 受理 = 艇端写入账本并开始/停止动作；终态 = 任务已结束，不再变化。
export type ReplyPhase = 'accepted' | 'terminal' | 'snapshot' | 'not_found' | 'rejected' | 'unconfirmed' | 'mismatch'
export interface ReplyView { phase: ReplyPhase; tone: 'ok' | 'warn' | 'bad' | 'muted'; text: string; mission: MissionRecord | null }

export function classifyReply(command: MissionCommand, reply: MissionReply): ReplyView {
  const mission = reply.mission ?? null
  if ('request_id' in command && reply.request_id !== undefined && reply.request_id !== command.request_id) {
    return { phase: 'mismatch', tone: 'bad', text: '应答的请求 ID 与发出的不符，请按任务 ID 查询', mission: null }
  }
  if (!reply.ok) {
    if (reply.reason === 'mission_lookup_unavailable') {
      return { phase: 'unconfirmed', tone: 'warn', text: '艇端暂时无法读取历史任务，请保留编号再查', mission: null }
    }
    if (reply.reason === 'journal_unavailable') {
      // 旧版本在部分停止路径上可能先动作再回账本错误。只有明确的执行器回报能确认结果。
      if (command.op === 'stop_active') {
        return { phase: 'unconfirmed', tone: 'warn', text: '艇端账本不可用，全局停止结果待核，请稍后查询', mission }
      }
      const hint = command.op === 'stop' ? '；需要停艇时可用全局停止' : ''
      return { phase: 'rejected', tone: 'bad', text: reasonLabel(reply.reason) + hint, mission }
    }
    const unconfirmed = !!reply.reason && UNCONFIRMED_REASONS.includes(reply.reason)
    return { phase: unconfirmed ? 'unconfirmed' : 'rejected', tone: unconfirmed ? 'warn' : 'bad', text: reasonLabel(reply.reason), mission }
  }
  if (reply.recorded === false) {
    return { phase: 'accepted', tone: 'warn', text: '艇端已受理，回执尚未落盘，请保留任务编号', mission }
  }
  if (reply.executor_stop_sent === false && mission?.recovery === 'surfacing') {
    return { phase: 'snapshot', tone: 'warn', text: '上浮处置继续，执行器未接收新的停止请求', mission }
  }
  if (command.op === 'query') {
    if (!mission) return { phase: 'not_found', tone: 'muted', text: '艇端账本没有该任务 ID', mission }
    const label = missionStateLabels[mission.state] ?? mission.state
    return { phase: isTerminal(mission.state) ? 'terminal' : 'snapshot', tone: 'ok', text: '查询结果：' + label, mission }
  }
  if (!mission) return { phase: 'accepted', tone: 'muted', text: '艇端受理，当前无进行中的任务', mission }
  if (isTerminal(mission.state)) return { phase: 'terminal', tone: 'ok', text: '任务已处于终态：' + (missionStateLabels[mission.state] ?? mission.state), mission }
  const label = command.op === 'start' ? '开始已受理，等待执行器反馈' : '停止已受理，等待执行器停稳'
  return { phase: 'accepted', tone: 'ok', text: label, mission }
}
