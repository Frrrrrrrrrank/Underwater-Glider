import { onUnmounted, ref, shallowRef } from 'vue'
import { classifyReply, isIdentifier, parseReply, type MissionCommand, type ReplyView } from '../domain/mission'

// 操作权 = 本页持有的 /api/v1/ws/mission 连接。台站同一时刻只接受一个，第二个会被拒绝。
// 关闭页面只断开此连接；艇端任务由台站后台心跳维持，不会因此停止。
export type MissionSessionPhase = 'idle' | 'connecting' | 'owned' | 'refused' | 'lost'
export interface MissionResult { command: MissionCommand; view: ReplyView; at: string }
export interface UnresolvedCommand { command: MissionCommand; reason: string; at: string }

const HELLO_TIMEOUT_MS = 3_000
const REPLY_TIMEOUT_MS = 4_000
const RECENT_KEY = 'urgc.mission.recent_ids'
const RECENT_LIMIT = 10

function loadRecent(): string[] {
  try {
    const parsed: unknown = JSON.parse(window.localStorage.getItem(RECENT_KEY) ?? '[]')
    return Array.isArray(parsed) ? parsed.filter(isIdentifier).slice(0, RECENT_LIMIT) : []
  } catch { return [] }
}
const timeNow = () => new Date().toLocaleTimeString('zh-CN', { hour12: false })

export function useMissionControl() {
  const phase = ref<MissionSessionPhase>('idle')
  const message = ref<string | null>(null)
  const pending = shallowRef<MissionCommand | null>(null)
  const result = shallowRef<MissionResult | null>(null)
  const unresolved = shallowRef<UnresolvedCommand | null>(null)
  const recentIds = ref<string[]>(loadRecent())
  let socket: WebSocket | null = null
  let helloTimer: number | null = null
  let replyTimer: number | null = null
  let disposed = false

  function remember(id: string) {
    recentIds.value = [id, ...recentIds.value.filter(item => item !== id)].slice(0, RECENT_LIMIT)
    try { window.localStorage.setItem(RECENT_KEY, JSON.stringify(recentIds.value)) } catch { /* 本机记忆失效不影响命令 */ }
  }
  function clearTimer(timer: number | null) { if (timer !== null) window.clearTimeout(timer) }

  // 未得到应答的命令只记为待核；绝不自动重发。重新接管后由操作员按任务 ID 查回。
  function abandonPending(reason: string) {
    clearTimer(replyTimer); replyTimer = null
    const command = pending.value
    pending.value = null
    if (command && command.op !== 'query') unresolved.value = { command, reason, at: timeNow() }
  }

  function closeSocket(nextPhase: MissionSessionPhase, reason: string | null) {
    clearTimer(helloTimer); helloTimer = null
    abandonPending(reason ?? '操作连接已关闭')
    const current = socket
    socket = null
    if (current && current.readyState <= WebSocket.OPEN) current.close()
    if (!disposed) { phase.value = nextPhase; message.value = reason }
  }

  function acquire() {
    if (socket || disposed) return
    phase.value = 'connecting'
    message.value = null
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
    const connection = new WebSocket(protocol + '//' + window.location.host + '/api/v1/ws/mission')
    socket = connection
    let greeted = false
    helloTimer = window.setTimeout(() => {
      if (socket === connection && !greeted) closeSocket('refused', '台站未确认操作权（超时）')
    }, HELLO_TIMEOUT_MS)
    connection.addEventListener('message', event => {
      if (socket !== connection) return
      let payload: unknown
      try { payload = JSON.parse(String(event.data)) } catch { message.value = '收到无法解析的任务消息'; return }
      const record = payload as Record<string, unknown>
      if (record && typeof record === 'object' && record.type === 'mission.hello') {
        clearTimer(helloTimer); helloTimer = null
        if (record.ok === true) { greeted = true; phase.value = 'owned'; message.value = null }
        else closeSocket('refused', typeof record.reason === 'string' ? record.reason : '台站拒绝操作权')
        return
      }
      const command = pending.value
      if (!command) { message.value = '收到未对应命令的任务应答，已忽略'; return }
      const reply = parseReply(payload)
      clearTimer(replyTimer); replyTimer = null
      pending.value = null
      if (!reply) {
        unresolved.value = { command, reason: '应答格式无法识别', at: timeNow() }
        return
      }
      const view = classifyReply(command, reply)
      result.value = { command, view, at: timeNow() }
      if (view.phase === 'unconfirmed' || view.phase === 'mismatch') {
        unresolved.value = { command, reason: view.text, at: timeNow() }
      } else if (unresolved.value) {
        // 查回同一任务 ID（含“账本无此任务”）即视为已核对；无任务 ID 的全局停止由新的全局停止应答覆盖。
        const open = unresolved.value.command
        const sameMission = 'mission_id' in open && 'mission_id' in command && open.mission_id === command.mission_id
        if ((sameMission && view.phase !== 'rejected') || (open.op === 'stop_active' && command.op === 'stop_active' && reply.ok)) {
          unresolved.value = null
        }
      }
    })
    connection.addEventListener('close', () => {
      if (socket !== connection) return
      closeSocket(greeted ? 'lost' : 'refused', greeted ? '操作连接中断，可重新接管' : '操作权已被其它页面持有或台站拒绝')
    })
  }

  function release() { closeSocket('idle', null) }

  function send(command: MissionCommand): boolean {
    if (phase.value !== 'owned' || !socket || socket.readyState !== WebSocket.OPEN || pending.value) return false
    if ('mission_id' in command) remember(command.mission_id)
    pending.value = command
    try {
      socket.send(JSON.stringify(command))
    } catch {
      closeSocket('lost', '发送失败，结果待核')
      return false
    }
    replyTimer = window.setTimeout(() => {
      // 迟到的应答可能与下一条命令错配，因此超时即放弃整个连接。
      if (pending.value === command) closeSocket('lost', '等待应答超时，已释放操作权；请重新接管后按任务 ID 查询')
    }, REPLY_TIMEOUT_MS)
    return true
  }

  onUnmounted(() => {
    disposed = true
    clearTimer(helloTimer)
    clearTimer(replyTimer)
    socket?.close()
    socket = null
  })

  return { phase, message, pending, result, unresolved, recentIds, acquire, release, send }
}
