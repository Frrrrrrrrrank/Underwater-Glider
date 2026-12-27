import { computed, onMounted, onUnmounted, ref, shallowRef, watch } from 'vue'
import type { CoreConnectionStatus, GamepadPreview, GroundStationSnapshot, TelemetrySample } from '../types'
import {
  AUV_TELEMETRY_TIMEOUT_MS,
  ECHO_TIMEOUT_MS,
  describeAuvManual,
  identifyVehicle,
  parseAuvManual,
  readAuvAttitude,
  readAuvDepth,
  readAuvEcho,
  readAuvPressure,
  readPower,
  powerHint,
  powerUnlocked,
  validLimit,
  validSequence,
  type AuvEcho,
  type AuvReceipt,
} from '../domain/vehicle'
import { ageGamepadPreview, parseGamepadPreview } from '../domain/gamepad'

const HEARTBEAT_TIMEOUT_MS = 3_500
const REQUEST_TIMEOUT_MS = 3_000
const POWER_KEEP_INTERVAL_MS = 500
const POWER_STREAM_TIMEOUT_MS = 1_000
const LINK_STATUSES = ['stopped', 'waiting', 'connected', 'disconnected', 'error']
const isRecord = (value: unknown): value is Record<string, unknown> =>
  typeof value === 'object' && value !== null && !Array.isArray(value)
const isFiniteNumber = (value: unknown): value is number => typeof value === 'number' && Number.isFinite(value)
const isStrings = (value: unknown): value is string[] => Array.isArray(value) && value.every(item => typeof item === 'string')
const isNullableString = (value: unknown) => value === null || typeof value === 'string'

// 网络输入逐层验证；不能把一个缺少子结构的对象断言成完整快照。
export function isSnapshot(value: unknown): value is GroundStationSnapshot {
  if (!isRecord(value) || value.schema_version !== 1 || typeof value.generated_at !== 'string') return false
  const { backend, device_link: link, telemetry, state } = value
  if (!isRecord(backend) || !['name', 'version', 'mode', 'started_at'].every(key => typeof backend[key] === 'string')) return false
  if (!isRecord(link) || !LINK_STATUSES.includes(String(link.status)) || typeof link.transport !== 'string') return false
  if (!['peer', 'session_id', 'connected_at', 'last_rx_at', 'last_tx_at', 'last_error'].every(key => isNullableString(link[key]))) return false
  if (!isRecord(state) || !isFiniteNumber(state.generation) || typeof state.overall_fresh !== 'boolean' || !isNullableString(state.stale_reason)) return false
  if (!isStrings(state.stale_topics) || !isRecord(state.capabilities) || !['disabled', 'manual'].includes(String(state.command_capability))) return false
  if (state.required_topics !== undefined && !isStrings(state.required_topics)) return false
  if (state.missing_topics !== undefined && !isStrings(state.missing_topics)) return false
  if (!isRecord(telemetry)) return false
  return Object.values(telemetry).every(sample => {
    if (!isRecord(sample) || !isRecord(sample.data) || typeof sample.source !== 'string' || typeof sample.received_at !== 'string') return false
    if (!isFiniteNumber(sample.age_ms) || sample.age_ms < 0 || !isFiniteNumber(sample.stale_after_ms) || sample.stale_after_ms <= 0 || typeof sample.fresh !== 'boolean') return false
    if (!isNullableString(sample.session_id) || !isNullableString(sample.sampled_at)) return false
    if (sample.device_tick_ms !== null && !isFiniteNumber(sample.device_tick_ms)) return false
    if (sample.invalid_fields !== undefined && (!isRecord(sample.invalid_fields) || !Object.values(sample.invalid_fields).every(reason => typeof reason === 'string'))) return false
    if (sample.quality !== undefined && (!isRecord(sample.quality) || !['valid', 'invalid', 'unknown'].includes(String(sample.quality.status)) || !isStrings(sample.quality.reasons))) return false
    return true
  })
}

export interface StationLogEvent { id: number; time: string; text: string; tone: string }
export interface PadConnection {
  label: string
  disabled: boolean
  pending: boolean
  power?: boolean
  slot?: number | null
  error: string | null
  connect: () => Promise<void>
  limit?: PowerLimit
}
export interface PowerLimit {
  percent: number | null  // 艇端回报的当前值
  hint: string | null     // 不能改的原因。为空时可改
  set: (percent: number) => void
}

// 只在 App 创建一次；所有面板接收同一份状态，不各自打开 WebSocket。
export function useStationState() {
  const snapshot = shallowRef<GroundStationSnapshot | null>(null)
  const gamepadSnapshot = shallowRef<GamepadPreview | null>(null)
  const gamepadParseIssue = ref<string | null>(null)
  const coreConnection = ref<CoreConnectionStatus>('connecting')
  const lastEventAt = ref<string | null>(null)
  const errorMessage = ref<string | null>(null)
  const now = ref(performance.now())
  const acceptedAt = ref<number | null>(null)
  const events = ref<StationLogEvent[]>([])
  let eventId = 0
  let socket: WebSocket | null = null
  let reconnectTimer: number | null = null
  let clockTimer: number | null = null
  let reconnectAttempt = 0
  let disposed = false
  let initialRequest: AbortController | null = null
  let socketStartedAt = performance.now()

  const coreLive = computed(() => coreConnection.value === 'live' && acceptedAt.value !== null && now.value - acceptedAt.value < HEARTBEAT_TIMEOUT_MS)
  // 同一帧可能随状态推送重复出现。记住首次接收的时刻，
  // 避免心跳或重新打开页签把它变成新帧。换操纵连接后序号可重新起算。
  const vehicle = computed(() => identifyVehicle(snapshot.value, coreLive.value))
  const receivedEcho = shallowRef<AuvEcho>(readAuvEcho(null, null, 0))
  // lost 隐藏四轴与八桨，仍有自己的到期时刻。真正的停止确认不随读数一起过期。
  const echoDeadline = ref<number | null>(null)
  const auvEcho = computed<AuvEcho>(() => {
    if (vehicle.value?.model !== 'AUV2') return readAuvEcho(null, null, 0)
    const current = receivedEcho.value
    if (errorMessage.value)
      return { status: 'unknown', label: '回显中断，停止待确认', frame: null }
    if (echoDeadline.value === null || acceptedAt.value === null) return current
    const elapsed = Math.max(0, now.value - acceptedAt.value)
    // 后台已明确超时或反复推同一旧帧时，acceptEcho 已撤值并返回中断。
    // 如果仅仅没等到下次推送，撤值但不要把浏览器调度延迟误报为艇端断连。
    if (elapsed >= 350) return { status: 'unknown', label: '后台推送中断，停止待确认', frame: null }
    if (now.value >= echoDeadline.value) return { status: 'waiting', label: '等待新帧', frame: null }
    return current.frame ? readAuvEcho(vehicle.value, current.frame, elapsed) : current
  })
  // 共用时钟每 50 ms 更新一次。另在这一帧到期时唤醒一次，换帧或卸载时取消。
  watch(echoDeadline, (deadline, _, cleanup) => {
    if (deadline === null) return
    const remaining = deadline - performance.now()
    const timer = window.setTimeout(() => { now.value = performance.now() }, Math.max(0, Math.ceil(remaining)))
    cleanup(() => window.clearTimeout(timer))
  })
  // 只保存本操纵连接最后一帧的校验信息；拔线时只留回执序号，不复用实时输入。
  const auvReceipt = shallowRef<AuvReceipt | null>(null)
  let previousAttempt: number | null = null
  let last: { device: string; control: string; source: string; seq: bigint; origin: number;
    payload: string | null; ending: boolean } | null = null

  function acceptEcho(data: GroundStationSnapshot, time: number): AuvEcho {
    const id = identifyVehicle(data, true)
    const manual = parseAuvManual(data.auv_manual)
    const attempt = id?.model === 'AUV2' && manual?.valid ? manual.attempt : null
    const f = data.auv_echo
    const result = readAuvEcho(id, f, 0)
    const link = data.device_link
    // 手动重连后 TCP 可能仍在等待，尚无 control_session_id。此时旧停止确认也应撤下。
    if ((attempt !== null && previousAttempt !== null && attempt !== previousAttempt)
        || id?.model === 'Glider' || (link.status === 'connected' && link.session_id && link.session_id !== last?.device)
        || (id?.control_session_id && id.control_session_id !== last?.control)) {
      last = null
      auvReceipt.value = null
    }
    if (attempt !== null || id?.model === 'Glider') previousAttempt = attempt

    // 停止回执只对这次操纵有效。可重复展示同一回执，但随后出现矛盾信息时，
    // 即使再推旧回执、清空字段或断开连接，也不能重新宣称已停止。
    const prior = auvReceipt.value
    if (prior?.status === 'confirmed' && f && last) {
      const same = f.sequence === prior.sequence && f.source === last.source
        && readAuvEcho({ model: 'AUV2', session_id: last.device, control_session_id: last.control }, f, 0).status === 'stopped'
      if (!same) {
        auvReceipt.value = { sequence: validSequence(f.sequence) ? f.sequence : prior.sequence, status: 'conflict' }
      }
    }
    if (auvReceipt.value?.status === 'conflict')
      return { status: 'unknown', label: '停止回执冲突，停止待确认', frame: null }
    if (id?.model === 'AUV2' && !f) {
      if (prior?.status === 'confirmed') return { status: 'stopped', label: '已收到停止确认', frame: null }
      // 第一帧尚未到达和曾经有回显、随后字段消失是两件事。后者不能回到初次等待。
      if (last?.device === id.session_id && (!id.control_session_id || id.control_session_id === last.control)) {
        last.payload = null
        return { status: 'unknown', label: '回显中断，停止待确认', frame: null }
      }
    }

    // 匹配失败后即使又见到刚才的帧也不能恢复亮层。必须收到更高序号的新回显。
    if (!id?.control_session_id || f?.session_id !== id.session_id ||
        f.control_session_id !== id.control_session_id || !validSequence(f.sequence) ||
        f.sent_sequence !== f.sequence || (f.source !== 'pad' && f.source !== 'sim')) {
      if (last) last.payload = null
      return result
    }
    const seq = BigInt(f.sequence)
    const timed = result.frame !== null || result.status === 'lost'
    const payload = timed ? JSON.stringify([f.action, f.axes, f.triggers, f.state, f.thrusters,
      f.lock_state, f.held_ms, f.output_enabled, f.output_reason, f.published_sequence, f.published_kind]) : null
    let origin = time - f.age_ms
    if (last && last.device === id.session_id && last.control === id.control_session_id) {
      const repeated = seq === last.seq
      if (last.source !== f.source || seq < last.seq || (last.ending && (!repeated || f.action !== 'stop'))
          || (repeated && payload && payload !== last.payload)) {
        last.payload = null
        return { status: 'unknown', label: '回显来源或序号冲突', frame: null }
      }
      if (repeated && payload) origin = Math.min(origin, last.origin)
    }

    // lost、未确认 stop 和坏数值也要推进序号，否则较早的 active 可能在短暂失联后再次点亮。
    last = { device: id.session_id, control: id.control_session_id, source: f.source, seq, origin,
      payload, ending: f.action === 'stop' }
    if (result.status === 'stopped' || result.frame) {
      auvReceipt.value = { sequence: f.sequence, status: result.status === 'stopped' ? 'confirmed' : 'unconfirmed' }
    } else if (f.action === 'stop' || f.action === 'lost') {
      auvReceipt.value = { sequence: f.sequence, status: 'unconfirmed' }
    }
    return timed ? readAuvEcho(id, { ...f, age_ms: time - origin }, 0) : result
  }

  const gamepad = computed(() => ageGamepadPreview(gamepadSnapshot.value, acceptedAt.value === null ? 0 : Math.max(0, now.value - acceptedAt.value), coreLive.value))
  const gamepadIssue = computed(() => !coreLive.value ? '后台离线' : gamepadParseIssue.value ?? gamepad.value?.error ?? null)
  const deviceStatus = computed(() => coreLive.value ? snapshot.value?.device_link.status ?? 'unknown' : 'unknown')
  const telemetry = computed<Record<string, TelemetrySample>>(() => {
    const elapsed = acceptedAt.value === null ? 0 : Math.max(0, now.value - acceptedAt.value)
    return Object.fromEntries(Object.entries(snapshot.value?.telemetry ?? {}).map(([topic, sample]) => {
      const age = sample.age_ms + elapsed
      const auvTopic = topic.startsWith('auv_') && sample.source === 'auv2'
      const withinWindow = auvTopic
        ? age < AUV_TELEMETRY_TIMEOUT_MS && age <= sample.stale_after_ms
        : age <= sample.stale_after_ms
      return [topic, {
        ...sample,
        age_ms: auvTopic ? Math.floor(age) : Math.round(age),
        fresh: coreLive.value && deviceStatus.value === 'connected' && sample.fresh && withinWindow,
      }]
    }))
  })
  const auvAttitude = computed(() => readAuvAttitude(vehicle.value, telemetry.value.auv_attitude))
  const auvDepth = computed(() => readAuvDepth(vehicle.value, telemetry.value.auv_depth))
  const auvPressure = computed(() => readAuvPressure(vehicle.value, telemetry.value.auv_pressure))
  const power = computed(() => readPower(snapshot.value?.auv_power))
  const powerSocket = shallowRef<WebSocket | null>(null)
  const powerError = ref<string | null>(null)
  const exiting = ref(false)
  // 只有本页已确认的这一轮连接能保活。切页、重连或其他页收到快照均不能取得它。
  let powerOwner: { session: string; attempt: number; lastState: number; lastKeep: number } | null = null
  const powerWarning = computed(() => {
    if (power.value?.phase === 'preview' && power.value.outcome === 'unconfirmed')
      return '上次退出未确认上锁，请核对飞控'
    if (power.value && power.value.phase !== 'preview' && (!coreLive.value || !vehicle.value))
      return '动力状态未知，请核对飞控'
    return null
  })
  const auvManual = computed(() => {
    if (vehicle.value?.model !== 'AUV2') return null
    const base = describeAuvManual(vehicle.value, auvEcho.value, snapshot.value?.auv_manual, gamepad.value, gamepadIssue.value)
    const p = power.value
    if (!p) return base
    const hint = powerHint(p, auvEcho.value)
    if (p.phase === 'preview') {
      if (powerWarning.value) return { ...base, topbarLabel: '上锁未确认', topbarWarn: true,
        statusLabel: hint, statusDetail: '', statusWarn: true, modeDetail: '回显中 · 上次上锁未确认' }
      if (base.manual?.restartRequired) return { ...base, statusDetail: '正在恢复普通回显' }
      return base
    }
    return { ...base, canActuate: true, topbarLabel: hint, topbarWarn: true, modeLabel: '动力连接',
      modeDetail: 'X 上锁 · 网页退出动力并断开', statusLabel: hint, statusDetail: '', statusWarn: true }
  })

  // 只有点击确认才创建动力连接。遥测重连和手柄回显都不能重新取得动力。
  function releasePower() {
    const ws = powerSocket.value
    if (!ws || exiting.value) return
    exiting.value = true
    powerOwner = null
    if (ws.readyState === WebSocket.OPEN) ws.send('exit')
    ws.close()
  }
  function keepPowerOnSnapshot(at: number) {
    // 后台页签的定时器可能被浏览器暂停。保活只随有效的实时 WebSocket 推送发送，
    // 不响应首次 REST、超时定时器或不属于本轮的快照。先核对上一帧，避免迟到续期。
    const owner = powerOwner
    const ws = powerSocket.value
    if (!owner || !ws || exiting.value) return
    const current = power.value
    if (at - owner.lastState >= POWER_STREAM_TIMEOUT_MS || ws.readyState !== WebSocket.OPEN
        || !coreLive.value || errorMessage.value || vehicle.value?.model !== 'AUV2'
        || vehicle.value.session_id !== owner.session || !current) {
      releasePower()
      return
    }
    // 两条连接可能交错。连接动力前已经发出的最后一份回显不能给新会话续期。
    if (current.phase === 'preview' && current.attempt === owner.attempt - 1) return
    if (current.attempt !== owner.attempt || current.phase === 'preview') {
      releasePower()
      return
    }
    owner.lastState = at
    if (current.phase !== 'stopping' && at - owner.lastKeep >= POWER_KEEP_INTERVAL_MS) {
      ws.send('keep')
      owner.lastKeep = at
    }
  }
  async function togglePower() {
    const p = power.value
    if (powerSocket.value) { releasePower(); return }
    if (!p || disposed) return
    powerError.value = null
    if (p.phase !== 'preview') {
      // 另一个本机页签也能退出，但不能接替原页签维持连接。
      try {
        const result = await fetch('/api/v1/auv2/power/exit', { method: 'POST', redirect: 'error' })
        if (!result.ok) throw new Error()
      } catch { powerError.value = '退出请求未送达，请核对飞控' }
      return
    }
    const session = vehicle.value?.session_id
    if (padConnection.value?.disabled !== false || !session) return
    if (!window.confirm('确认连接 AUV2 动力？请确保推进器周围无人。连接后仍需双杆回中、松开扳机，再同时按住 LB 和 RB 满 2 秒解锁。')) return
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
    const ws = new WebSocket(protocol + '//' + window.location.host + '/api/v1/auv2/power')
    powerSocket.value = ws
    let accepted = false
    ws.addEventListener('open', () => {
      if (powerSocket.value !== ws || exiting.value || session !== vehicle.value?.session_id
          || !power.value?.can_start || p.attempt !== power.value.attempt) { ws.close(); return }
      ws.send(JSON.stringify({ session_id: session, attempt: p.attempt }))
    })
    ws.addEventListener('message', event => {
      if (powerSocket.value !== ws || exiting.value) return
      let result: unknown
      try { result = JSON.parse(String(event.data)) } catch { result = null }
      if (!isRecord(result) || result.accepted !== true || accepted) {
        powerError.value = isRecord(result) && typeof result.error === 'string' ? result.error : '动力请求未确认'
        releasePower()
        return
      }
      accepted = true
      const at = performance.now()
      if (!coreLive.value || errorMessage.value || vehicle.value?.session_id !== session
          || acceptedAt.value === null || at - acceptedAt.value >= POWER_STREAM_TIMEOUT_MS) {
        releasePower()
        return
      }
      // connect_power() 接受当前回显编号后恰好加一。旧页不能替新连接保活。
      powerOwner = { session, attempt: p.attempt + 1, lastState: acceptedAt.value, lastKeep: at }
    })
    ws.addEventListener('close', () => {
      if (powerSocket.value !== ws) return
      powerOwner = null
      if (!accepted && !exiting.value && !powerError.value) powerError.value = '动力连接未建立'
      powerSocket.value = null
      exiting.value = false
    })
  }
  // 限幅由艇端保管，默认值也在艇端。这里只转发本页操作者设定的数，页面显示的始终是艇端回报值。
  const powerLimit = computed<PowerLimit>(() => {
    const p = power.value
    const elsewhere = !powerSocket.value && !!p && p.phase !== 'preview'
    const unlocked = !!p && powerUnlocked(p) && !exiting.value && coreLive.value
    return { percent: p?.limit_percent ?? null, set: setLimit,
      hint: elsewhere ? '请在连接动力的页面修改' : unlocked ? null : '解锁后可改' }
  })
  function setLimit(percent: number): void {
    if (powerLimit.value.hint === null && validLimit(percent)) powerSocket.value?.send('limit ' + percent)
  }
  // 两处入口共享一条请求。收到 202 只表示线程已启动，连接状态始终由新一轮艇端回显决定。
  const connectPending = ref(false)
  const connectError = ref<string | null>(null)
  const connectionKey = computed(() => {
    const manual = auvManual.value?.manual
    return vehicle.value && manual?.valid && manual.attempt !== null && !auvManual.value?.canActuate
      ? vehicle.value.session_id + '/' + manual.attempt : null
  })
  let connectRequest: AbortController | null = null
  watch(connectionKey, () => {
    connectPending.value = false
    connectError.value = null
  })
  const padConnection = computed<PadConnection | null>(() => {
    const manual = auvManual.value?.manual
    const p = power.value
    if (p || powerSocket.value) {
      const leaving = exiting.value || p?.phase === 'stopping'
      const active = !!powerSocket.value || p?.phase !== 'preview'
      const eligible = p?.can_start && manual?.valid && manual.mode === 'pad'
        && manual.transport === 'preview' && manual.attempt === p.attempt
        && coreLive.value && !errorMessage.value && acceptedAt.value !== null
        && now.value - acceptedAt.value < AUV_TELEMETRY_TIMEOUT_MS
      return { label: leaving ? '退出中…' : active ? '退出动力' : '连接动力',
        power: true, slot: snapshot.value?.auv_manual?.pad_index, pending: leaving,
        disabled: leaving || (!active && !eligible), connect: togglePower, limit: powerLimit.value,
        error: powerError.value ?? (!active && p && (p.reason || p.outcome)
          ? powerHint(p, auvEcho.value) : null) }
    }
    if (!connectionKey.value || !manual) return null
    const sim = manual.mode === 'sim'
    const pending = connectPending.value || (!manual.restartRequired && !manual.running)
    const canClick = manual.canConnect && !pending && !errorMessage.value && acceptedAt.value !== null
      && now.value - acceptedAt.value < AUV_TELEMETRY_TIMEOUT_MS
    let label = sim ? '连接模拟输入' : '恢复回显'
    if (pending) label = '正在连接…'
    else if (manual.running) {
      if (auvEcho.value.status === 'valid') label = sim ? '模拟已连接' : '手柄已连接'
      else label = !sim && auvEcho.value.status === 'lost' ? '等待手柄' : '等待回显'
    }
    return { label, disabled: !canClick, pending, error: connectError.value, connect: connectPad }
  })

  async function connectPad() {
    const key = connectionKey.value
    if (!key || padConnection.value?.disabled !== false) return
    const body = { session_id: vehicle.value?.session_id, attempt: auvManual.value?.manual?.attempt }
    const request = new AbortController()
    connectRequest = request
    connectPending.value = true
    connectError.value = null
    const timer = window.setTimeout(() => request.abort(), REQUEST_TIMEOUT_MS)
    try {
      const response = await fetch('/api/v1/auv2/gamepad/connect', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
        signal: request.signal, redirect: 'error',
      })
      if (response.status !== 202) {
        const result: unknown = await response.json().catch(() => null)
        throw new Error(isRecord(result) && typeof result.detail === 'string'
          ? result.detail : '重连请求失败，请检查 URGC 后台')
      }
      // 保持等待，下一次快照更换 attempt 时解除。浏览器不会自行重发这个请求。
    } catch (error) {
      if (!disposed && key === connectionKey.value && connectRequest === request) {
        connectPending.value = false
        connectError.value = error instanceof Error && !(error instanceof TypeError) && !request.signal.aborted
          ? error.message : '未收到后台回复，请核对回显状态'
        recordEvent(connectError.value, 'warn')
      }
    } finally {
      window.clearTimeout(timer)
      if (connectRequest === request) connectRequest = null
    }
  }
  const requiredTopics = computed(() => snapshot.value?.state.required_topics ?? ['ugekf', 'ugctl', 'ugwrm'])
  const missingTopics = computed(() => requiredTopics.value.filter(topic => !telemetry.value[topic]))
  const allFresh = computed(() => coreLive.value && deviceStatus.value === 'connected' && missingTopics.value.length === 0 && requiredTopics.value.every(topic => telemetry.value[topic]?.fresh))

  function recordEvent(text: string, tone = 'muted') {
    events.value = [{ id: ++eventId, time: new Date().toLocaleTimeString('zh-CN', { hour12: false }), text, tone }, ...events.value].slice(0, 80)
  }
  watch(coreConnection, value => recordEvent({ connecting: '连接后台', live: '后台已连接', reconnecting: '后台重连中', offline: '后台离线' }[value], value === 'live' ? 'ok' : value === 'connecting' ? 'muted' : 'warn'))
  watch(deviceStatus, value => recordEvent({ stopped: '设备未监听', waiting: '等待设备', connected: '设备已连接', disconnected: '设备已断开', error: '设备连接异常', unknown: '设备状态未知' }[value], value === 'connected' ? 'ok' : ['disconnected', 'error'].includes(value) ? 'warn' : 'muted'))
  watch(errorMessage, value => { if (value) recordEvent(value, 'bad') })

  function acceptSnapshot(value: unknown): void {
    if (!isSnapshot(value)) throw new Error('收到不兼容的状态数据')
    // 手柄不通过板端 fresh 门禁；旧后台或坏字段只清除此输入源。
    gamepadSnapshot.value = parseGamepadPreview(value.gamepad)
    gamepadParseIssue.value = gamepadSnapshot.value ? null : value.gamepad === undefined ? '后台未提供手柄预览' : '手柄数据格式错误'
    snapshot.value = value
    acceptedAt.value = performance.now()
    now.value = acceptedAt.value
    const echo = acceptEcho(value, acceptedAt.value)
    receivedEcho.value = echo
    echoDeadline.value = last && (echo.frame || echo.status === 'lost') ? last.origin + ECHO_TIMEOUT_MS : null
    lastEventAt.value = new Date().toISOString()
  }
  async function fetchInitialState() {
    const controller = new AbortController()
    initialRequest = controller
    const timer = window.setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS)
    try {
      const response = await fetch('/api/v1/state', { signal: controller.signal, cache: 'no-store', headers: { Accept: 'application/json' } })
      if (!response.ok) throw new Error('状态接口 HTTP ' + response.status)
      const data: unknown = await response.json()
      // 较慢的初始 REST 不能覆盖已经抵达的新推送。
      if (!disposed && snapshot.value === null) acceptSnapshot(data)
    } catch (error) {
      if (!disposed && !coreLive.value) errorMessage.value = error instanceof Error && error.name === 'AbortError' ? '读取初始状态超时' : '初始状态暂不可用'
    } finally { window.clearTimeout(timer); initialRequest = null }
  }
  function scheduleReconnect() {
    releasePower()
    if (disposed || reconnectTimer !== null) return
    coreConnection.value = snapshot.value ? 'reconnecting' : 'offline'
    reconnectTimer = window.setTimeout(() => { reconnectTimer = null; connectWebSocket() }, Math.min(500 * 2 ** reconnectAttempt++, 10_000))
  }
  function connectWebSocket() {
    if (disposed) return
    coreConnection.value = snapshot.value ? 'reconnecting' : 'connecting'
    socketStartedAt = performance.now()
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:'
    const connection = new WebSocket(protocol + '//' + window.location.host + '/api/v1/ws/state')
    socket = connection
    connection.addEventListener('message', event => {
      if (socket !== connection || disposed) return
      try {
        const message: unknown = JSON.parse(String(event.data))
        if (!isRecord(message)) throw new Error('状态消息格式错误')
        if (message.type === 'state.snapshot' || message.type === 'heartbeat') {
          acceptSnapshot(message.data)
          reconnectAttempt = 0
          errorMessage.value = null
          coreConnection.value = 'live'
          keepPowerOnSnapshot(now.value)
        } else if (message.type === 'error' && typeof message.message === 'string') {
          releasePower()
          gamepadSnapshot.value = null
          gamepadParseIssue.value = '后台异常'
          errorMessage.value = message.message
        }
      } catch (error) {
        releasePower()
        gamepadSnapshot.value = null
        gamepadParseIssue.value = '状态消息格式错误'
        errorMessage.value = error instanceof Error ? error.message : '无法解析状态消息'
      }
    })
    connection.addEventListener('error', () => {
      if (socket === connection && !disposed) {
        releasePower()
        gamepadSnapshot.value = null
        gamepadParseIssue.value = '状态连接异常'
        errorMessage.value = '状态推送连接异常'
      }
    })
    connection.addEventListener('close', () => { if (socket === connection) { socket = null; scheduleReconnect() } })
  }
  function closePageStream() {
    releasePower()
    // 刷新整页时 Vue 不一定卸载。先结束只读推送，避免旧连接在后台继续写已销毁的页面。
    initialRequest?.abort()
    if (reconnectTimer !== null) window.clearTimeout(reconnectTimer)
    reconnectTimer = null
    const current = socket
    socket = null
    current?.close(1000, 'pagehide')
    coreConnection.value = 'offline'
  }
  function resumePage(event: PageTransitionEvent) {
    // 浏览器从往返缓存恢复时只恢复遥测，遥控仍需操作者重新接管。
    if (event.persisted && !disposed && socket === null) connectWebSocket()
  }
  onMounted(() => {
    window.addEventListener('pagehide', closePageStream)
    window.addEventListener('pageshow', resumePage)
    recordEvent('工作台已打开')
    void fetchInitialState()
    connectWebSocket()
    clockTimer = window.setInterval(() => {
      now.value = performance.now()
      // 定时器只检查断流。若整个页面挂起，后台还有独立的 2 秒超时。
      if (powerOwner && now.value - powerOwner.lastState >= POWER_STREAM_TIMEOUT_MS) releasePower()
      const lastActivity = Math.max(socketStartedAt, acceptedAt.value ?? socketStartedAt)
      if (socket && now.value - lastActivity >= HEARTBEAT_TIMEOUT_MS) {
        errorMessage.value = '后台推送超时'
        const expired = socket
        socket = null
        expired.close()
        scheduleReconnect()
      }
    }, 50)
  })
  onUnmounted(() => {
    disposed = true
    connectRequest?.abort()
    window.removeEventListener('pagehide', closePageStream)
    window.removeEventListener('pageshow', resumePage)
    closePageStream()
    if (clockTimer !== null) window.clearInterval(clockTimer)
  })
  return { snapshot, coreConnection, coreLive, deviceStatus, lastEventAt, errorMessage, telemetry, allFresh, missingTopics, events, now, gamepad, gamepadIssue, vehicle, auvEcho, auvReceipt, auvAttitude, auvDepth, auvPressure, auvManual, padConnection, powerWarning }
}
