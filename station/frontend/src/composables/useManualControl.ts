import { computed, onMounted, onUnmounted, ref, shallowRef, watch, type Ref } from 'vue'
import { neutralInput, parseControl, type ControlSnapshot, type ManualInput } from '../domain/control'

export function useManualControl(coreLive: Ref<boolean>, deviceSession: Ref<string | null>, advertised: Ref<ControlSnapshot | null>) {
  const local = shallowRef<ControlSnapshot | null>(null)
  const issue = ref<string | null>(null)
  const issueId = ref(0)
  const issueSlot = ref<number | null>(null)
  const connecting = ref(false)
  const source = ref<'browser' | 'gamepad'>('browser')
  const slot = ref(0)
  const maximum = ref(20)
  const input = ref(neutralInput())
  let socket: WebSocket | null = null
  let sequence = 0
  let timer: number | undefined
  let lastResponse = 0
  let boundSession: string | null = null
  let disposed = false
  const state = computed(() => local.value ?? advertised.value)
  const sentAt = ref<number | null>(null)
  // 先读取响应式状态；socket为普通对象，不能在空连接时短路掉全部依赖。
  const owned = computed(() => local.value?.owned === true && coreLive.value && socket !== null)
  const active = computed(() => owned.value && local.value?.phase === 'ACTIVE')

  function send(op: string) {
    if (socket?.readyState !== WebSocket.OPEN) return false
    try {
      socket.send(JSON.stringify({ op, seq: ++sequence, ...(op === 'acquire' ? {
        source: source.value, slot: slot.value, max_percent: maximum.value, device_session_id: boundSession,
      } : {}), ...(source.value === 'browser' && op !== 'release' ? { input: input.value } : {}) }))
      return true
    } catch { release('控制发送失败'); return false }
  }
  function release(reason?: string) {
    input.value = neutralInput()
    window.clearInterval(timer)
    timer = undefined
    // 先从本地撤销，再提交释放；断网时由核心的操作者租约退出。
    const current = socket
    if (current?.readyState === WebSocket.OPEN) {
      try { current.send(JSON.stringify({ op: 'release', seq: ++sequence })) } catch { /* close仍会触发核心释放 */ }
    }
    socket = null
    connecting.value = false
    current?.close()
    local.value = null
    sentAt.value = null
    // 共享的输入状态机对两种来源都可能给出“手柄输入样本过期”，按本次实际来源解释。
    if (source.value === 'browser' && reason === '手柄输入样本过期') reason = '网页点动输入超时，已退出接管'
    if (reason) issueId.value++
    issueSlot.value = reason && source.value === 'gamepad' ? slot.value : null
    // 旧协议只有俯仰回零状态，页面上没有双轴取消入口。
    issue.value = reason?.replaceAll('核心', '后台')
      .replace('蜗杆正在回零；请先执行 calibstop，观察结束后重新进入',
        '俯仰轴回零中，网页无法取消\n回零结束后再接管')
      .replace('双轴正在校准；请先执行 calibstop，观察结束后重新进入', advertised.value?.calibration?.can_cancel
        ? '双轴校准中，可在「双轴」取消\n艇端确认结束后再接管'
        : '双轴校准中，艇端确认结束后再接管')
      .replace('；停止/释放发送失败', '\n停止/释放发送失败') ?? null
  }
  function acquire() {
    if (!coreLive.value || !deviceSession.value || !advertised.value?.enabled || advertised.value.calibration?.busy || connecting.value || owned.value) return
    release()
    issue.value = null
    local.value = null
    connecting.value = true
    boundSession = deviceSession.value
    const connection = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/api/v1/ws/control`)
    socket = connection
    lastResponse = performance.now()
    timer = window.setInterval(() => {
      if (document.hidden || !document.hasFocus() || !coreLive.value) { release('操控已退出'); return }
      if (performance.now() - lastResponse > 750) { release('控制响应超时'); return }
      if (local.value?.owned) send('heartbeat')
    }, 100)
    connection.addEventListener('open', () => {
      if (socket !== connection || disposed) { connection.close(); return }
      send('acquire')
    })
    connection.addEventListener('message', event => {
      if (socket !== connection || disposed) return
      try {
        const envelope: unknown = JSON.parse(String(event.data))
        if (!envelope || typeof envelope !== 'object') throw new Error('控制状态格式错误')
        const message = envelope as Record<string, unknown>
        const next = parseControl(message.data)
        if (!['control.hello', 'control.state'].includes(String(message.type)) || !next) throw new Error('控制状态格式错误')
        lastResponse = performance.now()
        // 初始快照可能仍展示上一会话的FINISHED；只把接管后的响应用于本次退出。
        if (message.type === 'control.hello') return
        const finishedHere = local.value?.owned && next.phase === 'FINISHED' &&
          next.control_id === local.value.control_id && next.device_session_id === boundSession
        const sent = next.sent_summary
        if (sent) {
          const written = performance.now() - sent.age_ms
          const previous = local.value?.sent_summary
          sentAt.value = previous?.sent_id === sent.sent_id && previous.control_id === sent.control_id && sentAt.value !== null
            ? Math.min(sentAt.value, written) : written
        } else sentAt.value = null
        local.value = next
        // 手柄拔出后，下一拍心跳可能同时得到「请重新接管」和本次退出原因。
        if (finishedHere && next.reason) { release(next.reason); return }
        if (typeof message.error === 'string' && message.error) { release(message.error); return }
        if (next.owned) connecting.value = false
        else if (next.phase === 'FINISHED' || (!connecting.value && next.occupied)) release(next.reason ?? '控制已退出')
      } catch (error) { release(error instanceof Error ? error.message : '控制状态读取失败') }
    })
    connection.addEventListener('close', () => { if (socket === connection) release('控制连接已关闭') })
    connection.addEventListener('error', () => { if (socket === connection) release('控制连接异常') })
  }
  function setInput(value: Partial<ManualInput>) {
    if (!active.value || source.value !== 'browser') return
    input.value = { ...neutralInput(), ...value }
    send('heartbeat')
  }
  function stopInput() {
    input.value = neutralInput()
    if (owned.value && source.value === 'browser') send('heartbeat')
  }
  function loseFocus() { if (socket) release('窗口失焦，操控已退出') }
  function visibility() { if (document.hidden) loseFocus() }
  watch(coreLive, value => { if (!value && socket) release('后台离线，已退出接管') })
  // 后台离线也会使已识别的设备会话变空。两个观察器不论谁先到，退出原因应一致。
  watch(deviceSession, value => {
    if (socket && value !== boundSession) release(coreLive.value ? '设备连接已变化' : '后台离线，已退出接管')
  })
  watch([source, slot, maximum], () => { if (socket) release('控制配置已变化') }, { flush: 'sync' })
  onMounted(() => {
    window.addEventListener('blur', loseFocus)
    window.addEventListener('pagehide', loseFocus)
    document.addEventListener('visibilitychange', visibility)
  })
  onUnmounted(() => {
    disposed = true
    release()
    window.removeEventListener('blur', loseFocus)
    window.removeEventListener('pagehide', loseFocus)
    document.removeEventListener('visibilitychange', visibility)
  })
  return { state, issue, issueId, issueSlot, sentAt, connecting, source, slot, maximum, owned, active, acquire, release, setInput, stopInput }
}
