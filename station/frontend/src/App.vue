<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref, shallowRef, watch } from 'vue'
import VehicleGlyph from './components/VehicleGlyph.vue'
import { axisNames, describeAuvTopic, formatAuvNumber, formatAxis } from './domain/vehicle'
import { useStationState } from './composables/useStationState'
import { definition, estimateReady, fieldIssue, formatField, topics, travelDisplay, type Topic } from './domain/fields'
import DataValue from './components/DataValue.vue'
import TrendPanel from './components/TrendPanel.vue'
import DiagnosticView from './components/DiagnosticView.vue'
import RecordingView from './components/RecordingView.vue'
import HomeView from './components/HomeView.vue'
import ViewModeSwitch from './components/ViewModeSwitch.vue'
import GamepadView from './components/GamepadView.vue'
import { parseControl, type CalibrationStatus } from './domain/control'
import { batterySummary, navigationSummary } from './domain/monitoring'
import { appendPosition, emptyTrack } from './domain/track'
import { useManualControl } from './composables/useManualControl'
import { useDock } from './composables/useDock'
import { useNotices } from './composables/useNotices'
import ManualControlPanel from './components/ManualControlPanel.vue'

// 主题只影响本页的显示。切换时保留工作台和接管会话，不重新挂载任何视图。
type Theme = 'dark' | 'daylight'
const themeKey = 'urgc.theme'
function readTheme(): Theme {
  try {
    return localStorage.getItem(themeKey) === 'daylight' ? 'daylight' : 'dark'
  } catch {
    return 'dark'
  }
}
const theme = ref<Theme>(readTheme())
watch(theme, value => {
  const root = document.documentElement
  root.dataset.theme = value
  document.querySelector('meta[name="theme-color"]')?.setAttribute('content', getComputedStyle(root).getPropertyValue('--bg').trim())
}, { immediate: true })
function toggleTheme() {
  theme.value = theme.value === 'dark' ? 'daylight' : 'dark'
  try {
    localStorage.setItem(themeKey, theme.value)
  } catch {
    // 浏览器禁用存储时，本窗口仍可切换。
  }
}

const { snapshot, coreConnection, coreLive, deviceStatus, lastEventAt, errorMessage, telemetry: samples,
  events, now, gamepad, gamepadIssue, vehicle, auvEcho, auvReceipt,
  auvAttitude: attitude, auvDepth, auvPressure, auvManual, padConnection, powerWarning } = useStationState()
const auv = computed(() => vehicle.value?.model === 'AUV2')
const auvSensors = computed(() => {
  if (!auv.value) return []
  const attTopic = describeAuvTopic(vehicle.value, samples.value.auv_attitude)
  const presTopic = describeAuvTopic(vehicle.value, samples.value.auv_pressure)
  const depthTopic = describeAuvTopic(vehicle.value, samples.value.auv_depth)
  const formatSensor = (topic: ReturnType<typeof describeAuvTopic>, validText: string | null) => {
    if (validText !== null) return { value: validText, tone: 'ok' as const }
    if (topic.state === 'missing') return { value: '未收到数据', tone: 'muted' as const }
    if (topic.state === 'stale') return { value: '已过期', tone: 'warn' as const }
    return { value: topic.reason ? '数据无效（' + topic.reason + '）' : '数据无效', tone: 'warn' as const }
  }
  return [
    { name: '姿态估计', ...formatSensor(attTopic, attitude.value ? '有效' : null) },
    { name: '外部水压', ...formatSensor(presTopic, auvPressure.value ? formatAuvNumber(auvPressure.value.pressureKpa, 2) + ' kPa' : null) },
    { name: '深度估计', ...formatSensor(depthTopic, auvDepth.value && auvDepth.value.depth !== null ? formatAuvNumber(auvDepth.value.depth, 2) + ' m' : null) },
    { name: 'DVL', value: '未收到数据', tone: 'muted' as const },
    { name: 'GPS', value: '未收到数据', tone: 'muted' as const },
  ]
})
const auvDiagnosticTopics = computed(() => {
  if (!auv.value) return []
  const formatDiag = (
    name: string,
    topicKey: 'auv_attitude' | 'auv_depth' | 'auv_pressure' | 'auv_estimator',
    valueText: string | null,
  ) => {
    const status = describeAuvTopic(vehicle.value, samples.value[topicKey])
    const age = status.ageMs !== null ? ' · ' + status.ageMs + ' ms' : ''
    if (status.state === 'valid' && valueText !== null) return { name, value: valueText + age, warn: false }
    if (status.state === 'missing') return { name, value: '未收到数据', warn: false }
    if (status.state === 'stale') return { name, value: '已过期' + age, warn: true }
    return { name, value: (status.reason ? '无效（' + status.reason + '）' : '数据无效') + age, warn: true }
  }
  const attText = attitude.value
    ? '俯仰 ' + formatAuvNumber(attitude.value.pitch, 2) + '° / 横滚 ' + formatAuvNumber(attitude.value.roll, 2) + '°'
    : null
  const depthParts: string[] = []
  if (auvDepth.value?.depth !== null && auvDepth.value?.depth !== undefined)
    depthParts.push(formatAuvNumber(auvDepth.value.depth, 2) + ' m')
  if (auvDepth.value?.verticalSpeed !== null && auvDepth.value?.verticalSpeed !== undefined)
    depthParts.push('下向 ' + formatAuvNumber(auvDepth.value.verticalSpeed, 2) + ' m/s')
  const presText = auvPressure.value ? formatAuvNumber(auvPressure.value.pressureKpa, 2) + ' kPa' : null
  const estSample = samples.value.auv_estimator
  const diag = describeAuvTopic(vehicle.value, estSample).state === 'valid' ? estSample.data : null
  const estReset = diag?.reset_count
  // 诊断流新鲜只说明收到了报告。丢帧、断流和重置分别展示。
  const estText = typeof estReset === 'number' && Number.isSafeInteger(estReset)
    ? '累计重置 ' + estReset + ' 次' : '收到诊断'
  const rows = [
    formatDiag('姿态遥测', 'auv_attitude', attText),
    formatDiag('深度遥测', 'auv_depth', depthParts.length ? depthParts.join(' · ') : null),
    formatDiag('水压遥测', 'auv_pressure', presText),
    formatDiag('估计器报告', 'auv_estimator', estText),
  ]
  if (diag) {
    const gaps = diag.imu_short_gaps
    const breaks = diag.imu_interruptions
    if (typeof gaps === 'number' && Number.isSafeInteger(gaps) && gaps >= 0
        && typeof breaks === 'number' && Number.isSafeInteger(breaks) && breaks >= 0) {
      rows.push({ name: 'IMU 积分', value: '丢帧 ' + gaps + ' 次 · 断流 ' + breaks + ' 次', warn: false })
    }
    if (typeof diag.pressure_check === 'string' && diag.pressure_check.trim()) {
      rows.push({ name: '压力检查', value: diag.pressure_check, warn: diag.pressure_check !== 'ok' })
    }
  }
  return rows
})
// 保留旧后台离线时的本地手柄预览。已接入但身份不明时不提供 H7 入口。
const lastModel = ref<'Glider' | 'AUV2' | null>(null)
watch(vehicle, value => { if (value) lastModel.value = value.model })
const disconnected = computed(() => deviceStatus.value !== 'connected')
const glider = computed(() => {
  if (padConnection.value?.power) return false
  if (!disconnected.value) return vehicle.value?.model === 'Glider'
  // 新会话还未识别就断开时，本次 AUV2 声明仍可排除旧艇入口。残留在别的会话的声明不参与判断。
  const declared = snapshot.value?.vehicle
  const currentAuv = declared?.model === 'AUV2' && declared.session_id === snapshot.value?.device_link.session_id
  return lastModel.value !== 'AUV2' && !currentAuv
})
const lastAuv = computed(() => {
  const receipt = auvReceipt.value
  if (!disconnected.value || lastModel.value !== 'AUV2' || !receipt) return null
  // 后台中断时无法知道是否又发生过操纵。仅在后台仍在线时解释本次断艇的停止确认。
  const confirmed = coreLive.value && receipt.status === 'confirmed'
  const label = !coreLive.value ? '后台离线，艇端状态未知' : confirmed ? '艇端已确认停止'
    : receipt.status === 'conflict' ? '停止回执冲突，停止待确认' : '未收到停止确认'
  return { label, sequence: receipt.sequence, confirmed }
})
const idleReason = computed(() => lastAuv.value
  ? lastAuv.value.label + '　#' + lastAuv.value.sequence
  : disconnected.value ? '等待设备连接' : '已连接设备，等待识别艇型')
const gliderSession = computed(() => vehicle.value?.model === 'Glider' ? vehicle.value.session_id : null)
const telemetry = computed(() => {
  if (!glider.value) return {}
  const id = gliderSession.value
  if (!id) return samples.value
  return Object.fromEntries(Object.entries(samples.value).filter(([, s]) => s.session_id === id))
})
type Page = 'home' | 'gamepad' | 'monitor' | 'diagnostic' | 'recording'
const page = ref<Page>('home')
const control = computed(() => glider.value ? parseControl(snapshot.value?.control) : null)
// 仅保存本浏览器的预览选择，不请求接管，也不因插拔自动选其它槽位。
const selectedGamepadSlot = ref(0)
const pages: { key: Page; label: string }[] = [
  { key: 'home', label: '主页' },
  { key: 'gamepad', label: '手柄输入' },
  { key: 'monitor', label: '运行监控' },
  { key: 'diagnostic', label: '遥测诊断' },
  { key: 'recording', label: '会话记录' },
]
const coreLabel = computed(() => coreLive.value ? '后台在线' : { connecting: '后台连接中', live: '后台推送超时', reconnecting: '后台重连中', offline: '后台离线' }[coreConnection.value])
const deviceLabel = computed(() => ({ unknown: '设备状态未知', stopped: '设备未监听', waiting: '等待设备', connected: '设备已连接', disconnected: '设备已断开', error: '设备连接异常' }[deviceStatus.value]))
const deviceTone = computed(() => deviceStatus.value === 'connected' ? 'ok' : ['disconnected', 'error'].includes(deviceStatus.value) ? 'warn' : 'muted')
const estimationReady = computed(() => auv.value ? !!attitude.value : estimateReady(telemetry.value.ugekf))
const battery = computed(() => batterySummary(telemetry.value.ugbat))
const manual = useManualControl(coreLive, gliderSession, control)
const remote = ref<InstanceType<typeof ManualControlPanel>>()
const remoteHeight = ref(0)
watch(remote, panel => { if (!panel) remoteHeight.value = 0 })
const deviceSession = computed(() => snapshot.value?.device_link.session_id ?? null)
// 只列出插入的手柄。内部槽位始终保持 XInput 的 0～3，显示名称从 1 起。
// 只剩一个手柄时也不能替换已选择的输入，必须由操作者选用。
const connectedGamepads = computed(() => (gamepad.value?.slots ?? []).filter(s => s.connected).map(s => s.index))
const gamepadConnected = computed(() => gamepad.value?.slots.some(s => s.index === manual.slot.value && s.fresh) ?? false)
const controllingSlot = computed(() => {
  const state = manual.state.value
  return state?.occupied && state.source === 'gamepad' ? state.slot : null
})
const left = useDock(true)
const mode = ref<'video' | 'map'>('video')
// 相机画面由浏览器直接向 Jetson 的 uStreamer 取，不经过地面站后台。只在看视频时取流。
const cameraBase = computed(() => {
  const host = snapshot.value?.device_link.peer?.split(':')[0]
  return auv.value && host && page.value === 'home' && mode.value === 'video' ? 'http://' + host + ':8811' : null
})
const camera = ref<string | null>(null)
// 每秒问一次相机是否在线。拔线或相机掉线就撤下画面，避免把最后一帧当成实时，恢复后自动重连。
watch(cameraBase, (base, _, onCleanup) => {
  camera.value = null
  if (!base) return
  const check = async () => {
    const online = await fetch(base + '/state', { signal: AbortSignal.timeout(900) })
      .then(async reply => (await reply.json()).result.source.online).catch(() => false)
    // 等回应时可能已经切走，不再写回。
    if (base === cameraBase.value) camera.value = online ? base + '/stream' : null
  }
  void check()
  const timer = window.setInterval(check, 1000)
  onCleanup(() => window.clearInterval(timer))
}, { immediate: true })
const navigation = computed(() => navigationSummary(telemetry.value))
const track = shallowRef(emptyTrack())
watch([deviceSession, () => navigation.value.position], ([session, position]) => {
  track.value = glider.value ? appendPosition(track.value, session, position) : emptyTrack()
}, { immediate: true })
const pitchAxis = computed(() => travelDisplay(telemetry.value.ugwrm, 'stroke_percent'))
const rollAxis = computed(() => travelDisplay(telemetry.value.ugwrm, 'roll_percent'))
// 一次性校准不借用接管连接。确认框保留当时的设备与操作版本，换设备或状态变化就作废。
const confirmDialog = ref<HTMLDialogElement>()
const confirmation = ref<{ session: string; revision: string } | null>(null)
const submitting = ref<'start' | 'cancel' | null>(null)
const calibrationIssue = ref<string | null>(null)
const receipt = shallowRef<{ previous: string; status: CalibrationStatus } | null>(null)
const calibration = computed(() => {
  const announced = control.value?.calibration
  if (!announced || announced.device_session_id !== deviceSession.value) return null
  // 响应可能比下一帧状态先到。期间立即锁住重复开始，并让取消入口可见。
  return receipt.value?.previous === announced.revision ? receipt.value.status : announced
})
const calibrationOnline = computed(() => !!gliderSession.value && coreLive.value && deviceStatus.value === 'connected'
  && control.value?.enabled && snapshot.value?.state.capabilities.worm_calibration === true && calibration.value?.enabled)
const canStart = computed(() => !!(calibrationOnline.value && calibration.value?.can_start && !submitting.value
  && !manual.connecting.value && !manual.owned.value && telemetry.value.ugctl?.fresh && telemetry.value.ugwrm?.fresh))
const canCancel = computed(() => !!(calibrationOnline.value && calibration.value?.can_cancel && !submitting.value))
const calibrating = computed(() => !!calibration.value?.busy || !!submitting.value)
// 只有开始请求可能和上次终态混淆。取消等待期间仍要看得到艇端的实时阶段。
const awaitingStart = computed(() => submitting.value === 'start' || (!submitting.value &&
  (calibration.value?.phase === 'pending' || calibration.value?.phase === 'unconfirmed')))
const calibrationText = computed(() => {
  const c = calibration.value
  if (submitting.value) return submitting.value === 'start' ? '正在发送校准指令' : '正在发送取消指令'
  if (!coreLive.value || deviceStatus.value !== 'connected') return '等待设备连接'
  if (c?.busy && (!c.fresh || !telemetry.value.ugwrm?.fresh)) return '遥测超时，校准状态未知'
  // pending 只确认了地面站写出。看到艇端运行回报后才显示“校准中”。
  if (c?.phase === 'pending') return '指令已下发，等待状态更新'
  if (c?.phase === 'cancelling') return '取消指令已下发，等待状态更新'
  if (c?.phase === 'unconfirmed') return '校准启动未确认'
  if (c?.phase === 'cancel_unconfirmed')
    return c.fresh && telemetry.value.ugwrm?.fresh && telemetry.value.ugwrm.data.calib_state === 1
      ? '取消未确认，双轴仍在校准' : '取消未确认，核对艇端状态'
  if (c?.phase === 'running') return '双轴校准中'
  return ''
})
const calibrationHint = computed(() => {
  if (calibrationIssue.value) return calibrationIssue.value
  if (submitting.value) return calibrationText.value
  if (calibration.value?.phase === 'running' && calibration.value.fresh && coreLive.value && telemetry.value.ugwrm?.fresh) {
    if (!control.value?.enabled)
      return '只读模式无法取消，断网不会停止校准\n先退出后台，再用 URGC-Control.cmd 启动\n重连后若仍在校准，点「取消校准」'
    return '断网或关闭网页不会停止校准'
  }
  if (calibrationText.value) return calibrationText.value
  if (!control.value?.enabled) return '只读模式\n先退出后台，再用 URGC-Control.cmd 启动'
  if (!calibrationOnline.value) return '当前后台不支持双轴校准'
  if (manual.connecting.value || manual.owned.value) return '退出接管后可校准'
  if (control.value.occupied) return '其他窗口正在接管'
  const reason = calibration.value?.reason
  if (reason === '校准保持中，请回中后重新接管') return '校准保持中\n回中后重新接管'
  if (reason === '请先关闭 PID 并确认已解除使能') return '关闭 PID 并解除使能后可校准'
  return reason || (canStart.value ? '' : '等待新的控制和双轴遥测')
})
const calibrationAlert = computed(() => {
  if (calibrationIssue.value) return calibrationIssue.value
  const c = calibration.value
  if (c?.busy && (!coreLive.value || !c.fresh || !telemetry.value.ugwrm?.fresh))
    return '校准状态未知，断网不会停止校准\n取消指令晚到可能使横滚参考失效'
  if (c?.phase === 'unconfirmed' || c?.phase === 'cancel_unconfirmed') return calibrationText.value
  if (c?.request_id && c.phase === 'reported' && c.fresh && telemetry.value.ugwrm?.fresh) {
    const row = telemetry.value.ugwrm.data
    if (row.calib_state === 3) return '校准失败，见「双轴」故障原因'
    if (row.calib_state === 4 && row.roll_valid === 0 && row.roll_home_state === 6 && row.home_state === 3)
      return '校准已取消，横滚参考失效'
  }
  return null
})
let pendingSocket: WebSocket | null = null
let requestTimer: number | undefined
function dismissConfirmation() {
  confirmation.value = null
  confirmDialog.value?.close()
}
function askCalibration() {
  if (!canStart.value || !deviceSession.value || !calibration.value) return
  confirmation.value = { session: deviceSession.value, revision: calibration.value.revision }
  confirmDialog.value?.showModal()
}
function sendCalibration(action: 'start' | 'cancel') {
  const intent = action === 'start' ? confirmation.value : calibration.value && deviceSession.value
    ? { session: deviceSession.value, revision: calibration.value.revision } : null
  dismissConfirmation()
  if (!intent || pendingSocket || !(action === 'start' ? canStart.value : canCancel.value)) return
  const request = crypto.randomUUID().replaceAll('-', '')
  const ws = new WebSocket((location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/api/v1/ws/control')
  pendingSocket = ws
  calibrationIssue.value = null
  submitting.value = action
  let sent = false
  function finish(message?: string) {
    if (pendingSocket !== ws) return
    window.clearTimeout(requestTimer)
    pendingSocket = null
    submitting.value = null
    calibrationIssue.value = message || null
    ws.close()
  }
  const interrupted = () => finish(sent ? '未收到回执，核对艇端状态' : '控制连接失败，指令未发送')
  requestTimer = window.setTimeout(interrupted, 1800)
  ws.addEventListener('error', interrupted)
  ws.addEventListener('close', interrupted)
  ws.addEventListener('message', event => {
    if (pendingSocket !== ws) return
    try {
      const envelope = JSON.parse(String(event.data))
      if (envelope.type === 'control.state') return
      const c = parseControl(envelope.data)?.calibration
      if (!sent && envelope.type === 'control.hello') {
        // 开始前必须仍在本页。操作者已点下的取消不因切窗而撤销，仍须匹配设备、版本和取消资格。
        if (!c?.enabled || !calibrationOnline.value || (action === 'start' && (document.hidden || !document.hasFocus()))
            || deviceSession.value !== intent.session || c.device_session_id !== intent.session
            || c.revision !== intent.revision || !(action === 'start' ? c.can_start : c.can_cancel)) {
          finish('校准条件已变化，未发送请求')
          return
        }
        ws.send(JSON.stringify({ op: 'calibration', action, seq: 1, device_session_id: intent.session,
          revision: intent.revision, request_id: request, ...(action === 'start' ? { confirmed: true } : {}) }))
        sent = true
      } else if (sent && envelope.type === 'calibration.result' && envelope.request_id === request) {
        if (typeof envelope.error === 'string' && envelope.error) { finish(envelope.error); return }
        if (!c || c.device_session_id !== intent.session || c.request_id !== request) { interrupted(); return }
        receipt.value = { previous: intent.revision, status: c }
        finish()
      } else interrupted()
    } catch { interrupted() }
  })
}
watch([deviceSession, () => control.value?.calibration?.revision, canStart, calibrating], ([session, revision], old) => {
  if (confirmation.value && (!canStart.value || confirmation.value.session !== session ||
      confirmation.value.revision !== revision)) dismissConfirmation()
  if (receipt.value && receipt.value.previous !== revision) receipt.value = null
  if (session !== old[0]) {
    if (old[0] && old[3])
      calibrationIssue.value = '设备连接已变化，上次校准结果未知'
    else if (session && calibration.value?.fresh) calibrationIssue.value = null
  } else if (revision !== old[1] && calibration.value?.fresh) calibrationIssue.value = null
})
onMounted(() => window.addEventListener('blur', dismissConfirmation))
onUnmounted(() => {
  window.removeEventListener('blur', dismissConfirmation)
  window.clearTimeout(requestTimer)
  pendingSocket?.close()
  pendingSocket = null
})
const allNotices = ref(false)
const { active: notices, visible: visibleNotices, dismiss, restore } = useNotices(computed(() => ({
  session: deviceSession.value, coreLive: coreLive.value, error: errorMessage.value,
  device: lastAuv.value?.confirmed && deviceStatus.value === 'disconnected' ? 'stopped' : deviceStatus.value,
  telemetry: telemetry.value, controlIssue: manual.issue.value && !glider.value
    ? 'Glider · ' + manual.issue.value : manual.issue.value, controlEvent: manual.issueId.value,
  gamepadLost: manual.issueSlot.value !== null && !gamepad.value?.slots.some(s => s.index === manual.issueSlot.value && s.fresh),
  recording: control.value?.recording_error ?? null,
  calibration: calibrationAlert.value,
})), now)
watch(() => notices.value.length, count => { if (!count) allNotices.value = false })
function showNotices() {
  if (notices.value.length > visibleNotices.value.length) {
    restore()
    allNotices.value = notices.value.length > 3
  } else {
    allNotices.value = !allNotices.value
  }
}
function showRemote() {
  // 预览页只打开手柄面板。控制手柄由操作者在遥控面板明确选定。
  if (!manual.owned.value && !manual.connecting.value) manual.source.value = 'gamepad'
  remote.value?.setCollapsed(false)
}
function changeView(next: Page) {
  if (next !== page.value) remote.value?.finish()
  page.value = next
  left.closeTemporary()
}
function setViewMode(next: 'video' | 'map') {
  if (mode.value !== next) remote.value?.finish()
  mode.value = next
}
const links = computed(() => linkSummary())
function linkSummary() {
  const link = snapshot.value?.device_link
  const start = Date.parse(link?.connected_at ?? '')
  const last = Date.parse(link?.last_rx_at ?? '')
  const live = deviceStatus.value === 'connected'
  const elapsed = live && Number.isFinite(start) ? Math.max(0, Math.floor((Date.now() - start) / 1000)) : null
  const duration = elapsed === null ? '—' : [Math.floor(elapsed / 3600), Math.floor(elapsed / 60) % 60, elapsed % 60]
    .map(n => String(n).padStart(2, '0')).join(':')
  return { transport: link?.transport, duration, last: live && last >= start ? timeLabel(link?.last_rx_at) : '—',
    streaming: live && (!!auvEcho.value.frame || Object.values(samples.value).some(s => s.session_id === link?.session_id && s.fresh)) }
}
const icons: Record<Page, string> = {
  home: 'M3 10L12 3L21 10 M5 9V21H10V15H14V21H19V9',
  gamepad: 'M8 6h8q3 0 4 4l1.5 7q-.7 4-4.5 1l-2.5-3H9.5L7 18q-3.5 3-4.5-1L4 10Q5 6 8 6zM6.5 10.7h4m-2-2v4M15 11h.2m2-2h.2',
  monitor: 'M2 12H7L10 4L14 20L17 12H22',
  diagnostic: 'M3 20H21M6 16V11M11 16V4M16 16V8M21 16V6',
  recording: 'M3 4V10H9M4 9A9 9 0 1 1 4.5 17M12 7V12L16 15',
}
const kpis = [{ key: 'depth', label: '深度', unit: 'm' }, { key: 'pitch_deg', label: '俯仰', unit: '°' }, { key: 'roll_deg', label: '横滚', unit: '°' }, { key: 'yaw_deg', label: '航向', unit: '°' }, { key: 'vD', label: '下向速度', unit: 'm/s' }]
const controls = [
  { label: '深度', target: 'target_depth', feedback: 'depth', error: 'depth_error', unit: 'm' },
  { label: '俯仰', target: 'pitch_sp_deg', feedback: 'pitch_deg', error: 'pitch_error_deg', unit: '°' },
  { label: '油囊位移', target: 'target_displacement_mm', feedback: 'displacement_mm', error: 'displacement_error_mm', unit: 'mm' },
]
const actuatorRows: { topic: Topic; keys: string[] }[] = [
  { topic: 'ugwrm', keys: ['stroke_percent', 'roll_percent'] }, { topic: 'ugwrm', keys: ['cmd_rpm', 'fb_rpm'] },
  { topic: 'ugwrm', keys: ['home_state', 'roll_home_state'] }, { topic: 'ugctl', keys: ['pump_enable', 'pump_direction'] },
  { topic: 'ugwrm', keys: ['calib_state', 'calib_hold'] },
  { topic: 'ugctl', keys: ['worm_rpm', 'thrust_pct'] },
]
const controlFields = ['mode', 'armed', 'output_valid', 'fault', 'core_fault', 'pid_valid']
function valueLabel(topic: Topic, key: string): string {
  return fieldIssue(telemetry.value[topic], topic, key) ? '—' : formatField(topic, key, telemetry.value[topic]?.data[key])
}
function timeLabel(value: string | null | undefined) {
  if (!value) return '—'
  return new Date(value).toLocaleTimeString('zh-CN', { hour12: false })
}
</script>
<template>
  <div class="app-shell" data-testid="workbench" :data-core-live="coreLive">
    <header class="topbar">
      <div class="brand">
        <img src="/Redbird.png?v=2" alt="Redbird" />
        <div title="UnderwaterRobotGroundControl"><h1>URGC</h1><span>UnderwaterRobotGroundControl</span></div>
        <button type="button" class="theme-toggle" data-testid="theme-toggle" @click="toggleTheme"
                :aria-label="theme === 'dark' ? '切换为日光浅灰' : '切换为紫黑'"
                :title="theme === 'dark' ? '切换为日光浅灰' : '切换为紫黑'">
          <svg viewBox="0 0 24 24" aria-hidden="true">
            <g v-if="theme === 'dark'">
              <circle cx="12" cy="12" r="4.2"/>
              <path d="M12 1.5V4m0 16v2.5M1.5 12H4m16 0h2.5M4.6 4.6l1.8 1.8m11.2 11.2 1.8 1.8M4.6 19.4l1.8-1.8M17.6 6.4l1.8-1.8"/>
            </g>
            <path v-else d="M20.9 14.1A9.3 9.3 0 0 1 9.9 3.1a9.2 9.2 0 1 0 11 11Z"/>
          </svg>
        </button>
        <VehicleGlyph :vehicle="vehicle" :connected="deviceStatus === 'connected'" />
      </div>
      <div class="topbar-status">
        <div v-if="calibrating" class="calibration-live" data-testid="calibration-live" role="status">
          <span>{{ calibrationText }}</span>
          <button v-if="canCancel" data-testid="cancel-anywhere" @click="sendCalibration('cancel')">取消校准</button>
        </div>
        <span class="status-label" :class="{ 'connected-text': coreLive, 'tone-warn': !coreLive && coreConnection !== 'connecting' }" data-testid="core-status">
          <i></i>{{ coreLabel }}
        </span>
        <span class="status-label" :class="{ 'connected-text': links.streaming, 'tone-warn': deviceTone === 'warn' }"
              data-testid="device-status" :data-status="deviceStatus" :title="snapshot?.device_link.peer ?? undefined">
          <svg v-if="links.transport === 'ethernet_tcp'" class="ethernet-icon" viewBox="0 0 24 24" role="img" aria-label="以太网">
            <path d="M12.5 5H23V21H9.5M12.5 8H20V16H18V18H14V16H11"/>
            <path d="M2 6V1.5H9V6M4.4 1.5V4M6.7 1.5V4M1 6H10V12L8 17H3L1 12ZM1 12H10M4 17V22.5H7V17M5.5 6V9"/>
          </svg>
          <svg v-else-if="links.transport === 'radio'" viewBox="0 0 20 20" aria-label="无线电"><path d="M10 9v9M7 18h6M7 5a4 4 0 0 0 0 7M13 5a4 4 0 0 1 0 7M4 2a9 9 0 0 0 0 13M16 2a9 9 0 0 1 0 13"/></svg>
          <i v-else></i>{{ deviceLabel }}
        </span>
        <span class="status-label" :class="{ 'tone-muted': !estimationReady }" data-testid="freshness-status" :data-ready="estimationReady">
          <i></i>{{ auv ? (attitude ? '姿态有效' : '暂无估计') : glider ? (estimationReady ? '估计就绪' : '估计未就绪') : '暂无估计' }}
        </span>
        <span class="status-label voltage" :class="'tone-' + battery.tone" data-testid="battery-status" :title="'电池 · ' + battery.label">
          <svg viewBox="0 0 22 20" aria-label="电池"><path d="M1 5H18V15H1ZM21 8V12M5 10H9M7 8V12M12 10H15"/></svg>{{ battery.voltage }}
        </span>
        <span v-if="auv && auvManual" class="auv-indicator" data-testid="auv-link" :class="{ 'tone-warn': auvManual.topbarWarn }">
          <svg viewBox="0 0 24 24" aria-hidden="true"><path :d="icons.gamepad" /></svg>
          {{ auvManual.topbarLabel }}
        </span>
        <ManualControlPanel v-else v-show="glider" ref="remote" :controller="manual" :core-live="coreLive" :device-session="gliderSession"
                            :now="now" :gamepad-connected="gamepadConnected" :connected-gamepads="connectedGamepads"
                            :calibrating="calibrating" @reserve="remoteHeight = $event" />
      </div>
    </header>
    <dialog v-if="glider" class="calibration-dialog" ref="confirmDialog" data-testid="confirm-dialog"
            aria-labelledby="calibration-title" @cancel.prevent="dismissConfirmation">
      <h2 id="calibration-title">开始双轴校准？</h2>
      <p class="calibration-subtitle" lang="en">Calibration Process</p>
      <p v-if="snapshot?.device_link.peer" class="calibration-peer">设备　{{ snapshot.device_link.peer }}</p>
      <p>俯仰轴和横滚轴将移动<br><strong>断网或关闭网页不会停止校准</strong></p>
      <p>中止时保持连接，点「取消校准」并核对艇端状态</p>
      <div>
        <button autofocus data-testid="calibration-back" @click="dismissConfirmation">返回</button>
        <button class="confirm-start" data-testid="confirm-start" :disabled="!canStart || !confirmation" @click="sendCalibration('start')">确认开始</button>
      </div>
    </dialog>
    <div class="workspace" :class="{ 'left-pinned': left.pinned, 'left-visible': left.visible }"
         :style="{ '--remote-height': (glider ? remoteHeight : 0) + 'px' }">
      <aside v-show="left.visible" id="task-nav" class="navigation" :data-pinned="left.pinned"
             @pointerenter="left.enter" @pointerleave="left.leave" @focusout="left.focusOut" @keydown.esc="left.closeTemporary">
        <div class="workspace-label" @dblclick="left.togglePinned">
          <span>工作台侧栏</span>
          <button class="rail-toggle" :aria-label="left.pinned ? '收起工作台侧栏' : '固定工作台侧栏'"
                  :title="left.pinned ? '收起工作台侧栏' : '固定工作台侧栏'" data-testid="left-pin" @dblclick.stop @click="$event.detail < 2 && left.togglePinned()">
            <svg viewBox="0 0 16 16"><path :d="left.pinned ? 'M10 3L5 8L10 13' : 'M6 3L11 8L6 13'"/></svg>
          </button>
        </div>
        <nav aria-label="任务视图">
          <button v-for="item in pages" :key="item.key" :class="{ active: page === item.key }"
                  :aria-current="page === item.key ? 'page' : undefined" @click="changeView(item.key)">
            <svg viewBox="0 0 24 24" aria-hidden="true"><path :d="icons[item.key]" /></svg>{{ item.label }}
          </button>
        </nav>
        <div class="nav-footer" :title="'后台版本 ' + (snapshot?.backend.version ?? '—')">
          <span>本次连接</span><strong data-testid="link-duration">{{ links.duration }}</strong>
          <span>最近遥测</span><strong data-testid="last-device-rx">{{ links.last }}</strong>
        </div>
      </aside>
      <button v-if="!left.visible" class="edge-toggle left-edge" aria-label="临时显示工作台侧栏"
              data-testid="left-open" aria-controls="task-nav" @click="left.openTemporary()" @keydown.enter.prevent="left.pin">
        <svg viewBox="0 0 16 16"><path d="M6 3L11 8L6 13"/></svg>
      </button>
      <main class="main-workspace" :class="{ 'home-workspace': page === 'home' }">
        <div class="workspace-heading">
          <h2>{{ pages.find(item => item.key === page)?.label }}</h2>
          <strong v-if="powerWarning" role="alert" class="tone-warn">{{ powerWarning }}</strong>
          <ViewModeSwitch v-if="page === 'home'" :mode="mode" @select="setViewMode" />
          <span v-if="page === 'home' && mode === 'video' && !camera" class="time-label">无视频信号</span>
          <span v-if="page !== 'home' && glider" class="time-label">更新 {{ timeLabel(lastEventAt) }}</span>
          <div v-if="auv && auvEcho.frame && !powerWarning" class="auv-summary" aria-label="地面站本帧已发">
            <span class="mono">已发 #{{ auvEcho.frame.sent_sequence }}</span>
            <span v-for="i in [1, 0, 3, 2]" :key="i" :class="{ moved: auvEcho.frame.axes[i] }">
              {{ axisNames[i].axis }} <b class="mono">{{ formatAxis(auvEcho.frame.axes[i]) }}</b>
            </span>
          </div>
        </div>
        <HomeView v-show="page === 'home'" :auv-echo="auv ? auvEcho : null" :auv-depth="auv ? auvDepth : null"
                  :auv-pressure="auv ? auvPressure : null" :auv-manual="auv ? auvManual : null" :pad-connection="padConnection"
                  :auv-sensors="auv ? auvSensors : []" :attitude="attitude" :glider="glider"
                  :last-auv="lastAuv" :telemetry="telemetry" :core-live="coreLive" :device-status="deviceStatus"
                  :gamepad="gamepad" :gamepad-issue="gamepadIssue" :gamepad-slot="controllingSlot ?? selectedGamepadSlot"
                  :slot-in-control="controllingSlot !== null" :connected-gamepads="connectedGamepads"
                  :mode="mode" :camera="camera" :navigation="navigation" :track="track" :active-page="page === 'home'"
                  :can-start="canStart" :can-cancel="canCancel" :calibrating="calibrating" :calibration-hint="calibrationHint"
                  :awaiting-result="awaitingStart"
                  :confirming="!!confirmation" @ask-calibration="askCalibration" @cancel-calibration="sendCalibration('cancel')"
                  @navigate="changeView" @finish-input="remote?.finish()" />
        <GamepadView v-if="page === 'gamepad' && (glider || auv || padConnection?.power)" :auv-echo="auv || padConnection?.power ? auvEcho : null" :auv-manual="auv ? auvManual : null" @diagnose="changeView('diagnostic')"
                     :pad-connection="padConnection"
                     :gamepad="gamepad" :issue="gamepadIssue" :selected-slot="selectedGamepadSlot"
                     :connected-gamepads="connectedGamepads" :controlling-slot="controllingSlot"
                     @select-slot="selectedGamepadSlot = $event" @control="showRemote" />
        <div v-if="glider" v-show="page === 'monitor'" class="monitor-grid">
          <section class="panel measurements-panel">
            <header class="panel-heading"><h2>姿态与深度</h2><span class="panel-meta">估计器 <DataValue :sample="telemetry.ugekf" topic="ugekf" field="status" /></span></header>
            <div class="kpi-strip"><div v-for="item in kpis" :key="item.key" class="kpi" :data-testid="'metric-' + item.key"><span>{{ item.label }}</span><strong><DataValue :sample="telemetry.ugekf" topic="ugekf" :field="item.key" /><small>{{ item.unit }}</small></strong></div></div>
            <div class="section-caption"><span>PID 目标与反馈</span><span>UGCTL</span></div>
            <div class="panel-scroll"><table class="data-table comparison-table"><thead><tr><th>量</th><th class="numeric">目标</th><th class="numeric">反馈</th><th class="numeric">误差</th><th>单位</th></tr></thead><tbody><tr v-for="item in controls" :key="item.label"><td>{{ item.label }}</td><td class="numeric"><DataValue :sample="telemetry.ugctl" topic="ugctl" :field="item.target" /></td><td class="numeric"><DataValue :sample="telemetry.ugctl" topic="ugctl" :field="item.feedback" /></td><td class="numeric"><DataValue :sample="telemetry.ugctl" topic="ugctl" :field="item.error" /></td><td class="subtle">{{ item.unit }}</td></tr></tbody></table></div>
          </section>
          <section class="panel actuator-panel">
            <header class="panel-heading"><h2>双轴与浮力系统</h2>
              <span v-if="awaitingStart" class="panel-meta tone-warn">校准阶段和状态为上次回报</span>
              <span v-else class="panel-meta">俯仰轴参考 <DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="ref_kind" /></span>
            </header>
            <div class="panel-scroll"><table class="data-table paired-table"><tbody><tr v-for="(row, index) in actuatorRows" :key="index"><template v-for="key in row.keys" :key="key"><th>{{ definition(row.topic, key).label }}<small v-if="definition(row.topic, key).unit"> {{ definition(row.topic, key).unit }}</small></th><td class="numeric"><DataValue :sample="telemetry[row.topic]" :topic="row.topic" :field="key" /></td></template></tr></tbody></table>
            <div v-for="item in [{ axis: pitchAxis, key: 'pitch' }, { axis: rollAxis, key: 'roll' }]" :key="item.key"
                 class="worm-track" :class="{ 'tone-bad': !!item.axis.alarm }" :data-testid="item.key + '-track'">
              <span>{{ item.key === 'pitch' ? '前端' : '零端' }} 0%</span>
              <div><i v-if="item.axis.pointer !== null" :style="{ left: item.axis.pointer + '%' }"></i>
                <span v-if="item.axis.outside" class="outside-text">{{ item.axis.label }}%（{{ item.axis.alarm ?? '刻度外' }}）</span>
              </div>
              <span>{{ item.key === 'pitch' ? '后端' : '满端' }} 100%</span>
            </div>
            </div>
          </section>
          <TrendPanel :estimate="telemetry.ugekf" :control="telemetry.ugctl" :now="now" :active="!!telemetry.ugekf?.fresh" />
          <section class="panel control-panel"><header class="panel-heading"><h2>PID 状态</h2><span class="panel-meta">UGCTL</span></header><div class="panel-scroll"><dl class="compact-details"><div v-for="key in controlFields" :key="key"><dt>{{ definition('ugctl', key).label }}</dt><dd><DataValue :sample="telemetry.ugctl" topic="ugctl" :field="key" /></dd></div></dl></div></section>
          <section class="panel link-panel"><header class="panel-heading"><h2 :title="snapshot?.device_link.peer ?? '未连接'">链路与数据流</h2><span class="panel-meta">相位 {{ valueLabel('ugctl', 'phase') }} · 接收 {{ timeLabel(snapshot?.device_link.last_rx_at) }}</span></header><div class="panel-scroll"><table class="data-table"><thead><tr><th>数据流</th><th>接收状态</th><th class="numeric">距更新</th><th>字段质量</th></tr></thead><tbody><tr v-for="topic in topics" :key="topic.key"><td>{{ topic.label }}</td><td :class="telemetry[topic.key]?.fresh ? 'tone-ok' : !coreLive || !telemetry[topic.key] ? 'tone-muted' : 'tone-warn'">{{ !coreLive ? '后台离线' : !telemetry[topic.key] ? '未收到' : telemetry[topic.key].fresh ? '正常' : '过期' }}</td><td class="numeric mono">{{ telemetry[topic.key] ? telemetry[topic.key].age_ms + ' ms' : '—' }}</td><td>{{ !telemetry[topic.key] ? '—' : telemetry[topic.key].quality?.status === 'invalid' ? '部分不可用' : telemetry[topic.key].quality?.status === 'valid' ? '有效' : '待判定' }}</td></tr></tbody></table></div></section>
          <section class="panel event-panel"><header class="panel-heading"><h2>连接事件</h2><span class="panel-meta">当前浏览器 · 最近 {{ events.length }} 条</span></header><ol class="panel-scroll event-list"><li v-for="event in events" :key="event.id"><time>{{ event.time }}</time><span :class="'tone-' + event.tone">{{ event.text }}</span></li></ol></section>
        </div>
        <DiagnosticView v-if="!auv && page === 'diagnostic'" v-show="glider" :telemetry="telemetry" :snapshot="snapshot" :core-live="coreLive" />
        <section v-if="!glider && !auv && page !== 'home' && page !== 'recording' && !(page === 'gamepad' && padConnection?.power)" class="panel">
          <header class="panel-heading"><h2>{{ idleReason }}</h2><span class="panel-meta">连接事件</span></header>
          <dl class="compact-details">
            <div><dt>对端</dt><dd>{{ snapshot?.device_link.peer ?? '—' }}</dd></div>
            <div><dt>设备会话</dt><dd>{{ deviceSession ?? '—' }}</dd></div>
          </dl>
          <ol class="panel-scroll event-list"><li v-for="event in events" :key="event.id">
            <time>{{ event.time }}</time><span :class="'tone-' + event.tone">{{ event.text }}</span>
          </li></ol>
        </section>
        <div v-if="auv && (page === 'monitor' || page === 'diagnostic')" class="auv-monitor">
          <section class="panel">
            <header class="panel-heading">
              <h2>{{ page === 'monitor' ? '操纵与推进器' : '收发核对' }}</h2>
              <span class="panel-meta" :class="{ 'tone-warn': auvManual?.canActuate }">{{ auvManual?.modeDetail ?? '仅回显（无推进器输出）' }}</span>
            </header>
            <div class="panel-scroll">
              <table class="data-table">
                <thead><tr><th>通道</th><th>操纵</th><th class="numeric">地面站已发</th></tr></thead>
                <tbody><tr v-for="(a, i) in axisNames" :key="a.key"><th>{{ a.key }}　{{ a.stick }}</th><td>{{ a.axis }}</td>
                  <td class="numeric mono">{{ formatAxis(auvEcho.frame?.axes[i] ?? null) }}</td></tr></tbody>
                <thead><tr><th>桨号</th><th>安装位置</th><th class="numeric">艇端回显</th></tr></thead>
                <tbody><tr v-for="i in 8" :key="i"><th>T{{ i }}　{{ i < 5 ? '水平桨' : '垂直桨' }}</th>
                  <td>{{ ['前右', '前左', '后右', '后左'][(i - 1) % 4] }}</td>
                  <td class="numeric mono">{{ formatAxis(auvEcho.frame?.thrusters[i - 1] ?? null) }}</td></tr></tbody>
              </table>
            </div>
          </section>
          <section class="panel">
            <header class="panel-heading"><h2>AUV2 · {{ page === 'monitor' ? '运行状态' : '会话与帧序号' }}</h2>
              <button class="details-link" @click="changeView('gamepad')">手柄输入 ↗</button>
            </header>
            <dl class="compact-details panel-scroll">
              <div><dt>操纵模式</dt><dd :class="{ 'tone-warn': auvManual?.canActuate }">{{ auvManual?.modeLabel ?? '仅回显' }}</dd></div>
              <div v-if="auvManual && auvManual.phase !== 'legacy' && !auvEcho.frame && auvManual.statusLabel !== auvEcho.label">
                <dt>操纵 / 握手</dt><dd :class="{ 'tone-warn': auvManual.statusWarn }">{{ auvManual.statusLabel }}</dd>
              </div>
              <div v-if="auvManual && auvManual.phase !== 'legacy'"><dt>本机手柄</dt><dd :class="{ 'tone-warn': auvManual.statusWarn && !auvEcho.frame }">{{ auvManual.localPadLabel }}</dd></div>
              <div><dt>回显状态</dt><dd :class="{ 'tone-warn': auvEcho.status === 'unknown' || auvEcho.status === 'lost' }">{{ auvEcho.label }}</dd></div>
              <div><dt>输入来源</dt><dd>{{ auvManual?.sourceLabel ?? (auvEcho.frame ? (auvEcho.frame.source === 'sim' ? '模拟输入' : '手柄') : '—') }}</dd></div>
              <div><dt>已发序号</dt><dd>{{ auvEcho.frame?.sent_sequence ?? '—' }}</dd></div>
              <div><dt>回显序号</dt><dd>{{ auvEcho.frame?.sequence ?? '—' }}</dd></div>
              <div><dt>回显年龄</dt><dd>{{ auvEcho.frame ? auvEcho.frame.age_ms + ' ms' : '—' }}</dd></div>
              <template v-if="page === 'diagnostic'">
                <div><dt>设备会话</dt><dd>{{ vehicle?.session_id }}</dd></div>
                <div><dt>操纵连接</dt><dd>{{ vehicle?.control_session_id ?? '—' }}</dd></div>
                <div><dt>动作 / 回显</dt><dd>{{ auvEcho.frame ? auvEcho.frame.action + ' / ' + auvEcho.frame.state : '—' }}</dd></div>
                <div v-if="auvEcho.frame?.output_enabled !== undefined">
                  <dt>执行门控</dt>
                  <dd :class="{ 'tone-warn': auvEcho.frame.output_enabled }">{{ (auvEcho.frame.output_enabled ? '已使能' : '未使能') + (auvEcho.frame.output_reason ? ' · ' + auvEcho.frame.output_reason : '') }}</dd>
                </div>
                <template v-if="auvManual?.manual">
                  <div><dt>后台通道</dt><dd>{{ (auvManual.manual.mode ?? '—') + ' / ' + (auvManual.manual.transport ?? '—') }}</dd></div>
                  <div v-if="auvManual.manual.restartRequired"><dt>重新连接</dt><dd class="tone-warn">{{ padConnection?.power ? '等待自动回显' : padConnection ? '前往手柄输入页连接' : '需要重启后台' }}</dd></div>
                  <div v-if="auvManual.manual.endReason || auvManual.manual.error">
                    <dt>结束 / 提示</dt><dd class="tone-warn">{{ auvManual.manual.endReason ?? auvManual.manual.error }}</dd>
                  </div>
                </template>
                <div v-for="item in auvDiagnosticTopics" :key="item.name">
                  <dt>{{ item.name }}</dt><dd :class="{ 'tone-warn': item.warn }">{{ item.value }}</dd>
                </div>
              </template>
              <template v-else>
                <div><dt>深度</dt><dd>{{ auvDepth && auvDepth.depth !== null ? formatAuvNumber(auvDepth.depth, 2) + ' m' : '—' }}</dd></div>
                <div><dt>下向速度</dt><dd>{{ auvDepth && auvDepth.verticalSpeed !== null ? formatAuvNumber(auvDepth.verticalSpeed, 2) + ' m/s' : '—' }}</dd></div>
                <div><dt>外部水压</dt><dd>{{ auvPressure ? formatAuvNumber(auvPressure.pressureKpa, 2) + ' kPa' : '—' }}</dd></div>
                <div><dt>俯仰角</dt><dd>{{ attitude ? formatAuvNumber(attitude.pitch, 2) + '°' : '—' }}</dd></div>
                <div><dt>横滚角</dt><dd>{{ attitude ? formatAuvNumber(attitude.roll, 2) + '°' : '—' }}</dd></div>
              </template>
            </dl>
          </section>
          <section class="panel">
            <header class="panel-heading"><h2>连接事件</h2><span class="panel-meta">当前浏览器 · 最近 {{ events.length }} 条</span></header>
            <ol class="panel-scroll event-list"><li v-for="event in events" :key="event.id">
              <time>{{ event.time }}</time><span :class="'tone-' + event.tone">{{ event.text }}</span>
            </li></ol>
          </section>
        </div>
        <RecordingView v-if="page === 'recording'" :core-live="coreLive" />
      </main>
      <section v-if="notices.length" aria-label="现场提醒" class="notices" :class="{ 'over-home': page === 'home', 'is-expanded': allNotices }">
        <div v-for="item in (allNotices ? visibleNotices : visibleNotices.slice(0, 3))" :key="item.key" class="notice-bar" :class="{ 'notice-warning': item.important, 'notice-alarm': item.alarm }"
             :role="item.important ? 'alert' : 'status'" data-testid="station-notice">
          <span>{{ lastAuv && item.key.endsWith('/link') ? idleReason : item.text }}</span>
          <button v-if="item.important" class="notice-link" @click="changeView('diagnostic')">诊断 ↗</button>
          <button class="notice-close" aria-label="收起这条提醒" @click="dismiss(item.key)">×</button>
        </div>
        <button v-if="notices.length > visibleNotices.length || visibleNotices.length > 3" class="notice-restore"
                :class="{ 'notice-alarm': notices.some(n => n.alarm) }"
                @click="showNotices">{{ allNotices && notices.length === visibleNotices.length ? '收起列表' : '查看提醒（' + notices.length + '）' }}</button>
      </section>
    </div>
  </div>
</template>
