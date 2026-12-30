<script setup lang="ts">
import { computed, ref, watch } from 'vue'
import type { DeviceLinkStatus, GamepadPreview, TelemetrySample } from '../types'
import AuvThrusters from './AuvThrusters.vue'
import AuvConnectButton from './AuvConnectButton.vue'
import AuvLimit from './AuvLimit.vue'
import type { PadConnection } from '../composables/useStationState'
import {
  describeInput,
  formatAuvNumber,
  type AuvAttitude,
  type AuvDepth,
  type AuvEcho,
  type AuvManualSummary,
  type AuvPressure,
} from '../domain/vehicle'
import { gamepadStatusLabel } from '../domain/gamepad'
import { numeric, travelDisplay } from '../domain/fields'
import DataValue from './DataValue.vue'
import NavigationStatus from './NavigationStatus.vue'
import RdssStatus from './RdssStatus.vue'
import { batterySummary, type NavigationSummary } from '../domain/monitoring'
import { useDock } from '../composables/useDock'
import RelativeTrack from './RelativeTrack.vue'
import type { Track } from '../domain/track'

const props = defineProps<{
  telemetry: Record<string, TelemetrySample>
  auvEcho: AuvEcho | null
  auvDepth?: AuvDepth | null
  auvPressure?: AuvPressure | null
  auvManual?: AuvManualSummary | null
  padConnection: PadConnection | null
  auvSensors?: readonly { name: string; value: string; tone: 'ok' | 'warn' | 'muted' }[]
  lastAuv: { label: string; sequence: string; confirmed: boolean } | null
  attitude: AuvAttitude
  glider: boolean
  coreLive: boolean
  deviceStatus: DeviceLinkStatus | 'unknown'
  gamepad: GamepadPreview | null
  gamepadIssue: string | null
  gamepadSlot: number
  slotInControl: boolean
  connectedGamepads: number[]
  mode: 'video' | 'map'
  camera: string | null
  track: Track
  navigation: NavigationSummary
  activePage: boolean
  canStart: boolean
  canCancel: boolean
  calibrating: boolean
  confirming: boolean
  awaitingResult: boolean
  calibrationHint: string
}>()
const emit = defineEmits<{ navigate: [page: 'monitor' | 'diagnostic' | 'gamepad']; finishInput: []
  askCalibration: []; cancelCalibration: [] }>()
const right = useDock(true)
watch(() => props.activePage, active => { if (!active) right.closeTemporary() })
const position = computed(() => props.navigation.position)
const referenceLost = computed(() => {
  const sample = props.telemetry.ugwrm
  return sample?.fresh && sample.data.calib_state === 4 && sample.data.roll_valid === 0 &&
    sample.data.home_state === 3 && sample.data.roll_home_state === 6
})
const axes = computed(() => ({
  stroke_percent: travelDisplay(props.telemetry.ugwrm, 'stroke_percent'),
  roll_percent: travelDisplay(props.telemetry.ugwrm, 'roll_percent'),
}))
const inputSlot = computed(() => props.gamepad?.slots.find(item => item.index === props.gamepadSlot))
const previewMissing = computed(() => !props.slotInControl && props.connectedGamepads.length > 0
  && !props.connectedGamepads.includes(props.gamepadSlot))
const auvTabs = [
  { key: 'overview', label: '状态' }, { key: 'thrusters', label: '推进器' },
  { key: 'navigation', label: '定位' }, { key: 'sensors', label: '传感器' },
] as const
// 分别记住两艇的侧栏选择，保持原有侧栏固定、悬停和切页行为。
const auvTab = ref<typeof auvTabs[number]['key']>('thrusters')
const intent = computed(() => props.auvEcho && describeInput(props.auvEcho))
const auvMetrics = computed(() => [
  ['深度', formatAuvNumber(props.auvDepth?.depth, 2), 'm'],
  ['俯仰角', formatAuvNumber(props.attitude?.pitch, 2), '°'],
  ['横滚角', formatAuvNumber(props.attitude?.roll, 2), '°'],
  ['相对位置', '北 —　东 —', 'm'],
  ['下向速度', formatAuvNumber(props.auvDepth?.verticalSpeed, 2), 'm/s'],
  ['对底速度', '—', 'm/s'],
  ['离底高度', '—', 'm'],
  ['外部水压', formatAuvNumber(props.auvPressure?.pressureKpa, 2), 'kPa'],
])
const auvSensorRows = computed(() => props.auvSensors?.length ? props.auvSensors : [
  { name: '惯性测量单元', value: '未收到数据', tone: 'muted' as const },
  { name: '外部水压', value: '未收到数据', tone: 'muted' as const },
  { name: '深度估计', value: '未收到数据', tone: 'muted' as const },
  { name: 'DVL', value: '未收到数据', tone: 'muted' as const },
  { name: 'GPS', value: '未收到数据', tone: 'muted' as const },
])
const selected = ref<'overview' | 'calibration' | 'navigation' | 'rdss'>('overview')
watch(selected, () => emit('finishInput'))
const battery = computed(() => batterySummary(props.telemetry.ugbat))
const roll = computed(() => props.auvEcho ? props.attitude?.roll ?? null : numeric(props.telemetry.ugekf, 'ugekf', 'roll_deg'))
const pitch = computed(() => props.auvEcho ? props.attitude?.pitch ?? null : numeric(props.telemetry.ugekf, 'ugekf', 'pitch_deg'))
const yaw = computed(() => props.auvEcho ? props.attitude?.yaw ?? null : numeric(props.telemetry.ugekf, 'ugekf', 'yaw_deg'))
const poseValid = computed(() => props.coreLive && props.deviceStatus === 'connected' && roll.value !== null && pitch.value !== null)
const headingValid = computed(() => poseValid.value && yaw.value !== null)
const heading = computed(() => yaw.value === null ? null : ((yaw.value % 360) + 360) % 360)
const homingActive = computed(() => {
  const sample = props.telemetry.ugwrm
  if (sample?.data.schema === 3) return numeric(sample, 'ugwrm', 'calib_state') === 1
  const pitchState = numeric(sample, 'ugwrm', 'home_state')
  return pitchState === 1 || pitchState === 2
})
const horizonTransform = computed(() => 'rotate(' + -(roll.value ?? 0) + ' 300 160) translate(0 ' + (pitch.value ?? 0) * 4 + ')')
const attitudeTicks = [-30, -20, -10, 0, 10, 20, 30]
const metrics = [
  { topic: 'ugekf' as const, key: 'depth', label: '深度', unit: 'm' },
  { topic: 'ugekf' as const, key: 'pitch_deg', label: '俯仰角', unit: '°' },
  { topic: 'ugekf' as const, key: 'roll_deg', label: '横滚角', unit: '°' },
  { topic: 'ugekf' as const, key: 'position', label: 'EKF 北 / 东', unit: 'm' },
  { topic: 'ugekf' as const, key: 'vD', label: '下向速度', unit: 'm/s' },
  { topic: 'ugwrm' as const, key: 'stroke_percent', label: '俯仰轴位置', unit: '%' },
  { topic: 'ugwrm' as const, key: 'roll_percent', label: '横滚轴（估算）', unit: '%' },
  { topic: 'ugctl' as const, key: 'displacement_mm', label: '油囊位移', unit: 'mm' },
]
// 仪表图形随容器缩放；读数和空态使用 HTML，保持固定可读字号。
</script>

<template>
  <section class="home-view" data-testid="home-view">
    <div class="home-stage" :class="{ 'right-pinned': right.pinned, 'right-open': right.visible, 'map-mode': mode === 'map' }">
      <section class="situation-view" aria-label="机器人态势仪表">
        <RelativeTrack v-if="mode === 'map' && activePage" :track="track" />
        <!-- 撤下画面时只清 src。直接删掉元素，浏览器还会继续取流。 -->
        <img v-show="camera" :src="camera ?? undefined" class="camera" alt="相机画面" data-testid="camera" />
        <div class="instrument-layout" :class="{ 'over-camera': camera }">
          <div class="attitude" data-testid="home-attitude" :data-valid="poseValid">

            <div class="attitude-drawing">
              <svg viewBox="0 0 600 320" role="img" aria-label="横滚俯仰仪表">
                <defs><clipPath id="sxgc-home-attitude-clip"><rect x="35" y="20" width="530" height="280" /></clipPath></defs>
                <g class="instrument-frame"><path d="M70 60V32H102 M498 32H530V60 M70 260V288H102 M498 288H530V260" /><path d="M300 22V33 M300 288V299" /></g>
                <g v-if="poseValid" clip-path="url(#sxgc-home-attitude-clip)">
                  <g :transform="horizonTransform" class="pitch-ladder">
                    <g v-for="angle in attitudeTicks" :key="angle" :transform="'translate(0 ' + -angle * 4 + ')'">
                      <path :d="angle === 0 ? 'M70 160H264 M336 160H530' : 'M218 160H274 M326 160H382'" :class="{ horizon: angle === 0 }" :stroke-dasharray="angle < 0 ? '5 5' : undefined" />
                      <template v-if="angle !== 0 && mode === 'video'">
                        <text x="206" y="166" text-anchor="end">{{ angle }}</text>
                        <text x="394" y="166">{{ angle }}</text>
                      </template>
                    </g>
                  </g>
                  <path class="vehicle-reticle" d="M232 160H275L287 172 M368 160H325L313 172 M300 147V173" />
                  <circle class="vehicle-center" cx="300" cy="160" r="4" />
                </g>
                <path v-else class="instrument-empty" d="M262 160H338 M300 135V185" />
              </svg>
              <p v-if="!poseValid" class="attitude-empty">未收到有效估计</p>
            </div>
            <dl class="instrument-readouts" data-testid="home-attitude-readout">
              <div><dt>横滚</dt><dd :class="{ unavailable: !poseValid }">{{ poseValid ? roll?.toFixed(1) + '°' : '—' }}</dd></div>
              <div><dt>俯仰</dt><dd :class="{ unavailable: !poseValid }">{{ poseValid ? pitch?.toFixed(1) + '°' : '—' }}</dd></div>
            </dl>
          </div>
          <div class="heading-instrument">

            <div class="compass-drawing">
              <span class="compass-direction north">N</span><span class="compass-direction east">E</span><span class="compass-direction south">S</span><span class="compass-direction west">W</span>
              <svg viewBox="0 0 200 200" role="img" aria-label="估计航向罗盘">
                <circle cx="100" cy="100" r="76" class="compass-ring" /><circle cx="100" cy="100" r="57" class="compass-inner" />
                <path v-for="i in 36" :key="i" class="compass-ticks" :transform="'rotate(' + 10*i + ' 100 100)'"
                      :d="i%9===0 ? 'M100 24V40' : i%3===0 ? 'M100 24V35' : 'M100 24V29'"/>
                <g v-if="headingValid" :transform="'rotate(' + heading + ' 100 100)'" data-testid="home-heading-pointer"><path class="heading-pointer" d="M100 42L111 112L100 105L89 112Z" /><path class="heading-tail" d="M100 105V143" /></g>
              </svg>
              <span v-if="!headingValid" class="compass-missing unavailable">—</span>
            </div>
            <strong class="heading-number" data-testid="home-heading-readout" :class="{ unavailable: !headingValid, pending: !glider && !headingValid }">{{ headingValid ? heading?.toFixed(1) + '°' : glider ? '—' : '航向待定' }}</strong>
          </div>
        </div>
      </section>

      <button v-if="!right.visible" class="edge-toggle right-edge" data-testid="right-open" aria-label="临时显示状态侧栏"
              aria-controls="status-side" @click="right.openTemporary()" @keydown.enter.prevent="right.pin">
        <svg viewBox="0 0 16 16"><path d="M10 3L5 8L10 13"/></svg>
      </button>
      <aside v-show="right.visible" class="operation-panel" aria-label="机器人状态" id="status-side" :data-pinned="right.pinned"
                 @pointerenter="right.enter" @pointerleave="!confirming && right.leave($event)"
                 @focusout="!confirming && right.focusOut($event)" @keydown.esc="right.closeTemporary">
        <nav class="status-tabs" aria-label="状态分组">
          <button class="rail-toggle" data-testid="right-pin" :title="right.pinned ? '收起状态侧栏' : '固定状态侧栏'"
                  :aria-label="right.pinned ? '收起状态侧栏' : '固定状态侧栏'" @click="$event.detail < 2 && right.togglePinned()" @dblclick.stop>
            <svg viewBox="0 0 16 16"><path :d="right.pinned ? 'M6 3L11 8L6 13' : 'M10 3L5 8L10 13'"/></svg>
          </button>
          <template v-if="glider">
            <button data-home-tab="overview" :class="{ selected: selected === 'overview' }" :aria-pressed="selected === 'overview'" @click="selected = 'overview'">状态</button>
            <button data-home-tab="calibration" :class="{ selected: selected === 'calibration' }" :aria-pressed="selected === 'calibration'" @click="selected = 'calibration'">双轴</button>
            <button data-home-tab="navigation" :class="{ selected: selected === 'navigation' }" :aria-pressed="selected === 'navigation'" @click="selected = 'navigation'">定位</button>
            <button data-home-tab="rdss" :class="{ selected: selected === 'rdss' }" :aria-pressed="selected === 'rdss'" @click="selected = 'rdss'">北斗</button>
          </template>
          <template v-else-if="auvEcho">
            <button v-for="tab in auvTabs" :key="tab.key" :data-home-tab="tab.key" :aria-pressed="auvTab === tab.key"
                    :class="{ selected: auvTab === tab.key }" @click="auvTab = tab.key">{{ tab.label }}</button>
          </template>
          <span v-else class="pending-tab">状态</span>
        </nav>
        <div class="operation-content">
          <template v-if="auvEcho">
            <div v-if="auvTab === 'thrusters'" class="auv-mapping" data-testid="auv-mapping">
              <div class="auv-heading">
                <h4>推进器映射</h4>
                <span :class="{ 'tone-warn': auvManual?.canActuate }">{{ auvManual?.modeDetail ?? '仅回显（无推进器输出）' }}</span>
              </div>
              <div class="auv-caption" :class="{ 'tone-warn': auvManual ? auvManual.statusWarn : (auvEcho.status === 'unknown' || auvEcho.status === 'lost') }">
                <div v-if="auvEcho.frame" class="auv-sequence">
                  <span class="mono">艇端 #{{ auvEcho.frame.sequence }}</span>
                  <span>{{ auvEcho.frame.age_ms }} ms 前（混控相对量）</span>
                </div>
                <span v-else>{{ auvManual?.statusLabel ?? auvEcho.label }}</span>
                <AuvConnectButton v-if="padConnection" :action="padConnection" />
                <AuvLimit v-if="padConnection?.limit" :limit="padConnection.limit" />
              </div>
              <AuvThrusters compact :values="auvEcho.frame?.thrusters ?? null" />
              <div v-if="intent" class="auv-intent">
                <div v-if="auvEcho.frame"><span>{{ intent.detail }}</span><strong>{{ intent.label }}</strong></div>
                <span v-if="auvEcho.frame && intent.note">{{ intent.note }}</span>
                <span v-else-if="!auvEcho.frame && auvManual && auvManual.phase !== 'legacy' && auvManual.statusDetail">{{ auvManual.statusDetail }}</span>
                <button class="details-link" @click="emit('navigate', 'gamepad')">手柄输入 ↗</button>
              </div>
            </div>
            <div v-else-if="auvTab === 'overview'">
              <h4>AUV2 <small>八推进器</small></h4>
              <dl class="home-details">
                <div><dt>操纵模式</dt><dd :class="{ 'tone-warn': auvManual?.canActuate }">{{ auvManual?.modeLabel ?? '仅回显' }}</dd></div>
                <div><dt>输入来源</dt><dd>{{ auvManual?.sourceLabel ?? (auvEcho.frame ? (auvEcho.frame.source === 'sim' ? '模拟输入' : '手柄') : '—') }}</dd></div>
                <div v-if="auvManual && auvManual.phase !== 'legacy'"><dt>本机手柄</dt><dd :class="{ 'tone-warn': auvManual.statusWarn && !auvEcho.frame }">{{ auvManual.localPadLabel }}</dd></div>
                <div v-if="auvManual && auvManual.phase !== 'legacy' && !auvEcho.frame && auvManual.statusLabel !== auvEcho.label">
                  <dt>操纵 / 握手</dt><dd :class="{ 'tone-warn': auvManual.statusWarn }">{{ auvManual.statusLabel }}</dd>
                </div>
                <div><dt>回显状态</dt><dd :class="{ 'tone-warn': auvEcho.status === 'unknown' || auvEcho.status === 'lost' }">{{ auvEcho.label }}</dd></div>
                <div><dt>已发序号</dt><dd>{{ auvEcho.frame?.sent_sequence ?? '—' }}</dd></div>
                <div><dt>回显序号</dt><dd>{{ auvEcho.frame?.sequence ?? '—' }}</dd></div>
              </dl>
              <button class="details-link" @click="emit('navigate', 'gamepad')">手柄输入 ↗</button>
            </div>
            <div v-else-if="auvTab === 'navigation'">
              <h4>定位 <small>相对位置</small></h4>
              <dl class="home-details"><div v-for="name in ['北向位置', '东向位置', '对底速度', '离底高度']" :key="name">
                <dt>{{ name }}</dt><dd>—</dd></div></dl>
              <p class="calibration-hint">等待艇端定位数据</p>
            </div>
            <div v-else>
              <h4>传感器</h4>
              <dl class="home-details"><div v-for="item in auvSensorRows" :key="item.name">
                <dt>{{ item.name }}</dt>
                <dd :class="{ 'tone-warn': item.tone === 'warn', unavailable: item.tone === 'muted' }">{{ item.value }}</dd>
              </div></dl>
            </div>
          </template>
          <div v-else-if="lastAuv" data-testid="auv-last-receipt">
            <h4 :class="{ 'tone-warn': !lastAuv.confirmed }">{{ lastAuv.label }}</h4>
            <p class="calibration-hint">{{ coreLive ? 'AUV2 回显连接已断开' : '上次连接 · AUV2' }}</p>
            <dl class="home-details"><div><dt>{{ lastAuv.confirmed ? '停止确认' : '最后记录' }}</dt>
              <dd class="mono">#{{ lastAuv.sequence }}</dd></div></dl>
            <p v-if="coreLive" class="calibration-hint">{{ lastAuv.confirmed ? '重新连接后需回中并再次使能' : '连接已断开，无法确认艇端是否停止' }}</p>
          </div>
          <p v-else-if="!glider" class="calibration-hint">{{ deviceStatus === 'connected' ? '等待识别艇型' : '等待设备连接' }}</p>
          <div v-else-if="selected === 'overview'" data-testid="home-status-panel">
            <h4>Glider <small>水下滑翔机</small></h4>
            <dl class="home-details">
              <div><dt>电池</dt><dd data-testid="home-battery" :class="'tone-' + battery.tone">{{ battery.voltage }} · {{ battery.label }}</dd></div>
              <div><dt>PID 模式</dt><dd><DataValue :sample="telemetry.ugctl" topic="ugctl" field="mode" /></dd></div>
              <div><dt>PID 使能</dt><dd><DataValue :sample="telemetry.ugctl" topic="ugctl" field="armed" /></dd></div>
              <div><dt>PID 输出有效</dt><dd><DataValue :sample="telemetry.ugctl" topic="ugctl" field="output_valid" /></dd></div>
              <div><dt>PID 状态</dt><dd><DataValue :sample="telemetry.ugctl" topic="ugctl" field="fault" /></dd></div>
              <div><dt>{{ awaitingResult ? '上次校准回报' : '双轴校准' }}</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="calib_state" /></dd></div>
              <div><dt>控制来源</dt><dd class="unavailable" title="当前遥测未提供控制来源">—</dd></div>
            </dl>
            <div class="home-input-summary" data-testid="home-gamepad-summary" :data-slot="gamepadSlot">
              <div v-if="previewMissing"><span>未选择预览手柄</span></div>
              <div v-else>
                <span>{{ slotInControl ? '接管手柄' : '预览手柄' }}{{ connectedGamepads.length > 1 ? ' ' + (gamepadSlot + 1) : '' }}</span>
                <strong :class="inputSlot?.fresh ? 'tone-ok' : 'tone-muted'" :title="gamepadIssue ?? undefined">{{ inputSlot ? gamepadStatusLabel[inputSlot.status] : '输入不可用' }}</strong>
              </div>
              <button class="details-link" data-testid="home-gamepad-link" @click="emit('navigate', 'gamepad')">手柄输入 ↗</button>
            </div>
          </div>
          <div v-else-if="selected === 'calibration'" data-testid="home-calibration-panel">
            <div class="calibration-heading">
              <h4 :class="{ 'tone-warn': homingActive }">双轴校准</h4>
              <button v-if="canCancel" data-testid="cancel-calibration" class="cancel-calibration"
                      @click="emit('cancelCalibration')">取消校准</button>
              <button v-else-if="!calibrating" data-testid="start-calibration" :disabled="!canStart"
                      @click="emit('askCalibration')">开始校准</button>
            </div>
            <p v-if="calibrationHint" data-testid="calibration-hint" class="calibration-hint"
               :class="{ 'tone-warn': calibrating }">{{ calibrationHint }}</p>
            <p v-if="referenceLost" class="calibration-hint tone-warn">
              横滚参考失效<br>{{ telemetry.ugwrm.data.calib_hold === 1 ? '解除保持并退出接管后重新校准' : '需要重新校准' }}
            </p>
            <dl class="home-details calibration-details" :class="{ 'awaiting-result': awaitingResult }">
              <div class="reported-state"><dt>{{ awaitingResult ? '上次回报' : '艇端状态' }}</dt><dd data-testid="calibration-report"><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="calib_state" /></dd></div>
              <div v-if="telemetry.ugwrm?.data.calib_fail && telemetry.ugwrm.data.calib_fail !== 3" class="reported-state"><dt>{{ awaitingResult ? '上次结束原因' : '结束原因' }}</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="calib_fail" /></dd></div>
              <div class="reported-state"><dt>{{ awaitingResult ? '上次俯仰阶段' : '俯仰轴阶段' }}</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="home_state" /></dd></div>
              <div v-if="telemetry.ugwrm?.data.home_fail" class="reported-state"><dt>{{ awaitingResult ? '上次俯仰故障' : '俯仰轴故障' }}</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="home_fail" /></dd></div>
              <div class="reported-state"><dt>{{ awaitingResult ? '上次横滚阶段' : '横滚轴阶段' }}</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="roll_home_state" /></dd></div>
              <div v-if="telemetry.ugwrm?.data.roll_home_fail" class="reported-state"><dt>{{ awaitingResult ? '上次横滚故障' : '横滚轴故障' }}</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="roll_home_fail" /></dd></div>
              <div><dt>俯仰轴位置</dt><dd :class="{ 'tone-bad': !!axes.stroke_percent.alarm }">{{ axes.stroke_percent.label }} %</dd></div>
              <div><dt>横滚轴位置（估算）</dt><dd :class="{ 'tone-bad': !!axes.roll_percent.alarm }">{{ axes.roll_percent.label }} %</dd></div>
              <div><dt>校准保持</dt><dd><DataValue :sample="telemetry.ugwrm" topic="ugwrm" field="calib_hold" /></dd></div>
            </dl>
            <p v-if="axes.stroke_percent.alarm" class="calibration-hint tone-bad">俯仰轴{{ axes.stroke_percent.alarm }}</p>
            <p v-if="axes.roll_percent.alarm" class="calibration-hint tone-bad">横滚轴{{ axes.roll_percent.alarm }}</p>
          </div>
          <NavigationStatus v-else-if="selected === 'navigation'" :telemetry="telemetry" />
          <RdssStatus v-else-if="selected === 'rdss'" :sample="telemetry.ugrds" />
        </div>
        <footer class="status-links"><button @click="emit('navigate', 'monitor')">运行监控 ↗</button><button @click="emit('navigate', 'diagnostic')">遥测诊断 ↗</button></footer>
      </aside>
    </div>
    <div v-if="!glider && !auvEcho" class="home-telemetry awaiting-data">等待遥测</div>
    <div v-else-if="auvEcho" class="home-telemetry" aria-label="主页关键遥测">
      <div v-for="[label,value,unit] in auvMetrics" :key="label" class="home-metric">
        <span>{{ label }}</span>
        <strong :class="{ unavailable: value.includes('—'), 'position-pair': label === '相对位置' }">{{ value }}<small>{{ unit }}</small></strong>
      </div>
    </div>
    <div v-else class="home-telemetry" aria-label="主页关键遥测">
      <div v-for="metric in metrics" :key="metric.key" class="home-metric" :data-testid="'home-metric-' + metric.key">
        <template v-if="metric.key === 'position'">
          <span>EKF 位置 <small>{{ navigation.estimate === '—' ? '' : navigation.estimate }}</small></span>
          <strong class="position-pair" :class="{ subdued: !position?.aided }" :data-aided="!!position?.aided">
            <span><small>北</small>{{ position?.north.toFixed(2) ?? '—' }}<small>m</small></span>
            <span><small>东</small>{{ position?.east.toFixed(2) ?? '—' }}<small>m</small></span>
          </strong>
        </template>
        <template v-else>
          <span>{{ metric.label }}</span>
          <strong :class="{ 'tone-bad': (metric.key === 'roll_percent' || metric.key === 'stroke_percent') && !!axes[metric.key].alarm }">
            <DataValue :sample="telemetry[metric.topic]" :topic="metric.topic" :field="metric.key" /><small>{{ metric.unit }}</small>
          </strong>
        </template>
      </div>
    </div>
  </section>
</template>

<style scoped>
.home-view { min-width:0; min-height:0; display:grid; grid-template-rows:minmax(0, 1fr) var(--strip-height); }
.home-stage { position:relative; min-height:0; --side:clamp(300px,24vw,374px); --occlusion:0px; --pinned:0px; --compass:clamp(124px,10.5vw,190px); }
.right-open:not(.right-pinned) { --occlusion:var(--side); }
.right-pinned { --pinned:var(--side); }
.situation-view { background:var(--instrument-bg); position:absolute; inset:0 var(--pinned) 0 0; overflow:hidden; min-width:0; }
.instrument-layout { position:absolute; inset:0; pointer-events:none; color:var(--text); font-variant-numeric:tabular-nums; }
.camera { position:absolute; inset:0; width:100%; height:100%; object-fit:contain; background:#000; }
.over-camera { --text:#fff; --muted:#fff; --subdued:#ccc; --hud-tick:#fff; --hud-frame:#ddd; --reticle:#dfc7ff; filter:drop-shadow(0 0 2px #000); }
.attitude { position:absolute; top:50%; left:50%; width:min(70%,88vh,790px); transform:translate(-50%,-50%); }
.attitude-drawing { position:relative; }
.attitude svg { display:block; width:100%; overflow:visible; }
.instrument-frame,.pitch-ladder path { fill:none; stroke:var(--hud-tick); stroke-width:1.2; vector-effect:non-scaling-stroke; }
.instrument-frame { stroke:var(--hud-frame); }
.pitch-ladder .horizon { stroke:var(--text); stroke-width:1.6; }
.pitch-ladder text { fill:var(--text); font:16px Consolas,monospace; stroke:none; }
.vehicle-reticle { stroke:var(--reticle); fill:none; stroke-width:3; }
.vehicle-center { fill:var(--reticle); }
.instrument-empty { fill:none; stroke:var(--hud-frame); stroke-width:1.5; }
.attitude-empty { position:absolute; top:65%; left:0; right:0; text-align:center; color:var(--muted); font-size:14px; }
.instrument-readouts { position:absolute; left:0; right:0; top:calc(100% - 12px); display:flex; justify-content:center; gap:36px; }
.instrument-readouts > div { display:flex; align-items:baseline; gap:8px; }
.instrument-readouts dt { color:var(--muted); font-size:13px; }
.instrument-readouts dd,.heading-number { font:20px/1.2 Consolas,monospace; }
.heading-instrument { position:absolute; right:calc(var(--occlusion) + 18px); bottom:17px; width:var(--compass); text-align:center; }
.map-mode { --compass:clamp(104px,8.6vw,152px); }
.map-mode .heading-instrument,.map-mode .attitude { filter:drop-shadow(0 1px 2px var(--map-bg)); }
.map-mode .attitude { top:auto; left:auto; right:calc(var(--occlusion) + var(--compass) + 32px); bottom:46px; width:clamp(176px,14.8vw,255px); transform:none; }
.map-mode .instrument-readouts { top:100%; gap:12px; }
.map-mode .instrument-readouts dt { font-size:12px; }
.map-mode .instrument-readouts dd,.map-mode .heading-number { font-size:16px; }
.map-mode .attitude-empty { font-size:12px; }
.heading-number { display:block; margin-top:4px; }
.compass-drawing { position:relative; width:100%; aspect-ratio:1; }
.compass-drawing svg { display:block; width:100%; height:100%; }
.compass-direction { position:absolute; font:14px Consolas,monospace; color:var(--text); }
.compass-direction.north { top:0; left:50%; transform:translateX(-50%); color:var(--reticle); }
.compass-direction.south { bottom:0; left:50%; transform:translateX(-50%); }
.compass-direction.east { right:0; top:50%; transform:translateY(-50%); }
.compass-direction.west { left:0; top:50%; transform:translateY(-50%); }
.compass-ring,.compass-inner,.compass-ticks { stroke:var(--hud-tick); fill:none; stroke-width:1; vector-effect:non-scaling-stroke; }
.compass-inner { stroke:var(--hud-frame); stroke-dasharray:2 8; }
.heading-pointer { fill:var(--reticle); }
.heading-tail { stroke:var(--hud-frame); stroke-width:2; }
.compass-missing { position:absolute; left:50%; top:50%; transform:translate(-50%,-50%); font:24px Consolas,monospace; }
.operation-panel { display:flex; flex-direction:column; position:absolute; z-index:3; right:0; bottom:0;
  top:max(0px, calc(var(--remote-height) - var(--heading-height))); width:var(--side); background:var(--surface);
  border-left:1px solid var(--line); animation:slide-right .16s ease-out; }
.status-tabs { display:grid; grid-template-columns:34px repeat(4,1fr); border-block:1px solid var(--line); flex-shrink:0; }
.status-tabs button { height:42px; background:transparent; border:0; border-bottom:2px solid transparent; color:var(--label); }
.status-tabs button:hover { background:var(--hover); }
.status-tabs button.selected { color:var(--selected-text); background:var(--selected); border-bottom-color:var(--marker); }
.status-tabs .rail-toggle { border-right:1px solid var(--line); }
.operation-content { min-height:0; flex:1; padding:16px; overflow-y:auto; scrollbar-width:thin; scrollbar-color:var(--scroll) var(--surface); }
.operation-content h4 { font-size:18px; font-weight:550; margin:0 0 10px; }
.operation-content h4 small { font-size:12px; color:var(--muted); margin-left:7px; }
.calibration-heading { display:flex; align-items:center; justify-content:space-between; margin-bottom:10px; }
.calibration-heading h4 { margin:0; }
.calibration-heading button { color:var(--selected-text); border:1px solid var(--selected-edge); background:var(--selected); padding:6px 14px; }
.calibration-heading button:enabled:hover { background:var(--pressed); }
.calibration-heading .cancel-calibration { color:var(--warning-text); border-color:var(--warning-edge); background:var(--warning-bg); }
.calibration-hint { color:var(--label); font-size:13px; line-height:1.6; margin:6px 0; }
.awaiting-result .reported-state dd { color:var(--muted); }
.home-details.calibration-details > div { padding-block:clamp(6px,1vh,10px); }
.home-details > div { display:flex; justify-content:space-between; align-items:baseline; gap:8px; padding:10px 0; border-bottom:1px solid var(--line); }
.home-details dt,.home-input-summary span { color:var(--muted); font-size:13px; flex-shrink:0; }
.home-details dd { font-size:14px; text-align:right; overflow-wrap:anywhere; }
.home-input-summary { margin-top:16px; }
.home-input-summary > div { display:flex; justify-content:space-between; gap:12px; align-items:baseline; }
.home-input-summary strong { font-weight:500; }
.details-link { margin-top:9px; }
.home-telemetry.awaiting-data { display:flex; padding-inline:16px; color:var(--label); }
.heading-number.pending { font:12px 'Microsoft YaHei',sans-serif; }
.pending-tab { align-self:center; text-align:center; color:var(--label); }
.auv-mapping { display:flex; flex-direction:column; min-height:100%; }
.auv-heading, .auv-caption, .auv-intent div { display:flex; align-items:baseline; justify-content:space-between; gap:6px; flex-wrap:wrap; }
.auv-heading span { color:var(--violet); font-size:12px; }
.auv-caption { align-items:center; color:var(--label); font-size:12px; border-bottom:1px solid var(--line); padding-bottom:10px; margin-bottom:10px; }
.auv-sequence { display:flex; flex:1; flex-wrap:wrap; gap:3px 10px; align-items:baseline; }
.auv-caption .mono { font-size:14px; overflow-wrap:anywhere; }
.auv-caption .auv-limit { width:100%; }
.auv-intent { margin-top:auto; border-top:1px solid var(--line); display:grid; gap:7px; justify-items:start; padding-top:9px; color:var(--muted); font-size:12px; }
.auv-intent div { width:100%; color:var(--label); }
.auv-intent strong { color:var(--text); font-weight:550; font-size:14px; }
.auv-intent .details-link { margin-top:0; }
.auv-mapping .auv-thrusters { margin-bottom:10px; }
@media(max-height:780px) {
  .auv-mapping :deep(.model-svg) { max-height:22vh; }
}
@media(max-height:740px) {
  .auv-mapping :deep(.model-svg) { max-height:19vh; }
  .auv-intent { gap:4px; padding-top:6px; }
}
.status-links { display:flex; align-items:center; justify-content:space-between; padding:10px 16px; border-top:1px solid var(--line); flex-shrink:0; }
.home-telemetry { display:grid; grid-template-columns:.93fr .88fr .88fr 1.72fr 1fr 1.08fr 1.14fr 1fr; align-items:center; min-width:0; border-top:1px solid var(--header-edge); background:var(--surface); }
.home-metric { min-width:0; padding:0 clamp(9px,1vw,20px); border-right:1px solid var(--line); }
.home-metric:last-child { border:0; }
.home-metric > span { color:var(--label); white-space:nowrap; font-size:clamp(12px,.87vw,15px); }
.home-metric strong { display:flex; align-items:baseline; gap:4px; font:clamp(21px,1.59vw,30px)/1.12 Consolas,monospace; margin-top:8px; white-space:nowrap; }
.home-metric small { font:12px 'Microsoft YaHei',sans-serif; color:var(--muted); }
.home-metric .position-pair { gap:12px; font-size:clamp(17px,1.32vw,24px); }
.position-pair span { display:flex; gap:4px; align-items:baseline; }
.position-pair.subdued,.position-pair.subdued small { color:var(--subdued); }
@media(max-height:780px) {
  .operation-content { padding:12px 15px; }
  .home-details > div { padding-block:7px; }
  .status-tabs button { height:37px; }
  .status-links { padding-block:7px; }
}
@media(max-width:1190px) {
  .home-metric { padding:0 7px; }
  .home-metric strong { font-size:18px; }
  .home-telemetry { grid-template-columns:repeat(3,1fr) 1.28fr 1.1fr 1fr 1.18fr 1fr; }
  .home-metric .position-pair { display:grid; grid-template-columns:1fr; gap:1px; margin-top:2px; font-size:16px; }
  .home-metric > span small { display:none; }
  .home-stage { --side:270px; --compass:110px; }
}
@media(max-width:950px) {
  .home-telemetry { grid-template-columns:repeat(4,1fr); }
  .home-metric strong { margin-top:2px; font-size:16px; }
  .home-metric .position-pair { display:flex; gap:6px; font-size:14px; }
  .right-pinned { --pinned:0px; --occlusion:var(--side); }
  .heading-instrument { bottom:8px; }
}
@keyframes slide-right { from { transform:translateX(10px); opacity:.4; } }
</style>
