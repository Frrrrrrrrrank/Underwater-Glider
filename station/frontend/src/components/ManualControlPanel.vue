<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref, watch } from 'vue'
import { commandReadout, type ManualInput } from '../domain/control'
import type { useManualControl } from '../composables/useManualControl'
import { useDock } from '../composables/useDock'

const props = defineProps<{
  controller: ReturnType<typeof useManualControl>
  connectedGamepads: number[]
  coreLive: boolean; deviceSession: string | null; now: number; gamepadConnected: boolean; calibrating: boolean
}>()
const emit = defineEmits<{ reserve: [height: number] }>()
const { state, issue, sentAt, connecting, source, slot, maximum, owned, active, acquire, release, setInput, stopInput } = props.controller
const dock = useDock(false, finish)
const floating = ref<HTMLElement>()
const current = computed(() => owned.value || connecting.value)
const readout = computed(() => sentAt.value === null ? null : commandReadout(state.value, props.deviceSession, props.now - sentAt.value))
const receipt = computed(() => {
  if (!active.value) return status.value
  if (readout.value?.stale) return '指令更新超时'
  if (readout.value) return '已发 · ' + (readout.value.age / 1000).toFixed(1) + ' 秒前'
  return '暂无发送记录'
})
const sourceName = computed(() => source.value !== 'gamepad' ? '网页点动'
  : props.connectedGamepads.length > 1 ? '手柄 ' + (slot.value + 1) : '手柄')
const commandLabels = ['左推进', '右推进', '俯仰轴', '横滚轴', '尾舵目标']
const canAcquire = computed(() => !!state.value?.enabled && props.coreLive && !!props.deviceSession
  && !props.calibrating && !state.value.occupied && !connecting.value && (source.value !== 'gamepad' || props.gamepadConnected))
function setCollapsed(collapsed: boolean) {
  if (collapsed) dock.collapse()
  else dock.pin()
}
function togglePinned() {
  setCollapsed(dock.pinned)
}
function finishAndRelease() {
  finish()
  release()
  dock.collapse()
}
function reserve() {
  emit('reserve', dock.pinned && floating.value ? Math.ceil(floating.value.getBoundingClientRect().height) : 0)
}
let measure: ResizeObserver | undefined
onMounted(() => {
  measure = new ResizeObserver(reserve)
  if (floating.value) measure.observe(floating.value)
})
watch(() => dock.pinned, reserve, { flush: 'post' })
onUnmounted(() => measure?.disconnect())
defineExpose({ finish, setCollapsed })
const held = ref<string | null>(null)
let pointer: number | null = null
let captured: HTMLElement | null = null
const labels: Record<string, string> = { IDLE: '未接管', WAIT_CENTER: '等待回中', PREPARING: '准备接管', ACTIVE: '控制中', FINISHED: '已退出' }
const status = computed(() => !state.value?.enabled ? '控制未启用' : connecting.value ? '正在连接' : labels[state.value.phase] ?? '—')
const actions: { key: string; label: string; input: Partial<ManualInput> }[] = [
  { key: 'forward', label: '前进', input: { forward: 1 } },
  { key: 'reverse', label: '后退', input: { forward: -1 } },
  { key: 'pitch-front', label: '俯仰轴向前', input: { button_y: true } },
  { key: 'pitch-back', label: '俯仰轴向后', input: { button_a: true } },
  { key: 'roll-positive', label: '横滚轴正向', input: { dpad_left: true } },
  { key: 'roll-negative', label: '横滚轴负向', input: { dpad_right: true } },
  { key: 'rudder-positive', label: '尾舵正向', input: { right_trigger: 1 } },
  { key: 'rudder-negative', label: '尾舵负向', input: { left_trigger: 1 } },
  { key: 'rudder-center', label: '尾舵回中', input: { button_b: true } },
]
function press(event: PointerEvent, action: typeof actions[number]) {
  if (!dock.pinned || source.value !== 'browser' || !active.value || pointer !== null || (event.pointerType === 'mouse' && event.button !== 0)) return
  event.preventDefault()
  pointer = event.pointerId
  held.value = action.key
  captured = event.currentTarget as HTMLElement
  captured.setPointerCapture(event.pointerId)
  setInput(action.input)
}
function finish(event?: PointerEvent) {
  if (pointer === null || (event && event.pointerId !== pointer)) return
  const previousPointer = pointer
  const previousElement = captured
  pointer = null
  captured = null
  held.value = null
  stopInput()
  if (previousPointer !== null && previousElement?.hasPointerCapture(previousPointer)) previousElement.releasePointerCapture(previousPointer)
}
watch(active, value => { if (!value) finish() })

</script>
<template>
  <div class="remote" @pointerenter="dock.enter" @pointerleave="dock.leave" @focusout="dock.focusOut"
       @keydown.esc.stop.prevent="setCollapsed(true)">
    <button class="remote-entry" data-home-tab="manual" aria-controls="remote-float"
            :aria-expanded="dock.visible" @click="togglePinned">
      <svg viewBox="0 0 24 24" aria-hidden="true">
        <path d="M8 6h8q3 0 4 4l1.5 7q-.7 4-4.5 1l-2.5-3H9.5L7 18q-3.5 3-4.5-1L4 10Q5 6 8 6zM6.5 10.7h4m-2-2v4M15 11h.2m2-2h.2"/>
      </svg>
      <span :class="{ 'connected-text': source === 'gamepad' && gamepadConnected && current }">{{ current ? sourceName : '遥控' }}</span>
      <strong>{{ active ? '接管中' : current ? status : !state?.enabled ? '只读观测' : state.occupied ? '其他窗口接管' : calibrating ? '不可接管' : '待接管' }}</strong>
    </button>
    <div v-show="current || dock.visible" ref="floating" id="remote-float" data-testid="manual-control"
         class="manual-control" :class="{ pinned: dock.pinned }" :data-pinned="dock.pinned"
         @pointerenter="current && dock.openTemporary(150)">
      <div class="manual-heading">
        <button class="handle" data-testid="remote-handle" type="button" :aria-expanded="dock.visible"
                :title="dock.pinned ? '双击收起' : '移入查看，双击固定'"
                @dblclick="togglePinned" @keydown.enter.prevent="togglePinned" @keydown.space.prevent="togglePinned">
          <svg viewBox="0 0 16 16" aria-hidden="true"><path :d="dock.pinned ? 'M5 2H11L10 6L13 10H3L6 6ZM8 10V15' : 'M3 6L8 11L13 6'" /></svg>
          <span>{{ current ? sourceName + ' · ' + maximum + '%' : '遥控' }}</span>
          <template v-if="current">
            <span v-if="!dock.visible && readout && !readout.stale" class="mini-command" data-testid="sent-compact">
              已发　左 {{ readout.values[0] }}　右 {{ readout.values[1] }}　俯仰 {{ readout.values[2] }}　横滚 {{ readout.values[3] }}　舵 {{ readout.values[4] }}
            </span>
            <span v-else :class="{ warning: readout?.stale }">{{ receipt }}</span>
          </template>
          <span v-else class="secondary">{{ !state?.enabled ? '只读观测' : state.occupied ? '其他窗口正在接管' : '未接管' }}</span>
        </button>
        <button v-if="current" class="exit-control" data-testid="control-exit" @click.stop="finishAndRelease">{{ owned ? '退出接管' : '取消接管' }}</button>
        <button v-else class="close-remote" aria-label="收起遥控" @click.stop="setCollapsed(true)">×</button>
      </div>
      <div v-if="dock.visible" class="manual-details">
        <dl v-if="current" class="command-values" data-testid="command-values">
          <div v-for="(label, index) in commandLabels" :key="label"><dt>{{ label }}</dt><dd>{{ readout?.values[index] ?? '—' }}</dd></div>
        </dl>
        <template v-if="dock.pinned">
          <div v-if="!current" class="control-options">
            <label>输入<select v-model="source"><option value="browser">网页点动</option><option value="gamepad">手柄</option></select></label>
            <template v-if="source === 'gamepad'">
              <label v-if="connectedGamepads.length > 1">控制手柄
                <select v-model.number="slot" data-testid="control-gamepad">
                  <option v-if="!connectedGamepads.includes(slot)" :value="slot" disabled>未连接</option>
                  <option v-for="index in connectedGamepads" :key="index" :value="index">手柄 {{ index + 1 }}</option>
                </select>
              </label>
              <button v-else-if="connectedGamepads.length === 1 && !connectedGamepads.includes(slot)"
                      data-testid="select-connected" @click="slot = connectedGamepads[0]">选用已连接的手柄</button>
            </template>
            <label>推进上限<select v-model.number="maximum"><option :value="20">20%</option><option :value="50">50%</option><option :value="100">100%</option></select></label>
            <button data-testid="control-acquire" :disabled="!canAcquire" @click="acquire">接管</button>
          </div>
          <p v-if="!state?.enabled">启用遥控前先退出后台，再用 URGC-Control.cmd 启动</p>
          <p v-else-if="!coreLive || !deviceSession">等待设备连接</p>
          <p v-else-if="calibrating">双轴校准结束后可接管</p>
          <p v-else-if="source === 'gamepad' && !gamepadConnected && !current">{{ !connectedGamepads.length ? '手柄未连接' : connectedGamepads.includes(slot) ? '等待手柄输入' : '未选择控制手柄' }}</p>
          <p v-if="issue" class="warning">{{ issue }}</p>
          <div v-if="source === 'browser' && current" class="jog-grid" @contextmenu.prevent>
            <button v-for="action in actions" :key="action.key" :data-testid="'jog-' + action.key" :disabled="!active"
              :class="{ held: held === action.key && active }" @pointerdown="press($event, action)" @pointerup="finish"
              @pointercancel="finish" @lostpointercapture="finish" @keydown.esc.stop.prevent="finishAndRelease">{{ action.label }}</button>
            <p>推进和双轴松开即停，尾舵保持目标角</p>
          </div>
          <p v-if="source === 'browser' && state?.enabled && !current">推进和双轴按住点动，松开即停　尾舵松开后保持目标角</p>
          <p v-else-if="source === 'gamepad'">左摇杆推进　Y/A 俯仰　十字键横滚　LT/RT 尾舵　B 回中　X 退出</p>
          <p v-if="state?.recording_error" class="warning">记录异常 · {{ state.recording_error }}</p>
        </template>
      </div>
    </div>
  </div>
</template>
<style scoped>
.remote { align-self: stretch; display:flex; align-items:center; position:relative; }
.remote-entry,.handle { display:flex; gap:9px; align-items:center; border:0; padding:0; background:transparent; }
.remote-entry { height:100%; min-height:35px; padding-inline:10px; border-left:1px solid var(--line); }
.remote-entry:hover,.remote-entry[aria-expanded=true] { background:var(--selected); }
.remote-entry strong { font-weight:550; color:var(--text); }
svg { width:18px; height:18px; fill:none; stroke:currentColor; stroke-width:1.6; stroke-linejoin:round; stroke-linecap:round; }
.manual-control { position:absolute; z-index:15; right:0; top:100%; width:min(566px, calc(100vw - 38px)); background:var(--raised); border:1px solid var(--outline); color:var(--text); font-size:13px; white-space:normal; max-height:calc(100dvh - 168px); overflow:auto; }
.manual-heading { display:flex; height:40px; align-items:center; padding-inline:10px 6px; }
.handle { flex:1; min-width:0; height:100%; white-space:nowrap; user-select:none; text-align:left; cursor:default; }
.handle svg { width:15px; height:15px; color:var(--violet); }
.handle span+span { margin-left:auto; padding-right:14px; font-size:12px; }
.secondary,p,dt { color:var(--muted); }
.exit-control, .control-options button { height:30px; color:var(--primary-text); background:var(--primary-fill); border:0; padding:0 13px; flex-shrink:0; font-weight:600; }
.exit-control:hover,.control-options button:hover:enabled { background:var(--primary-hover); }
.close-remote { border:0; background:transparent; font-size:22px; width:32px; color:var(--muted); }
.manual-details { padding:10px 13px 12px; border-top:1px solid var(--line); animation:reveal .16s ease-out; }
.command-values { display:grid; grid-template-columns:repeat(5,1fr); padding:2px 0; }
.command-values div+div { border-left:1px solid var(--line); padding-left:14px; }
dt,p { font-size:12px; }
dd { margin-top:5px; font:600 18px/1.2 Consolas,'Microsoft YaHei',monospace; }
.control-options { display:flex; gap:16px; align-items:center; justify-content:space-between; }
.control-options label { display:flex; align-items:center; gap:7px; }
select { color:inherit; border:1px solid var(--outline); background:var(--control); padding:4px; font:inherit; }
p { margin:10px 0 0; }
p.warning,.warning { color:var(--amber); white-space:pre-line; }
.jog-grid { display:grid; grid-template-columns:repeat(4,minmax(0,1fr)); gap:5px; margin-top:10px; user-select:none; }
.jog-grid [data-testid=jog-rudder-center] { grid-column:4; grid-row:3; }
.jog-grid p { grid-column:1 / 4; grid-row:3; margin:0; align-self:center; }
.manual-control:has(.jog-grid) { width:min(472px,calc(100vw - 26px)); }
.jog-grid button { border:1px solid var(--outline); background:var(--control); color:var(--text); min-height:37px; touch-action:none; }
.jog-grid button.held { background:var(--pressed); border-color:var(--marker); }
@media(max-width:900px){.manual-control {width:min(558px,calc(100vw - 26px))}.control-options {flex-wrap:wrap;gap:7px}.handle span+span{font-size:11px}}
@media(max-width:540px){.manual-heading {height:auto;min-height:43px}.handle{white-space:normal;flex-wrap:wrap;gap:3px}.command-values{grid-template-columns:repeat(3,1fr);row-gap:8px}}
</style>
