<script setup lang="ts">
import { computed, ref, toRef, watch } from 'vue'
import type { ControlSnapshot, ManualInput } from '../domain/control'
import { useManualControl } from '../composables/useManualControl'
const props = defineProps<{ coreLive: boolean; deviceSession: string | null; control: ControlSnapshot | null; initialSlot?: number }>()
const { state, issue, connecting, source, slot, maximum, owned, active, acquire, release, setInput, stopInput } =
  useManualControl(toRef(props, 'coreLive'), toRef(props, 'deviceSession'), toRef(props, 'control'))
slot.value = props.initialSlot ?? 0
const held = ref<string | null>(null)
let pointer: number | null = null
let captured: HTMLElement | null = null
const labels: Record<string, string> = { IDLE: '未接管', WAIT_CENTER: '等待回中', PREPARING: '准备接管', ACTIVE: '控制中', FINISHED: '已退出' }
const status = computed(() => !state.value?.enabled ? '控制未启用' : connecting.value ? '正在连接' : labels[state.value.phase] ?? '—')
const actions: { key: string; label: string; input: Partial<ManualInput> }[] = [
  { key: 'forward', label: '推进前进', input: { forward: 1 } },
  { key: 'reverse', label: '推进后退', input: { forward: -1 } },
  { key: 'pitch-front', label: '俯仰轴向前', input: { button_y: true } },
  { key: 'pitch-back', label: '俯仰轴向后', input: { button_a: true } },
  { key: 'roll-positive', label: '横滚轴正向', input: { dpad_left: true } },
  { key: 'roll-negative', label: '横滚轴负向', input: { dpad_right: true } },
  { key: 'rudder-positive', label: '尾舵正向', input: { right_trigger: 1 } },
  { key: 'rudder-negative', label: '尾舵负向', input: { left_trigger: 1 } },
  { key: 'rudder-center', label: '尾舵回中', input: { button_b: true } },
]
function press(event: PointerEvent, action: typeof actions[number]) {
  if (!active.value || pointer !== null || (event.pointerType === 'mouse' && event.button !== 0)) return
  event.preventDefault()
  pointer = event.pointerId
  held.value = action.key
  captured = event.currentTarget as HTMLElement
  captured.setPointerCapture(event.pointerId)
  setInput(action.input)
}
function finish(event?: PointerEvent) {
  if (event && pointer !== null && event.pointerId !== pointer) return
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
  <div class="manual-control" data-testid="manual-control">
    <div class="manual-heading"><strong :class="active ? 'tone-ok' : 'tone-muted'">{{ status }}</strong><button v-if="owned || connecting" class="exit-control" @click="finish(); release()">退出控制</button></div>
    <p v-if="!control?.enabled" class="subtle">退出核心后，双击 URGC-Control.cmd 启用。</p>
    <div class="control-options">
      <label>输入<select v-model="source" :disabled="owned || connecting"><option value="browser">网页点动</option><option value="gamepad">手柄</option></select></label>
      <label v-if="source === 'gamepad'">槽位<select v-model.number="slot" :disabled="owned || connecting"><option v-for="index in 4" :key="index" :value="index - 1">{{ index - 1 }}</option></select></label>
      <label>推进上限<select v-model.number="maximum" :disabled="owned || connecting"><option :value="20">20%</option><option :value="50">50%</option><option :value="100">100%</option></select></label>
      <button v-if="!owned" data-testid="control-acquire" :disabled="!control?.enabled || !coreLive || !deviceSession || connecting || !!control.occupied" @click="acquire">接管</button>
    </div>
    <p v-if="issue || state?.reason" class="inline-alert">{{ issue ?? state?.reason }}</p>
    <div v-if="source === 'browser'" class="jog-grid" @contextmenu.prevent>
      <button v-for="action in actions" :key="action.key" :data-testid="'jog-' + action.key" :disabled="!active" :class="{ held: held === action.key && active }"
        @pointerdown="press($event, action)" @pointerup="finish" @pointercancel="finish" @lostpointercapture="finish"
        @keydown.escape.prevent="finish(); release()">{{ action.label }}</button>
    </div>
    <p v-else class="subtle">左摇杆推进 · Y/A 俯仰轴 · 十字键横滚轴 · LT/RT 尾舵 · B 回中 · X 退出</p>
    <p v-if="source === 'browser'" class="subtle">按住移动，松开停止；尾舵松开保持目标角。</p>
    <dl class="control-feedback"><div><dt>最近发送</dt><dd :class="state?.last_command?.success === false ? 'tone-warn' : ''">{{ state?.last_command ? state.last_command.success ? '已发送' : '发送失败' : '—' }}</dd></div><div><dt>尾舵目标</dt><dd>{{ typeof state?.last_command?.packet.rudder_angle_cdeg === 'number' ? (state.last_command.packet.rudder_angle_cdeg / 100).toFixed(1) + '°' : '—' }}</dd></div></dl>
    <p v-if="state?.recording_error" class="inline-alert">记录异常：{{ state.recording_error }}</p>
  </div>
</template>
<style scoped>
.manual-control { padding: 10px 12px; min-width: 0; font-size: 12px; }
.manual-heading, .control-options { display: flex; gap: 8px; align-items: center; flex-wrap: wrap; }
.manual-heading { justify-content: space-between; margin-bottom: 8px; }
.control-options label { display: flex; align-items: center; gap: 5px; }
select, button { background: #080808; border: 1px solid #554363; border-radius: 0; color: #eee; padding: 5px 8px; font: inherit; }
button { cursor: pointer; } button:disabled { color: #777; cursor: default; border-color: #333; }
.exit-control { border-color: #aa7142; }
.jog-grid { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 5px; margin: 10px 0; }
.jog-grid button { min-height: 34px; touch-action: none; user-select: none; }
.jog-grid button.held { background: #4d315c; border-color: #ba8bd3; }
.control-feedback { margin: 8px 0; }
.control-feedback > div { display: flex; justify-content: space-between; border-top: 1px solid #29232e; padding: 5px 0; }
.control-feedback dd { margin: 0; }
.subtle { margin: 8px 0; line-height: 1.5; }
</style>
