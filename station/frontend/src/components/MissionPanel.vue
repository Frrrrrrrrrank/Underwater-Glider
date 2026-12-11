<script setup lang="ts">
import { computed, ref } from 'vue'
import type { useMissionControl } from '../composables/useMissionControl'
import {
  ackLabels, buildCommand, isActive, isIdentifier, isTerminal, missionStateLabels, parseGoal, recoveryLabels, secureId,
  type MissionLink, type MissionOp,
} from '../domain/mission'
import type { VehicleOrigin } from '../domain/vehicle'

const props = defineProps<{
  link: MissionLink
  vehicleOrigin: VehicleOrigin
  coreLive: boolean
  // 台站 state.capabilities.autonomous_mission：仅夹具执行器在线时为 true；live 暂无执行器。
  autonomous: boolean
  control: ReturnType<typeof useMissionControl>
}>()

const { phase, message, pending, result, unresolved, recentIds } = props.control
// 只有任务链路来源与遥测来源一致、且为 live/fixture 时才提供操作入口；其余情况纯只读。
const operable = computed(() => props.link.origin === props.vehicleOrigin && ['live', 'fixture'].includes(props.vehicleOrigin))
const owned = computed(() => phase.value === 'owned')
const linkReady = computed(() => props.coreLive && props.link.connected)
const mission = computed(() => props.link.mission)
const missionActive = computed(() => isActive(mission.value?.state))
const goalX = ref('0'), goalY = ref('0'), goalZ = ref('0')
const goal = computed(() => parseGoal(goalX.value, goalY.value, goalZ.value))
const confirmingStart = ref(false)
const queryId = ref('')
const localError = ref<string | null>(null)

const phaseLabels = { idle: '只读（未持有操作权）', connecting: '正在获取操作权', owned: '本页持有操作权', refused: '获取被拒绝', lost: '操作连接中断' }
const resultPhaseLabels = { accepted: '已受理', terminal: '终态', snapshot: '进行中', not_found: '未找到', rejected: '被拒绝', unconfirmed: '结果待核', mismatch: '应答错配' }
const canSend = computed(() => owned.value && linkReady.value && !pending.value)

function timeText(value: string | null) {
  if (!value) return '—'
  const parsed = new Date(value)
  return Number.isFinite(parsed.getTime()) ? parsed.toLocaleTimeString('zh-CN', { hour12: false }) : value
}
function goalText(value: { x_m: number; y_m: number; z_m: number } | undefined) {
  return value ? `(${value.x_m}, ${value.y_m}, ${value.z_m}) m` : '—'
}
function issue(op: MissionOp, fields: Parameters<typeof buildCommand>[1]) {
  localError.value = null
  try {
    const command = buildCommand(op, fields)
    if (!props.control.send(command)) localError.value = '当前不能发送：需持有操作权、链路在线且无等待中的命令'
  } catch (error) {
    localError.value = error instanceof Error ? error.message : '命令构造失败'
  }
}
function confirmStart() {
  confirmingStart.value = false
  if (!goal.value) { localError.value = '目标坐标须为有限数值'; return }
  let missionId: string
  try { missionId = secureId('mission') } catch (error) { localError.value = error instanceof Error ? error.message : '无法生成任务 ID'; return }
  queryId.value = missionId
  issue('start', { mission_id: missionId, goal: goal.value })
}
function stopCurrent() { if (mission.value) issue('stop', { mission_id: mission.value.mission_id }) }
function query() {
  const id = queryId.value.trim()
  if (!isIdentifier(id)) { localError.value = '任务 ID 只允许字母、数字、- 和 _，长度 1–96'; return }
  issue('query', { mission_id: id })
}
function queryUnresolved() {
  const open = unresolved.value?.command
  if (open && 'mission_id' in open) { queryId.value = open.mission_id; query() }
}
</script>

<template>
  <section class="panel mission-panel" data-testid="mission-panel" :data-owned="owned">
    <header class="panel-heading">
      <h2>八桨任务</h2>
      <span class="panel-meta">
        <span :class="linkReady ? 'tone-ok' : 'tone-warn'" data-testid="mission-link">{{ !coreLive ? '浏览器断线' : link.connected ? '任务链路在线' : '任务链路断开' }}</span>
        · 确认 {{ timeText(link.last_confirmed_at) }}
      </span>
    </header>
    <div class="panel-scroll mission-body">
      <div v-if="!link.connected && link.reason" class="inline-alert">任务链路：{{ link.reason }}</div>
      <div v-if="link.journal_pending" class="inline-alert" data-testid="mission-journal-pending">艇端账本有未落盘的状态变化（journal_pending），恢复写入前新任务会被拒绝；停止仍可执行。</div>
      <div v-if="operable && link.origin === 'live'" class="recording-note" data-testid="mission-no-executor">实艇执行器尚未接入：开始任务会被艇端以“执行器不可用”拒绝，本页不提供开始；停止与查询照常可用。</div>
      <dl class="compact-details">
        <div><dt>当前任务</dt><dd class="mono break-word">{{ mission?.mission_id ?? '无' }}</dd></div>
        <div><dt>状态</dt><dd :class="mission ? (isTerminal(mission.state) ? 'tone-ok' : missionActive ? 'tone-warn' : 'tone-bad') : ''" data-testid="mission-state">
          {{ mission ? (missionStateLabels[mission.state] ?? mission.state) + (isTerminal(mission.state) ? '（终态）' : missionActive ? '（进行中）' : '') : '—' }}</dd></div>
        <div><dt>恢复</dt><dd>{{ mission?.recovery ? recoveryLabels[mission.recovery] ?? mission.recovery : '—' }}</dd></div>
        <div v-if="mission?.stop_ack && mission.stop_ack !== 'none'"><dt>停止确认</dt><dd>{{ ackLabels[mission.stop_ack] ?? mission.stop_ack }}</dd></div>
        <div v-if="mission?.recovery_ack && mission.recovery_ack !== 'none'"><dt>上浮确认</dt><dd>{{ ackLabels[mission.recovery_ack] ?? mission.recovery_ack }}</dd></div>
        <div><dt>原因</dt><dd class="break-word">{{ mission?.reason ?? '—' }}</dd></div>
        <div><dt>目标（home 系）</dt><dd class="mono">{{ goalText(mission?.goal) }}</dd></div>
        <div><dt>艇端启动</dt><dd class="mono break-word">{{ link.boot_id ?? '—' }}</dd></div>
      </dl>

      <div v-if="!operable" class="recording-note" data-testid="mission-readonly">
        只读：任务链路来源 {{ link.origin }} 与遥测来源 {{ vehicleOrigin }} 不一致或不支持命令，本页不提供操作。
      </div>
      <template v-else>
        <div class="mission-ownership">
          <span :class="owned ? 'tone-ok' : phase === 'refused' || phase === 'lost' ? 'tone-warn' : 'tone-muted'" data-testid="mission-ownership">{{ phaseLabels[phase] }}</span>
          <button v-if="!owned" class="text-button" :disabled="phase === 'connecting' || !coreLive" data-testid="mission-acquire" @click="control.acquire()">获取操作权</button>
          <button v-else class="text-button" :disabled="!!pending" data-testid="mission-release" @click="control.release()">释放操作权</button>
        </div>
        <div v-if="message" class="inline-alert">{{ message }}</div>
        <p class="recording-note">关闭或刷新本页只释放操作权，不会停止艇端任务；任务由台站后台心跳维持。</p>

        <template v-if="owned">
          <div class="section-caption"><span>开始新任务</span><span>frame_id = home · 单位 m</span></div>
          <div class="mission-goal">
            <label>x_m <input v-model="goalX" inputmode="decimal" :disabled="confirmingStart" /></label>
            <label>y_m <input v-model="goalY" inputmode="decimal" :disabled="confirmingStart" /></label>
            <label>z_m <input v-model="goalZ" inputmode="decimal" :disabled="confirmingStart" /></label>
          </div>
          <div class="mission-actions">
            <template v-if="!confirmingStart">
              <button class="text-button" :disabled="!canSend || !goal || missionActive || !autonomous" data-testid="mission-start" @click="confirmingStart = true">开始任务…</button>
            </template>
            <template v-else>
              <span class="tone-warn">确认前往 {{ goalText(goal ?? undefined) }}？</span>
              <button class="text-button" :disabled="!canSend" data-testid="mission-start-confirm" @click="confirmStart">确认开始</button>
              <button class="text-button" @click="confirmingStart = false">取消</button>
            </template>
            <button class="text-button" :disabled="!canSend || !missionActive" data-testid="mission-stop" @click="stopCurrent">停止当前任务</button>
            <button class="text-button tone-bad" :disabled="!canSend" data-testid="mission-stop-active" title="不带任务 ID，停止艇端任何正在执行的任务" @click="issue('stop_active', {})">全局停止</button>
          </div>
          <div class="section-caption"><span>按任务 ID 查询</span><span>最近 {{ recentIds.length }} 个</span></div>
          <div class="mission-actions">
            <input v-model="queryId" class="mission-query" list="mission-recent-ids" placeholder="mission-…" data-testid="mission-query-id" />
            <datalist id="mission-recent-ids"><option v-for="id in recentIds" :key="id" :value="id" /></datalist>
            <button class="text-button" :disabled="!canSend" data-testid="mission-query" @click="query">查询</button>
          </div>
        </template>
      </template>

      <div v-if="pending" class="recording-note" data-testid="mission-pending">等待艇端应答：{{ pending.op }}{{ 'mission_id' in pending ? ' · ' + pending.mission_id : '' }}</div>
      <div v-if="unresolved" class="inline-alert" data-testid="mission-unresolved">
        结果待核（{{ unresolved.at }}）：{{ unresolved.command.op }}{{ 'mission_id' in unresolved.command ? ' · ' + unresolved.command.mission_id : '' }} — {{ unresolved.reason }}。命令不会自动重发。
        <button v-if="owned && 'mission_id' in unresolved.command" class="text-button" :disabled="!canSend" @click="queryUnresolved">查询此任务</button>
      </div>
      <div v-if="localError" class="inline-alert">{{ localError }}</div>
      <div v-if="result" class="mission-result" data-testid="mission-result" :data-phase="result.view.phase">
        <span class="status-label" :class="'tone-' + result.view.tone">{{ resultPhaseLabels[result.view.phase] }}</span>
        <span>{{ result.at }} · {{ result.command.op }}</span>
        <span :class="'tone-' + result.view.tone">{{ result.view.text }}</span>
        <span v-if="result.view.mission" class="mono break-word">{{ result.view.mission.mission_id }} · {{ missionStateLabels[result.view.mission.state] ?? result.view.mission.state }}</span>
      </div>
    </div>
  </section>
</template>
