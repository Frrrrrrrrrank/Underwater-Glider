<script setup lang="ts">
import { computed } from 'vue'
import type { GroundStationSnapshot, TelemetrySample } from '../types'
import {
  formatValue, originLabels, rovConditions, sampleStatus, sampleStatusLabels, sampleStatusTone, sourceTimeLabel,
  unitOf, vehicleTypeLabels, type VehicleIdentity,
} from '../domain/vehicle'

const props = defineProps<{
  snapshot: GroundStationSnapshot | null
  telemetry: Record<string, TelemetrySample>
  coreLive: boolean
  vehicle: VehicleIdentity
}>()

const link = computed(() => props.snapshot?.device_link ?? null)
const required = computed(() => props.snapshot?.state.required_topics ?? [])
const conditions = computed(() => rovConditions({
  coreLive: props.coreLive, linkStatus: link.value?.status ?? 'unknown', linkError: link.value?.last_error ?? null,
  telemetry: props.telemetry, required: required.value,
}))
// 必需观测排前，其余按上游给出的名称排序；未收到的必需项也占一行。
const sampleNames = computed(() => {
  const names = new Set([...required.value, ...Object.keys(props.telemetry).sort()])
  return Array.from(names)
})
function timeText(value: string | null | undefined) {
  if (!value) return '—'
  const parsed = new Date(value)
  return Number.isFinite(parsed.getTime()) ? parsed.toLocaleTimeString('zh-CN', { hour12: false }) : value
}
const shortId = (value: string | null | undefined) => value ? (value.length > 18 ? value.slice(0, 18) + '…' : value) : '—'
</script>

<template>
  <div class="rov-view" data-testid="rov-view" :data-vehicle-type="vehicle.type">
    <section class="panel rov-condition-panel" data-testid="rov-conditions">
      <header class="panel-heading"><h2>艇况判定</h2><span class="panel-meta">由外向内：浏览器 → 台站链路 → 导航 → 各观测</span></header>
      <ul class="rov-conditions">
        <li v-for="item in conditions" :key="item.kind" :data-kind="item.kind">
          <strong :class="'tone-' + item.tone">{{ item.title }}</strong><span>{{ item.detail }}</span>
        </li>
      </ul>
    </section>

    <section class="panel rov-identity-panel">
      <header class="panel-heading"><h2>{{ vehicleTypeLabels[vehicle.type] }} · {{ vehicle.id }}</h2><span class="panel-meta">{{ originLabels[vehicle.origin] }}</span></header>
      <div class="panel-scroll">
        <dl class="compact-details">
          <div><dt>链路</dt><dd :class="link?.status === 'connected' ? 'tone-ok' : 'tone-warn'">{{ link?.status ?? '—' }} · {{ link?.transport ?? '—' }}</dd></div>
          <div><dt>对端</dt><dd class="mono">{{ link?.peer ?? '—' }}</dd></div>
          <div><dt>艇端启动</dt><dd class="mono" :title="vehicle.boot_id">{{ shortId(vehicle.boot_id) }}</dd></div>
          <div><dt>帧序号</dt><dd class="mono">{{ vehicle.seq ?? '—' }}</dd></div>
          <div><dt>连接于</dt><dd>{{ timeText(link?.connected_at) }}</dd></div>
          <div><dt>最近接收</dt><dd>{{ timeText(link?.last_rx_at) }}</dd></div>
          <div v-if="link?.last_error"><dt>最近错误</dt><dd class="tone-warn break-word">{{ link.last_error }}</dd></div>
        </dl>
        <p class="panel-note">年龄 = 网关收到该观测后经过的时长（台站与浏览器继续累加），不与两机墙钟相减。源时间按各自时基显示，仅供同一时基内比较。</p>
      </div>
    </section>

    <section class="panel rov-samples-panel" data-testid="rov-samples">
      <header class="panel-heading"><h2>观测样本</h2><span class="panel-meta">必需：{{ required.join('、') || '—' }}</span></header>
      <div class="panel-scroll rov-sample-list">
        <article v-for="name in sampleNames" :key="name" class="rov-sample" :data-sample="name" :data-status="sampleStatus(telemetry[name])">
          <header>
            <strong>{{ name }}<small v-if="required.includes(name)"> 必需</small></strong>
            <span class="status-label" :class="'tone-' + sampleStatusTone[sampleStatus(telemetry[name])]">{{ sampleStatusLabels[sampleStatus(telemetry[name])] }}</span>
          </header>
          <template v-if="telemetry[name]">
            <div class="rov-sample-meta">
              <span>年龄 {{ telemetry[name].age_ms }} / {{ telemetry[name].stale_after_ms }} ms</span>
              <span>源时间 {{ sourceTimeLabel(telemetry[name]) }}</span>
              <span v-if="telemetry[name].quality?.reasons.length" class="tone-warn">{{ telemetry[name].quality?.reasons.join('；') }}</span>
            </div>
            <table class="data-table">
              <tbody>
                <tr v-for="(value, key) in telemetry[name].data" :key="key" :data-invalid="String(key) in (telemetry[name].invalid_fields ?? {}) || undefined">
                  <th class="mono">{{ key }}</th>
                  <!-- 过期或上游判无效的字段只保留诊断值，置灰并在悬停提示原因。 -->
                  <td class="numeric mono" :class="{ unavailable: !telemetry[name].fresh || String(key) in (telemetry[name].invalid_fields ?? {}) }"
                      :title="telemetry[name].invalid_fields?.[String(key)]">{{ formatValue(String(key), value) }}</td>
                  <td class="subtle">{{ unitOf(String(key)) }}</td>
                </tr>
                <tr v-if="!Object.keys(telemetry[name].data).length"><td colspan="3" class="subtle">样本无数值（上游判定无效时不下发数值）</td></tr>
              </tbody>
            </table>
          </template>
        </article>
        <div v-if="!sampleNames.length" class="empty-message">尚未收到任何观测</div>
      </div>
    </section>

    <slot name="mission" />
  </div>
</template>
