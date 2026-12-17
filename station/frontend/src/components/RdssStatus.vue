<script setup lang="ts">
import { computed } from 'vue'
import type { TelemetrySample } from '../types'
import { rdssRows } from '../domain/monitoring'
const props = defineProps<{ sample?: TelemetrySample }>()
const rows = computed(() => rdssRows(props.sample))
</script>
<template>
  <div class="rdss-status" data-testid="rdss-status">
    <div class="monitor-caption"><span>北斗短报文</span><small>{{ !sample ? '未收到' : sample.fresh ? 'UGRDS' : '数据过期' }}</small></div>
    <dl class="monitor-rows"><div v-for="row in rows" :key="row.key"><dt>{{ row.label }}</dt><dd :data-testid="'rdss-' + row.key" :class="'tone-' + (row.tone ?? 'muted')">{{ row.value }}</dd></div></dl>
  </div>
</template>
<style scoped>
.monitor-caption { display: flex; justify-content: space-between; margin-bottom: 8px; font-size: 13px; }
.monitor-caption small { color: var(--muted); font-size: 10px; }
.monitor-rows > div { display: flex; justify-content: space-between; align-items: baseline; gap: 8px; padding: 9px 0; border-bottom: 1px solid var(--line); }
.monitor-rows dt { color: var(--muted); font-size: 12px; white-space: nowrap; }
.monitor-rows dd { text-align: right; overflow-wrap: anywhere; font-size: 12px; font-variant-numeric: tabular-nums; }
@media (max-height: 800px) { .monitor-rows > div { padding-block: 7px; } }
</style>
