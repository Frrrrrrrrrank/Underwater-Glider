<script setup lang="ts">
import { computed } from 'vue'
import type { TelemetrySample } from '../types'
import { navigationSummary } from '../domain/monitoring'
const props = defineProps<{ telemetry: Record<string, TelemetrySample> }>()
const navigation = computed(() => navigationSummary(props.telemetry))
</script>
<template>
  <div class="navigation-status" data-testid="navigation-status">
    <div class="monitor-caption"><span>位置与定位</span><small>{{ navigation.source }}</small></div>
    <dl class="monitor-rows"><div v-for="row in navigation.rows" :key="row.key"><dt>{{ row.label }}</dt><dd :data-testid="'navigation-' + row.key" :class="'tone-' + (row.tone ?? 'muted')">{{ row.value }}</dd></div></dl>
  </div>
</template>
<style scoped>
.monitor-caption { display: flex; justify-content: space-between; margin-bottom: 8px; font-size: 13px; }
.monitor-caption small { color: var(--muted); font: 10px Consolas, monospace; }
.monitor-rows > div { display: flex; justify-content: space-between; align-items: baseline; gap: 8px; padding: 9px 0; border-bottom: 1px solid var(--line); }
.monitor-rows dt { color: var(--muted); font-size: 12px; white-space: nowrap; }
.monitor-rows dd { text-align: right; overflow-wrap: anywhere; font-size: 12px; font-variant-numeric: tabular-nums; }
@media (max-height: 800px) { .monitor-rows > div { padding-block: 7px; } }
</style>
