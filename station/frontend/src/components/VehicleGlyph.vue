<script setup lang="ts">
import { computed } from 'vue'
import type { VehicleIdentity } from '../types'

const props = defineProps<{ vehicle: VehicleIdentity | null; connected: boolean }>()
const model = computed(() => props.vehicle?.model)
const label = computed(() => model.value === 'Glider' ? 'Glider · 水下滑翔机'
  : model.value === 'AUV2' ? 'AUV2 · 八推进器' : props.connected ? '设备已连接，等待识别' : '未识别艇型，等待设备连接')
</script>

<template>
  <span class="vehicle-glyph" :title="label" :aria-label="label" role="img"
        data-testid="vehicle-glyph" :data-model="model ?? 'unknown'">
    <svg viewBox="0 0 24 24" aria-hidden="true" stroke="currentColor" stroke-linecap="round"
         stroke-linejoin="round" stroke-width="1.55" fill="none">
      <path v-if="!model" stroke-width="1.85" d="M8 16l1.9-1.9M14.1 9.9 16 8 M11 5.5l1.9-1.9a5.3 5.3 0 0 1 7.5 7.5L18.5 13M13 18.5l-1.9 1.9a5.3 5.3 0 0 1-7.5-7.5L5.5 11M2.8 2.8l18.4 18.4" />
      <template v-else>
        <path v-if="model === 'Glider'" d="M2 10.3 5.45 8.45H17.35C19.8 8.45 21.5 9.85 22.5 11.1Q20.6 13.6 17.35 13.6H13.5M6.15 12.55 2 11.7Z M5.45 8.45 3.3 4.15 8.65 8.45M14.1 11.15 9.55 15.1H6.55L10.35 11.15Z M17.3 8.45V13.6"/>
        <g v-else>
          <path d="M8 7.4V5.8H16V14.8H8V7.4Z M5 5.15H2.25 M19 5.15H21.75 M8 10.1H16"/>
          <g v-for="x in [4.7,19.3]" :key="x">
            <circle :cx="x" cy="10.6" r="3.15" stroke-width="1.7"/>
            <circle :cx="x" cy="10.6" r="1.05" stroke="none" fill="currentColor"/>
          </g>
        </g>
        <path d="M1.6 18.6Q4.2 16.4 6.8 18.6T12 18.6T17.2 18.6T22.4 18.6" stroke-width="1.45"/>
      </template>
    </svg>
  </span>
</template>
<style scoped>
.vehicle-glyph { width:24px; height:24px; display:inline-flex; color:var(--text); }
.vehicle-glyph[data-model=unknown] { color:var(--label); }
</style>
