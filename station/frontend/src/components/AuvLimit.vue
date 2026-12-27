<script setup lang="ts">
import { ref, watch } from 'vue'
import type { PowerLimit } from '../composables/useStationState'

const props = defineProps<{ limit: PowerLimit }>()
// 左边显示艇端回报的当前值，输入框是准备设定的数。艇端数值变化后输入框跟着对齐。
const draft = ref<number | ''>('')
watch(() => props.limit.percent, value => { if (value !== null) draft.value = value }, { immediate: true })
</script>

<template>
  <form class="auv-limit" data-testid="auv-limit" @submit.prevent="draft !== '' && limit.set(draft)">
    <div>限幅 <b class="mono" data-testid="auv-limit-current">{{ limit.percent === null ? '—' : limit.percent + '%' }}</b></div>
    <label><input v-model.number="draft" type="number" min="1" max="100" step="1" required
                  :disabled="limit.hint !== null" aria-label="新的限幅，1 到 100" /> %</label>
    <button type="submit" :disabled="limit.hint !== null || draft === limit.percent">设定</button>
    <small v-if="limit.hint">{{ limit.hint }}</small>
  </form>
</template>

<style scoped>
.auv-limit { display:flex; flex-wrap:wrap; align-items:center; gap:5px 10px; color:var(--label); font-size:12px; }
.auv-limit b { color:var(--text); font-size:14px; font-weight:600; }
.auv-limit input { width:58px; padding:4px 6px; color:var(--text); background:var(--bg); border:1px solid var(--outline); border-radius:6px; font-size:14px; }
.auv-limit button { min-height:28px; padding:3px 13px; color:var(--selected-text); background:var(--selected); border:1px solid var(--selected-edge); border-radius:9px; font-size:13px; cursor:pointer; }
.auv-limit button:enabled:hover { background:var(--pressed); }
.auv-limit :is(input,button):disabled { opacity:.5; cursor:default; }
.auv-limit small { color:var(--muted); font-size:12px; }
</style>
