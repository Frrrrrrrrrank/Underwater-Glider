<script setup lang="ts">
import type { PadConnection } from '../composables/useStationState'

defineProps<{ action: PadConnection }>()
</script>

<template>
  <div class="auv-connect">
    <button type="button" :disabled="action.disabled" :aria-busy="action.pending"
            @click="action.connect()">{{ action.label }}</button>
    <small v-if="action.error" role="alert">{{ action.error }}</small>
  </div>
</template>

<style scoped>
.auv-connect { display:grid; justify-items:end; gap:5px; margin-left:auto; max-width:100%; }
.auv-connect button {
  min-height:31px; padding:5px 15px; border:1px solid var(--violet); border-radius:9px;
  background:var(--violet); color:var(--bg); font:inherit; font-size:13px; font-weight:600;
  line-height:1.35; white-space:nowrap; cursor:pointer;
}
.auv-connect button:enabled:hover { background:var(--primary-fill); color:var(--primary-text); }
.auv-connect button:enabled:active { background:var(--selected); color:var(--selected-text); }
.auv-connect button:focus-visible { outline:2px solid var(--violet); outline-offset:3px; }
.auv-connect button:disabled {
  background:var(--selected); border-color:var(--selected-edge); color:var(--selected-text); opacity:1; cursor:default;
}
.auv-connect small { max-width:17em; color:var(--amber); font-size:12px; line-height:1.45; text-align:right; }
</style>
