<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref } from 'vue'
import { projectTrack, type Track } from '../domain/track'

const props = defineProps<{ track: Track }>()
const area = ref<HTMLElement>()
const width = ref(600), height = ref(340)
const plot = computed(() => projectTrack(props.track.points, width.value, height.value))
let resize: ResizeObserver | undefined
onMounted(() => {
  resize = new ResizeObserver(([entry]) => {
    width.value = Math.max(1, entry.contentRect.width)
    height.value = Math.max(1, entry.contentRect.height)
  })
  if (area.value) resize.observe(area.value)
})
onUnmounted(() => resize?.disconnect())
</script>
<template>
  <div ref="area" class="relative-track" data-testid="relative-track">
    <svg width="100%" height="100%" role="img" aria-label="本次连接的 EKF 相对轨迹，北向上，东向右">
      <defs>
        <pattern id="metres" :width="plot.grid" :height="plot.grid" :x="plot.x0" :y="plot.y0" patternUnits="userSpaceOnUse">
          <path :d="'M0 ' + plot.grid + 'V0H' + plot.grid" fill="none" stroke="var(--grid)" stroke-width="1.4" />
        </pattern>
      </defs>
      <rect width="100%" height="100%" fill="url(#metres)" />
      <g v-if="plot.end">
        <path :d="plot.aidedPath" fill="none" stroke="var(--violet)" stroke-width="2.3" stroke-linecap="round" />
        <path :d="plot.driftPath" fill="none" stroke="var(--subdued)" stroke-width="1.8" />
        <g :transform="'translate(' + plot.x0 + ' ' + plot.y0 + ')'">
          <path d="M-7 0H7 M0 -7V7" stroke="var(--label)" />
          <text x="9" y="-8">原点</text>
        </g>
        <g v-if="track.live" :color="plot.end.aided ? 'var(--violet)' : 'var(--subdued)'" data-testid="track-position" :transform="'translate(' + plot.end.x + ' ' + plot.end.y + ')'">
          <circle r="7" fill="var(--map-bg)" stroke="currentColor" stroke-width="2" />
          <circle r="2.6" fill="currentColor" />
        </g>
      </g>
      <g class="map-keys">
      <g transform="translate(17 25)">
        <path d="M0 18V0L-4 6M0 0L4 6M0 18H17L12 14M17 18L12 22" stroke="var(--label)" fill="none" />
        <text x="-4" y="-5">北</text><text x="21" y="22">东</text>
      </g>
      <g transform="translate(18 87)" data-testid="track-scale">
        <path :d="'M0 -5V0H' + plot.grid + 'V-5'" stroke="var(--label)" fill="none" />
        <text :x="plot.grid / 2" y="-8" text-anchor="middle">{{ plot.metres }} m</text>
      </g>
      </g>
    </svg>
    <span class="map-key">相对轨迹 · 无底图<span v-if="track.live">　{{ plot.end?.aided ? 'GPS 辅助' : '惯性推算' }}</span></span>
    <p v-if="!plot.end">等待有效的 EKF 位置和原点</p>
    <p v-else-if="!track.live">位置更新中断，仅显示历史轨迹</p>
  </div>
</template>
<style scoped>
.relative-track { position:absolute; inset:0; background:var(--map-bg); overflow:hidden; pointer-events:none; }
text { font-size:11px; fill:var(--label); paint-order:stroke; stroke:var(--map-bg); stroke-width:3px; }
.map-key { position:absolute; left:calc(72px + var(--map-offset, 0px)); top:18px; font-size:12px; color:var(--label); }
.map-keys { transform:translateX(var(--map-offset, 0px)); }
.map-key span, p { color:var(--muted); }
p { position:absolute; inset:50% 0 auto; text-align:center; background:var(--map-bg); padding:6px; }
</style>
