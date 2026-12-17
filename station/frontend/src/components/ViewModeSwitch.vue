<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'

type Mode = 'video' | 'map'
const props = defineProps<{ mode: Mode }>()
const emit = defineEmits<{ select: [next: Mode] }>()
const labels = { video: '视频', map: '地图' } as const

// 只有 App 持有实际画面。预览位置在两个图标的中心之间，从 0（视频）到 1（地图）。
const preview = ref<number | null>(null)
const center = computed(() => 25 + 50 * (preview.value ?? (props.mode === 'video' ? 0 : 1)) + '%')
let drag: { rail: HTMLElement; id: number; startX: number; origin: number; distance: number } | null = null

function beginDrag(event: PointerEvent) {
  const target = event.target
  // 未选中的一侧交给原生单选按钮，点击、触摸轻点和键盘切换共用 change。
  if (drag || !event.isPrimary || event.button !== 0 || !(target instanceof HTMLInputElement) || !target.checked) return
  const rail = event.currentTarget as HTMLElement
  const distance = rail.getBoundingClientRect().width / 2
  if (!distance) return
  // 由轨道捕获指针，鼠标松手后的 click 不会落回原来的单选按钮。
  rail.setPointerCapture(event.pointerId)
  // 触摸按下时焦点可能在别处。仅在拖动期间监听 Esc，不强制聚焦或显示键盘焦点框。
  window.addEventListener('keydown', cancelOnEscape, true)
  const origin = props.mode === 'video' ? 0 : 1
  drag = { rail, id: event.pointerId, startX: event.clientX, origin, distance }
  preview.value = origin
}

function moveDrag(event: PointerEvent) {
  if (!drag || drag.id !== event.pointerId) return
  const offset = (event.clientX - drag.startX) / drag.distance
  preview.value = Math.min(1, Math.max(0, drag.origin + offset))
}

function cancelOnEscape(event: KeyboardEvent) {
  if (event.key === 'Escape') cancelDrag()
}

function cancelDrag(event?: PointerEvent) {
  if (!drag || (event && event.pointerId !== drag.id)) return
  window.removeEventListener('keydown', cancelOnEscape, true)
  const { rail, id } = drag
  drag = null
  preview.value = null
  if (rail.hasPointerCapture(id)) rail.releasePointerCapture(id)
}

function endDrag(event: PointerEvent) {
  if (!drag || drag.id !== event.pointerId) return
  const { rail } = drag
  moveDrag(event)
  const position = preview.value
  cancelDrag()
  if (document.hidden || !document.hasFocus() || position === null || position === 0.5) return
  const next = position > 0.5 ? 'map' : 'video'
  if (next === props.mode) return
  emit('select', next)
  if (rail.contains(document.activeElement)) {
    rail.querySelector<HTMLInputElement>(`[data-view-mode="${next}"]`)?.focus({ preventScroll: true })
  }
}

// 触控取消、失焦和切离主页都丢弃预览，不能在返回时补一次切换。
function discardPreview() { cancelDrag() }
onMounted(() => {
  window.addEventListener('blur', discardPreview)
  document.addEventListener('visibilitychange', discardPreview)
})
onBeforeUnmount(() => {
  window.removeEventListener('blur', discardPreview)
  document.removeEventListener('visibilitychange', discardPreview)
  cancelDrag()
})
</script>

<template>
  <div class="view-switch" role="radiogroup" aria-label="主画面"
       :class="{ dragging: preview !== null }" :style="{ '--thumb-x': center }"
       @pointerdown="beginDrag" @pointermove="moveDrag" @pointerup="endDrag"
       @pointercancel="cancelDrag" @lostpointercapture="cancelDrag" @focusout="cancelDrag()">
    <!-- 从圆片起手时只由拖动决定结果，阻止短拖后浏览器补点起点。另一侧仍可直接轻点。 -->
    <input v-for="(label, key) in labels" :key="key" type="radio" name="home-view-mode"
           :data-view-mode="key" :value="key" :aria-label="label" :title="label"
           @touchstart="mode === key && $event.preventDefault()"
           :checked="mode === key" @change="emit('select', key)" />
    <!-- 两层共用同一路径，圆片只改变覆盖区的底色和图标颜色。滑过中间时两个图标都能辨认。 -->
    <svg v-for="layer in ['symbols', 'thumb']" :key="layer" :class="layer"
         viewBox="0 0 72 36" aria-hidden="true" fill="none" stroke="currentColor"
         stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round">
      <rect x="8.5" y="11.5" width="12.5" height="13" rx="2" />
      <path d="M21 15.8 27.5 12v12L21 20.2Z" />
      <path d="M45 12.5 51 10l6 2.5 6-2.5v13.5L57 26l-6-2.5-6 2.5ZM51 10v13.5M57 12.5V26" />
    </svg>
  </div>
</template>
