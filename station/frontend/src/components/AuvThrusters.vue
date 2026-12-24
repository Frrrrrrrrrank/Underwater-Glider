<script lang="ts">
// 推进器逐桨回显的纯计算与防御逻辑，保持独立可测且不做混控推算。
const CHANNEL_COUNT = 8
const FULL_SCALE = 1000

/**
 * 校验整帧八路回显：仅接受长度为 8 且全为 [-1000, 1000] 整数的数组。
 * 任一通道缺失、非整数、越界或数组长度不符时，整帧视为失效并返回 null。
 */
export function normalizeValues(values: readonly number[] | null | undefined): readonly number[] | null {
  if (!Array.isArray(values) || values.length !== CHANNEL_COUNT) return null
  const normalized: number[] = new Array(CHANNEL_COUNT)
  for (let i = 0; i < CHANNEL_COUNT; i++) {
    const value = values[i]
    if (typeof value !== 'number' || !Number.isInteger(value) || value < -FULL_SCALE || value > FULL_SCALE) {
      return null
    }
    normalized[i] = value === 0 ? 0 : value
  }
  return normalized
}

/**
 * 将单路回显整数映射为局部亮层透明度。
 * 有效非零按绝对幅值单调增亮（约 0.512–0.88），零、无效或越界立即返回 0。
 */
export function lightLevel(value: number | null | undefined, valid = true): number {
  if (!valid || typeof value !== 'number' || !Number.isInteger(value) || value === 0 || value < -FULL_SCALE || value > FULL_SCALE) {
    return 0
  }
  return 0.5 + 0.38 * Math.sqrt(Math.abs(value) / FULL_SCALE)
}

/**
 * 仅在当前有效八路读数自身构成明确对称证据时给出分组方向说明；
 * 单桨、不对称、全零或无效帧立即返回空字符串，避免无证据推断。
 */
export function groupDirectionHint(
  values: readonly number[] | null | undefined,
  group: 'horizontal' | 'vertical',
): string {
  const frame = normalizeValues(values)
  if (!frame) return ''
  if (group === 'horizontal') {
    const [t1, t2, t3, t4] = frame
    if (t1 === 0 && t2 === 0 && t3 === 0 && t4 === 0) return ''
    if (t1 !== t3 || t2 !== t4) return ''
    if (t1 === t2) return t1 > 0 ? '四桨前推' : '四桨后推'
    if (t1 === -t2) return t2 > 0 ? '左舷前推，右舷后推' : '右舷前推，左舷后推'
    return '进退与偏航混控'
  }
  const t5 = frame[4]
  const t6 = frame[5]
  const t7 = frame[6]
  const t8 = frame[7]
  if (t5 === 0 && t6 === 0 && t7 === 0 && t8 === 0) return ''
  if (t5 === t6 && t6 === t7 && t7 === t8) return t5 > 0 ? '四桨上推' : '四桨下推'
  if (t5 === -t8 && t6 === -t7) {
    if (t5 === t6) return t5 < 0 ? '前桨下推，后桨上推' : '前桨上推，后桨下推'
    if (t5 === t7) return t5 < 0 ? '右舷下推，左舷上推' : '左舷下推，右舷上推'
    return '俯仰与横滚混控'
  }
  return ''
}
</script>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { formatAxis } from '../domain/vehicle'
import projection from '../assets/auv2/projection.json'
import darkBody from '../assets/auv2/dark/body.png'
import darkCompact from '../assets/auv2/dark/compact.png'
import darkT1 from '../assets/auv2/dark/T1.png'
import darkT2 from '../assets/auv2/dark/T2.png'
import darkT3 from '../assets/auv2/dark/T3.png'
import darkT4 from '../assets/auv2/dark/T4.png'
import darkT5 from '../assets/auv2/dark/T5.png'
import darkT6 from '../assets/auv2/dark/T6.png'
import darkT7 from '../assets/auv2/dark/T7.png'
import darkT8 from '../assets/auv2/dark/T8.png'
import dayBody from '../assets/auv2/day/body.png'
import dayCompact from '../assets/auv2/day/compact.png'
import dayT1 from '../assets/auv2/day/T1.png'
import dayT2 from '../assets/auv2/day/T2.png'
import dayT3 from '../assets/auv2/day/T3.png'
import dayT4 from '../assets/auv2/day/T4.png'
import dayT5 from '../assets/auv2/day/T5.png'
import dayT6 from '../assets/auv2/day/T6.png'
import dayT7 from '../assets/auv2/day/T7.png'
import dayT8 from '../assets/auv2/day/T8.png'

type ThemeAssets = {
  body: string
  compact: string
  thrusters: readonly [string, string, string, string, string, string, string, string]
}

const themeAssets: Record<'dark' | 'day', ThemeAssets> = {
  dark: {
    body: darkBody,
    compact: darkCompact,
    thrusters: [darkT1, darkT2, darkT3, darkT4, darkT5, darkT6, darkT7, darkT8],
  },
  day: {
    body: dayBody,
    compact: dayCompact,
    thrusters: [dayT1, dayT2, dayT3, dayT4, dayT5, dayT6, dayT7, dayT8],
  },
}

const props = withDefaults(defineProps<{
  values: readonly number[] | null
  compact?: boolean
}>(), {
  compact: false,
})

function readDocumentTheme(): 'dark' | 'day' {
  if (typeof document === 'undefined') return 'dark'
  return document.documentElement.dataset.theme === 'daylight' ? 'day' : 'dark'
}

const theme = ref<'dark' | 'day'>(readDocumentTheme())
let themeObserver: MutationObserver | undefined

function syncTheme() {
  theme.value = readDocumentTheme()
}

onMounted(() => {
  syncTheme()
  if (typeof MutationObserver !== 'undefined' && typeof document !== 'undefined') {
    themeObserver = new MutationObserver(syncTheme)
    themeObserver.observe(document.documentElement, {
      attributes: true,
      attributeFilter: ['data-theme'],
    })
  }
})

onBeforeUnmount(() => {
  themeObserver?.disconnect()
  themeObserver = undefined
})

const frame = computed(() => normalizeValues(props.values))
const frameValid = computed(() => frame.value !== null)
const page = computed(() => (props.compact ? projection.pages.home : projection.pages.gamepad))
const activeAssets = computed(() => themeAssets[theme.value])
const bodySrc = computed(() => (props.compact ? activeAssets.value.compact : activeAssets.value.body))

const headLabel = computed(() => {
  const margin = props.compact ? 18 : 57
  return { x: page.value.w - margin, y: props.compact ? 13 : 16 }
})

const tailLabel = computed(() => {
  const margin = props.compact ? 18 : 57
  return { x: margin, y: page.value.h - (props.compact ? 18 : 20) }
})

const channels = computed(() => {
  const current = frame.value
  const valid = frameValid.value
  const glowImages = activeAssets.value.thrusters
  return page.value.motors.map((motor, index) => {
    const raw = current ? current[index] : null
    const level = lightLevel(raw, valid)
    const text = formatAxis(raw)
    const part = projection.parts[index]
    return {
      n: motor.n,
      raw,
      level,
      lit: level > 0,
      text,
      longText: text.length >= 6,
      title: part ? `${part.id} ${part.position}${part.type}` : `T${motor.n}`,
      glowSrc: glowImages[index],
      motor,
    }
  })
})

const groups = computed(() => [
  {
    key: 'horizontal' as const,
    label: '水平桨',
    hint: groupDirectionHint(frame.value, 'horizontal'),
    items: channels.value.slice(0, 4),
  },
  {
    key: 'vertical' as const,
    label: '垂直桨',
    hint: groupDirectionHint(frame.value, 'vertical'),
    items: channels.value.slice(4, 8),
  },
])
</script>

<template>
  <section
    class="auv-thrusters"
    :class="{ compact, invalid: !frameValid }"
    data-testid="auv-thrusters"
    :data-compact="compact"
    :data-valid="frameValid"
    :data-theme="theme"
    aria-label="AUV2 八路推进器回显"
  >
    <div class="model-stage">
      <svg
        class="model-svg"
        :viewBox="`0 0 ${page.w} ${page.h}`"
        role="img"
        aria-label="AUV2 C 斜俯视，机头在右上，机尾在左下，按 T1 至 T8 对应八路回显"
      >
        <image
          class="model-body"
          data-testid="auv-model-body"
          :href="bodySrc"
          :x="page.rect[0]"
          :y="page.rect[1]"
          :width="page.rect[2]"
          :height="page.rect[3]"
          preserveAspectRatio="none"
          :style="{ opacity: frameValid ? 1 : 0.48 }"
        />
        <image
          v-for="ch in channels"
          :key="'glow-' + ch.n"
          class="thruster-glow"
          :class="{ 'is-lit': ch.lit }"
          :data-thruster-glow="ch.n"
          :data-lit="ch.lit"
          :data-level="ch.level.toFixed(4)"
          :href="ch.glowSrc"
          :x="ch.motor.box[0]"
          :y="ch.motor.box[1]"
          :width="ch.motor.box[2]"
          :height="ch.motor.box[3]"
          preserveAspectRatio="none"
          :style="{ opacity: ch.level }"
        />
        <g
          v-for="ch in channels"
          :key="'callout-' + ch.n"
          class="callout"
          :class="{ 'is-lit': ch.lit }"
          :data-callout="ch.n"
          :data-lit="ch.lit"
        >
          <line
            :x1="ch.motor.ax"
            :y1="ch.motor.ay"
            :x2="ch.motor.ex"
            :y2="ch.motor.ey"
            :stroke-width="ch.lit ? 1.25 : 0.9"
            stroke-linecap="round"
          />
          <circle :cx="ch.motor.ax" :cy="ch.motor.ay" :r="ch.lit ? 1.6 : 1.2" />
          <text
            class="callout-label"
            :x="ch.motor.tx"
            :y="ch.motor.ty"
            text-anchor="middle"
            dominant-baseline="central"
          >T{{ ch.n }}</text>
        </g>
        <text
          class="end-label head-label"
          :x="headLabel.x"
          :y="headLabel.y"
          text-anchor="middle"
          dominant-baseline="central"
        >机头</text>
        <text
          class="end-label tail-label"
          :x="tailLabel.x"
          :y="tailLabel.y"
          text-anchor="middle"
          dominant-baseline="central"
        >机尾</text>
      </svg>
    </div>

    <div class="thruster-groups">
      <div
        v-for="group in groups"
        :key="group.key"
        class="thruster-group"
        :data-group="group.key"
      >
        <div class="group-head">
          <span class="group-title">{{ group.label }}</span>
          <span
            v-if="group.hint"
            class="group-hint"
            :data-testid="'auv-hint-' + group.key"
          >{{ group.hint }}</span>
        </div>
        <div class="thruster-row" role="list" :aria-label="group.label + '读数'">
          <div
            v-for="item in group.items"
            :key="item.n"
            class="thruster-cell"
            :class="{ 'is-lit': item.lit }"
            role="listitem"
            :title="item.title"
            :data-testid="'auv-thruster-' + item.n"
            :data-thruster="item.n"
            :data-lit="item.lit"
            :data-value="item.raw ?? ''"
          >
            <span class="thruster-id">T{{ item.n }}</span>
            <strong class="thruster-val" :class="{ 'is-long': item.longText }">{{ item.text }}</strong>
          </div>
        </div>
      </div>
    </div>
  </section>
</template>

<style scoped>
.auv-thrusters {
  width: 100%;
  min-width: 0;
  container-type: inline-size;
  color: var(--text);
}

.model-stage {
  width: 100%;
  line-height: 0;
}

.model-svg {
  display: block;
  width: 100%;
  height: auto;
  overflow: visible;
}

.model-body {
  pointer-events: none;
}

/* 有效非零约 120 ms 渐亮；归零或失效时去掉过渡立即熄灭，无呼吸循环。 */
.thruster-glow {
  pointer-events: none;
  opacity: 0;
  transition: none;
}

.thruster-glow.is-lit {
  transition: opacity 120ms cubic-bezier(0.215, 0.61, 0.355, 1);
}

.callout line {
  stroke: var(--subdued);
  transition: none;
}

.callout circle {
  fill: var(--subdued);
  transition: none;
}

.callout-label {
  font-family: "Cascadia Mono", Consolas, monospace;
  font-size: 14px;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
  fill: var(--label);
  transition: none;
}

.auv-thrusters.compact .callout-label {
  font-size: 12px;
}

.auv-thrusters.invalid .callout-label {
  fill: var(--subdued);
}

.callout.is-lit line {
  stroke: var(--reticle);
  transition: stroke 120ms cubic-bezier(0.215, 0.61, 0.355, 1);
}

.callout.is-lit circle {
  fill: var(--reticle);
  transition: fill 120ms cubic-bezier(0.215, 0.61, 0.355, 1);
}

.callout.is-lit .callout-label {
  fill: var(--reticle);
  font-weight: 700;
  transition: fill 120ms cubic-bezier(0.215, 0.61, 0.355, 1);
}

.end-label {
  font-family: "Microsoft YaHei", "Segoe UI", sans-serif;
  font-size: 14px;
  font-weight: 500;
  user-select: none;
}

.auv-thrusters.compact .end-label {
  font-size: 12px;
}

.head-label {
  fill: var(--text);
  font-weight: 600;
}

.tail-label {
  fill: var(--label);
}

.thruster-groups {
  border-top: 1px solid var(--line);
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding-top: 4px;
}

.auv-thrusters.compact .thruster-groups {
  gap: 4px;
  padding-top: 3px;
}

.thruster-group {
  min-width: 0;
}

.group-head {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 2px 10px;
  min-height: 20px;
  padding: 0 2px;
  font-size: 12px;
  line-height: 1.35;
}

.auv-thrusters.compact .group-head {
  min-height: 19px;
}

.group-title {
  color: var(--muted);
  font-weight: 500;
  white-space: nowrap;
}

.group-hint {
  color: var(--reticle);
  font-weight: 500;
  text-align: right;
  margin-left: auto;
}

.thruster-row {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  align-items: center;
  margin-top: 3px;
  min-height: 31px;
}

.auv-thrusters.compact .thruster-row {
  min-height: 28px;
}

.thruster-cell {
  position: relative;
  min-width: 0;
  display: flex;
  align-items: baseline;
  gap: 10px;
  padding: 0 6px 0 14px;
  font-family: "Cascadia Mono", Consolas, monospace;
  font-variant-numeric: tabular-nums;
}

.thruster-cell:first-child {
  padding-left: 10px;
}

.thruster-cell:not(:first-child)::before {
  content: "";
  position: absolute;
  left: 0;
  top: 50%;
  width: 1px;
  height: 17px;
  transform: translateY(-50%);
  background: var(--line);
}

.auv-thrusters.compact .thruster-cell {
  gap: 4px;
  padding: 0 3px 0 6px;
}

.auv-thrusters.compact .thruster-cell:first-child {
  padding-left: 2px;
}

.auv-thrusters.compact .thruster-cell:not(:first-child)::before {
  height: 13px;
}

.thruster-id {
  flex-shrink: 0;
  font-size: 15px;
  font-weight: 500;
  line-height: 1.2;
  color: var(--label);
}

.auv-thrusters.compact .thruster-id {
  font-size: 12px;
}

.thruster-val {
  min-width: 0;
  font-size: 17px;
  font-weight: 500;
  line-height: 1.2;
  color: var(--text);
  white-space: nowrap;
}

.auv-thrusters.compact .thruster-val {
  font-size: 13.5px;
}

.auv-thrusters.compact .thruster-val.is-long {
  font-size: 12px;
}

.thruster-cell.is-lit .thruster-val {
  color: var(--reticle);
  font-weight: 700;
}

.auv-thrusters.invalid .thruster-val {
  color: var(--muted);
}

/* 宽版在中等容器下平滑收紧间距与字号，防止 ±99.9%、−100% 折行或挤碰。 */
@container (max-width: 460px) {
  .thruster-cell {
    gap: 6px;
    padding: 0 4px 0 9px;
  }

  .thruster-cell:first-child {
    padding-left: 4px;
  }

  .thruster-id {
    font-size: 13px;
  }

  .thruster-val {
    font-size: 14px;
  }

  .thruster-val.is-long {
    font-size: 13px;
  }
}

@container (max-width: 340px) {
  .thruster-cell {
    gap: 4px;
    padding: 0 3px 0 6px;
  }

  .thruster-cell:first-child {
    padding-left: 2px;
  }

  .thruster-cell:not(:first-child)::before {
    height: 13px;
  }

  .thruster-id {
    font-size: 12px;
  }

  .thruster-val {
    font-size: 13px;
  }

  .thruster-val.is-long {
    font-size: 12px;
  }
}

/* 窄栏（如 <=268px）改为桨号与读数上下排布，保证 ±99.9%、−100% 完整单行显示。 */
@container (max-width: 268px) {
  .thruster-cell,
  .auv-thrusters.compact .thruster-cell {
    flex-direction: column;
    align-items: flex-start;
    gap: 1px;
    padding: 2px 3px 2px 7px;
  }

  .thruster-cell:first-child,
  .auv-thrusters.compact .thruster-cell:first-child {
    padding-left: 2px;
  }

  .thruster-cell:not(:first-child)::before,
  .auv-thrusters.compact .thruster-cell:not(:first-child)::before {
    height: 22px;
  }

  .thruster-id,
  .auv-thrusters.compact .thruster-id {
    font-size: 11px;
    line-height: 1.15;
  }

  .thruster-val,
  .auv-thrusters.compact .thruster-val {
    font-size: 12.5px;
    line-height: 1.2;
  }

  .thruster-val.is-long,
  .auv-thrusters.compact .thruster-val.is-long {
    font-size: 11.5px;
  }
}

/* 极窄小屏改为每组两列两行，避免四列强挤。 */
@container (max-width: 205px) {
  .thruster-row {
    grid-template-columns: repeat(2, minmax(0, 1fr));
    row-gap: 4px;
  }

  .thruster-cell:nth-child(odd),
  .auv-thrusters.compact .thruster-cell:nth-child(odd) {
    padding-left: 2px;
  }

  .thruster-cell:nth-child(odd)::before,
  .auv-thrusters.compact .thruster-cell:nth-child(odd)::before {
    display: none;
  }
}

@media (prefers-reduced-motion: reduce) {
  .thruster-glow.is-lit,
  .callout.is-lit line,
  .callout.is-lit circle,
  .callout.is-lit .callout-label {
    transition: none;
  }
}
</style>
