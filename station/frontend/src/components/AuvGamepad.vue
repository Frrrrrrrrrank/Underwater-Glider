<script setup lang="ts">
import { computed } from 'vue'
import { axisNames, describeInput, formatAxis, type AuvEcho, type AuvManualSummary } from '../domain/vehicle'
import AuvThrusters from './AuvThrusters.vue'

const props = defineProps<{ echo: AuvEcho; manual?: AuvManualSummary | null }>()
const emit = defineEmits<{ diagnose: [] }>()
const frame = computed(() => props.echo.frame)
const intent = computed(() => describeInput(props.echo))
const source = computed(() => frame.value
  ? (frame.value.source === 'sim' ? '模拟输入' : '手柄输入')
  : (props.manual?.sourceLabel ?? '来源待定'))
// 对称时可以直接并列读出前后两组，混合输入仍以八路明细为准。
const pitchPair = computed(() => {
  const t = frame.value?.thrusters
  if (!t || !t[4] || t[4] !== t[5] || t[6] !== t[7] || t[4] !== -t[6]) return null
  return { front: formatAxis(t[4]), rear: formatAxis(t[6]) }
})
const buttons = [
  { key: 'X', x: 235, y: 70, color: '#40baff' }, { key: 'Y', x: 260, y: 46, color: '#ffe055' },
  { key: 'A', x: 260, y: 94, color: '#96e156' }, { key: 'B', x: 285, y: 70, color: '#ff655e' },
]

// 轴值来自同一已发帧。屏幕的 y 轴朝下，所以前推只在画摇杆时反转符号。
const sticks = computed(() => [[75, 70], [216, 126]].map(([x, y], i) => {
  const a = frame.value?.axes
  const dx = a?.[2 * i] ?? 0
  const dy = a?.[2 * i + 1] ?? 0
  const direction = [dy ? (dy > 0 ? '前推 ' : '后拉 ') + formatAxis(Math.abs(dy)).slice(1) : '',
    dx ? (dx > 0 ? '右推 ' : '左推 ') + formatAxis(Math.abs(dx)).slice(1) : ''].filter(Boolean)
  return { x, y, offset: 'translate(' + dx * .016 + ' ' + -dy * .016 + ')', active: !!(dx || dy),
    lines: direction.length ? direction : [a ? '中立' : '—'] }
}))
</script>

<template>
  <section class="gamepad-view auv-gamepad" data-testid="auv-gamepad" :data-status="echo.status">
    <div class="gamepad-toolbar">
      <strong>输入来源　{{ source }}</strong>
      <button class="details-link" @click="emit('diagnose')">查看遥测 ↗</button>
    </div>
    <div class="gamepad-state-strip">
      <strong role="status" :class="{ 'tone-warn': manual ? manual.statusWarn : (echo.status === 'unknown' || echo.status === 'lost') }">{{ manual?.statusLabel ?? echo.label }}</strong>
      <span v-if="frame">已发与回显序号一致</span>
      <span v-else-if="manual && manual.phase !== 'legacy' && manual.localPadLabel !== '—'">本机：{{ manual.localPadLabel }}</span>
      <span class="gamepad-state-detail" :class="{ 'tone-warn': manual?.canActuate }">{{ manual?.modeDetail ?? '仅回显（无推进器输出）' }}</span>
    </div>
    <div class="gamepad-grid">
      <section class="panel input">
        <header class="panel-heading"><h2>本帧输入</h2><span class="panel-meta">Xbox 手柄（{{ source }}）</span></header>
        <div class="controller">
          <svg viewBox="0 0 567 252" role="img" aria-label="双摇杆已发位置，左杆控制进退和偏航，右杆控制俯仰和横滚">
            <g transform="translate(116 16)" :opacity="frame ? 1 : .5" stroke-linejoin="round">
              <path d="M35 40Q45 6 86 2Q99 1 107 14H228Q236 1 249 2Q290 6 300 40Z" fill="#282730" stroke="#777681"/>
              <path d="M54 18Q76 7 127 10H208Q259 7 281 18C296 25 303 39 311 62C322 93 334 147 333 185Q333 213 315 217C296 221 284 203 258 164Q249 149 239 149H96Q86 149 77 164C51 203 39 221 20 217Q2 213 2 185C1 147 13 93 24 62C32 39 39 25 54 18Z" fill="#303037" stroke="#8d8b98" stroke-width="1.2"/>
              <path d="M25 63Q41 15 104 14H231Q294 15 310 63Q285 111 243 144L238 148H97L92 144Q50 111 25 63Z" fill="#38383f"/>
              <path d="M11 126Q26 148 75 133L92 144Q83 147 74 162C51 199 35 219 21 214Q4 210 5 179Z M324 126Q309 148 260 133L243 144Q252 147 261 162C284 199 300 219 314 214Q331 210 330 179Z" fill="#25252b"/>
              <path d="M8 178Q20 201 48 183Q29 216 17 209Q7 202 8 178M327 178Q315 201 287 183Q306 216 318 209Q328 202 327 178" fill="#1b1b21"/>
              <path d="M29 50Q45 9 133 12H202Q290 9 306 50M9 124Q31 148 69 134M326 124Q304 148 266 134" fill="none" stroke="#62616c" stroke-width="1.4"/>
              <circle cx="167.5" cy="35" r="15.5" fill="#08080b" stroke="#5b5c63"/>
              <circle cx="167.5" cy="35" r="13.5" fill="#f2f2f4"/>
              <path transform="translate(154 21.5)" d="M3.3 4.5Q6.6 1.1 13.5 5Q20.5 1.1 23.7 4.5Q20.1 4.2 17 8.5Q23.6 15.1 24.1 21.3Q20.4 15.7 13.5 11.9Q6.6 15.7 2.9 21.3Q3.4 15.1 10 8.5Q6.9 4.2 3.3 4.5Z" fill="#414148"/>
              <circle v-for="x in [141,194]" :key="x" :cx="x" cy="71" r="9.5" fill="#18181c" stroke="#4c4c54"/>
              <rect x="157" y="85" width="21" height="13" rx="6.5" fill="#202026" stroke="#09090b"/>
              <path d="M137 72H136V67H143V68M139 70H146V75H139Z M190 68H198M190 71H198M190 74H198 M163 92V95H171V92M167 92V87" fill="none" stroke="#e4e3e7"/>
              <g v-for="b in buttons" :key="b.key" :transform="'translate(' + b.x + ' ' + b.y + ')'">
                <circle r="14" fill="#111115" stroke="#57565b"/><circle r="12" fill="#1a1a1d" stroke="#070709"/>
                <path d="M-8 -7Q-1 -12 7 -7" fill="none" stroke="#65656e"/>
                <text text-anchor="middle" y="5.5" font-size="16" font-weight="700" :fill="b.color">{{ b.key }}</text>
              </g>
              <g transform="translate(91 98)">
                <circle cx="28" cy="28" r="28" fill="#0b0b0e" stroke="#62636c"/>
                <circle cx="28" cy="28" r="25" fill="#28282c"/>
                <path d="M18 6Q28 1 38 6V18H50Q55 28 50 38H38V50Q28 55 18 50V38H6Q1 28 6 18H18Z" fill="#44444b" stroke="#5c5b62"/>
                <path d="M18 6Q28 1 38 6V18H18Z M38 18H50Q55 28 50 38H38Z" fill="#303037"/>
                <path d="M18 38H38V50Q28 55 18 50Z" fill="#55555c"/>
              </g>
              <g v-for="(s, i) in sticks" :key="i" :transform="'translate(' + s.x + ' ' + s.y + ')'">
                <circle r="31.5" fill="#18181c" :stroke="s.active ? '#d8adff' : '#52525d'" :stroke-width="s.active ? 1.8 : 1"/>
                <circle r="28" fill="#0b0b0f" stroke="#030304"/>
                <g v-if="frame" :transform="s.offset" :data-stick="i">
                  <circle r="22.5" fill="#25252b" :stroke="s.active ? '#d6b5ff' : '#65646d'" stroke-width="1.2"/>
                  <circle r="19.5" fill="#15151b" stroke="#414147" stroke-width="2"/>
                  <circle r="16" :fill="s.active ? '#3e3051' : '#28282d'" stroke="#101015"/>
                  <path d="M-12 10Q0 22 12 10" fill="none" :stroke="s.active ? '#806698' : '#54535a'"/>
                </g>
              </g>
            </g>
            <path d="M88 86H154M371 142H477" stroke="var(--muted)"/>
            <g v-for="(s, i) in sticks" :key="i" :transform="i ? 'translate(555 117)' : 'translate(12 61)'" :text-anchor="i ? 'end' : 'start'">
              <text font-size="14" font-weight="600" fill="var(--text)">{{ i ? '右摇杆' : '左摇杆' }}</text>
              <text v-for="(line, j) in s.lines" :key="j" font-size="13" :y="26 + 20 * j" :fill="s.active ? 'var(--violet)' : 'var(--label)'">{{ line }}</text>
              <text font-size="12" :y="33 + 20 * s.lines.length" fill="var(--label)">{{ i ? '俯仰 / 横滚' : '进退 / 偏航' }}</text>
            </g>
          </svg>
        </div>
        <header class="panel-heading sent">
          <h2>地面站已发 <span class="mono" data-testid="sent-sequence">{{ frame ? '#' + frame.sent_sequence : '—' }}</span></h2>
          <span class="panel-meta">满杆 ±100%</span>
        </header>
        <table class="data-table">
          <thead><tr><th>输入通道</th><th>操纵</th><th>正向</th><th class="numeric">已发杆量（死区前）</th></tr></thead>
          <tbody>
            <tr v-for="(a, i) in axisNames" :key="a.key" :class="{ moved: frame?.axes[i] }">
              <td><span class="mono">{{ a.key }}</span>{{ a.stick }}</td><td>{{ a.axis }}</td><td>{{ a.positive }}</td>
              <td class="numeric mono" :data-axis="a.key">{{ formatAxis(frame?.axes[i] ?? null) }}</td>
            </tr>
          </tbody>
        </table>
      </section>
      <section class="panel echo">
        <header class="panel-heading">
          <h2>艇端回显 <span class="mono" data-testid="echo-sequence">{{ frame ? '#' + frame.sequence : '—' }}</span></h2>
          <span class="panel-meta">{{ frame ? frame.age_ms + ' ms 前（混控相对量）' : '混控相对量' }}</span>
        </header>
        <div class="directions"><span>水平桨 T1 – T4（正向朝前）</span><span>垂直桨 T5 – T8（正向朝上）</span></div>
        <AuvThrusters :values="frame?.thrusters ?? null" />
        <div class="analysis" :class="{ 'input-lost': echo.status === 'lost' }">
          <div v-if="frame">
            <strong>{{ intent.label }}</strong>
            <span v-if="intent.detail">{{ intent.detail }}</span>
          </div>
          <div v-else>
            <strong>{{ echo.status === 'stopped' ? '本次操纵已结束' : manual && manual.phase !== 'legacy' ? manual.statusLabel : '暂无有效读数' }}</strong>
            <span>{{ manual && manual.phase !== 'legacy' && manual.statusDetail ? manual.statusDetail : echo.status === 'stopped' ? '新的操纵需要重新建立连接' : '等待同一序号的已发输入与艇端回显' }}</span>
          </div>
          <template v-if="pitchPair">
            <div><span>前桨 T5 / T6</span><b class="mono">{{ pitchPair.front }}</b></div>
            <div><span>后桨 T7 / T8</span><b class="mono">{{ pitchPair.rear }}</b></div>
          </template>
          <div v-if="frame"><span>{{ intent.note }}</span>
            <span v-if="frame.state === 'active'">非零回显 {{ frame.thrusters.filter(n => n !== 0).length }} / 8</span>
          </div>
        </div>
      </section>
      <details class="panel reference">
        <summary>映射参数</summary>
        <p>四轴均以满行程的百分比显示。艇端按每轴 10% 死区重新换算，水平桨与垂直桨分别限幅。亮层只表示同一序号的非零回显，不能据此判断实际转速或推力。</p>
      </details>
      <details class="panel reference">
        <summary>按键映射</summary>
        <p>使能　未绑定　　　停止　未绑定</p>
      </details>
    </div>
  </section>
</template>

<style scoped>
.auv-gamepad { font-variant-numeric:tabular-nums; }
.gamepad-toolbar strong,.panel-heading h2 { font-size:14px; }
.gamepad-toolbar { min-height:42px; }
.gamepad-state-strip,.panel-meta { font-size:12px; }
.gamepad-state-strip strong { color:var(--text); }
.gamepad-state-detail,.panel-heading .mono { color:var(--violet); }
.gamepad-grid { grid-template-rows:minmax(0,1fr) auto; }
.panel-heading .mono { margin-left:16px; }
.controller { display:grid; place-items:center; min-height:0; flex:1; }
.controller svg { width:100%; height:100%; min-height:0; }
.sent,.analysis { border-top:1px solid var(--line); }
.data-table td { font-size:14px; }
.data-table :is(td,th) { padding-block:clamp(7px,1.1vh,15px); }
.data-table td:first-child span { margin-right:20px; color:var(--label); }
.data-table td.numeric { font-size:16px; }
.data-table .moved td { color:var(--selected-text); background:var(--selected); }
.data-table .moved .numeric { font-weight:600; color:var(--reticle); }
.directions,.analysis { display:flex; align-items:center; justify-content:space-between; gap:12px; padding:12px 16px; color:var(--label); }
.directions { padding-bottom:2px; }
.auv-thrusters { padding:0 11px; flex:1; display:flex; flex-direction:column; min-height:0; }
.auv-thrusters :deep(.model-stage) { flex:1; min-height:0; }
.auv-thrusters :deep(.model-svg) { height:100%; }
.analysis { margin:10px 11px 0; padding:12px 5px; flex-shrink:0; font-size:12px; }
.analysis > div { display:grid; gap:5px; min-width:0; }
.analysis > div + div { text-align:right; flex-shrink:0; }
.analysis.input-lost { visibility:hidden; }
.analysis b { color:var(--reticle); font-size:16px; }
.analysis strong { font-size:16px; color:var(--text); font-weight:550; }
.reference { display:block; align-self:start; }
.reference summary { cursor:pointer; padding:11px 12px; }
.reference p { padding:7px 12px 12px; color:var(--label); line-height:1.7; font-size:12px; }
@media(max-height:780px) {
  .data-table :is(td,th) { padding-block:7px; }
  .analysis { padding-block:9px; }
  .gamepad-toolbar { padding:0; }
}
@media(max-height:725px) {
  .data-table :is(td,th) { padding-block:5px; }
  .directions { padding-top:6px; }
  .analysis { padding-block:6px; margin-top:5px; }
}
@media(max-width:1140px) {
  .data-table :is(td,th) { padding-inline:7px; }
  .data-table td:first-child span { margin-right:9px; }
  .directions { font-size:12px; }
}
</style>
