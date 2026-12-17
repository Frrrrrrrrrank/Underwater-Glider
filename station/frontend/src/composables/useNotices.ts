import { computed, ref, watch, type Ref } from 'vue'
import type { TelemetrySample } from '../types'
import { estimateReady, fieldIssue, topics, travelDisplay } from '../domain/fields'
import { batterySummary } from '../domain/monitoring'

interface NoticeState {
  session: string | null; coreLive: boolean; error: string | null; device: string
  telemetry: Record<string, TelemetrySample>; controlIssue: string | null; controlEvent: number; gamepadLost: boolean
  recording: string | null
  calibration: string | null
}
// important 决定是否常驻，alarm 只决定报警色。收起、恢复和去重仍按事件键处理。
interface Notice { key: string; text: string; important: boolean; alarm?: boolean; since: number; hidden: boolean; recovered?: boolean }

type NoticeContent = Pick<Notice, 'key' | 'text' | 'important' | 'alarm'>
export function collectNotices(state: NoticeState, previous: readonly NoticeContent[] = []) {
  const notices: NoticeContent[] = []
  function add(id: string, text: string, alarm = false) {
    notices.push({ key: (state.session ?? 'offline') + '/' + id, text, important: true, alarm })
  }
  if (state.error) add('backend', state.error)
  if (state.coreLive && ['disconnected', 'error'].includes(state.device)) {
    add('link', state.device === 'error' ? '设备连接异常' : '设备连接中断')
  }
  if (state.controlIssue) {
    const lost = /手柄断开|采集失败|手柄输入样本过期/.test(state.controlIssue)
    const failed = /发送失败|释放失败/.test(state.controlIssue)
    // 退出属于这次操作。设备重连不创建新事件，预览已经恢复也要交代刚才为什么退出。
    const text = !lost || failed ? state.controlIssue : state.gamepadLost
      ? '手柄信号中断，已退出接管' : '手柄输入曾中断，已退出接管'
    notices.push({ key: 'exit/' + state.controlEvent, text, important: failed || (lost && state.gamepadLost) })
  }
  if (state.recording) add('record', '记录异常（' + state.recording + '）')
  if (state.calibration) add('calibration/' + state.calibration, state.calibration)
  if (state.coreLive && state.device === 'connected') {
    const samples = state.telemetry
    const battery = batterySummary(samples.ugbat)
    if (battery.notice) add('battery/' + battery.label, battery.notice, battery.tone === 'bad')
    const stale = topics.filter(t => t.key !== 'ugbat' && samples[t.key] && !samples[t.key].fresh)
    if (stale.length) add('stale/' + stale.map(t => t.key).join('.'), '遥测超时（' + stale.map(t => t.label).join('、') + '）')
    const invalid = topics.filter(t => Object.values(samples[t.key]?.invalid_fields ?? {}).includes('non_finite'))
    if (invalid.length) add('invalid/' + invalid.map(t => t.key).join('.'), '遥测数值异常（' + invalid.map(t => t.label).join('、') + '）')
    if (samples.ugekf?.fresh && !estimateReady(samples.ugekf)) add('estimate', '姿态估计未就绪')
    for (const key of ['stroke_percent', 'roll_percent'] as const) {
      const axis = travelDisplay(samples.ugwrm, key)
      const name = key === 'roll_percent' ? '横滚轴' : '俯仰轴'
      // 同侧越界只更新幅度。若跳到另一端，须独立提醒，不能沿用已收起的报警。
      if (axis.alarm && axis.value !== null) {
        add(key + (axis.value < 0 ? '/low' : '/high'), name + axis.alarm, true)
      } else if (axis.value === null && state.session) {
        // 反馈失效不能证明越界已恢复。只接续同一设备该轴的提醒和收起状态，不沿用旧读数。
        const prior = previous.find(n => n.key.startsWith(state.session + '/' + key + '/'))
        if (prior) {
          const why = fieldIssue(samples.ugwrm, 'ugwrm', key) ?? '数值不可用'
          const detail = why.startsWith(name) ? why.slice(name.length) : why
          notices.push({ ...prior, text: name + '位置未知（' + detail + '）' })
        }
      }
    }
  }
  return notices
}

export function useNotices(input: Ref<NoticeState>, now: Ref<number>) {
  const notices = ref<Notice[]>([])
  // 数值更新不重置计时，也不弹出同一条已收起的告警。条件消失后才允许重新提醒。
  const reported = computed<NoticeContent[]>(previous => collectNotices(input.value, previous))
  watch(reported, changes => {
    const previous = new Map(notices.value.map(n => [n.key, n]))
    notices.value = changes.map(item => {
      const old = previous.get(item.key)
      if (old && item.key.startsWith('exit/')) {
        // 预览与控制回报最多相差数拍。已恢复或已过提示期的事件不能因以后拔出手柄再次报警。
        if (old.recovered || (!old.important && now.value - old.since >= 4000)) return old
        if (old.important && !item.important) return { ...old, ...item, recovered: true }
      }
      return { ...item, since: old?.since ?? now.value, hidden: old?.hidden ?? false }
    })
  }, { immediate: true })
  const active = computed(() => notices.value.filter(n => n.important || now.value - n.since < 4000))
  const visible = computed(() => active.value.filter(n => !n.hidden).sort((a, b) =>
    Number(b.important) - Number(a.important) || b.since - a.since))
  function dismiss(key: string) {
    const item = notices.value.find(n => n.key === key)
    if (item) item.hidden = true
  }
  function restore() {
    for (const item of notices.value) item.hidden = false
  }
  return { active, visible, dismiss, restore }
}
