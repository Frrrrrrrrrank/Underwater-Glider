<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref, watch } from 'vue'
const props = defineProps<{ coreLive: boolean }>()
type HistoryStatus = 'recording' | 'complete' | 'incomplete' | 'unknown'
interface SessionSummary {
  source: 'web' | 'cli'; name: string; session_id: string | null; started_at: string | null;
  ended_at: string | null; status: HistoryStatus; dropped_records: number | null; last_error: string | null;
}
interface SessionDetail extends SessionSummary { files: { name: string; bytes: number }[] }
interface SessionPage { total: number; offset: number; limit: number; sessions: SessionSummary[] }
interface RecordingState {
  enabled: boolean; status: 'idle' | 'starting' | 'recording' | 'error' | 'stopped'; session_id: string | null;
  started_at: string | null; directory: string | null; files: Record<string, string>; rows: Record<string, number>;
  raw_lines: number; dropped_records: number; last_error: string | null
}
const recording = ref<RecordingState | null>(null)
const requestError = ref<string | null>(null)
const confirmed = ref(false)
const tab = ref<'current' | 'history'>('current')
const history = ref<SessionPage>({ total: 0, offset: 0, limit: 50, sessions: [] })
const historyError = ref<string | null>(null)
const historyLoading = ref(false)
const selected = ref<SessionSummary | null>(null)
const detail = ref<SessionDetail | null>(null)
const detailError = ref<string | null>(null)
const detailLoading = ref(false)
let timer: number | undefined
let controller: AbortController | null = null
let historyController: AbortController | null = null
let detailController: AbortController | null = null
let disposed = false
const statusLabels = { idle: '等待会话', starting: '准备记录', recording: '正在记录', error: '记录异常', stopped: '记录停止' }
const historyLabels: Record<HistoryStatus, string> = { recording: '正在记录', complete: '完整', incomplete: '不完整', unknown: '未确认' }
const statusText = computed(() => !props.coreLive ? '后台离线' : !confirmed.value ? '状态未知' : !recording.value?.enabled ? '记录未启用' : statusLabels[recording.value.status])
const pageText = computed(() => history.value.total ? `${history.value.offset + 1}–${Math.min(history.value.offset + history.value.sessions.length, history.value.total)} / ${history.value.total}` : '0 个会话')
function filename(path: string) { return path.split(/[\\/]/).pop() || path }
function dateText(value: string | null) {
  if (!value) return '—'
  const parsed = new Date(value)
  return Number.isFinite(parsed.getTime()) ? parsed.toLocaleString('zh-CN', { hour12: false }) : value
}
function fileSize(bytes: number) {
  if (bytes < 1024) return `${bytes} B`
  if (bytes < 1024 * 1024) return `${(bytes / 1024).toFixed(1)} KB`
  return `${(bytes / (1024 * 1024)).toFixed(1)} MB`
}
function sessionPath(value: SessionSummary) { return `/api/v1/sessions/${value.source}/${encodeURIComponent(value.name)}` }
function sameSession(left: SessionSummary | null, right: SessionSummary) { return left?.source === right.source && left.name === right.name }
function isObject(value: unknown): value is Record<string, unknown> { return !!value && typeof value === 'object' && !Array.isArray(value) }
function validSession(value: unknown): value is SessionSummary {
  if (!isObject(value)) return false
  return (value.source === 'web' || value.source === 'cli') && typeof value.name === 'string'
    && typeof value.status === 'string' && Object.hasOwn(historyLabels, value.status)
    && ['session_id', 'started_at', 'ended_at', 'last_error'].every(key => value[key] === null || typeof value[key] === 'string')
    && (value.dropped_records === null || typeof value.dropped_records === 'number' && Number.isInteger(value.dropped_records) && value.dropped_records >= 0)
}
function validPage(value: unknown): value is SessionPage {
  return isObject(value) && ['total', 'offset', 'limit'].every(key => typeof value[key] === 'number' && Number.isInteger(value[key]) && (value[key] as number) >= 0)
    && (value.limit as number) > 0 && Array.isArray(value.sessions) && value.sessions.every(validSession)
}
function validDetail(value: unknown): value is SessionDetail {
  return validSession(value) && isObject(value) && Array.isArray(value.files)
    && value.files.every(file => isObject(file) && typeof file.name === 'string' && typeof file.bytes === 'number' && Number.isFinite(file.bytes) && file.bytes >= 0)
}
async function request(path: string, signal: AbortSignal): Promise<unknown> {
  const response = await fetch(path, { signal, cache: 'no-store' })
  if (!response.ok) throw new Error(`读取失败（HTTP ${response.status}）`)
  return response.json()
}
function errorText(error: unknown) {
  return error instanceof Error && error.name === 'AbortError' ? '读取超时' : error instanceof Error ? error.message : '读取失败'
}
async function selectSession(session: SessionSummary) {
  detailController?.abort()
  selected.value = session; detail.value = null; detailError.value = null
  if (disposed || !props.coreLive) return
  const current = new AbortController(); detailController = current; detailLoading.value = true
  const timeout = window.setTimeout(() => current.abort(), 4_000)
  try {
    const data = await request(sessionPath(session), current.signal)
    if (!validDetail(data)) throw new Error('会话详情格式不兼容')
    if (!disposed && props.coreLive && detailController === current && sameSession(selected.value, data)) detail.value = data
  } catch (error) {
    if (!disposed && props.coreLive && detailController === current) detailError.value = errorText(error)
  } finally {
    window.clearTimeout(timeout)
    if (detailController === current) { detailController = null; detailLoading.value = false }
  }
}
async function refreshHistory(offset = history.value.offset) {
  if (disposed || !props.coreLive) return
  historyController?.abort()
  const current = new AbortController(); historyController = current; historyLoading.value = true; historyError.value = null
  const timeout = window.setTimeout(() => current.abort(), 4_000)
  try {
    const data = await request(`/api/v1/sessions?offset=${offset}&limit=50`, current.signal)
    if (!validPage(data)) throw new Error('会话列表格式不兼容')
    if (!disposed && props.coreLive && historyController === current) {
      history.value = data
      const session = data.sessions.find(item => sameSession(selected.value, item)) ?? data.sessions[0]
      if (session) void selectSession(session)
      else { detailController?.abort(); detailController = null; detailLoading.value = false; selected.value = null; detail.value = null; detailError.value = null }
    }
  } catch (error) {
    if (!disposed && props.coreLive && historyController === current) historyError.value = errorText(error)
  } finally {
    window.clearTimeout(timeout)
    if (historyController === current) { historyController = null; historyLoading.value = false }
  }
}
function valid(value: unknown): value is RecordingState {
  if (!value || typeof value !== 'object') return false
  const item = value as Partial<RecordingState>
  return typeof item.enabled === 'boolean' && typeof item.status === 'string' && Object.hasOwn(statusLabels, item.status)
    && ['session_id', 'started_at', 'directory', 'last_error'].every(key => (item as Record<string, unknown>)[key] === null || typeof (item as Record<string, unknown>)[key] === 'string')
    && !!item.files && typeof item.files === 'object' && !Array.isArray(item.files) && Object.values(item.files).every(file => typeof file === 'string')
    && !!item.rows && typeof item.rows === 'object' && !Array.isArray(item.rows) && Object.values(item.rows).every(count => typeof count === 'number' && Number.isFinite(count) && count >= 0)
    && typeof item.raw_lines === 'number' && Number.isFinite(item.raw_lines) && typeof item.dropped_records === 'number' && Number.isFinite(item.dropped_records)
}
async function refresh() {
  if (controller || disposed || !props.coreLive) return
  const current = new AbortController(); controller = current
  const timeout = window.setTimeout(() => current.abort(), 2_500)
  try {
    const response = await fetch('/api/v1/recording', { signal: current.signal, cache: 'no-store' })
    if (!response.ok) throw new Error('记录接口 HTTP ' + response.status)
    const data: unknown = await response.json()
    if (!valid(data)) throw new Error('记录状态格式不兼容')
    if (!disposed && props.coreLive) { recording.value = data; confirmed.value = true; requestError.value = null }
  } catch (error) { if (!disposed) { confirmed.value = false; requestError.value = error instanceof Error && error.name === 'AbortError' ? '记录状态读取超时' : error instanceof Error ? error.message : '记录状态读取失败' } }
  finally { window.clearTimeout(timeout); controller = null }
}
watch(() => props.coreLive, value => {
  confirmed.value = false
  if (!value) { controller?.abort(); historyController?.abort(); detailController?.abort() }
  else { void refresh(); if (tab.value === 'history') void refreshHistory() }
})
watch(tab, value => { if (value === 'history') void refreshHistory() })
onMounted(() => { void refresh(); timer = window.setInterval(refresh, 2_000) })
onUnmounted(() => { disposed = true; window.clearInterval(timer); controller?.abort(); historyController?.abort(); detailController?.abort() })
</script>
<template>
  <section class="panel recording-view">
    <header class="panel-heading"><h2>会话记录</h2><div class="segmented recording-tabs" role="tablist" aria-label="记录范围"><button role="tab" :aria-selected="tab === 'current'" :class="{ selected: tab === 'current' }" @click="tab = 'current'">当前会话</button><button role="tab" :aria-selected="tab === 'history'" :class="{ selected: tab === 'history' }" @click="tab = 'history'">历史会话</button></div><span :class="coreLive && confirmed && recording?.status === 'recording' ? 'tone-ok' : requestError || recording?.status === 'error' ? 'tone-warn' : 'tone-muted'">{{ statusText }}</span></header>
    <div v-if="tab === 'current'" class="panel-scroll recording-content">
      <p v-if="requestError || recording?.last_error" class="inline-alert">{{ requestError ?? recording?.last_error }}</p>
      <dl class="recording-details"><div><dt>会话编号</dt><dd class="mono">{{ recording?.session_id ?? '—' }}</dd></div><div><dt>开始时间</dt><dd>{{ recording?.started_at ? new Date(recording.started_at).toLocaleString('zh-CN', { hour12: false }) : '—' }}</dd></div><div><dt>记录目录</dt><dd class="mono">{{ recording?.directory ?? '—' }}</dd></div><div><dt>原始报文 / 丢弃记录</dt><dd>{{ recording?.raw_lines ?? '—' }} / <span :class="recording?.dropped_records ? 'tone-bad' : ''">{{ recording?.dropped_records ?? '—' }}</span></dd></div></dl>
      <table class="data-table"><thead><tr><th>记录项</th><th>文件名</th><th class="numeric">记录行数</th></tr></thead><tbody><tr v-for="(file, key) in recording?.files ?? {}" :key="key"><td>{{ key }}</td><td class="mono break-word" :title="file">{{ filename(file) }}</td><td class="numeric mono">{{ recording?.rows[key] ?? '—' }}</td></tr></tbody></table>
      <p v-if="!recording || Object.keys(recording.files).length === 0" class="empty-message">暂无记录</p>
    </div>
    <div v-else class="recording-history">
      <div class="history-toolbar"><button class="text-button" :disabled="!coreLive || historyLoading" @click="refreshHistory()">{{ historyLoading ? '读取中…' : '刷新' }}</button><span class="tone-muted">{{ pageText }}</span><div class="history-pagination"><button class="text-button" :disabled="!coreLive || historyLoading || history.offset === 0" @click="refreshHistory(Math.max(0, history.offset - history.limit))">上一页</button><button class="text-button" :disabled="!coreLive || historyLoading || history.offset + history.limit >= history.total" @click="refreshHistory(history.offset + history.limit)">下一页</button></div></div>
      <p v-if="historyError" class="inline-alert history-error">{{ historyError }}</p>
      <div class="history-columns">
        <div class="panel-scroll history-list">
          <table class="data-table session-table"><thead><tr><th>开始时间 / 会话</th><th>来源</th><th>记录状态</th><th class="numeric">丢弃</th></tr></thead><tbody><tr v-for="session in history.sessions" :key="session.source + '/' + session.name" :class="{ selected: sameSession(selected, session) }"><td><button class="session-select" :aria-pressed="sameSession(selected, session)" :title="session.name" @click="selectSession(session)"><span>{{ dateText(session.started_at) }}</span><small class="mono">{{ session.name }}</small></button></td><td>{{ session.source === 'web' ? 'URGC' : 'CLI' }}</td><td :class="session.status === 'complete' ? 'tone-ok' : session.status === 'incomplete' ? 'tone-warn' : 'tone-muted'">{{ historyLabels[session.status] }}</td><td class="numeric mono" :class="session.dropped_records ? 'tone-bad' : ''">{{ session.dropped_records ?? '—' }}</td></tr></tbody></table>
          <p v-if="!historyLoading && !history.sessions.length" class="empty-message">暂无历史会话</p>
        </div>
        <div class="panel-scroll history-detail">
          <p v-if="detailLoading" class="empty-message">读取会话…</p><p v-else-if="detailError" class="inline-alert">{{ detailError }}</p>
          <template v-else-if="detail"><dl class="recording-details history-details"><div><dt>会话编号</dt><dd class="mono">{{ detail.session_id ?? '—' }}</dd></div><div><dt>结束时间</dt><dd>{{ dateText(detail.ended_at) }}</dd></div><div><dt>记录状态</dt><dd>{{ historyLabels[detail.status] }}</dd></div></dl><p v-if="detail.last_error" class="inline-alert">{{ detail.last_error }}</p><table class="data-table file-table"><thead><tr><th>记录文件</th><th class="numeric">大小</th><th>下载</th></tr></thead><tbody><tr v-for="file in detail.files" :key="file.name"><td class="mono break-word">{{ file.name }}</td><td class="numeric mono">{{ fileSize(file.bytes) }}</td><td><a v-if="coreLive" :href="sessionPath(detail) + '/files/' + encodeURIComponent(file.name)" :download="file.name" :aria-label="'下载 ' + file.name">下载</a><span v-else class="tone-muted">—</span></td></tr></tbody></table><p v-if="!detail.files.length" class="empty-message">暂无记录文件</p></template>
          <p v-else class="empty-message">选择会话查看文件</p>
        </div>
      </div>
    </div>
  </section>
</template>

<style scoped>
.panel-heading h2 { font-size: 14px; }
.panel-heading > span, .recording-details dt, .data-table th { font-size: 12px; }
.recording-details dd, .data-table { font-size: 13px; }
.recording-details > div { grid-template-columns: 145px minmax(0, 1fr); }
.recording-tabs { margin-right: auto; margin-left: 14px; }
.recording-tabs button, .text-button { border-radius: 0; }
.recording-history { flex: 1; min-height: 0; display: flex; flex-direction: column; }
.history-toolbar { padding: 9px 13px; display: flex; align-items: center; gap: 12px; border-bottom: 1px solid var(--line); font-size: 12px; }
.history-pagination { margin-left: auto; display: flex; gap: 7px; }
.history-error { margin: 8px 13px; }
.history-columns { flex: 1; min-height: 0; display: grid; grid-template-columns: 55% minmax(0, 1fr); }
.history-list { border-right: 1px solid var(--line); }
.history-detail { padding: 0 12px; }
.history-details { margin: 0 0 10px; }
.history-details > div { grid-template-columns: 75px minmax(0, 1fr); padding: 9px 0; gap: 9px; }
.session-table, .file-table { table-layout: fixed; }
.session-table th:first-child { width: 49%; }
.session-table th:nth-child(2) { width: 14%; }
.session-table th:last-child { width: 13%; }
.session-table th, .session-table td { padding: 8px 10px; }
.session-table tr.selected { background: var(--selected); }
.session-select { display: block; text-align: left; width: 100%; border: 0; background: transparent; padding: 0; }
.session-select span, .session-select small { display: block; overflow: hidden; text-overflow: ellipsis; white-space: nowrap; }
.session-select small { margin-top: 5px; font-size: 10px; color: var(--muted); }
.file-table th:first-child { width: 65%; }
.file-table th, .file-table td { padding: 8px 5px; }
.file-table { font-size: 11px; }
.file-table a { color: var(--violet); }
.history-detail .empty-message, .history-list .empty-message { padding: 12px; }
</style>
