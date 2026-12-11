// ROV 视图与八桨任务前端逻辑的单元测试。运行：npm test（需已安装 node_modules）。
// 用 esbuild 把 TS 源码即时打包为 CommonJS，vue 保持外部依赖，WebSocket/window 用最小替身。
import assert from 'node:assert/strict'
import { createRequire } from 'node:module'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import Module from 'node:module'

const require = createRequire(import.meta.url)
const esbuild = require('esbuild')
const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..')

function load(relative) {
  const filename = path.join(root, relative)
  const result = esbuild.buildSync({ entryPoints: [filename], bundle: true, write: false, platform: 'node',
    format: 'cjs', target: 'node18', external: ['vue'], logLevel: 'silent' })
  const compiled = new Module(filename)
  compiled.paths = Module._nodeModulePaths(path.dirname(filename))
  compiled._compile(result.outputFiles[0].text, filename)
  return compiled.exports
}

const vehicle = load('src/domain/vehicle.ts')
const mission = load('src/domain/mission.ts')
const tests = []
const test = (name, body) => tests.push([name, body])

// ---------- vehicle ----------
test('视图种类由快照 vehicle.source 决定', () => {
  assert.equal(vehicle.viewKind(vehicle.parseVehicle(undefined)), 'glider-direct')
  assert.equal(vehicle.viewKind(vehicle.parseVehicle({ id: 'g', type: 'glider', origin: 'live', source: 'contcp' })), 'glider-contcp')
  assert.equal(vehicle.viewKind(vehicle.parseVehicle({ id: 'h', type: 'hippo4', origin: 'sim', source: 'rov', seq: 3, boot_id: 'b' })), 'rov')
  assert.equal(vehicle.parseVehicle({ id: 'h', type: 'boat', origin: 'sim', source: 'rov' }), null)
  assert.equal(vehicle.parseVehicle({ id: 'h', type: 'auv8', origin: 'replay', source: 'rov' }), null)
})

test('单位按字段后缀推断', () => {
  assert.equal(vehicle.unitOf('x_m'), 'm')
  assert.equal(vehicle.unitOf('vx_mps'), 'm/s')
  assert.equal(vehicle.unitOf('pressure_pa'), 'Pa')
  assert.equal(vehicle.unitOf('age_ms'), 'ms')
  assert.equal(vehicle.unitOf('qw'), '')
  assert.equal(vehicle.formatValue('pressure_pa', 101325.4), '101325')
  assert.equal(vehicle.formatValue('ready', true), '是')
  assert.equal(vehicle.formatValue('x_m', 1.23456), '1.235')
})

test('源时间用 BigInt 解析纳秒并带时基', () => {
  const sample = { source_stamp_ns: '1765432109876543210', clock_domain: 'ros' }
  assert.equal(vehicle.sourceTimeLabel(sample), 'ros · 1765432109.876 s')
  assert.equal(vehicle.sourceTimeLabel({ source_stamp_ns: 'abc', clock_domain: 'sim' }), 'sim · —')
  assert.equal(vehicle.sourceTimeLabel({}), '未知时基 · —')
})

const fresh = (data, extra = {}) => ({ data, fresh: true, age_ms: 10, stale_after_ms: 1000, quality: { status: 'valid', reasons: [] }, ...extra })
const base = { coreLive: true, linkStatus: 'connected', linkError: null, required: ['navigation'] }

test('艇况：浏览器断线优先于一切', () => {
  const result = vehicle.rovConditions({ ...base, coreLive: false, linkStatus: 'disconnected', telemetry: {} })
  assert.deepEqual(result.map(item => item.kind), ['browser_offline'])
})
test('艇况：整艇断联优先于传感器', () => {
  const result = vehicle.rovConditions({ ...base, linkStatus: 'disconnected', linkError: '有效心跳超时', telemetry: {} })
  assert.deepEqual(result.map(item => item.kind), ['vehicle_offline'])
  assert.equal(result[0].detail, '有效心跳超时')
})
test('艇况：未 READY 与某传感器过期分开列出', () => {
  const telemetry = {
    navigation: fresh({ ready: false, status: 'waiting_tag' }, { quality: { status: 'invalid', reasons: ['waiting_tag'] } }),
    pressure: fresh({ pressure_pa: 1e5 }, { fresh: false }),
    pose: fresh({ x_m: 0 }),
  }
  const result = vehicle.rovConditions({ ...base, telemetry })
  assert.deepEqual(result.map(item => item.kind), ['nav_not_ready', 'sensor_stale'])
  assert.equal(result[0].detail, 'waiting_tag')
  assert.match(result[1].detail, /pressure/)
})
test('艇况：全部正常', () => {
  const result = vehicle.rovConditions({ ...base, telemetry: { navigation: fresh({ ready: true, status: 'READY' }) } })
  assert.deepEqual(result.map(item => item.kind), ['ok'])
})

test('艇况：非必需诊断无效不告警，必需观测无效才告警', () => {
  const invalidSample = (data) => fresh(data, { quality: { status: 'invalid', reasons: ['x'] } })
  const telemetry = { navigation: fresh({ ready: true, status: 'READY' }), gps: invalidSample({ fix_valid: false }) }
  assert.deepEqual(vehicle.rovConditions({ ...base, telemetry }).map(item => item.kind), ['ok'])
  const withDvl = { ...telemetry, dvl: invalidSample({}) }
  const result = vehicle.rovConditions({ ...base, required: ['navigation', 'dvl'], telemetry: withDvl })
  assert.deepEqual(result.map(item => item.kind), ['sensor_invalid'])
  assert.equal(result[0].detail, 'dvl')
})

// ---------- mission ----------
test('mission_link 解析', () => {
  const link = mission.parseMissionLink({ connected: true, origin: 'fixture', mission: null, boot_id: 'b', last_confirmed_at: null, reason: null })
  assert.equal(link.connected, true)
  assert.equal(mission.parseMissionLink({ connected: 'yes', origin: 'fixture' }), null)
  assert.equal(mission.parseMissionLink({ connected: true, origin: 'fixture', mission: { state: 'running' }, boot_id: null, last_confirmed_at: null, reason: null }), null)
})

test('命令 key 集严格等于 MissionClient.command 期望', () => {
  const goal = mission.parseGoal('1', '-2.5', '0.3')
  assert.deepEqual(goal, { frame_id: 'home', x_m: 1, y_m: -2.5, z_m: 0.3 })
  assert.equal(mission.parseGoal('1', '', '0'), null)
  assert.equal(mission.parseGoal('1', 'Infinity', '0'), null)
  const cases = {
    start: mission.buildCommand('start', { mission_id: 'mission-a', goal: { ...goal, extra: 1 } }),
    stop: mission.buildCommand('stop', { mission_id: 'mission-a' }),
    stop_active: mission.buildCommand('stop_active', {}),
    query: mission.buildCommand('query', { mission_id: 'mission-a' }),
  }
  for (const [op, command] of Object.entries(cases)) {
    assert.deepEqual(Object.keys(command).sort(), [...mission.COMMAND_KEYS[op]].sort(), op)
    if ('request_id' in command) assert.ok(mission.isIdentifier(command.request_id))
  }
  assert.deepEqual(Object.keys(cases.start.goal).sort(), ['frame_id', 'x_m', 'y_m', 'z_m'])
  assert.throws(() => mission.buildCommand('stop', { mission_id: 'bad id' }))
})

test('安全 ID 唯一且符合艇端格式', () => {
  const ids = new Set(Array.from({ length: 200 }, () => mission.secureId('mission')))
  assert.equal(ids.size, 200)
  for (const id of ids) assert.ok(/^mission-[0-9a-f-]{36}$/.test(id))
})

test('应答分类区分受理、终态、拒绝、待核、错配', () => {
  const start = mission.buildCommand('start', { mission_id: 'm1', goal: { frame_id: 'home', x_m: 0, y_m: 0, z_m: 0 } })
  const ok = (state) => ({ ok: true, request_id: start.request_id, mission: { mission_id: 'm1', state } })
  assert.equal(mission.classifyReply(start, ok('accepted')).phase, 'accepted')
  assert.equal(mission.classifyReply(start, { ok: false, reason: 'navigation_not_ready', request_id: start.request_id }).phase, 'rejected')
  assert.equal(mission.classifyReply(start, { ok: false, reason: 'result_unconfirmed_query_by_id' }).phase, 'unconfirmed')
  assert.equal(mission.classifyReply(start, { ...ok('accepted'), request_id: 'req-other' }).phase, 'mismatch')
  const query = mission.buildCommand('query', { mission_id: 'm1' })
  assert.equal(mission.classifyReply(query, { ok: true, mission: { mission_id: 'm1', state: 'succeeded' } }).phase, 'terminal')
  assert.equal(mission.classifyReply(query, { ok: true, mission: { mission_id: 'm1', state: 'running' } }).phase, 'snapshot')
  assert.equal(mission.classifyReply(query, { ok: true, mission: null }).phase, 'not_found')
})

test('journal_pending 解析与上浮恢复措辞', () => {
  const linkBase = { connected: true, origin: 'fixture', mission: null, boot_id: 'b', last_confirmed_at: null, reason: null }
  assert.equal(mission.parseMissionLink(linkBase).journal_pending, false, '握手前缺字段视为 false')
  assert.equal(mission.parseMissionLink({ ...linkBase, journal_pending: true }).journal_pending, true)
  assert.equal(mission.parseMissionLink({ ...linkBase, journal_pending: 'yes' }), null)
  assert.equal(mission.recoveryLabels.surfacing, '上浮已请求，待执行器确认')
  assert.equal(mission.recoveryLabels.surfaced, '已上浮')
})

test('request_or_storage_error 结果待核；journal_unavailable 按命令区分', () => {
  const start = mission.buildCommand('start', { mission_id: 'm1', goal: { frame_id: 'home', x_m: 0, y_m: 0, z_m: 0 } })
  const stop = mission.buildCommand('stop', { mission_id: 'm1' })
  const stopAll = mission.buildCommand('stop_active', {})
  // mission_server 异常应答不带 request_id。
  for (const command of [start, stop, stopAll]) {
    const view = mission.classifyReply(command, { ok: false, reason: 'request_or_storage_error' })
    assert.equal(view.phase, 'unconfirmed', command.op)
    assert.match(view.text, /结果待核/)
  }
  const journal = (command) => mission.classifyReply(command, { ok: false, reason: 'journal_unavailable' })
  assert.equal(journal(start).phase, 'rejected')
  assert.match(journal(start).text, /未执行/)
  assert.equal(journal(stop).phase, 'rejected')
  assert.match(journal(stop).text, /全局停止/)
  assert.equal(journal(stopAll).phase, 'unconfirmed')
  assert.match(journal(stopAll).text, /结果待核/)
  assert.match(mission.classifyReply(stopAll, { ok: true, recorded: false }).text, /尚未落盘/)
  assert.equal(mission.classifyReply({ op: 'query', mission_id: 'm1' },
    { ok: false, reason: 'mission_lookup_unavailable' }).phase, 'unconfirmed')
  assert.equal(mission.classifyReply(start, { ok: false, reason: 'executor_unavailable', request_id: start.request_id }).text, '执行器不可用')
})

// ---------- useMissionControl：WebSocket 替身 ----------
class FakeSocket {
  static instances = []
  static CONNECTING = 0; static OPEN = 1; static CLOSING = 2; static CLOSED = 3
  constructor(url) { this.url = url; this.readyState = 1; this.sent = []; this.listeners = {}; FakeSocket.instances.push(this) }
  addEventListener(type, fn) { (this.listeners[type] ??= []).push(fn) }
  send(text) { this.sent.push(JSON.parse(text)) }
  close() { if (this.readyState === 3) return; this.readyState = 3; this.emit('close', {}) }
  emit(type, event) { for (const fn of this.listeners[type] ?? []) fn(event) }
  message(payload) { this.emit('message', { data: JSON.stringify(payload) }) }
}
const timers = new Map()
let timerId = 0
const store = new Map()
globalThis.WebSocket = FakeSocket
globalThis.window = {
  location: { protocol: 'http:', host: '127.0.0.1:8000' },
  setTimeout: (fn) => { timers.set(++timerId, fn); return timerId },
  clearTimeout: (id) => { timers.delete(id) },
  localStorage: { getItem: key => store.get(key) ?? null, setItem: (key, value) => store.set(key, value) },
}
const flushTimers = () => { const pending = [...timers.values()]; timers.clear(); pending.forEach(fn => fn()) }
const originalWarn = console.warn
console.warn = () => {} // 组件外调用 onUnmounted 的 Vue 提示与测试无关
const { useMissionControl } = load('src/composables/useMissionControl.ts')

test('操作权：hello 后持有；关闭前未收到 hello 视为被拒', () => {
  FakeSocket.instances.length = 0
  const control = useMissionControl()
  control.acquire()
  const socket = FakeSocket.instances[0]
  assert.equal(socket.url, 'ws://127.0.0.1:8000/api/v1/ws/mission')
  assert.equal(control.phase.value, 'connecting')
  socket.message({ type: 'mission.hello', ok: true })
  assert.equal(control.phase.value, 'owned')

  const second = useMissionControl()
  second.acquire()
  FakeSocket.instances[1].close()
  assert.equal(second.phase.value, 'refused')
})

test('命令一次一条；掉线只记待核，不自动重发；重新接管后查询可核对', () => {
  FakeSocket.instances.length = 0
  timers.clear()
  const control = useMissionControl()
  control.acquire()
  let socket = FakeSocket.instances[0]
  socket.message({ type: 'mission.hello', ok: true })
  const start = mission.buildCommand('start', { mission_id: 'mission-x', goal: { frame_id: 'home', x_m: 1, y_m: 2, z_m: 3 } })
  assert.equal(control.send(start), true)
  assert.equal(control.send(mission.buildCommand('stop_active', {})), false, '有等待中的命令时拒绝再发')
  assert.deepEqual(socket.sent, [start])
  assert.ok(control.recentIds.value.includes('mission-x'), '发送前记住任务 ID')
  socket.close() // 模拟断线
  assert.equal(control.phase.value, 'lost')
  assert.equal(control.unresolved.value.command, start)
  assert.equal(control.pending.value, null)

  control.acquire()
  socket = FakeSocket.instances[1]
  socket.message({ type: 'mission.hello', ok: true })
  assert.equal(socket.sent.length, 0, '重新接管后不自动重发')
  control.send(mission.buildCommand('query', { mission_id: 'mission-x' }))
  socket.message({ ok: true, vehicle_id: 'auv8', origin: 'fixture', boot_id: 'b', mission: { mission_id: 'mission-x', state: 'running' } })
  assert.equal(control.result.value.view.phase, 'snapshot')
  assert.equal(control.unresolved.value, null)
})

test('受理应答与超时释放', () => {
  FakeSocket.instances.length = 0
  timers.clear()
  const control = useMissionControl()
  control.acquire()
  const socket = FakeSocket.instances[0]
  socket.message({ type: 'mission.hello', ok: true })
  timers.clear() // 丢弃 hello 计时器
  const stop = mission.buildCommand('stop', { mission_id: 'mission-y' })
  control.send(stop)
  socket.message({ ok: true, request_id: stop.request_id, mission: { mission_id: 'mission-y', state: 'stopping' } })
  assert.equal(control.result.value.view.phase, 'accepted')
  const stopAll = mission.buildCommand('stop_active', {})
  control.send(stopAll)
  flushTimers()
  assert.equal(control.phase.value, 'lost')
  assert.equal(control.unresolved.value.command, stopAll)
  assert.equal(socket.readyState, 3)
})

test('释放操作权只关闭本页连接，不发送停止', () => {
  FakeSocket.instances.length = 0
  const control = useMissionControl()
  control.acquire()
  const socket = FakeSocket.instances[0]
  socket.message({ type: 'mission.hello', ok: true })
  control.release()
  assert.equal(control.phase.value, 'idle')
  assert.equal(socket.sent.length, 0)
})

let failed = 0
for (const [name, body] of tests) {
  try { body(); console.log('ok   ' + name) } catch (error) { failed++; console.log('FAIL ' + name + '\n' + (error.stack ?? error)) }
}
console.warn = originalWarn
console.log(`${tests.length - failed}/${tests.length} passed`)
process.exit(failed ? 1 : 0)
