// 跨端回归：台站用真实八桨夹具帧（tools/fixture_auv8.py）经 ExternalSource 接收路径生成的快照，
// 交给前端 vehicle.ts 判定。由 tools/test_groundstation_wired_sources.py 生成快照文件并调用：
//   node tests/fixture_snapshots.test.mjs <snapshots.json>
// 单独运行时须自备同格式文件；没有参数时直接报错，不静默通过。
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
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

const file = process.argv[2]
if (!file) { console.error('用法：node tests/fixture_snapshots.test.mjs <snapshots.json>'); process.exit(2) }
const scenarios = JSON.parse(readFileSync(file, 'utf-8'))
const vehicle = load('src/domain/vehicle.ts')

// 与 RovView.vue 相同的入参组装：coreLive 取 true，只检验台站快照本身。
const conditions = (snapshot) => vehicle.rovConditions({
  coreLive: true, linkStatus: snapshot.device_link.status, linkError: snapshot.device_link.last_error ?? null,
  telemetry: snapshot.telemetry, required: snapshot.state.required_topics,
})
const kinds = (snapshot) => conditions(snapshot).map(item => item.kind)

const tests = []
const test = (name, body) => tests.push([name, body])

test('显示来源：夹具身份被前端识别为 FIXTURE 八桨 ROV 视图', () => {
  const identity = vehicle.parseVehicle(scenarios.nominal.vehicle)
  assert.ok(identity, '快照 vehicle 未通过前端解析')
  assert.deepEqual([identity.id, identity.type, identity.origin, identity.source], ['auv8-test', 'auv8', 'fixture', 'rov'])
  assert.equal(identity.boot_id, 'fixture-frontend')
  assert.equal(vehicle.viewKind(identity), 'rov')
  assert.equal(vehicle.originLabels[identity.origin], 'FIXTURE 夹具')
  assert.equal(vehicle.originTone(identity.origin), 'warn')
})

test('READY 与源时：navigation 必需且就绪，源时按 fixture_sim 时基显示', () => {
  const snapshot = scenarios.nominal
  assert.deepEqual(snapshot.state.required_topics, ['imu', 'pressure', 'dvl', 'navigation'])
  assert.equal(snapshot.telemetry.navigation.data.ready, true)
  assert.deepEqual(kinds(snapshot), ['ok'])
  // seq 5、5 Hz → 1.000 s；所有样本同一时基。
  for (const [name, sample] of Object.entries(snapshot.telemetry)) {
    assert.equal(vehicle.sourceTimeLabel(sample), 'fixture_sim · 1.000 s', name)
    assert.equal(vehicle.sampleStatus(sample), name === 'gps' ? 'invalid' : 'fresh', name)
  }
})

test('DVL 失锁：样本新鲜但判无效，速度字段列入无效字段', () => {
  const snapshot = scenarios.dvl_invalid
  const dvl = snapshot.telemetry.dvl
  assert.equal(vehicle.sampleStatus(dvl), 'invalid')
  assert.ok('velocity_body_mps' in dvl.invalid_fields)
  const result = conditions(snapshot)
  assert.deepEqual(result.map(item => item.kind), ['sensor_invalid'])
  assert.match(result[0].detail, /dvl/)
})

test('DVL 停更：过期且链路仍在线，与整艇断联分开', () => {
  const snapshot = scenarios.dvl_stale
  assert.equal(snapshot.device_link.status, 'connected')
  assert.equal(vehicle.sampleStatus(snapshot.telemetry.dvl), 'stale')
  const result = conditions(snapshot)
  assert.ok(result.some(item => item.kind === 'sensor_stale' && /过期：.*dvl/.test(item.detail)), JSON.stringify(result))
  assert.ok(!result.some(item => item.kind === 'vehicle_offline'))
})

test('导航未 READY：显示诊断 status', () => {
  const result = conditions(scenarios.nav_wait)
  assert.equal(result[0].kind, 'nav_not_ready')
  assert.equal(result[0].detail, 'WAIT_DVL')
})

test('整艇断联：只报断联并给出原因，旧值全部不新鲜', () => {
  const snapshot = scenarios.vehicle_offline
  const result = conditions(snapshot)
  assert.deepEqual(result.map(item => item.kind), ['vehicle_offline'])
  assert.equal(result[0].detail, '有效心跳超时')
  assert.ok(Object.values(snapshot.telemetry).every(sample => sample.fresh === false))
})

let failed = 0
for (const [name, body] of tests) {
  try { body(); console.log('ok   ' + name) } catch (error) { failed++; console.log('FAIL ' + name + '\n' + (error.stack ?? error)) }
}
console.log(`${tests.length - failed}/${tests.length} passed`)
process.exit(failed ? 1 : 0)
