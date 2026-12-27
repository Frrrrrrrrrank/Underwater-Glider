#!/usr/bin/env python3
"""在内存执行真实 frontend/src/domain/vehicle.ts 规则，覆盖双艇识别、回显、姿态与四轴说明。"""

import json
import shutil
import subprocess
import unittest

from test_frontend_control import COMPOSABLE_RUNNER
from test_frontend_fields import FRONTEND_DIR, NODE_RUNNER


class FrontendVehicleTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node = shutil.which("node")
        cls.esbuild = FRONTEND_DIR / "node_modules" / "esbuild"
        if not cls.node or not (cls.esbuild / "package.json").is_file():
            raise unittest.SkipTest("前端测试需要 Node 与已有 npm ci 依赖；不会自动联网安装")
        cls.fixture = {
            "snapshot": {
                "schema_version": 1,
                "generated_at": "2026-12-23T00:00:00Z",
                "backend": {"name": "urgc", "version": "1", "mode": "observe", "started_at": "2026-12-23T00:00:00Z"},
                "device_link": {
                    "transport": "ethernet_tcp",
                    "status": "connected",
                    "peer": "192.168.1.20:17882",
                    "session_id": "sess-1",
                    "connected_at": "2026-12-23T00:00:00Z",
                    "last_rx_at": "2026-12-23T00:00:00Z",
                    "last_tx_at": None,
                    "last_error": None,
                },
                "telemetry": {},
                "state": {
                    "generation": 1,
                    "overall_fresh": True,
                    "stale_reason": None,
                    "stale_topics": [],
                    "command_capability": "disabled",
                    "capabilities": {
                        "observe": True,
                        "realtime_control": False,
                        "parameter_write": False,
                        "autonomous_mission": False,
                        "intermittent_command": False,
                    },
                },
            },
            "identity": {
                "model": "AUV2",
                "session_id": "sess-auv",
                "control_session_id": "ctrl-1",
            },
            "echo": {
                "session_id": "sess-auv",
                "control_session_id": "ctrl-1",
                "sent_sequence": "42",
                "sequence": "42",
                "source": "sim",
                "action": "hold",
                "axes": [0, 0, 0, 550],
                "thrusters": [0, 0, 0, 0, -500, -500, 500, 500],
                "state": "active",
                "age_ms": 12,
                "stop_confirmed": False,
            },
            "attitude": {
                "source": "auv2",
                "sampled_at": "2026-12-23T00:00:00Z",
                "received_at": "2026-12-23T00:00:00Z",
                "device_tick_ms": 1000,
                "session_id": "sess-auv",
                "age_ms": 8,
                "stale_after_ms": 1500,
                "fresh": True,
                "invalid_fields": {},
                "quality": {"status": "valid", "reasons": []},
                "data": {"roll_deg": 4.2, "pitch_deg": -1.8, "yaw_deg": 135.5},
            },
        }

    def run_frontend(self, script, fixture=None):
        # 仅在内存转译真实 TS，不产出构建产物、缓存或临时文件。
        result = subprocess.run(
            [self.node, "-e", NODE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "domain" / "vehicle.ts")],
            input=json.dumps({"fixture": self.fixture if fixture is None else fixture, "script": script},
                             allow_nan=False),
            text=True, encoding="utf-8", capture_output=True, timeout=20,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_freshness_with_independent_clocks_and_frozen_heartbeat(self):
        """驱动真实 Vue 状态接收器。模拟每 50 ms 生成一帧，浏览器独立调度，期间重复同一序号。"""
        script = "const fixture=" + json.dumps(self.fixture, allow_nan=False) + ";\n" + r"""
let time = 0, next = 0, pulse, socket, station;
const timers = new Map();
global.performance = {now:()=>time};
global.location = {protocol:'http:',host:'127.0.0.1'};
global.fetch = () => new Promise(()=>{});
global.window = {
  location:global.location,
  setTimeout(fn,delay){ timers.set(++next,{fn,due:time+delay}); return next; },
  clearTimeout(id){ timers.delete(id); },
  setInterval(fn){ pulse=fn; return -1; }, clearInterval(){},
  addEventListener(){}, removeEventListener(){}
};
global.WebSocket = class {
  constructor(){ socket=this; this.listeners={}; }
  addEventListener(name,fn){ this.listeners[name]=fn; }
  close(){}
};
const renderer = vue.createRenderer({patchProp(){},insert(){},remove(){},createElement(){return {};},
  createText(){return {};},createComment(){return {};},setText(){},setElementText(){},parentNode(){return null;},nextSibling(){return null;}});
const app=renderer.createApp({setup(){ station=api.useStationState(); return ()=>null; }});
app.mount({});
const current = () => station.auvEcho.value;
function at(ms, tick = true){
  time=ms;
  for (const [id, task] of timers) if(task.due<=time){ timers.delete(id); task.fn(); }
  if(tick) pulse();
}
async function push(n, age, extra={}){
  const data = {...fixture.snapshot,vehicle:fixture.identity,
    device_link:{...fixture.snapshot.device_link,session_id:fixture.identity.session_id},
    auv_echo:{...fixture.echo,sequence:String(n),sent_sequence:String(n),age_ms:age,...extra}};
  socket.listeners.message({data:JSON.stringify({type:'heartbeat',data})});
  await vue.nextTick();
}
(async()=>{
  // 一分钟，采样相对前端时刻偏移 0..48 ms。推送时刻再加小幅抖动。
  for(let i=0;i<1200;i++){
    at(50*i+[0,7,2,11,4,9][i%6]);
    if(i) assert.equal(current().status,'valid','健康推送间隙不能撤值');
    await push(i,(i*13)%49);
    assert.equal(current().frame.sequence,String(i));
  }
  // 1199 之后给一个已用掉 149 ms 的新帧。只触发到期定时器，不靠 50 ms 公共时钟兜底。
  at(60000); await push(1200,149);
  assert.equal(current().status,'valid');
  at(60001,false); assert.equal(current().frame,null);
  at(60350); assert.match(current().label,/后台推送中断/);
  // 同序号重发并且年龄写成零，不能延长有效期。新的 lost 也只能代表当次确认。
  at(60400); await push(1208,0);
  at(60500); await push(1208,0);
  at(60549); assert.equal(current().status,'valid');
  at(60550); await push(1208,0);
  assert.equal(current().label,'回显中断，停止待确认');
  const lost={action:'lost',state:'lost',axes:Array(4).fill(0),thrusters:Array(8).fill(0)};
  at(60600); await push(1212,0,lost);
  assert.equal(current().frame,null);
  assert.equal(current().label,'手柄输入中断，等待重新回中');
  at(60750); await push(1212,0,lost);
  assert.equal(current().label,'回显中断，停止待确认');
  at(60800); await push(1216,0);
  assert.equal(current().status,'valid');
  app.unmount();
  assert.equal(timers.size,0);
})().catch(e=>{console.error(e);process.exitCode=1;});
"""
        result = subprocess.run(
            [self.node, "-e", COMPOSABLE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "composables" / "useStationState.ts")],
            input=json.dumps({"script": script}), text=True, encoding="utf-8",
            capture_output=True, timeout=20,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_identify_legacy_glider_sources_and_topics(self):
        """无 vehicle 字段时，仅凭本会话两种旧源与八个滑翔机主题可识别旧艇。"""
        self.run_frontend("""
const topics = ['ugekf', 'ugctl', 'ugwrm', 'ugbat', 'ugrds', 'ugps', 'ugio', 'ugraw'];
for (const source of ['ethernet_tcp', 'cli_ethernet_tcp']) {
  for (const topic of topics) {
    const snap = structuredClone(fixture.snapshot);
    snap.telemetry[topic] = { ...fixture.attitude, session_id: 'sess-1', source, fresh: false };
    assert.deepEqual(api.identifyVehicle(snap, true), { model: 'Glider', session_id: 'sess-1' }, source + ':' + topic);
  }
}
""")

    def test_identify_rejects_disconnect_empty_and_mismatched_sessions(self):
        """断连、离线、空/空白会话、错会话与畸形 vehicle 字段一律返回未知。"""
        self.run_frontend("""
const base = structuredClone(fixture.snapshot);
base.vehicle = { model: 'AUV2', session_id: 'sess-1', control_session_id: 'ctrl-1' };
assert.equal(api.identifyVehicle(null, true), null);
assert.equal(api.identifyVehicle(base, false), null);
for (const status of ['stopped', 'waiting', 'disconnected', 'error']) {
  const snap = structuredClone(base);
  snap.device_link.status = status;
  assert.equal(api.identifyVehicle(snap, true), null, status);
}
for (const session of [null, '', '   ', '\\t\\n']) {
  const snap = structuredClone(base);
  snap.device_link.session_id = session;
  snap.vehicle = { model: 'AUV2', session_id: session, control_session_id: 'ctrl-1' };
  snap.telemetry.ugekf = { ...fixture.attitude, session_id: session, source: 'ethernet_tcp' };
  assert.equal(api.identifyVehicle(snap, true), null, JSON.stringify(session));
}
// 旧会话遥测与错会话 vehicle 均不得生效。
const staleTopic = structuredClone(fixture.snapshot);
staleTopic.telemetry.ugekf = { ...fixture.attitude, session_id: 'old-session', source: 'ethernet_tcp' };
assert.equal(api.identifyVehicle(staleTopic, true), null);
const wrongVehicle = structuredClone(base);
wrongVehicle.vehicle.session_id = 'old-session';
assert.equal(api.identifyVehicle(wrongVehicle, true), null);
wrongVehicle.telemetry.ugctl = { ...fixture.attitude, session_id: 'sess-1', source: 'ethernet_tcp' };
assert.equal(api.identifyVehicle(wrongVehicle, true)?.model, 'Glider', '旧身份声明不否决当前已经核实的来源');
for (const malformed of ['AUV2', 123, true, [], {}]) {
  const snap = structuredClone(fixture.snapshot);
  snap.vehicle = malformed;
  assert.equal(api.identifyVehicle(snap, true), null, JSON.stringify(malformed));
}
""")

    def test_identify_explicit_identities_and_auv2_conflict(self):
        """明确身份按本会话校验；AUV2 无控制连接仍可识别，但与本会话旧艇主题冲突则撤下。"""
        self.run_frontend("""
const gliderSnap = structuredClone(fixture.snapshot);
gliderSnap.vehicle = { model: 'Glider', session_id: 'sess-1', control_session_id: 'ignored' };
assert.deepEqual(api.identifyVehicle(gliderSnap, true), { model: 'Glider', session_id: 'sess-1' });

const auvSnap = structuredClone(fixture.snapshot);
auvSnap.vehicle = { model: 'AUV2', session_id: 'sess-1', control_session_id: 'ctrl-9' };
assert.deepEqual(api.identifyVehicle(auvSnap, true), {
  model: 'AUV2', session_id: 'sess-1', control_session_id: 'ctrl-9',
});

// 操纵连接缺失或空白时保留 AUV2 身份，但置空控制连接以免显示八路。
for (const badCtrl of [undefined, null, '', '   ', 42]) {
  const snap = structuredClone(auvSnap);
  snap.vehicle.control_session_id = badCtrl;
  assert.deepEqual(api.identifyVehicle(snap, true), {
    model: 'AUV2', session_id: 'sess-1', control_session_id: null,
  }, String(badCtrl));
}

// 上一会话遗留的旧艇遥测不应污染当前 AUV2 会话。
const withOldGlider = structuredClone(auvSnap);
withOldGlider.telemetry.ugekf = { ...fixture.attitude, session_id: 'old-glider', source: 'ethernet_tcp' };
assert.equal(api.identifyVehicle(withOldGlider, true).model, 'AUV2');

// 同会话内出现任一旧源滑翔机主题即判定身份冲突。
for (const source of ['ethernet_tcp', 'cli_ethernet_tcp']) {
  const conflict = structuredClone(auvSnap);
  conflict.telemetry.ugctl = { ...fixture.attitude, session_id: 'sess-1', source };
  assert.equal(api.identifyVehicle(conflict, true), null, source);
}

for (const badModel of ['auv2', 'glider', 'ROV', '', null, 2]) {
  const snap = structuredClone(auvSnap);
  snap.vehicle.model = badModel;
  assert.equal(api.identifyVehicle(snap, true), null, String(badModel));
}
""")

    def test_identify_rejects_glider_conflict_with_same_session_auv2_data(self):
        """漏洞回归：同会话出现 AUV2 回显或姿态时，Glider（显式或旧源）不得通过识别以免误开 H7 入口。"""
        self.run_frontend("""
const auvPose = { ...fixture.attitude, session_id: 'sess-1', source: 'auv2' };
const auvEcho = { ...fixture.echo, session_id: 'sess-1' };

// 旧会话遗留的 AUV2 数据不应阻碍当前 Glider 会话。
const cleanGlider = structuredClone(fixture.snapshot);
cleanGlider.vehicle = { model: 'Glider', session_id: 'sess-1' };
cleanGlider.telemetry.auv_attitude = { ...auvPose, session_id: 'old-auv' };
cleanGlider.auv_echo = { ...auvEcho, session_id: 'old-auv' };
assert.deepEqual(api.identifyVehicle(cleanGlider, true), { model: 'Glider', session_id: 'sess-1' });

// 同会话并存 Glider 与 AUV2 证据属于来源冲突，应返回 null。
const explicitWithPose = structuredClone(fixture.snapshot);
explicitWithPose.vehicle = { model: 'Glider', session_id: 'sess-1' };
explicitWithPose.telemetry.auv_attitude = auvPose;
assert.equal(api.identifyVehicle(explicitWithPose, true), null, '显式 Glider 与同会话 auv_attitude 冲突');

const explicitWithEcho = structuredClone(fixture.snapshot);
explicitWithEcho.vehicle = { model: 'Glider', session_id: 'sess-1' };
explicitWithEcho.auv_echo = auvEcho;
assert.equal(api.identifyVehicle(explicitWithEcho, true), null, '显式 Glider 与同会话 auv_echo 冲突');

const legacyWithPose = structuredClone(fixture.snapshot);
legacyWithPose.telemetry.ugekf = { ...fixture.attitude, session_id: 'sess-1', source: 'ethernet_tcp' };
legacyWithPose.telemetry.auv_attitude = auvPose;
assert.equal(api.identifyVehicle(legacyWithPose, true), null, '旧源 Glider 与同会话 auv_attitude 冲突');

const legacyWithEcho = structuredClone(fixture.snapshot);
legacyWithEcho.telemetry.ugekf = { ...fixture.attitude, session_id: 'sess-1', source: 'cli_ethernet_tcp' };
legacyWithEcho.auv_echo = auvEcho;
assert.equal(api.identifyVehicle(legacyWithEcho, true), null, '旧源 Glider 与同会话 auv_echo 冲突');
""")

    def test_identify_rejects_prefix_port_and_unqualified_guessing(self):
        """绝不依据端口、会话名前缀、伪主题前缀、未授权来源或仅有 AUV2 回显猜测艇型。"""
        self.run_frontend("""
const snap = structuredClone(fixture.snapshot);
snap.device_link.session_id = 'AUV2-glider-17882';
snap.device_link.peer = 'AUV2:17882';
snap.auv_echo = { ...fixture.echo, session_id: 'AUV2-glider-17882' };
snap.telemetry = {
  ugfake: { ...fixture.attitude, session_id: 'AUV2-glider-17882', source: 'ethernet_tcp' },
  ugekf2: { ...fixture.attitude, session_id: 'AUV2-glider-17882', source: 'cli_ethernet_tcp' },
  ugekf: { ...fixture.attitude, session_id: 'AUV2-glider-17882', source: 'ethernet_tcp_v2' },
  ugctl: { ...fixture.attitude, session_id: 'AUV2-glider-17882', source: 'auv2' },
  auv_attitude: { ...fixture.attitude, session_id: 'AUV2-glider-17882', source: 'auv2' },
};
assert.equal(api.identifyVehicle(snap, true), null);
""")

    def test_format_axis_sign_percent_precision_and_invalid_values(self):
        """核对千分整数转百分比：零无符号，负数用 Unicode 负号，非整百分数一位小数，异常值返回破折号。"""
        self.run_frontend("""
const MINUS = '\\u2212';
assert.equal(api.formatAxis(0), '0%');
assert.equal(api.formatAxis(-0), '0%');
assert.equal(api.formatAxis(1), '+0.1%');
assert.equal(api.formatAxis(-1), MINUS + '0.1%');
assert.equal(api.formatAxis(500), '+50%');
assert.equal(api.formatAxis(-500), MINUS + '50%');
assert.equal(api.formatAxis(555), '+55.5%');
assert.equal(api.formatAxis(-999), MINUS + '99.9%');
assert.equal(api.formatAxis(1000), '+100%');
assert.equal(api.formatAxis(-1000), MINUS + '100%');
assert.ok(!api.formatAxis(-10).startsWith('-'), '负数应使用 Unicode 负号而非 ASCII 连字符');

// 穷举协议合法范围 [-1000, 1000]，确认无 IEEE-754 浮点尾差。
for (let v = -1000; v <= 1000; v++) {
  const text = api.formatAxis(v);
  if (v === 0) {
    assert.equal(text, '0%');
  } else {
    const abs = Math.abs(v);
    const body = abs % 10 === 0 ? String(abs / 10) : Math.floor(abs / 10) + '.' + (abs % 10);
    assert.equal(text, (v > 0 ? '+' : MINUS) + body + '%', String(v));
  }
}

for (const bad of [null, undefined, NaN, Infinity, -Infinity, 1001, -1001, 0.5, -0.1, '0', '500', true, false, {}, []]) {
  assert.equal(api.formatAxis(bad), '—', String(bad));
}
""")

    def test_read_auv_echo_valid_zero_and_mixed_without_recomputing(self):
        """核对有效零、各正常状态与混控八路透传；绝不按杆量补算或改写原帧。"""
        self.run_frontend("""
const zeros = [0, 0, 0, 0, 0, 0, 0, 0];
// 有效零：active+hold、ready+idle、neutral+idle/hold 均应为 valid 且保留全零回显。
for (const [action, state, expectedLabel] of [
  ['hold', 'active', '使能已按住'],
  ['idle', 'ready', '已回中，等待使能'],
  ['idle', 'neutral', '请松开使能并回中'],
  ['hold', 'neutral', '请松开使能并回中'],
]) {
  const raw = { ...fixture.echo, action, state, axes: [0, 0, 0, 0], thrusters: [...zeros] };
  const snapshotBefore = JSON.stringify(raw);
  const res = api.readAuvEcho(fixture.identity, raw, 0);
  assert.equal(res.status, 'valid', action + '/' + state);
  assert.equal(res.label, expectedLabel);
  assert.deepEqual(res.frame.thrusters, zeros);
  assert.equal(JSON.stringify(raw), snapshotBefore, '不得改写原始回显对象');
}

assert.equal(api.readAuvEcho(fixture.identity, {
  ...fixture.echo, action: 'idle', state: 'ready', axes: [101, 0, 0, 0], thrusters: zeros
}, 0).status, 'unknown', '超出回中死区不得提示等待使能');

// 混控样例（对照 manual.cpp 与交接验收）：sim 与 pad 两源、正负零混控、满量程与最小步长。
const mixedCases = [
  { source: 'sim', axes: [0, 0, 0, 550], thrusters: [0, 0, 0, 0, -500, -500, 500, 500] },
  { source: 'pad', axes: [550, 550, 0, 0], thrusters: [0, 1000, 0, 1000, 0, 0, 0, 0] },
  { source: 'sim', axes: [1000, 1000, 0, -1000], thrusters: [0, 1000, 0, 1000, 1000, 1000, -1000, -1000] },
  { source: 'pad', axes: [0, 0, 0, 0], thrusters: [1, -1, 999, -999, 1000, -1000, 0, -0] },
];
for (const entry of mixedCases) {
  const frame = { ...fixture.echo, ...entry };
  const res = api.readAuvEcho(fixture.identity, frame, 10);
  assert.equal(res.status, 'valid');
  assert.equal(res.label, '使能已按住');
  assert.equal(res.frame.age_ms, 22);
  assert.deepEqual(res.frame.thrusters, entry.thrusters);
  assert.deepEqual(res.frame.axes, entry.axes);
}
""")

    def test_read_auv_echo_uint64_sequence_and_mismatch(self):
        """核对无符号 64 位十进制序号逐位校验，覆盖超过 2^53 精度区、溢出、前导零与收发不符。"""
        self.run_frontend("""
for (const seq of ['0', '1', '42', '9007199254740991', '9007199254740992',
                   '9007199254740993', '9999999999999999999', '18446744073709551615']) {
  const res = api.readAuvEcho(fixture.identity, { ...fixture.echo, sequence: seq, sent_sequence: seq }, 0);
  assert.equal(res.status, 'valid', seq);
  assert.equal(res.frame.sequence, seq);
}

// 超过 2^53 后 JS Number 会混淆的相邻序号必须严格区分。
for (const [sent, recv] of [
  ['41', '42'],
  ['9007199254740992', '9007199254740993'],
  ['18446744073709551614', '18446744073709551615'],
  [42, '42'],
]) {
  const res = api.readAuvEcho(fixture.identity, { ...fixture.echo, sent_sequence: sent, sequence: recv }, 0);
  assert.deepEqual(res, { status: 'unknown', label: '收发序号不符', frame: null }, sent + '!=' + recv);
}

for (const bad of ['', '00', '01', '-1', '+1', ' 1', '1 ', '1.0', '1e5', 'abc',
                   '18446744073709551616', '19999999999999999999', '100000000000000000000', 42, null, undefined]) {
  const res = api.readAuvEcho(fixture.identity, { ...fixture.echo, sequence: bad, sent_sequence: bad }, 0);
  assert.deepEqual(res, { status: 'unknown', label: '收发序号不符', frame: null }, String(bad));
}
""")

    def test_read_auv_echo_waiting_and_wrong_control_session(self):
        """非 AUV2 或缺帧返回等待；无控制连接、错设备会话或错控制连接整组撤下。"""
        self.run_frontend("""
const waiting = { status: 'waiting', label: '等待艇端回显', frame: null };
assert.deepEqual(api.readAuvEcho(null, fixture.echo, 0), waiting);
assert.deepEqual(api.readAuvEcho({ model: 'Glider', session_id: 'sess-auv' }, fixture.echo, 0), waiting);
assert.deepEqual(api.readAuvEcho(fixture.identity, null, 0), waiting);
assert.deepEqual(api.readAuvEcho(fixture.identity, undefined, 0), waiting);
assert.deepEqual(api.readAuvEcho({ ...fixture.identity, control_session_id: null }, null, 0), waiting);

const mismatch = { status: 'unknown', label: '回显会话不符', frame: null };
assert.deepEqual(api.readAuvEcho({ ...fixture.identity, control_session_id: null }, fixture.echo, 0), mismatch);
assert.deepEqual(api.readAuvEcho({ ...fixture.identity, control_session_id: undefined }, fixture.echo, 0), mismatch);
assert.deepEqual(api.readAuvEcho(fixture.identity, { ...fixture.echo, session_id: 'other-device' }, 0), mismatch);
assert.deepEqual(api.readAuvEcho(fixture.identity, { ...fixture.echo, control_session_id: 'ctrl-old' }, 0), mismatch);
""")

    def test_read_auv_echo_and_attitude_reject_blank_direct_session_ids(self):
        """漏洞回归：直接调用 readAuvEcho/readAuvAttitude 时，空串或纯空白会话号不得匹配通过。"""
        self.run_frontend("""
for (const blank of ['', '   ']) {
  const echoEmptyDev = api.readAuvEcho(
    { model: 'AUV2', session_id: blank, control_session_id: 'ctrl-1' },
    { ...fixture.echo, session_id: blank, control_session_id: 'ctrl-1' },
    0,
  );
  assert.equal(echoEmptyDev.status, 'unknown', '空设备会话不应放行回显: ' + JSON.stringify(blank));
  assert.equal(echoEmptyDev.frame, null);

  const echoBlankCtrl = api.readAuvEcho(
    { model: 'AUV2', session_id: 'sess-auv', control_session_id: blank },
    { ...fixture.echo, session_id: 'sess-auv', control_session_id: blank },
    0,
  );
  assert.equal(echoBlankCtrl.status, 'unknown', '空控制连接不应放行回显: ' + JSON.stringify(blank));
  assert.equal(echoBlankCtrl.frame, null);

  const poseBlankDev = api.readAuvAttitude(
    { model: 'AUV2', session_id: blank, control_session_id: null },
    { ...fixture.attitude, session_id: blank },
  );
  assert.equal(poseBlankDev, null, '空设备会话不应放行姿态: ' + JSON.stringify(blank));
}
""")

    def test_read_auv_echo_rejects_malformed_inputs_and_state_conflicts(self):
        """异常输入、稀疏数组、越界值、非激活态非零推进器与非法状态组合均整组撤下，杜绝误点亮。"""
        self.run_frontend("""
const formatErr = { status: 'unknown', label: '回显格式错误', frame: null };
const sparse4 = new Array(4);
const sparse8 = new Array(8);
const badFormatCases = [
  { source: 'keyboard' },
  { source: '' },
  { axes: [0, 0, 0] },
  { axes: [0, 0, 0, 0, 0] },
  { axes: sparse4 },
  { axes: { 0: 0, 1: 0, 2: 0, 3: 0, length: 4 } },
  { axes: [0, 0, 0, 1001] },
  { axes: [-1001, 0, 0, 0] },
  { axes: [0, 0.5, 0, 0] },
  { axes: [0, NaN, 0, 0] },
  { axes: [0, '0', 0, 0] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { thrusters: sparse8 },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, 1001] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, -1001] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, 1.5] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, Infinity] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, '0'] },
  { age_ms: -1 },
  { age_ms: NaN },
  { age_ms: Infinity },
  { age_ms: '12' },
  { stop_confirmed: 0 },
  { stop_confirmed: 'false' },
  { stop_confirmed: null },
];
for (const patch of badFormatCases) {
  assert.deepEqual(api.readAuvEcho(fixture.identity, { ...fixture.echo, ...patch }, 0), formatErr, JSON.stringify(patch));
}
for (const badElapsed of [-0.01, -1, NaN, Infinity, -Infinity, '0', null]) {
  assert.deepEqual(api.readAuvEcho(fixture.identity, fixture.echo, badElapsed), formatErr, String(badElapsed));
}
// 非对象畸形帧不得抛异常。
for (const nonObj of ['ECHO/1', 123, true, []]) {
  const res = api.readAuvEcho(fixture.identity, nonObj, 0);
  assert.equal(res.status, 'unknown');
  assert.equal(res.frame, null);
}

// 非 active 状态绝不允许出现非零推进器，非 stop 动作绝不允许带 stop_confirmed=true。
const conflict = { status: 'unknown', label: '回显状态冲突', frame: null };
assert.deepEqual(api.readAuvEcho(fixture.identity, { ...fixture.echo, stop_confirmed: true }, 0), conflict);
for (const state of ['ready', 'neutral', 'lost', 'stopped', 'timeout', 'invalid', 'closed']) {
  const action = state === 'ready' ? 'idle' : state === 'lost' ? 'lost' : 'hold';
  assert.deepEqual(
    api.readAuvEcho(fixture.identity, { ...fixture.echo, action, state, thrusters: [1, 0, 0, 0, 0, 0, 0, 0] }, 0),
    conflict,
    state,
  );
}

// 非法动作/状态组合与艇端终态故障均标记回显不可用。
const unavailable = { status: 'unknown', label: '回显不可用，停止待确认', frame: null };
const zeros = [0, 0, 0, 0, 0, 0, 0, 0];
for (const [action, state] of [
  ['idle', 'active'],
  ['lost', 'active'],
  ['hold', 'ready'],
  ['lost', 'ready'],
  ['lost', 'neutral'],
  ['hold', 'lost'],
  ['idle', 'lost'],
  ['hold', 'stopped'],
  ['hold', 'timeout'],
  ['hold', 'invalid'],
  ['hold', 'closed'],
  ['unknown_action', 'active'],
  ['hold', 'unknown_state'],
]) {
  assert.deepEqual(
    api.readAuvEcho(fixture.identity, { ...fixture.echo, action, state, thrusters: zeros }, 0),
    unavailable,
    action + '/' + state,
  );
}
""")

    def test_read_auv_echo_stop_confirmation_and_lost_states(self):
        """核对停止已确认、无确认及输入丢失三类安全状态，避免把未确认停止或丢流误判为已停。"""
        self.run_frontend("""
const stoppedBase = {
  ...fixture.echo,
  action: 'stop',
  state: 'stopped',
  axes: [0, 0, 0, 0],
  thrusters: [0, 0, 0, 0, 0, 0, 0, 0],
  stop_confirmed: true,
};
assert.deepEqual(
  api.readAuvEcho(fixture.identity, stoppedBase, 0),
  { status: 'stopped', label: '已收到停止确认', frame: null },
);

const pendingStop = { status: 'unknown', label: '停止待确认', frame: null };
for (const patch of [
  { stop_confirmed: false },
  { state: 'active' },
  { state: 'ready' },
  { state: 'lost' },
  { axes: [1, 0, 0, 0] },
  { thrusters: [0, 0, 0, 0, 0, 0, 0, -1] },
]) {
  assert.deepEqual(api.readAuvEcho(fixture.identity, { ...stoppedBase, ...patch }, 0), pendingStop, JSON.stringify(patch));
}

const lostFrame = {
  ...fixture.echo,
  action: 'lost',
  state: 'lost',
  axes: [0, 0, 0, 0],
  thrusters: [0, 0, 0, 0, 0, 0, 0, 0],
  stop_confirmed: false,
};
assert.deepEqual(
  api.readAuvEcho(fixture.identity, lostFrame, 0),
  { status: 'lost', label: '手柄输入中断，等待重新回中', frame: null },
);
assert.deepEqual(
  api.readAuvEcho(fixture.identity, { ...lostFrame, thrusters: [0, 50, 0, 0, 0, 0, 0, 0] }, 0),
  { status: 'unknown', label: '回显状态冲突', frame: null },
);
""")

    def test_read_auv_echo_150ms_timeout_boundary(self):
        """核对 150 ms 帧龄上限：未到期向下取整输出，达到或超过 150 ms 立即撤下并提示停止待确认。"""
        self.run_frontend("""
assert.equal(api.ECHO_TIMEOUT_MS, 150);
for (const [ageMs, elapsed, expectedAge] of [
  [0, 0, 0],
  [12, 0.9, 12],
  [149, 0, 149],
  [149.9, 0, 149],
  [50, 99.9, 149],
]) {
  const res = api.readAuvEcho(fixture.identity, { ...fixture.echo, age_ms: ageMs }, elapsed);
  assert.equal(res.status, 'valid', ageMs + '+' + elapsed);
  assert.equal(res.frame.age_ms, expectedAge);
}

const timedOut = { status: 'unknown', label: '回显中断，停止待确认', frame: null };
for (const [ageMs, elapsed] of [[150, 0], [50, 100], [0, 150], [150.1, 0], [1e308, 1e308]]) {
  assert.deepEqual(api.readAuvEcho(fixture.identity, { ...fixture.echo, age_ms: ageMs }, elapsed), timedOut);
}
// 待命、回中、丢失、未确认停止在到期后同样必须撤下。
const zeros = [0, 0, 0, 0, 0, 0, 0, 0];
for (const patch of [
  { action: 'idle', state: 'ready', thrusters: zeros },
  { action: 'idle', state: 'neutral', thrusters: zeros },
  { action: 'lost', state: 'lost', thrusters: zeros },
  { action: 'stop', state: 'stopped', axes: [0, 0, 0, 0], thrusters: zeros, stop_confirmed: false },
]) {
  assert.deepEqual(
    api.readAuvEcho(fixture.identity, { ...fixture.echo, ...patch, age_ms: 100 }, 50),
    timedOut,
    JSON.stringify(patch),
  );
}
""")

    def test_read_auv_echo_confirmed_stop_does_not_regress_after_150ms(self):
        """漏洞回归：同控制会话已确认停止后，艇端按协议断链，150 ms 后重传该帧不应误翻为停止待确认。"""
        self.run_frontend("""
const stopped = {
  ...fixture.echo,
  action: 'stop',
  state: 'stopped',
  axes: [0, 0, 0, 0],
  thrusters: [0, 0, 0, 0, 0, 0, 0, 0],
  stop_confirmed: true,
  age_ms: 20,
};
assert.deepEqual(
  api.readAuvEcho(fixture.identity, stopped, 150),
  { status: 'stopped', label: '已收到停止确认', frame: null },
);
""")

    def test_read_auv_attitude_independent_source_and_angle_bounds(self):
        """核对 AUV2 姿态独立数据源：不依赖控制连接，严检来源/会话/质量/角度边界，航向独立可选。"""
        self.run_frontend("""
const noControl = { model: 'AUV2', session_id: 'sess-auv', control_session_id: null };
assert.deepEqual(api.readAuvAttitude(noControl, fixture.attitude), { roll: 4.2, pitch: -1.8, yaw: 135.5 });

// 零值与边界角均应有效。
assert.deepEqual(
  api.readAuvAttitude(noControl, { ...fixture.attitude, data: { roll_deg: 0, pitch_deg: 0, yaw_deg: 0 } }),
  { roll: 0, pitch: 0, yaw: 0 },
);
assert.deepEqual(
  api.readAuvAttitude(noControl, { ...fixture.attitude, data: { roll_deg: -180, pitch_deg: 90, yaw_deg: -360 } }),
  { roll: -180, pitch: 90, yaw: -360 },
);
assert.deepEqual(
  api.readAuvAttitude(noControl, { ...fixture.attitude, data: { roll_deg: 180, pitch_deg: -90, yaw_deg: 360 } }),
  { roll: 180, pitch: -90, yaw: 360 },
);

// 航向缺失、越界、无效或被标记 invalid_fields 时保留横滚与俯仰。
for (const patch of [
  { data: { roll_deg: 1, pitch_deg: -2 } },
  { data: { roll_deg: 1, pitch_deg: -2, yaw_deg: 360.1 } },
  { data: { roll_deg: 1, pitch_deg: -2, yaw_deg: NaN } },
  { data: { roll_deg: 1, pitch_deg: -2, yaw_deg: '90' } },
  { data: { roll_deg: 1, pitch_deg: -2, yaw_deg: 90 }, invalid_fields: { yaw_deg: 'stale' } },
]) {
  assert.deepEqual(api.readAuvAttitude(noControl, { ...fixture.attitude, ...patch }), { roll: 1, pitch: -2, yaw: null });
}

// 身份、来源、会话、新鲜度、质量及 roll/pitch 异常均撤下整组姿态。
assert.equal(api.readAuvAttitude(null, fixture.attitude), null);
assert.equal(api.readAuvAttitude({ model: 'Glider', session_id: 'sess-auv' }, fixture.attitude), null);
assert.equal(api.readAuvAttitude(noControl, undefined), null);
for (const patch of [
  { fresh: false },
  { session_id: 'other' },
  { source: 'ethernet_tcp' },
  { source: 'cli_ethernet_tcp' },
  { source: 'sim' },
  { source: 'pad' },
  { source: 'auv2_sim' },
  { quality: undefined },
  { quality: { status: 'invalid', reasons: ['bad'] } },
  { quality: { status: 'unknown', reasons: [] } },
  { data: { roll_deg: 180.01, pitch_deg: 0, yaw_deg: 0 } },
  { data: { roll_deg: -180.01, pitch_deg: 0, yaw_deg: 0 } },
  { data: { roll_deg: 0, pitch_deg: 90.01, yaw_deg: 0 } },
  { data: { roll_deg: 0, pitch_deg: -90.01, yaw_deg: 0 } },
  { data: { roll_deg: NaN, pitch_deg: 0 } },
  { data: { roll_deg: 0, pitch_deg: Infinity } },
  { data: { roll_deg: '0', pitch_deg: 0 } },
  { data: { pitch_deg: 0 } },
  { data: { roll_deg: 0 } },
  { invalid_fields: { roll_deg: 'non_finite' } },
  { invalid_fields: { pitch_deg: 'non_finite' } },
]) {
  assert.equal(api.readAuvAttitude(noControl, { ...fixture.attitude, ...patch }), null, JSON.stringify(patch));
}
""")

    def test_describe_input_deadband_and_four_axis_directions(self):
        """对照 manual.cpp 核对非活动透传、10% 死区边界、四轴八方向及多轴拼接。"""
        self.run_frontend("""
const activeEcho = axes => ({
  status: 'valid',
  label: '使能已按住',
  frame: { ...fixture.echo, action: 'hold', state: 'active', axes },
});

// 无帧或非 active 状态不输出方向说明，即使 neutral 带非零杆量也只透传状态文案。
assert.deepEqual(
  api.describeInput({ status: 'waiting', label: '等待艇端回显', frame: null }),
  { label: '等待艇端回显', detail: '', note: '' },
);
assert.deepEqual(
  api.describeInput({
    status: 'valid',
    label: '请松开使能并回中',
    frame: { ...fixture.echo, action: 'hold', state: 'neutral', axes: [550, 0, 0, 0], thrusters: [0, 0, 0, 0, 0, 0, 0, 0] },
  }),
  { label: '请松开使能并回中', detail: '', note: '' },
);

// 死区边界：全零为双杆回中，±100 仍在 10% 死区内，±101 立即触发。
assert.deepEqual(
  api.describeInput(activeEcho([0, 0, 0, 0])),
  { label: '双杆回中', detail: '四轴均在死区内', note: '艇端死区 10%' },
);
assert.deepEqual(
  api.describeInput(activeEcho([100, -100, 100, -100])),
  { label: '死区内', detail: '四轴均在死区内', note: '艇端死区 10%' },
);
assert.deepEqual(
  api.describeInput(activeEcho([101, 0, 0, 0])),
  { label: '右转', detail: '左杆右推 10.1%', note: '艇端死区 10%' },
);

// 四轴八方向逐项对照 manual.cpp（LX 偏航、LY 进退、RX 横滚、RY 俯仰）。
for (const [axes, label, detail] of [
  [[550, 0, 0, 0], '右转', '左杆右推 55%'],
  [[-550, 0, 0, 0], '左转', '左杆左推 55%'],
  [[0, 550, 0, 0], '前进', '左杆前推 55%'],
  [[0, -550, 0, 0], '后退', '左杆后拉 55%'],
  [[0, 0, 550, 0], '右舷下沉', '右杆右推 55%'],
  [[0, 0, -550, 0], '左舷下沉', '右杆左推 55%'],
  [[0, 0, 0, 550], '机头下压', '右杆前推 55%'],
  [[0, 0, 0, -550], '机头上抬', '右杆后拉 55%'],
]) {
  assert.deepEqual(api.describeInput(activeEcho(axes)), { label, detail, note: '艇端死区 10%' }, detail);
}

// 多轴同时超死区时按 LX -> LY -> RX -> RY 顺序拼接并提醒以艇端回显为准。
assert.deepEqual(
  api.describeInput(activeEcho([550, 550, 0, -1000])),
  {
    label: '右转 · 前进 · 机头上抬',
    detail: '左杆右推 55%，左杆前推 55%，右杆后拉 100%',
    note: '各通道读数以艇端回显为准',
  },
);
""")

    def test_identify_rejects_glider_conflict_with_same_session_auv2_depth_and_pressure(self):
        """同会话出现 auv_depth/auv_pressure/auv_estimator 时，Glider（显式或旧源）不得通过识别。"""
        self.run_frontend("""
for (const topic of ['auv_depth', 'auv_pressure', 'auv_estimator']) {
  const sample = { ...fixture.attitude, session_id: 'sess-1', source: 'auv2', data: { valid: true } };

  const clean = structuredClone(fixture.snapshot);
  clean.vehicle = { model: 'Glider', session_id: 'sess-1' };
  clean.telemetry[topic] = { ...sample, session_id: 'old-auv' };
  assert.deepEqual(api.identifyVehicle(clean, true), { model: 'Glider', session_id: 'sess-1' }, 'old:' + topic);

  const explicitConflict = structuredClone(fixture.snapshot);
  explicitConflict.vehicle = { model: 'Glider', session_id: 'sess-1' };
  explicitConflict.telemetry[topic] = sample;
  assert.equal(api.identifyVehicle(explicitConflict, true), null, 'explicit:' + topic);

  const legacyConflict = structuredClone(fixture.snapshot);
  legacyConflict.telemetry.ugekf = { ...fixture.attitude, session_id: 'sess-1', source: 'ethernet_tcp' };
  legacyConflict.telemetry[topic] = sample;
  assert.equal(api.identifyVehicle(legacyConflict, true), null, 'legacy:' + topic);
}
""")

    def test_read_auv_depth_and_vertical_speed_independent_zero_and_timeout(self):
        """核对 AUV2 深度与下向速度独立过滤：0 合法、>=250ms 撤值、不跨艇/不跨会话。"""
        self.run_frontend("""
assert.equal(api.AUV_TELEMETRY_TIMEOUT_MS, 250);
const id = { model: 'AUV2', session_id: 'sess-auv', control_session_id: null };
const baseDepth = {
  ...fixture.attitude,
  age_ms: 15,
  stale_after_ms: 249,
  data: { depth_m: 1.25, vertical_speed_m_s: -0.35, valid: true, reason: 'ok' },
};

assert.deepEqual(api.readAuvDepth(id, baseDepth), { depth: 1.25, verticalSpeed: -0.35 });
// 0 与 -0 均合法。
assert.deepEqual(
  api.readAuvDepth(id, { ...baseDepth, data: { depth_m: 0, vertical_speed_m_s: -0, valid: true } }),
  { depth: 0, verticalSpeed: 0 },
);
assert.equal(api.formatAuvNumber(0, 2), '0.00');
assert.equal(api.formatAuvNumber(-0.001, 2), '0.00');
assert.equal(api.formatAuvNumber(-0.35, 2), '-0.35');
assert.equal(api.formatAuvNumber(null, 2), '—');
assert.equal(api.formatAuvNumber(NaN, 2), '—');

// 下向速度缺失、非有限或被 invalid_fields 标记时保留深度；深度缺失时保留有效下向速度。
assert.deepEqual(
  api.readAuvDepth(id, { ...baseDepth, data: { depth_m: 0.1, valid: true } }),
  { depth: 0.1, verticalSpeed: null },
);
assert.deepEqual(
  api.readAuvDepth(id, { ...baseDepth, data: { depth_m: 0.1, vertical_speed_m_s: NaN, valid: true } }),
  { depth: 0.1, verticalSpeed: null },
);
assert.deepEqual(
  api.readAuvDepth(id, { ...baseDepth, invalid_fields: { vertical_speed_m_s: 'stale' } }),
  { depth: 1.25, verticalSpeed: null },
);
assert.deepEqual(
  api.readAuvDepth(id, { ...baseDepth, data: { depth_m: null, vertical_speed_m_s: 0, valid: true } }),
  { depth: null, verticalSpeed: 0 },
);

// 250ms 边界：249ms 合法，250ms 及以上立即撤值（姿态同样遵守 250ms 上限）。
assert.deepEqual(api.readAuvDepth(id, { ...baseDepth, age_ms: 0 }), { depth: 1.25, verticalSpeed: -0.35 });
assert.deepEqual(api.readAuvDepth(id, { ...baseDepth, age_ms: 249 }), { depth: 1.25, verticalSpeed: -0.35 });
assert.equal(api.readAuvDepth(id, { ...baseDepth, age_ms: 250 }), null);
assert.equal(api.readAuvDepth(id, { ...baseDepth, age_ms: 250.1 }), null);
assert.equal(api.readAuvAttitude(id, { ...fixture.attitude, age_ms: 250 }), null);

// 跨艇、跨会话、错误来源、过期、无效标志与非有限数值一律撤值。
assert.equal(api.readAuvDepth(null, baseDepth), null);
assert.equal(api.readAuvDepth({ model: 'Glider', session_id: 'sess-auv' }, baseDepth), null);
assert.equal(api.readAuvDepth({ model: 'AUV2', session_id: '  ', control_session_id: null }, baseDepth), null);
for (const patch of [
  { fresh: false },
  { session_id: 'other-sess' },
  { source: 'ethernet_tcp' },
  { source: 'cli_ethernet_tcp' },
  { source: 'sim' },
  { age_ms: -1 },
  { age_ms: NaN },
  { quality: { status: 'invalid', reasons: ['reset'] } },
  { quality: { status: 'unknown', reasons: [] } },
  { invalid_fields: { valid: 'reset' } },
  { data: { depth_m: 1.0, valid: false, reason: 'reset' } },
  { data: { depth_m: 1000.1, valid: true } },
  { data: { depth_m: NaN, vertical_speed_m_s: Infinity, valid: true } },
  { data: { depth_m: '0.5', valid: true } },
]) {
  assert.equal(api.readAuvDepth(id, { ...baseDepth, ...patch }), null, JSON.stringify(patch));
}
""")

    def test_read_auv_pressure_water_only_kpa_and_timeout(self):
        """核对外部水压按 pressure_pa / 1000 显示 kPa，绝不拿空气源或表面压替代，>=250ms 撤值。"""
        self.run_frontend("""
const id = { model: 'AUV2', session_id: 'sess-auv', control_session_id: null };
const basePressure = {
  ...fixture.attitude,
  age_ms: 20,
  stale_after_ms: 249,
  data: { device_id: 5142033, pressure_pa: 102281, surface_pa: 101300, valid: true, reason: 'ok' },
};

const parsed = api.readAuvPressure(id, basePressure);
assert.equal(parsed.pressurePa, 102281);
assert.equal(parsed.pressureKpa, 102.281);
assert.equal(parsed.surfacePa, 101300);
assert.equal(parsed.deviceId, 5142033);
assert.equal(api.formatAuvNumber(parsed.pressureKpa, 2), '102.28');

assert.ok(api.readAuvPressure(id, { ...basePressure, age_ms: 249 }) !== null);
assert.equal(api.readAuvPressure(id, { ...basePressure, age_ms: 250 }), null);

// 不拿 surface_pa 或空气源代替水压，非法/非正水压与跨艇跨会话一律撤值。
assert.equal(api.readAuvPressure({ model: 'Glider', session_id: 'sess-auv' }, basePressure), null);
for (const patch of [
  { fresh: false },
  { session_id: 'other' },
  { source: 'ethernet_tcp' },
  { source: 'air' },
  { quality: { status: 'invalid', reasons: ['auv_invalid'] } },
  { data: { device_id: 5142033, surface_pa: 101300, valid: true } },
  { data: { device_id: 5142033, pressure_pa: 0, surface_pa: 101300, valid: true } },
  { data: { device_id: 5142033, pressure_pa: -100, surface_pa: 101300, valid: true } },
  { data: { device_id: 5142033, pressure_pa: 4.1e6, surface_pa: 101300, valid: true } },
  { data: { device_id: 0, pressure_pa: 102281, surface_pa: 101300, valid: true } },
  { data: { device_id: 4028193, air_device_id: 4028193, pressure_pa: 101294, valid: true } },
  { data: { device_id: 5142033, pressure_pa: 102281, medium: 'air', valid: true } },
  { data: { device_id: 5142033, pressure_pa: 102281, is_water: false, valid: true } },
  { data: { device_id: 5142033, pressure_pa: 102281, valid: false, reason: 'air_baro' } },
  { invalid_fields: { pressure_pa: 'missing_measurement' } },
]) {
  assert.equal(api.readAuvPressure(id, { ...basePressure, ...patch }), null, JSON.stringify(patch));
}

// 主题状态辅助函数：区分未收到、已过期、数据无效与正常。
assert.equal(api.describeAuvTopic(id, undefined).state, 'missing');
assert.equal(api.describeAuvTopic(id, { ...basePressure, source: 'ethernet_tcp' }).state, 'missing');
assert.equal(api.describeAuvTopic(id, { ...basePressure, session_id: 'old' }).state, 'missing');
assert.equal(api.describeAuvTopic(id, { ...basePressure, age_ms: 250 }).state, 'stale');
assert.equal(api.describeAuvTopic(id, { ...basePressure, fresh: false }).state, 'stale');
const inv = api.describeAuvTopic(id, { ...basePressure, quality: { status: 'invalid', reasons: ['reset'] }, data: { valid: false, reason: 'reset' } });
assert.equal(inv.state, 'invalid');
assert.equal(inv.reason, 'reset');
assert.equal(api.describeAuvTopic(id, basePressure).state, 'valid');
""")

    def test_describe_auv_manual_modes_gamepad_states_and_execute_safety(self):
        """核对未回显原因区分、握手与真回显分离、旧后端兼容及执行态禁止误示仅回显。"""
        self.run_frontend("""
const id = { model: 'AUV2', session_id: 'sess-auv', control_session_id: null };
const waitingEcho = { status: 'waiting', label: '等待艇端回显', frame: null };
const activeEcho = { status: 'valid', label: '使能已按住', frame: { ...fixture.echo, source: 'pad' } };
const lostEcho = { status: 'lost', label: '手柄输入中断，等待重新回中', frame: null };
const stoppedEcho = { status: 'stopped', label: '已收到停止确认', frame: null };
const unknownEcho = { status: 'unknown', label: '回显中断，停止待确认', frame: null };

function makePad(status, slotStates = {}) {
  return {
    schema_version: 1, mode: 'preview_only', source: 'core_xinput', status, error: null,
    config: { deadzone: 0.1, poll_period_s: 0.02, send_period_s: 0.05, input_timeout_s: 0.1,
              telemetry_timeout_s: 0.5, prepare_timeout_s: 2, max_percent: 50, pitch_rpm: 100,
              motor1_is_left: true, motor1_forward_dir: 1, motor2_forward_dir: 1, roll_rpm: 100,
              trigger_deadzone: 0.1, rudder_rate_deg_s: 30 },
    slots: [0, 1, 2, 3].map(index => ({
      index, connected: false, fresh: false, age_ms: null, status: 'disconnected',
      reason: null, sample: null, neutral: null, intent: null, ...(slotStates[index] || {}),
    })),
  };
}
const freshSlot = { connected: true, fresh: true, age_ms: 8, status: 'fresh', neutral: true };
const staleSlot = { connected: true, fresh: false, age_ms: 150, status: 'stale', reason: '采样超时' };
const manualBase = {
  mode: 'pad', pad_index: 0, transport: 'preview', running: true,
  restart_required: false, stop_confirmed: false, error: null, end_reason: null,
};

// 1. 旧后端无 auv_manual 字段：完全兼容原有文案。
const legacy = api.describeAuvManual(id, waitingEcho, undefined, null, null);
assert.equal(legacy.phase, 'legacy');
assert.equal(legacy.statusLabel, '等待艇端回显');
assert.equal(legacy.topbarLabel, '等待回显');
assert.equal(legacy.modeDetail, '仅回显（无推进器输出）');
assert.equal(legacy.canActuate, false);

// 2. mode=off：明确区分已关闭，即使本机插了手柄也不误报等待回显。
const off = api.describeAuvManual(
  id, waitingEcho, { ...manualBase, mode: 'off', transport: 'off', running: false },
  makePad('running', { 0: freshSlot }), null,
);
assert.equal(off.phase, 'off');
assert.equal(off.canActuate, false);
assert.match(off.statusLabel, /已关闭/);
assert.match(off.statusDetail, /手柄 0/);
assert.match(off.statusDetail, /URGC-AUV2.cmd/);

// 3. mode=pad 且本机手柄采样未运行 / 未识别 / 槽位不匹配 / 采样超时。
const padDisabled = api.describeAuvManual(id, waitingEcho, manualBase, makePad('disabled'), '手柄采样已关闭');
assert.equal(padDisabled.phase, 'gamepad_disabled');
assert.equal(padDisabled.statusWarn, true);

const padMissing = api.describeAuvManual(id, waitingEcho, manualBase, makePad('running'), null);
assert.equal(padMissing.phase, 'gamepad_missing');
assert.match(padMissing.statusLabel, /未识别到手柄.*槽位 0/);

const wrongSlot = api.describeAuvManual(id, waitingEcho, manualBase, makePad('running', { 1: freshSlot }), null);
assert.equal(wrongSlot.phase, 'gamepad_wrong_slot');
assert.match(wrongSlot.statusLabel, /槽位不匹配.*槽位 0/);
assert.match(wrongSlot.statusDetail, /手柄在槽位 1/);

const unready = api.describeAuvManual(id, waitingEcho, manualBase, makePad('running', { 0: staleSlot }), null);
assert.equal(unready.phase, 'gamepad_unready');
assert.match(unready.statusLabel, /槽位 0/);

// 4. dry 握手前等待（手柄已就绪、未建链）：与真实回显分开表达。
const handshake = api.describeAuvManual(
  id, waitingEcho,
  { ...manualBase, mode: 'dry', transport: 'dry', running: false, error: '等待松开使能并四轴回中' },
  makePad('running', { 0: freshSlot }), null,
);
assert.equal(handshake.phase, 'handshake_waiting');
assert.equal(handshake.statusLabel, '等待松开使能并四轴回中');
assert.match(handshake.statusDetail, /尚未完成/);
assert.equal(handshake.canActuate, false);

// 5. pad 就绪且运行中但尚无回显。
const waitEcho = api.describeAuvManual(id, waitingEcho, manualBase, makePad('running', { 0: freshSlot }), null);
assert.equal(waitEcho.phase, 'waiting_echo');
assert.match(waitEcho.statusLabel, /槽位 0 已识别，等待艇端回显/);
const retryEcho = api.describeAuvManual(id, waitingEcho, {
  ...manualBase, running: false, error: '回显端口 17882 未连通，正在重试。请检查 Jetson 的 echo:=true',
}, makePad('running', { 0: freshSlot }), null);
assert.equal(retryEcho.phase, 'handshake_waiting');
assert.match(retryEcho.statusLabel, /17882.*echo:=true/);
assert.match(retryEcho.localPadLabel, /槽位 0 输入正常/);

// 6. 失联/已终止需重启：优先级高于未插手柄，明确提示需重启且不宣称已停止。
const restart = api.describeAuvManual(
  id, waitingEcho,
  { ...manualBase, running: false, restart_required: true, end_reason: 'telemetry_disconnected' },
  makePad('running'), null,
);
assert.equal(restart.phase, 'restart_required');
assert.equal(restart.statusWarn, true);
assert.match(restart.statusLabel, /需重启/);
assert.match(restart.statusDetail, /未收到艇端停止确认/);

// 7. execute 模式（含旧字段仅 transport=live）：绝不能出现“仅回显”或“无推进器输出”。
for (const execManual of [
  { ...manualBase, mode: 'execute', transport: 'live' },
  { running: true, restart_required: false, stop_confirmed: false, end_reason: null, transport: 'live' },
]) {
  for (const echo of [waitingEcho, activeEcho, lostEcho, stoppedEcho, unknownEcho]) {
    const summary = api.describeAuvManual(id, echo, execManual, makePad('running', { 0: freshSlot }), null);
    assert.equal(summary.canActuate, true);
    for (const text of [summary.modeLabel, summary.modeDetail, summary.topbarLabel]) {
      assert.doesNotMatch(text, /仅回显|无推进器输出/, text);
    }
  }
}

// 8. 畸形或未知 auv_manual：按未知态保守告警，不能暗示无输出。
for (const badManual of ['bad', { mode: 'turbo', running: false, restart_required: false, stop_confirmed: false }]) {
  const bad = api.describeAuvManual(id, waitingEcho, badManual, makePad('running'), null);
  assert.equal(bad.phase, 'invalid');
  assert.equal(bad.canActuate, true);
  assert.doesNotMatch(bad.modeDetail, /仅回显|无推进器输出/);
}

// 9. 真实回显（active / lost / stopped / unknown）沿用原回显状态文案，lost 同时附带本机槽位信息。
const live = api.describeAuvManual(id, activeEcho, manualBase, makePad('running', { 0: freshSlot }), null);
assert.equal(live.phase, 'echo_live');
assert.equal(live.statusLabel, '使能已按住');

const lost = api.describeAuvManual(id, lostEcho, manualBase, makePad('running', { 1: freshSlot }), null);
assert.equal(lost.phase, 'echo_lost');
assert.equal(lost.statusLabel, '手柄输入中断，等待重新回中');
assert.match(lost.statusDetail, /手柄在槽位 1/);

const stopped = api.describeAuvManual(
  id, stoppedEcho, { ...manualBase, running: false, restart_required: true, stop_confirmed: true },
  makePad('running', { 0: freshSlot }), null,
);
assert.equal(stopped.phase, 'echo_stopped');
assert.equal(stopped.statusLabel, '已收到停止确认');
assert.equal(stopped.topbarLabel, '已收停止确认');
const staleStop = api.describeAuvManual(id, stoppedEcho,
  { ...manualBase, running: false, restart_required: true, stop_confirmed: true, end_reason: 'telemetry_stale' },
  makePad('running', { 0: freshSlot }), null);
assert.match(staleStop.statusDetail, /150 ms/);
// 新核心会返回连接编号。重连操作不能遮住自动停止的原因，也不能把按 X 误报为断网。
const reconnect = { ...manualBase, running: false, restart_required: true, attempt: 1, can_connect: true };
const staleConfirmed = api.describeAuvManual(id, stoppedEcho,
  { ...reconnect, stop_confirmed: true, end_reason: 'telemetry_stale' }, null, null);
assert.match(staleConfirmed.statusLabel, /艇况超时.*停止确认/);
assert.match(staleConfirmed.statusDetail, /150 ms.*网线.*恢复回显/);
assert.equal(staleConfirmed.statusWarn && staleConfirmed.topbarWarn, true);
assert.doesNotMatch(staleConfirmed.statusDetail, /重启|未收到/);
const xConfirmed = api.describeAuvManual(id, stoppedEcho,
  { ...reconnect, stop_confirmed: true, end_reason: 'stopped' }, null, null);
assert.equal(xConfirmed.statusLabel, '已收到停止确认');
assert.equal(xConfirmed.statusWarn, false);
assert.doesNotMatch(xConfirmed.statusDetail, /超时|重启/);
const interrupted = api.describeAuvManual(id, waitingEcho,
  { ...reconnect, mode: 'sim', end_reason: '艇端询问或回显超时' }, null, null);
assert.match(interrupted.statusDetail, /艇端询问或回显超时.*未收到.*连接模拟输入/);
const changed = api.describeAuvManual(id, waitingEcho,
  { ...reconnect, end_reason: 'telemetry_disconnected', stop_confirmed: true }, null, null);
assert.match(changed.statusDetail, /艇况遥测曾断开.*恢复回显/);
assert.doesNotMatch(changed.statusDetail, /未收到|重启/);
const conflict = api.describeAuvManual(id, { ...activeEcho, frame: { ...activeEcho.frame, output_enabled: true } },
  manualBase, null, null);
assert.equal(conflict.canActuate, true);
assert.doesNotMatch(conflict.modeDetail, /无推进器输出/);
""")

    def test_power_limit_value_and_when_it_can_change(self):
        self.run_frontend(r"""
const base={phase:'connected',attempt:5,can_start:false,reason:'active',last_reason:null,outcome:null,lock_state:'armed',held_ms:0};
// 没连动力时没有数值，不影响其余动力状态。超出范围的数不能拿来显示。
for (const limit_percent of [undefined,null,1,30,100]) assert.ok(api.readPower({...base,limit_percent}));
for (const limit_percent of [0,101,30.5,'30',NaN]) assert.equal(api.readPower({...base,limit_percent}),null);
// 只有本次连接已解锁并接管才可改。由别处解锁、等待回执和正在上锁都不算。
for (const reason of ['release_and_center','armed_ready','active']) assert.equal(api.powerUnlocked({...base,reason}),true);
for (const patch of [{reason:'need_disarmed'},{reason:'arming'},{reason:'disarming'},{reason:'disarm_rejected'},{reason:null},
    {reason:'release_and_center',lock_state:'disarmed'},{lock_state:'unknown'},{phase:'stopping'},{phase:'preview'}])
  assert.equal(api.powerUnlocked({...base,...patch}),false,JSON.stringify(patch));
""")

    def test_use_station_state_auv2_telemetry_aging_and_manual_reactivity(self):
        """驱动真实 useStationState：核对深度/水压 250ms 撤值、跨艇隔离与 auv_manual/手柄联动。"""
        script = "const fixture=" + json.dumps(self.fixture, allow_nan=False) + ";\n" + r"""
let time = 0, next = 0, pulse, socket, station;
const timers = new Map();
global.performance = {now:()=>time};
global.location = {protocol:'http:',host:'127.0.0.1'};
global.fetch = (_url, opts) => new Promise((_resolve, reject) => {
  opts?.signal?.addEventListener('abort', () => reject(Object.assign(new Error('aborted'), { name: 'AbortError' })));
});
global.window = {
  location:global.location,
  setTimeout(fn,delay){ timers.set(++next,{fn,due:time+delay}); return next; },
  clearTimeout(id){ timers.delete(id); },
  setInterval(fn){ pulse=fn; return -1; }, clearInterval(){},
  addEventListener(){}, removeEventListener(){}
};
global.WebSocket = class {
  constructor(){ socket=this; this.listeners={}; }
  addEventListener(name,fn){ this.listeners[name]=fn; }
  close(){}
};
const renderer = vue.createRenderer({patchProp(){},insert(){},remove(){},createElement(){return {};},
  createText(){return {};},createComment(){return {};},setText(){},setElementText(){},parentNode(){return null;},nextSibling(){return null;}});
const app=renderer.createApp({setup(){ station=api.useStationState(); return ()=>null; }});
app.mount({});
function at(ms){
  time=ms;
  for (const [id, task] of timers) if(task.due<=time){ timers.delete(id); task.fn(); }
  pulse();
}
function padSnapshot(connectedSlot) {
  const sample = { left_x: 0, forward: 0, left_trigger: 0, right_trigger: 0,
    button_x: false, button_y: false, button_a: false, button_b: false,
    dpad_left: false, dpad_right: false, exit_seq: 0, loss_seq: 0, rudder_center_seq: 0 };
  const intent = { left_percent: 0, right_percent: 0, pitch_enable: 0, pitch_rpm: 0,
    roll_enable: 0, roll_rpm: 0, rudder_rate_deg_s: 0, rudder_center: false };
  return {
    schema_version: 1, mode: 'preview_only', source: 'core_xinput', status: 'running', error: null,
    config: { deadzone: 0.1, poll_period_s: 0.02, send_period_s: 0.05, input_timeout_s: 0.1,
              telemetry_timeout_s: 0.5, prepare_timeout_s: 2, max_percent: 50, pitch_rpm: 100,
              motor1_is_left: true, motor1_forward_dir: 1, motor2_forward_dir: 1, roll_rpm: 100,
              trigger_deadzone: 0.1, rudder_rate_deg_s: 30 },
    slots: [0, 1, 2, 3].map(index => index === connectedSlot
      ? { index, connected: true, fresh: true, age_ms: 5, status: 'fresh', reason: null, sample, neutral: true, intent }
      : { index, connected: false, fresh: false, age_ms: null, status: 'disconnected', reason: null, sample: null, neutral: null, intent: null }),
  };
}
async function push(patch = {}) {
  const data = {
    ...fixture.snapshot,
    vehicle: fixture.identity,
    device_link: { ...fixture.snapshot.device_link, session_id: fixture.identity.session_id },
    telemetry: {
      auv_attitude: { ...fixture.attitude, age_ms: 20, stale_after_ms: 249, data: { roll_deg: 0, pitch_deg: 0, yaw_deg: null, valid: true } },
      auv_depth: { ...fixture.attitude, age_ms: 20, stale_after_ms: 249, data: { depth_m: 0, vertical_speed_m_s: 0, valid: true } },
      auv_pressure: { ...fixture.attitude, age_ms: 20, stale_after_ms: 249, data: { device_id: 5142033, pressure_pa: 102281, surface_pa: 101300, valid: true } },
    },
    gamepad: padSnapshot(1),
    auv_manual: { mode: 'pad', pad_index: 0, transport: 'preview', running: true, restart_required: false, stop_confirmed: false, error: null, end_reason: null },
    ...patch,
  };
  socket.listeners.message({ data: JSON.stringify({ type: 'state.snapshot', data }) });
  await vue.nextTick();
}
(async () => {
  at(100);
  await push();
  assert.deepEqual(station.auvDepth.value, { depth: 0, verticalSpeed: 0 });
  assert.equal(station.auvPressure.value.pressureKpa, 102.281);
  assert.equal(station.auvAttitude.value.pitch, 0);
  // 槽位不匹配：不会伪造回显帧。
  assert.equal(station.auvEcho.value.frame, null);
  assert.equal(station.auvManual.value.phase, 'gamepad_wrong_slot');

  // 推进 229 ms（总年龄 249 ms）仍有效；再推进 1 ms（总年龄 250 ms）立即撤值。
  at(329);
  assert.deepEqual(station.auvDepth.value, { depth: 0, verticalSpeed: 0 });
  assert.ok(station.auvPressure.value !== null);
  assert.ok(station.auvAttitude.value !== null);
  at(330);
  assert.equal(station.auvDepth.value, null);
  assert.equal(station.auvPressure.value, null);
  assert.equal(station.auvAttitude.value, null);

  // 切到 execute 模式 + 正确槽位 + 真实回显：允许真回显且绝不标为仅回显。
  at(400);
  await push({
    gamepad: padSnapshot(0),
    auv_manual: { mode: 'execute', pad_index: 0, transport: 'live', running: true, restart_required: false, stop_confirmed: false, error: null, end_reason: null },
    auv_echo: { ...fixture.echo, source: 'pad', sequence: '10', sent_sequence: '10', age_ms: 5, output_enabled: true, output_reason: 'ok' },
  });
  assert.equal(station.auvEcho.value.status, 'valid');
  assert.equal(station.auvEcho.value.frame.sequence, '10');
  assert.equal(station.auvManual.value.phase, 'echo_live');
  assert.equal(station.auvManual.value.canActuate, true);
  assert.doesNotMatch(station.auvManual.value.modeDetail, /仅回显|无推进器输出/);
  assert.equal(station.padConnection.value, null);

  // 同一艇况按 X 后可重连。HTTP 受理时不提前宣称连上，也不能复用上一轮的停止确认。
  const ended = {mode:'pad',pad_index:0,transport:'preview',attempt:1,can_connect:true,
    running:false,restart_required:true,stop_confirmed:true,error:null,end_reason:'stopped'};
  const stoppedFrame = {...fixture.echo, source:'pad', sequence:'11', sent_sequence:'11',
    age_ms:1, action:'stop', state:'stopped', axes:[0,0,0,0],thrusters:Array(8).fill(0),stop_confirmed:true};
  await push({auv_manual:ended,auv_echo:stoppedFrame,gamepad:padSnapshot(0)});
  assert.equal(station.auvReceipt.value.status,'confirmed');
  assert.equal(station.padConnection.value.label,'恢复回显');
  assert.equal(station.padConnection.value.disabled,false);
  assert.doesNotMatch(station.auvManual.value.statusDetail,/重启/);
  let posts=0;
  global.fetch = async (url,opts) => {
    assert.equal(url,'/api/v1/auv2/gamepad/connect');
    assert.equal(opts.method,'POST');
    assert.deepEqual(JSON.parse(opts.body),{session_id:fixture.identity.session_id,attempt:1});
    return ++posts === 1 ? {status:409,json:async()=>({detail:'请先松开 X'})} : {status:202};
  };
  await station.padConnection.value.connect();
  assert.equal(station.padConnection.value.error,'请先松开 X');
  await Promise.all([station.padConnection.value.connect(),station.padConnection.value.connect()]);
  assert.equal(posts,2);
  assert.equal(station.padConnection.value.pending,true);
  const fresh = {...ended,attempt:2,can_connect:false,restart_required:false,stop_confirmed:false,
    end_reason:null,error:'回显端口 17882 未连通，正在重试'};
  await push({vehicle:{...fixture.identity,control_session_id:null},auv_manual:fresh,
    auv_echo:null,gamepad:padSnapshot(0)});
  assert.equal(station.auvReceipt.value,null);
  assert.equal(station.auvEcho.value.frame,null);
  assert.match(station.auvManual.value.statusLabel,/17882/);
  assert.equal(station.padConnection.value.error,null);
  await push({vehicle:{...fixture.identity,control_session_id:'next'},
    auv_manual:{...fresh,running:true,error:null},gamepad:padSnapshot(0),
    auv_echo:{...fixture.echo,source:'pad',control_session_id:'next',sequence:'1',sent_sequence:'1',age_ms:1}});
  assert.equal(station.padConnection.value.label,'手柄已连接');
  assert.equal(station.padConnection.value.disabled,true);
  assert.equal(station.auvEcho.value.status,'valid');
  await push({auv_manual:{...ended,mode:'sim',attempt:3},auv_echo:null});
  assert.equal(station.padConnection.value.label,'连接模拟输入');
  for (const mode of ['off','dry','execute']) {
    await push({auv_manual:{...ended,mode},auv_echo:null});
    assert.equal(station.padConnection.value,null);
  }

  // 新入口只能确认当前一次接管。拒绝和退出都不得自动恢复动力。
  const power = { phase:'preview',attempt:4,can_start:true,reason:null,outcome:null,last_reason:null,
    lock_state:'unknown',held_ms:0,limit_percent:null };
  const liveManual = {...fresh,attempt:4,running:true,error:null};
  const preview = {...fixture.echo,source:'pad',state:'active',action:'steer',sequence:'12',sent_sequence:'12',
    axes:[0,0,0,0],triggers:[0,500],thrusters:[0,0,0,0,500,500,500,500],age_ms:0};
  await push({auv_manual:liveManual,auv_power:power,auv_echo:preview,gamepad:padSnapshot(0)});
  assert.equal(station.auvEcho.value.status,'valid');
  assert.equal(station.padConnection.value.label,'连接动力');
  assert.equal(station.padConnection.value.disabled,false);
  const limit=()=>station.padConnection.value.limit;
  assert.deepEqual([limit().percent,limit().hint],[null,'解锁后可改']);
  let driver=null, prompts=0;
  const commands=[];
  window.confirm=()=>++prompts>1;
  // 模拟后台标签的所有定时器都暂停。只有 WebSocket 仍持续收到正常的状态推送。
  window.setInterval=()=>{ throw new Error('动力保活不应依赖独立定时器'); };
  global.WebSocket=class {
    static OPEN=1;
    constructor(url){ assert.equal(url,'ws://127.0.0.1/api/v1/auv2/power'); driver=this; this.listeners={}; this.readyState=1; }
    addEventListener(k,fn){this.listeners[k]=fn;}
    send(v){commands.push(v);}
    close(){this.readyState=3;this.listeners.close();}
  };
  await station.padConnection.value.connect();
  assert.equal(driver,null);
  await station.padConnection.value.connect();
  driver.listeners.open();
  assert.deepEqual(JSON.parse(commands[0]),{session_id:fixture.identity.session_id,attempt:4});
  driver.listeners.message({data:'{"accepted":true}'});
  const session = {...fixture.identity,control_session_id:'power-session'};
  const armed = {...power,phase:'connected',attempt:5,can_start:false,lock_state:'armed',reason:'active',limit_percent:30};
  const output = {...liveManual,mode:'execute',transport:'live',attempt:5};
  await push({vehicle:session,auv_power:armed,auv_manual:output,auv_echo:{...preview,lock_state:'armed',
    control_session_id:'power-session',output_enabled:true,output_reason:'active',held_ms:0}});
  assert.match(station.auvManual.value.statusLabel,/已解锁/);
  assert.equal(station.padConnection.value.label,'退出动力');
  // 解锁后本页可改。发出的只是请求，显示值等艇端回报后才变。
  assert.deepEqual([limit().percent,limit().hint],[30,null]);
  for (const n of [45,0,101,4.5,NaN]) limit().set(n);
  assert.deepEqual(commands.splice(1),['limit 45']);
  assert.equal(limit().percent,30);
  const driving={vehicle:session,auv_power:armed,auv_manual:output,gamepad:padSnapshot(0)};
  const start=time;
  for (let i=1;i<=3100;++i){
    time=start+100*i;
    await push({...driving,auv_echo:{...preview,lock_state:'armed',
      control_session_id:'power-session',output_enabled:true,output_reason:'active',held_ms:0,
      sequence:String(12+i),sent_sequence:String(12+i)}});
    assert.equal(commands.length,1+Math.floor(i/5),'每 500 ms 一次，不能按推送帧率发送');
  }
  assert.ok(commands.slice(1).every(v=>v==='keep'));
  const afterBackground=commands.length;
  time+=500;
  pulse(); // 只有定时器，没有新状态，不得发保活
  assert.equal(commands.length,afterBackground);
  await push({vehicle:session,auv_power:{...armed,reason:'disarm_rejected'},auv_manual:output,
    auv_echo:{...preview,action:'disarm',state:'neutral',control_session_id:'power-session',triggers:[0,0],
    thrusters:Array(8).fill(0),sequence:'3113',sent_sequence:'3113',lock_state:'armed',output_enabled:false,
    output_reason:'disarm_rejected',held_ms:0}});
  assert.match(station.auvManual.value.statusLabel,/拒绝上锁/);
  const lock = {...armed,lock_state:'disarmed',reason:'disarmed'};
  await push({vehicle:session,auv_power:lock,auv_manual:output,auv_echo:{...preview,action:'disarm',state:'neutral',
    control_session_id:'power-session',triggers:[0,0],thrusters:Array(8).fill(0),sequence:'3114',sent_sequence:'3114',
    lock_state:'disarmed',output_enabled:false,output_reason:'disarmed',held_ms:0}});
  assert.match(station.auvManual.value.statusLabel,/已上锁/);
  assert.equal(station.padConnection.value.label,'退出动力');
  assert.deepEqual([limit().percent,limit().hint],[30,'解锁后可改']);
  limit().set(50);
  await station.padConnection.value.connect();
  assert.equal(prompts,2);
  assert.deepEqual(commands.slice(afterBackground),['keep','exit']);
  // 动力由另一个页面连接时，这里只显示数值。
  await push({vehicle:session,auv_power:{...armed,limit_percent:60},auv_manual:output});
  assert.deepEqual([limit().percent,limit().hint],[60,'请在连接动力的页面修改']);
  limit().set(50);
  assert.equal(commands.length,afterBackground+2);
  await push({auv_manual:{...liveManual,attempt:6},auv_power:{...power,attempt:6,outcome:'unconfirmed'},
    auv_echo:{...preview,sequence:'15',sent_sequence:'15',triggers:[0,1001]}});
  assert.equal(station.auvEcho.value.frame,null);
  assert.match(station.powerWarning.value,/未确认上锁/);
  assert.equal(station.padConnection.value.label,'连接动力');
  assert.equal(commands.length,afterBackground+2);
  await push({auv_manual:{...liveManual,attempt:6},auv_power:{...power,attempt:6,outcome:'unconfirmed',
    last_reason:'flight_disarmed'},auv_echo:null});
  assert.match(station.auvManual.value.statusLabel,/自行上锁/);

  // 后台拒绝这一次连接时，原回显和按键仍可用。只能由下一次点击重试，
  // 不等新的回显编号，也不需重建页面或重启后台。
  await push({auv_manual:liveManual,auv_power:power,auv_echo:preview,gamepad:padSnapshot(0)});
  const refused = '等待本艇遥测更新';
  await station.padConnection.value.connect();
  driver.listeners.open();
  const failed=driver;
  driver.listeners.message({data:JSON.stringify({error:refused})});
  assert.equal(station.padConnection.value.label,'连接动力');
  assert.equal(station.padConnection.value.error,refused);
  assert.equal(station.padConnection.value.disabled,false);
  await push({auv_manual:liveManual,auv_power:power,auv_echo:preview,gamepad:padSnapshot(0)});
  assert.equal(driver,failed);
  await station.padConnection.value.connect();
  assert.notEqual(driver,failed);
  assert.equal(station.padConnection.value.error,null);
  driver.listeners.open();
  assert.deepEqual(JSON.parse(commands.at(-1)),{session_id:fixture.identity.session_id,attempt:4});
  await station.padConnection.value.connect();

  // 计时器停摆时，迟到的数据也不能把断流已满 1 秒的旧操纵重新激活。
  for (const reason of ['late','clock','attempt','session','invalid']) {
    await push({auv_manual:liveManual,auv_power:power,auv_echo:preview,gamepad:padSnapshot(0)});
    const before=commands.length;
    await station.padConnection.value.connect();
    driver.listeners.open();
    driver.listeners.message({data:'{"accepted":true}'});
    await push(driving);
    if (reason==='late') {time+=1000; await push(driving);}
    if (reason==='clock') {time+=1000; pulse();}
    if (reason==='attempt') {time+=500; await push({...driving,auv_power:{...armed,attempt:7}});}
    if (reason==='session') {time+=500; await push({...driving,vehicle:{...session,session_id:'other'}});}
    if (reason==='invalid') {time+=500; socket.listeners.message({data:'broken'});}
    assert.deepEqual(commands.slice(before+1),['exit'],reason);
    time+=500;
    await push(driving);
    assert.equal(commands.length,before+2,'恢复推送不能自动恢复动力');
  }

  // 切换到 Glider 会话后，AUV2 深度/水压/姿态/操纵摘要立即清空，绝不跨艇残留。
  at(time+50);
  await push({
    vehicle: { model: 'Glider', session_id: 'sess-glider' },
    device_link: { ...fixture.snapshot.device_link, session_id: 'sess-glider' },
    telemetry: { ugekf: { ...fixture.attitude, session_id: 'sess-glider', source: 'ethernet_tcp', data: { depth: 5.5, fl: 2 } } },
    auv_echo: null,
    auv_manual: null,
  });
  assert.equal(station.vehicle.value.model, 'Glider');
  assert.equal(station.auvDepth.value, null);
  assert.equal(station.auvPressure.value, null);
  assert.equal(station.auvAttitude.value, null);
  assert.equal(station.auvManual.value, null);
  assert.equal(station.padConnection.value, null);

  app.unmount();
  await vue.nextTick();
  assert.equal(timers.size, 0);
})().catch(e => { console.error(e); process.exitCode = 1; });
"""
        result = subprocess.run(
            [self.node, "-e", COMPOSABLE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "composables" / "useStationState.ts")],
            input=json.dumps({"script": script}), text=True, encoding="utf-8",
            capture_output=True, timeout=20,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
