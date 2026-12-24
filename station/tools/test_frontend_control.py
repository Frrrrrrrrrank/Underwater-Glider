#!/usr/bin/env python3
"""真实 TS 控制快照校验；网络坏字段不能成为可用控制状态。"""

import json
import shutil
import subprocess
import unittest

from test_frontend_fields import FRONTEND_DIR, NODE_RUNNER


COMPOSABLE_RUNNER = r"""
const fs = require('node:fs');
const path = require('node:path');
const Module = require('node:module');
const assert = require('node:assert/strict');
const esbuild = require(process.argv[1]);
const filename = process.argv[2];
const result = esbuild.buildSync({entryPoints:[filename], bundle:true, write:false,
  platform:'node', format:'cjs', target:'node18', external:['vue'], logLevel:'silent'});
const compiled = new Module(filename);
compiled.paths = Module._nodeModulePaths(path.dirname(filename));
compiled._compile(result.outputFiles[0].text, filename);
const vue = compiled.require('vue');
const payload = JSON.parse(fs.readFileSync(0, 'utf8'));
new Function('api','vue','assert',payload.script)(compiled.exports,vue,assert);
"""


class FrontendControlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node = shutil.which("node")
        cls.esbuild = FRONTEND_DIR / "node_modules" / "esbuild"
        if not cls.node or not (cls.esbuild / "package.json").is_file():
            raise unittest.SkipTest("需要已有 Node/esbuild")

    def run_frontend(self, script):
        fixture = dict(enabled=True, phase="ACTIVE", reason=None, source="browser", slot=0,
                       occupied=True, owned=True, control_id="test", device_session_id="device-test",
                       lease_remaining_ms=400, last_command=None, recording_error=None)
        result = subprocess.run(
            [self.node, "-e", NODE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "domain" / "control.ts")],
            input=json.dumps({"fixture": fixture, "script": script}),
            text=True, encoding="utf-8", capture_output=True, timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_neutral_input_is_independent_and_zero(self):
        self.run_frontend("""
const first = api.neutralInput(), second = api.neutralInput();
assert.equal(Object.keys(first).length, 9);
assert.ok(Object.values(first).every(value => value === 0 || value === false));
first.forward = 1; assert.equal(second.forward, 0);
""")

    def test_accepts_idle_and_all_lifecycle_phases(self):
        self.run_frontend("""
for (const phase of ['IDLE', 'WAIT_CENTER', 'PREPARING', 'ACTIVE', 'FINISHED']) {
  assert.equal(api.parseControl({...fixture, phase}).phase, phase);
}
assert.equal(api.parseControl({...fixture, enabled: false, occupied: false, owned: false}).enabled, false);
""")

    def test_rejects_incomplete_and_out_of_range_snapshots(self):
        self.run_frontend("""
for (const value of [null, [], {}, {...fixture, phase: 'UNKNOWN'}, {...fixture, slot: -1},
  {...fixture, slot: 4}, {...fixture, slot: 0.5}, {...fixture, enabled: 1},
  {...fixture, lease_remaining_ms: -1}, {...fixture, lease_remaining_ms: NaN},
  {...fixture, device_session_id: 3}, {...fixture, recording_error: 7}]) {
  assert.equal(api.parseControl(value), null, JSON.stringify(value));
}
""")

    def test_sent_command_must_have_finite_numeric_packet(self):
        self.run_frontend("""
const command = {success: true, error: null, packet: {rudder_angle_cdeg: 1200, pitchmotor_speed_rpm: -100}};
assert.equal(api.parseControl({...fixture, last_command: command}).last_command.packet.rudder_angle_cdeg, 1200);
for (const packet of [null, [], {value: NaN}, {value: Infinity}, {value: true}, {value: '1200'}]) {
  assert.equal(api.parseControl({...fixture, last_command: {...command, packet}}), null);
}
assert.equal(api.parseControl({...fixture, last_command: {...command, error: 3}}), null);
""")

    def test_calibration_requires_an_explicit_consistent_capability(self):
        self.run_frontend("""
const status={enabled:true,device_session_id:'device-test',revision:'b'.repeat(32),request_id:null,
  phase:'reported',fresh:true,busy:false,can_start:true,can_cancel:false,reason:null};
const parse = c => api.parseControl({...fixture,calibration:c});
assert.equal(parse(status).calibration.can_start,true);
for (const value of [undefined,null, 'active', {}, {...status,can_start:1}, {...status,can_cancel:true},
  {...status,enabled:false}, {...status,fresh:false}, {...status,busy:true}, {...status,device_session_id:null},
  {...status,phase:'done'}, {...status,revision:'fake'}, {...status,request_id:1}]) {
  assert.equal(parse(value).calibration,null);
  assert.equal(parse(value).phase,fixture.phase);
}
const running={...status,busy:true,phase:'running',can_start:false,can_cancel:true,fresh:false};
assert.equal(parse(running).calibration.can_cancel,true);
assert.equal(parse({...running,phase:'cancelling'}).calibration,null);
""")

    def test_written_summary_rejects_stale_failure_and_other_session(self):
        self.run_frontend("""
const sent={control_id:'test',session_id:'device-test',sent_id:'123',age_ms:42,
  left_pct:10,right_pct:-8,pitch_rpm:-100,roll_rpm:300,rudder_deg:3.75};
const state={...fixture,sent_summary:sent,last_command:{success:true,packet:{},error:null}};
const view=(s,ms=10) => api.commandReadout(api.parseControl(s),'device-test',ms);
assert.deepEqual(view(state).values,['+10%','-8%','向前','正向','+3.8°']);
assert.equal(view(state,500).stale,true);
assert.equal(view({...state,sent_summary:{...sent,age_ms:501}}).values.length,0);
for(const change of [{phase:'PREPARING'},{source:'browser',owned:false},{device_session_id:'other'},
  {control_id:'old'},{last_command:{...state.last_command,success:false}}, {sent_summary:null},
  {sent_summary:{...sent,session_id:'old'}},{sent_summary:{...sent,left_pct:101}},
  {sent_summary:{...sent,age_ms:-1}},{sent_summary:{...sent,rudder_deg:46}}]) {
  assert.equal(view({...state,...change}),null);
}
""")

    def test_axis_notice_persists_until_recovery_and_each_direction_is_distinct(self):
        script = """
(async () => {
 const data = {stroke_percent:103,roll_percent:-5,ref_kind:2,span_valid:1,data_fresh:1,roll_valid:1};
 const input = vue.ref({session:'s1',coreLive:true,device:'connected',telemetry:{ugwrm:{fresh:true,data}}});
 const now = vue.ref(0);
 const notices = api.useNotices(input, now);
 const change = async patch => {Object.assign(input.value.telemetry.ugwrm.data,patch);await vue.nextTick()};
 const shown = () => notices.visible.value.map(n=>n.text);
 now.value+=5000;
 assert.deepEqual(shown(), ['横滚轴低于标定下限 5.00%']);
 notices.dismiss(notices.visible.value[0].key);
 await change({roll_percent:-52.96, stroke_percent:105});
 assert.deepEqual(shown(), ['俯仰轴高于标定上限 5.00%']);
 assert.equal(notices.active.value.length, 2);
 await change({stroke_percent:104.99});
 assert.deepEqual(shown(), []);
 await change({roll_percent:105});
 assert.deepEqual(shown(), ['横滚轴高于标定上限 5.00%']);
 notices.dismiss(notices.visible.value[0].key);
 await change({roll_percent:100});
 assert.equal(notices.active.value.length, 0);
 await change({roll_percent:109.25});
 assert.deepEqual(shown(), ['横滚轴高于标定上限 9.25%']);
 input.value.telemetry.ugwrm.fresh=false;
 await vue.nextTick();
 assert.ok(shown().every(text => !text.includes('标定')));
})().catch(e=>{console.error(e);process.exitCode=1;});
"""
        self.run_notice_checks(script)

    def test_axis_alarm_needs_valid_recovery_even_when_other_axis_stays_live(self):
        self.run_notice_checks("""
(async () => {
 const data={stroke_percent:107,roll_percent:-9,ref_kind:2,span_valid:1,data_fresh:1,roll_valid:1};
 const input=vue.ref({session:'s1',coreLive:true,device:'connected',telemetry:{ugwrm:{fresh:true,data}}});
 const now=vue.ref(0);
 const notices=api.useNotices(input,now);
 const patch=async v=>{Object.assign(input.value.telemetry.ugwrm.data,v);await vue.nextTick()};
 const visible=()=>notices.visible.value.map(n=>n.text);
 assert.equal(visible().length,2);
 await patch({data_fresh:0});
 assert.ok(visible().includes('俯仰轴位置未知（驱动反馈过期）'));
 assert.ok(visible().includes('横滚轴低于标定下限 9.00%'));
 await patch({ref_kind:1,roll_valid:0});
 now.value=12000;
 assert.equal(visible().length,2);
 assert.ok(visible().every(t=>t.includes('位置未知')&&!t.includes('%')));
 assert.ok(notices.visible.value.every(n=>n.important && n.alarm));
 await patch({ref_kind:2,data_fresh:1,stroke_percent:100});
 assert.equal(visible().length,1);
 assert.match(visible()[0],/横滚轴位置未知/);
 notices.dismiss(notices.visible.value[0].key);
 await patch({roll_valid:1});
 assert.deepEqual(visible(),[]);
 await patch({roll_percent:100});
 assert.equal(notices.active.value.length,0);
 await patch({roll_valid:0});
 assert.equal(notices.active.value.length,0);
 await patch({roll_valid:1,roll_percent:-5});
 assert.equal(visible().length,1);
 await patch({roll_valid:0});
 input.value.session='s2';
 await vue.nextTick();
 assert.equal(notices.active.value.length,0);
})().catch(e=>{console.error(e);process.exitCode=1;});
""")

    def test_exit_notice_uses_event_identity_and_survives_brief_input_loss(self):
        script = r"""
(async () => {
 const input=vue.ref({session:'s1',coreLive:true,device:'connected',telemetry:{},
    controlIssue:'手柄输入样本过期',gamepadLost:false,controlEvent:1});
 const now=vue.ref(100);
 const notices=api.useNotices(input, now);
 const change=async data=>{Object.assign(input.value,data);await vue.nextTick()};
 assert.equal(notices.visible.value.length,1);
 assert.equal(notices.visible.value[0].important,false);
 assert.match(notices.visible.value[0].text,/退出接管/);
 await change({gamepadLost:true});
 assert.equal(notices.visible.value[0].important,true);
 now.value+=4200;
 assert.equal(notices.visible.value.length,1);
 await change({gamepadLost:false});
 assert.equal(notices.visible.value.length,0);
 await change({gamepadLost:true,session:'s2'});
 assert.equal(notices.visible.value.length,0);
 await change({controlIssue:'窗口失焦，操控已退出',controlEvent:2});
 assert.equal(notices.visible.value.length,1);
 now.value+=4500;
 await change({session:null});
 await change({session:'s3'});
 assert.equal(notices.visible.value.length,0);
 await change({controlIssue:'释放失败',controlEvent:3});
 notices.dismiss(notices.active.value[0].key);
 await change({session:'s4'});
 assert.equal(notices.visible.value.length,0);
 await change({controlEvent:4});
 assert.equal(notices.visible.value.length,1);
})().catch(e=>{console.error(e);process.exitCode=1;});
"""
        self.run_notice_checks(script)

    def run_notice_checks(self, script):
        result = subprocess.run(
            [self.node, "-e", COMPOSABLE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "composables" / "useNotices.ts")],
            input=json.dumps({"script": script}), text=True, encoding="utf-8",
            capture_output=True, timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_owned_reacts_after_socket_opens_and_releases(self):
        script = r"""
global.window = {setInterval: () => 1, clearInterval: () => {}};
global.location = {protocol: 'http:', host: '127.0.0.1:9000'};
global.document = {hidden:false, hasFocus:()=>true};
class FakeSocket {
  static OPEN = 1;
  constructor() { this.listeners={}; this.sent=[]; this.readyState=1; FakeSocket.current=this; }
  addEventListener(name, fn) { this.listeners[name]=fn; }
  send(value) { this.sent.push(JSON.parse(value)); }
  close() { this.readyState=3; }
}
global.WebSocket = FakeSocket;
const state = {enabled:true,phase:'IDLE',reason:null,source:null,slot:0,occupied:false,owned:false,
 control_id:null,device_session_id:null,lease_remaining_ms:0,last_command:null};
// 在实际 setup 生命周期中创建；无需渲染 DOM。
let controller;
const live = vue.ref(true), session = vue.ref('fixture');
const identified = vue.computed(() => live.value ? session.value : null);
const App = {setup() { controller=api.useManualControl(live,identified,vue.ref(state)); return ()=>null; }};
const renderer=vue.createRenderer({patchProp(){},insert(){},remove(){},createElement(){return {};},
 createText(){return {};},createComment(){return {};},setText(){},setElementText(){},parentNode(){return null;},nextSibling(){return null;}});
window.addEventListener=window.removeEventListener=document.addEventListener=document.removeEventListener=()=>{};
const app=renderer.createApp(App); app.mount({});
assert.equal(controller.owned.value,false); assert.equal(controller.active.value,false);
controller.acquire(); FakeSocket.current.listeners.open();
// 新连接先看到前一会话的终态；只有本次接管的回复才能决定本次会话。
FakeSocket.current.listeners.message({data:JSON.stringify({type:'control.hello',data:{...state,phase:'FINISHED',control_id:'old-session'}})});
assert.equal(FakeSocket.current.readyState,1,'前一会话终态不能关闭新接管');
FakeSocket.current.listeners.message({data:JSON.stringify({type:'control.state',data:{...state,phase:'ACTIVE',owned:true,occupied:true,source:'browser',control_id:'fixture',device_session_id:'fixture',lease_remaining_ms:400}})});
assert.equal(controller.owned.value,true); assert.equal(controller.active.value,true);
const repeated = age => FakeSocket.current.listeners.message({data:JSON.stringify({type:'control.state',
  data:{...controller.state.value,sent_summary:{session_id:'fixture',control_id:'fixture',sent_id:'57',
   age_ms:age,left_pct:0,right_pct:0,pitch_rpm:0,roll_rpm:0,rudder_deg:0}}})});
repeated(290);
const original=controller.sentAt.value;
repeated(0);
assert.equal(controller.sentAt.value,original,'同一包重复推送不得重置年龄');
controller.setInput({forward:1}); assert.equal(FakeSocket.current.sent.at(-1).input.forward,1);
controller.stopInput(); assert.equal(FakeSocket.current.sent.at(-1).input.forward,0);
controller.release(); assert.equal(controller.active.value,false); assert.equal(FakeSocket.current.sent.at(-1).op,'release');
controller.release('蜗杆正在回零；请先执行 calibstop，观察结束后重新进入');
assert.match(controller.issue.value,/网页无法取消/);
assert.doesNotMatch(controller.issue.value,/。/);
assert.doesNotMatch(controller.issue.value,/点击|calibstop/);
state.calibration={can_cancel:true};
controller.release('双轴正在校准；请先执行 calibstop，观察结束后重新进入；停止\/释放发送失败');
assert.match(controller.issue.value,/可在「双轴」取消/);
assert.match(controller.issue.value,/释放发送失败/);
assert.equal(controller.issue.value.split(String.fromCharCode(10)).length,3);
state.calibration={can_cancel:false};
controller.release('双轴正在校准；请先执行 calibstop，观察结束后重新进入');
assert.doesNotMatch(controller.issue.value,/点击|calibstop|可在「双轴」取消|。/);
// 两个状态同时变化时，提示后台离线。仅换设备时仍提示会话改变。各自只释放一次。
(async () => {
  controller.acquire(); FakeSocket.current.listeners.open();
  live.value=false; await vue.nextTick();
  assert.equal(controller.issue.value,'后台离线，已退出接管');
  assert.equal(FakeSocket.current.sent.filter(m=>m.op==='release').length,1);
  live.value=true; await vue.nextTick();
  controller.acquire(); FakeSocket.current.listeners.open();
  session.value='another'; await vue.nextTick();
  assert.equal(controller.issue.value,'设备连接已变化');
  assert.equal(FakeSocket.current.sent.filter(m=>m.op==='release').length,1);
  app.unmount();
})().catch(e=>{console.error(e);process.exitCode=1;});
"""
        result = subprocess.run(
            [self.node, "-e", COMPOSABLE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "composables" / "useManualControl.ts")],
            input=json.dumps({"script": script}), text=True, encoding="utf-8",
            capture_output=True, timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
