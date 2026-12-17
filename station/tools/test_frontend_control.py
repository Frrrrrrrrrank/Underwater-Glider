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
const App = {setup() { controller=api.useManualControl(vue.ref(true),vue.ref('fixture'),vue.ref(state)); return ()=>null; }};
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
controller.setInput({forward:1}); assert.equal(FakeSocket.current.sent.at(-1).input.forward,1);
controller.stopInput(); assert.equal(FakeSocket.current.sent.at(-1).input.forward,0);
controller.release(); assert.equal(controller.active.value,false); assert.equal(FakeSocket.current.sent.at(-1).op,'release');
app.unmount();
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
