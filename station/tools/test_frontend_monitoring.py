#!/usr/bin/env python3
"""执行真实 TypeScript 监测选择器，验证电池、定位与北斗显示含义。"""

import json
import shutil
import subprocess
import unittest

from test_frontend_fields import FRONTEND_DIR, NODE_RUNNER
from groundstation.telemetry_quality import evaluate_telemetry_quality


class FrontendMonitoringTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node = shutil.which("node")
        cls.esbuild = FRONTEND_DIR / "node_modules" / "esbuild"
        if not cls.node or not (cls.esbuild / "package.json").is_file():
            raise unittest.SkipTest("需要已有 Node/esbuild 环境")

    def run_frontend(self, script, fixture=None, module="monitoring.ts"):
        result = subprocess.run(
            [self.node, "-e", NODE_RUNNER, str(self.esbuild),
             str(FRONTEND_DIR / "src" / "domain" / module)],
            input=json.dumps({"fixture": fixture, "script": script}, allow_nan=False),
            text=True, encoding="utf-8", capture_output=True, timeout=30,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_relative_track_avoids_false_lines_and_reanchoring(self):
        self.run_frontend("""
const sample = {source:'ugekf', north:0, east:0, aided:true, origin:2, session:'boat-1', staleAfterMs:500};
const pos = (t, extra={}) => ({...sample,received:new Date(t).toISOString(), ...extra});
const update = (state, point) => api.appendPosition(state,'boat-1',point);
let track = update(api.emptyTrack(),pos(0));
assert.equal(track.points.length,1);
assert.equal(update(track,pos(0)),track);
track=update(track,pos(200,{north:1,east:1}));
const path=api.projectTrack(track.points,820,440);
assert.ok(Math.abs((path.end.x-path.x0)-(path.y0-path.end.y)) < 1e-9);
assert.ok(path.end.y<path.y0 && path.end.x>path.x0 && path.grid>0);
assert.equal(path.aidedPath.split('M').length,2);
track=update(track,null);
assert.equal(track.live,false);
assert.equal(update(track,pos(200)).live,false);
track=update(track,pos(300,{east:8,aided:false}));
assert.equal(track.points.at(-1).start,true);
track=update(track,pos(400,{east:9,aided:false}));
assert.ok(api.projectTrack(track.points,640,420).driftPath);
track=update(track,pos(1600,{north:-10}));
assert.equal(track.points.at(-1).start,true);
track=update(track,pos(1800,{origin:3}));
assert.equal(track.points.length,1);
track=update(track,pos(2000,{origin:null}));
assert.equal(track.live,false);
assert.equal(api.appendPosition(track,'boat-2',pos(2400)).points.length,0);
for(let i=0;i<4300;i++)track=update(track,pos(3000+10*i,{east:i/100}));
assert.ok(track.points.length < 4096 && track.points.at(-1).east === 42.99);
""", module="track.ts")

    def test_same_origin_recovery_breaks_path_and_disconnect_preserves_history(self):
        self.run_frontend("""
const step = (t, gpsState, north, extra={}) => ({
  session:'s1', origin:1, gpsState, north, east:0, source:'ugekf', resetCount:null, aided:gpsState===2,
  received:new Date(t).toISOString(), staleAfterMs:500, ...extra});
let t=api.emptyTrack();
const push = (...args) => { t=api.appendPosition(t,'s1',step(...args)); return t.points.at(-1).start; };
push(0,3,0);
assert.equal(push(200,1,25),true);
assert.equal(push(400,2,25.3),false);
assert.equal(push(600,4,25.4),false);
assert.equal(push(800,2,25.8),true);
assert.equal(push(1000,2,50.8),true);
assert.equal(push(1200,2,51),false);
assert.equal(push(1400,2,51.1,{source:'ugps',resetCount:4}),true);
assert.equal(push(1600,2,51.3,{source:'ugps',resetCount:4}),false);
assert.equal(push(1800,2,51.6,{source:'ugps',resetCount:5}),true);
const offline=api.appendPosition(t,null,null);
assert.equal(offline.live,false);
assert.equal(offline.points,t.points);
assert.equal(api.appendPosition(offline,'s2',null).points.length,0);
""", module="track.ts")

    def test_position_for_plot_and_strip_is_estimate_only(self):
        self.run_frontend("""
const sample={fresh:true,received_at:'2026-01-01T00:00:01Z',session_id:'one',stale_after_ms:500,age_ms:250,
  data:{gps_flags:167,gps_origin_id:9,gps_state:2,gps_fuse_age_ms:4750,fl:3,gps_n:999,gps_e:777,pN:12,pE:-5}};
const read=() => api.navigationSummary({ugekf:sample}).position;
assert.equal(read().gpsState,2);
assert.equal(read().resetCount,null);
assert.deepEqual([read().north,read().east,read().aided,read().origin],[12,-5,true,9]);
sample.age_ms++;assert.equal(read().aided,false);
sample.invalid_fields={pE:'invalid'};assert.equal(read(),null);
sample.invalid_fields={};sample.data.pE=null;assert.equal(read(),null);
sample.data.pE=-1;sample.fresh=false;assert.equal(read(),null);
const {position} = api.navigationSummary({ugps:{...sample,fresh:true,data:{flags:3,origin_id:1,est_n_mm:2330,est_e_mm:-2100}}});
assert.deepEqual([position.north,position.east,position.aided],[2.33,-2.1,false]);
""")

    def test_battery_levels_and_recovery(self):
        self.run_frontend("""
const sample = {fresh: true, age_ms: 900, invalid_fields: {}, data: {filtered_mv: 24500, valid: 1, state: 1, sample_age_ms: 25}};
assert.deepEqual(api.batterySummary(sample), {label: '正常', voltage: '24.50 V', tone: 'ok', notice: null});
for (const [state, label, tone] of [[2, '低压预警', 'warn'], [3, '严重低压', 'bad']]) {
  sample.data.state = state;
  const result = api.batterySummary(sample);
  assert.equal(result.label, label); assert.equal(result.tone, tone);
  assert.equal(result.voltage, '24.50 V'); assert.match(result.notice, /电池/);
}
sample.data.state = 1; assert.equal(api.batterySummary(sample).notice, null);
sample.fresh = false; assert.equal(api.batterySummary(sample).voltage, '—');
sample.fresh = true; assert.equal(api.batterySummary(sample).voltage, '24.50 V');
""")

    def test_battery_backend_quality_reaches_display(self):
        cases = []
        for state, valid, age, expected in [(0, 0, 0, "采样初始化"), (4, 0, 10, "采样无效"),
                                             (1, 1, 501, "采样过期"), (1, 0, 10, "采样无效"),
                                             (9, 1, 20, "有效性未知"), (1, 1, None, "有效性未知")]:
            data, invalid, quality = evaluate_telemetry_quality("ugbat", {
                "state": state, "valid": valid, "sample_age_ms": age, "filtered_mv": 25000,
            })
            cases.append({"sample": {"fresh": True, "age_ms": 1, "data": data,
                                      "invalid_fields": invalid, "quality": quality}, "label": expected})
        self.run_frontend("""
for (const entry of fixture) {
  const result = api.batterySummary(entry.sample);
  assert.equal(result.voltage, '—'); assert.equal(result.label, entry.label);
  const legacy = api.batterySummary({...entry.sample, invalid_fields: {}});
  assert.equal(legacy.voltage, '—'); assert.equal(legacy.label, entry.label);
}
assert.equal(api.batterySummary().notice, null);
""", cases)

    def test_extended_snapshot_wins_without_mixing_topics(self):
        self.run_frontend("""
const ext = {fresh: true, age_ms: 20, invalid_fields: {}, data: {fl: 2, gps_flags: 167, gps_state: 2, gps_lat_e7: 223456789, gps_lon_e7: 1141234567, gps_n: 12.34, gps_e: -5.67, pN: 11.8, pE: -5.2, gps_origin_id: 3, gps_rx_age_ms: 80, gps_fuse_age_ms: 120}};
const old = {fresh: true, age_ms: 0, data: {schema: 2, flags: 167, state: 2, lat_e7: 0, lon_e7: 0}};
const result = api.navigationSummary({ugekf: ext, ugps: old});
const rows = Object.fromEntries(result.rows.map(r => [r.key, r.value]));
assert.equal(result.source, 'UGEKF'); assert.equal(rows.latitude, '22.3456789°');
assert.equal(rows['gps-ne'], '12.34 / -5.67 m'); assert.equal(rows['ekf-ne'], '11.80 / -5.20 m');
assert.equal(result.estimate, 'GPS 辅助'); assert.equal(result.measurement, '当前定位');
ext.fresh = false;
const stale = api.navigationSummary({ugekf: ext, ugps: old});
assert.equal(stale.source, 'UGEKF'); assert.equal(stale.rows.find(r => r.key === 'latitude').value, '—');
""")

    def test_legacy_schema_fallback_keeps_units_and_state_meanings(self):
        self.run_frontend("""
const sample = {fresh: true, age_ms: 0, invalid_fields: {}, data: {schema: 1, flags: 167, state: 1, lat_e7: 223000000, lon_e7: 1141000000, meas_n_mm: 12340, meas_e_mm: -5670, est_n_mm: 11800, est_e_mm: -5200, origin_id: 7, rx_age_ms: 100, fuse_age_ms: 100}};
const result = api.navigationSummary({ugekf: {fresh: true, data: {gps_flags: null}}, ugps: sample});
assert.equal(result.source, 'UGPS'); assert.equal(result.state, '获取定位');
assert.equal(result.rows.find(r => r.key === 'gps-ne').value, '12.34 / -5.67 m');
sample.data.schema = 2;
assert.equal(api.navigationSummary({ugps: sample}).state, '仅位置辅助');
""")

    def test_history_and_dead_reckoning_are_not_current_gps(self):
        self.run_frontend("""
const sample = {fresh: true, age_ms: 300, invalid_fields: {gps_lat_e7: 'gps_measurement_stale', gps_lon_e7: 'gps_measurement_stale', gps_n: 'gps_measurement_stale', gps_e: 'gps_measurement_stale'}, data: {fl: 2, gps_flags: 163, gps_state: 3, gps_lat_e7: 223000000, gps_lon_e7: 1141000000, gps_n: 1, gps_e: 2, pN: 3, pE: 4, gps_rx_age_ms: 6000, gps_fuse_age_ms: 6000, gps_origin_id: 1}};
const result = api.navigationSummary({ugekf: sample});
assert.equal(result.measurement, '历史定位'); assert.equal(result.estimate, '惯性推算');
assert.equal(result.rows.find(r => r.key === 'latitude').value, '22.3000000°');
assert.equal(result.rows.find(r => r.key === 'ages').value, '6.3 s / 6.3 s');
sample.data.gps_flags = 131;
assert.equal(api.navigationSummary({ugekf: sample}).rows.find(r => r.key === 'latitude').value, '—');
""")

    def test_navigation_unknown_flags_ages_and_invalid_estimate(self):
        self.run_frontend("""
const sample = {fresh: true, age_ms: 200, invalid_fields: {}, data: {fl: 0, gps_flags: 35, gps_state: 2, gps_lat_e7: 223000000, gps_lon_e7: 1141000000, gps_n: 1, gps_e: 2, pN: 3, pE: 4, gps_rx_age_ms: 0xffffffff, gps_fuse_age_ms: 0xffffffff}};
let result = api.navigationSummary({ugekf: sample});
assert.equal(result.measurement, '历史定位'); assert.equal(result.rows.find(r => r.key === 'ekf-ne').value, '—');
assert.equal(result.rows.find(r => r.key === 'ages').value, '— / —');
sample.data.gps_flags = true;
assert.equal(api.navigationSummary({ugekf: sample}).measurement, '无有效定位');
sample.data.gps_flags = 167; sample.data.gps_lat_e7 = 900000001;
assert.equal(api.navigationSummary({ugekf: sample}).measurement, '无有效定位');
assert.equal(api.navigationSummary({}).state, '未收到');
""")

    def test_gps_age_advances_without_new_data(self):
        self.run_frontend("""
const sample = {fresh: true, age_ms: 200, invalid_fields: {}, data: {schema: 2, flags: 167, state: 2, lat_e7: 223000000, lon_e7: 1141000000, rx_age_ms: 1200, fuse_age_ms: 100, origin_id: 1, meas_n_mm: 1, meas_e_mm: 2, est_n_mm: 3, est_e_mm: 4}};
assert.equal(api.navigationSummary({ugps: sample}).measurement, '当前定位');
sample.age_ms = 400;
assert.equal(api.navigationSummary({ugps: sample}).measurement, '历史定位');
sample.fresh = false;
assert.equal(api.navigationSummary({ugps: sample}).rows.find(r => r.key === 'gps-ne').value, '—');
""")

    def test_rdss_cached_position_and_module_ack(self):
        self.run_frontend("""
const sample = {fresh: true, age_ms: 10, invalid_fields: {}, data: {signal_good: 1, ready_to_send: 1, pending: 0, waiting_ack: 0, last_result: 3, tx_mode: 0, has_cached_fix: 1, local_latitude_deg_e7: 223000000, local_longitude_deg_e7: 1141000000, target_valid: 0, target_latitude_deg_e7: 99999999, target_longitude_deg_e7: 99999999, attempt_count: 5, send_ok_count: 2}};
let rows = Object.fromEntries(api.rdssRows(sample).map(r => [r.key, r.value]));
assert.equal(rows.result, '模块确认'); assert.equal(rows.mode, '信号查询'); assert.equal(rows.counts, '5 / 2');
assert.equal(rows['cached-lat'], '22.3000000°'); assert.equal(rows['target-lat'], '—');
sample.data.has_cached_fix = 0;
assert.equal(api.rdssRows(sample).find(r => r.key === 'cached-lat').value, '—');
sample.fresh = false;
assert.equal(api.rdssRows(sample).find(r => r.key === 'result').value, '—');
""")


if __name__ == "__main__":
    unittest.main()
