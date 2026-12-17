#!/usr/bin/env python3
"""在内存执行真实前端字段规则，覆盖估计就绪、PID 反馈与双轴参考。"""

import json
import math
import shutil
import subprocess
import sys
import unittest
from pathlib import Path


FRONTEND_DIR = Path(__file__).resolve().parents[1] / "frontend"
STATION_DIR = FRONTEND_DIR.parent
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from groundstation.telemetry_quality import evaluate_telemetry_quality  # noqa: E402


NODE_RUNNER = r"""
const fs = require('node:fs');
const Module = require('node:module');
const assert = require('node:assert/strict');
const esbuild = require(process.argv[1]);
const filename = process.argv[2];
const result = esbuild.buildSync({entryPoints: [filename], bundle: true, write: false,
  platform: 'node', format: 'cjs', target: 'node18', logLevel: 'silent'});
const compiled = new Module(filename);
compiled._compile(result.outputFiles[0].text, filename);
const payload = JSON.parse(fs.readFileSync(0, 'utf8'));
new Function('api', 'fixture', 'assert', payload.script)(compiled.exports, payload.fixture, assert);
"""


class FrontendFieldQualityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.node = shutil.which("node")
        cls.esbuild = FRONTEND_DIR / "node_modules" / "esbuild"
        if not cls.node or not (cls.esbuild / "package.json").is_file():
            raise unittest.SkipTest("前端测试需要 Node 与已有 npm ci 依赖；不会自动联网安装")
        cls.fixture = {
            "fresh": True,
            "age_ms": 20,
            "invalid_fields": {},
            "data": {
                "fl": 2, "mode": 1, "armed": 1, "output_valid": 1, "fault": 0,
                "depth": 0, "pitch_deg": 0, "displacement_mm": 0,
                "depth_error": 0, "pitch_error_deg": 0, "displacement_error_mm": 0,
                "pitch_sp_deg": 0, "target_displacement_mm": 0,
                "target_depth": 3, "target_pitch_deg": -10,
                "ref_kind": 2, "span_valid": 1, "data_fresh": 1,
                "stroke_percent": 25, "mm_from_front": 14.7, "pulse": 70330,
                "roll_percent": 50, "roll_valid": 1,
            },
        }

    def run_frontend(self, script, fixture=None):
        # 仅转换内存中的 TS；不写 dist、缓存或临时文件。
        result = subprocess.run(
            [self.node, "-e", NODE_RUNNER, str(self.esbuild), str(FRONTEND_DIR / "src" / "domain" / "fields.ts")],
            input=json.dumps({"fixture": self.fixture if fixture is None else fixture, "script": script}, allow_nan=False),
            text=True, encoding="utf-8", capture_output=True, timeout=20,
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def quality_case(self, topic, data, expected):
        """通过真实 Python 质量函数生成前端样本，并保留逐字段期望。"""
        cleaned, invalid, quality = evaluate_telemetry_quality(topic, data)
        for key, (reason, label) in expected.items():
            self.assertEqual(invalid.get(key), reason, (topic, key, data))
            if isinstance(data.get(key), (int, float)) and math.isfinite(data[key]):
                self.assertEqual(cleaned[key], data[key], "质量标记不得改写有限原值")
        return {
            "topic": topic,
            "sample": {"fresh": True, "age_ms": 20, "data": cleaned,
                       "invalid_fields": invalid, "quality": quality},
            "expected": {key: label for key, (_reason, label) in expected.items()},
        }

    def assert_quality_cases(self, cases):
        self.run_frontend("""
for (const entry of fixture) {
  const original = JSON.stringify(entry.sample);
  for (const [key, expected] of Object.entries(entry.expected)) {
    const context = entry.topic + '.' + key + ': ' + JSON.stringify(entry.sample.data);
    assert.equal(api.fieldIssue(entry.sample, entry.topic, key), expected, context);
    // 去掉后端标记模拟旧核心，两个路径仍应对可用性给出相同结论。
    const legacy = {...entry.sample, invalid_fields: {}};
    assert.equal(api.fieldIssue(legacy, entry.topic, key) === null, expected === null, context);
  }
  if ('ready' in entry) assert.equal(api.estimateReady(entry.sample), entry.ready);
  assert.equal(JSON.stringify(entry.sample), original, '显示不得改写原始样本');
}
""", cases)

    def test_estimate_ready_uses_only_fresh_estimate_flags(self):
        self.run_frontend("""
for (const flags of [2, 3, 0x80000002, 0xffffffff]) {
  assert.equal(api.estimateReady({ fresh: true, data: { fl: flags } }), true);
}
for (const flags of [0, 1, 4, 0xfffffffd]) {
  assert.equal(api.estimateReady({ fresh: true, data: { fl: flags } }), false);
}
assert.equal(api.estimateReady(undefined), false);
assert.equal(api.estimateReady({ fresh: true, data: {} }), false);
""")

    def test_estimate_ready_rejects_invalid_flag_types_and_uint32_overflow(self):
        self.run_frontend("""
for (const flags of [undefined, null, '2', true, 2.5, -2, NaN, Infinity, -Infinity, 0x100000002]) {
  fixture.data.fl = flags;
  assert.equal(api.estimateReady(fixture), false, String(flags));
  assert.equal(api.numeric(fixture, 'ugekf', 'pitch_deg'), null, String(flags));
}
""")

    def test_estimate_ready_rejects_stale_or_invalid_flag_field(self):
        self.run_frontend("""
fixture.fresh = false;
assert.equal(api.estimateReady(fixture), false);
fixture.fresh = true;
fixture.invalid_fields.fl = 'non_finite';
assert.equal(api.estimateReady(fixture), false);
""")

    def test_pid_off_hides_computed_feedback_without_rewriting_raw_values(self):
        self.run_frontend("""
fixture.data.mode = 0;
fixture.data.armed = 0;
fixture.data.output_valid = 0;
fixture.data.fault = 1;
const original = JSON.stringify(fixture);
for (const key of ['depth', 'pitch_deg', 'displacement_mm', 'depth_error', 'pitch_error_deg',
  'displacement_error_mm', 'pitch_sp_deg', 'target_displacement_mm']) {
  assert.equal(api.fieldIssue(fixture, 'ugctl', key), 'PID 已关闭', key);
  assert.equal(api.numeric(fixture, 'ugctl', key), null, key);
  assert.notEqual(api.formatField('ugctl', key, fixture.data[key]), '—', key);
}
for (const key of ['mode', 'target_depth', 'target_pitch_deg']) {
  assert.equal(api.fieldIssue(fixture, 'ugctl', key), null, key);
}
assert.equal(JSON.stringify(fixture), original);
""")

    def test_unknown_pid_mode_hides_computed_feedback_but_keeps_requests(self):
        self.run_frontend("""
for (const mode of [undefined, null, '1', -1, 3]) {
  fixture.data.mode = mode;
  fixture.data.armed = 0;
  fixture.data.output_valid = 0;
  fixture.data.fault = 1;
  for (const key of ['depth', 'pitch_deg', 'displacement_mm', 'depth_error', 'pitch_error_deg',
    'displacement_error_mm', 'pitch_sp_deg', 'target_displacement_mm']) {
    assert.equal(api.fieldIssue(fixture, 'ugctl', key), 'PID 模式未知', key);
  }
  assert.equal(api.fieldIssue(fixture, 'ugctl', 'target_depth'), null);
  assert.equal(api.fieldIssue(fixture, 'ugctl', 'target_pitch_deg'), null);
}
""")

    def test_active_pid_modes_allow_valid_computed_values_including_zero(self):
        self.run_frontend("""
for (const mode of [1, 2]) {
  fixture.data.mode = mode;
  for (const key of ['depth', 'pitch_deg', 'displacement_mm', 'depth_error', 'pitch_error_deg',
    'displacement_error_mm', 'pitch_sp_deg', 'target_displacement_mm']) {
    assert.equal(api.fieldIssue(fixture, 'ugctl', key), null, key);
    assert.equal(api.numeric(fixture, 'ugctl', key), 0, key);
  }
}
""")

    def test_inactive_or_faulted_pid_feedback_is_hidden_without_changing_raw_values(self):
        self.run_frontend("""
for (const mode of [1, 2]) {
  for (const [flag, values] of [
    ['armed', [undefined, null, 0, '1']],
    ['output_valid', [undefined, null, 0, '1']],
    ['fault', [undefined, null, 1, 2, 3, 4, 5, 6, 7, 8, 9, '0']],
  ]) {
    for (const value of values) {
      const changed = structuredClone(fixture);
      changed.data.mode = mode;
      if (value === undefined) delete changed.data[flag];
      else changed.data[flag] = value;
      const original = JSON.stringify(changed);
      for (const key of ['depth', 'pitch_deg', 'displacement_mm', 'depth_error', 'pitch_error_deg',
        'displacement_error_mm', 'pitch_sp_deg', 'target_displacement_mm']) {
        assert.equal(api.fieldIssue(changed, 'ugctl', key), 'PID 反馈未更新', flag + '=' + value + ', ' + key);
        assert.equal(api.numeric(changed, 'ugctl', key), null, key);
        assert.notEqual(api.formatField('ugctl', key, changed.data[key]), '—', key);
      }
      assert.equal(api.fieldIssue(changed, 'ugctl', 'target_depth'), null);
      assert.equal(api.fieldIssue(changed, 'ugctl', 'target_pitch_deg'), null);
      assert.equal(JSON.stringify(changed), original);
    }
  }
}
""")

    def test_observed_pitch_range_keeps_raw_pulses_and_independent_roll(self):
        self.run_frontend("""
fixture.data.ref_kind = 1;
const original = JSON.stringify(fixture);
for (const key of ['stroke_percent', 'mm_from_front']) {
  assert.equal(api.fieldIssue(fixture, 'ugwrm', key), '行程未校准', key);
  assert.equal(api.numeric(fixture, 'ugwrm', key), null, key);
}
assert.equal(api.numeric(fixture, 'ugwrm', 'pulse'), 70330);
assert.equal(api.numeric(fixture, 'ugwrm', 'roll_percent'), 50);
assert.equal(JSON.stringify(fixture), original);
""")

    def test_calibrated_pitch_position_requires_span_feedback_and_fresh_frame(self):
        self.run_frontend("""
for (const key of ['stroke_percent', 'mm_from_front']) {
  assert.equal(api.fieldIssue(fixture, 'ugwrm', key), null, key);
  for (const [flag, values] of [
    ['ref_kind', [undefined, null, 0, 1, '2']],
    ['span_valid', [undefined, null, 0, '1']],
    ['data_fresh', [undefined, null, 0, '1']],
  ]) {
    for (const value of values) {
      const changed = structuredClone(fixture);
      changed.data[flag] = value;
      assert.notEqual(api.fieldIssue(changed, 'ugwrm', key), null, flag + '=' + value);
    }
  }
  const stale = structuredClone(fixture); stale.fresh = false;
  assert.equal(api.fieldIssue(stale, 'ugwrm', key), '数据过期');
}
""")

    def test_axis_warning_at_five_percent_not_at_the_scale_edge(self):
        self.run_frontend("""
for (const key of ['stroke_percent','roll_percent']) {
  for (const value of [-52.96,-5,-4.999,-4.99,0,50,100,103,104.99,104.999,105,110.2]) {
    fixture.data[key] = value;
    const axis = api.travelDisplay(fixture, key);
    assert.equal(axis.value, value);
    assert.equal(axis.pointer, value < 0 || value > 100 ? null : value);
    assert.equal(axis.label, value.toFixed(2));
    const expected = value <= -5 ? '低于标定下限 ' + (-value).toFixed(2) + '%'
      : value >= 105 ? '高于标定上限 ' + (value - 100).toFixed(2) + '%' : null;
    assert.equal(axis.alarm, expected, key + '=' + value);
  }
  for (const bad of [undefined, null, NaN, Infinity, '-5']) {
    fixture.data[key] = bad;
    const axis = api.travelDisplay(fixture, key);
    assert.equal(axis.alarm, null);
    assert.equal(axis.pointer, null);
    assert.equal(axis.label, '—');
  }
}
""")

    def test_axis_alarm_uses_each_calibrated_reference_independently(self):
        self.run_frontend("""
Object.assign(fixture.data, {stroke_percent:105, roll_percent:-5});
const alarms = () => ['stroke_percent','roll_percent'].map(key => !!api.travelDisplay(fixture, key).alarm);
assert.deepEqual(alarms(), [true, true]);
for (const [key, value] of [['ref_kind',1], ['span_valid',0], ['data_fresh',0], ['roll_valid',0]]) {
  const before = fixture.data[key];
  fixture.data[key] = value;
  assert.deepEqual(alarms(), key === 'roll_valid' ? [true,false] : [false,true]);
  fixture.data[key] = before;
}
fixture.invalid_fields = {roll_percent:'roll_reference_invalid'};
assert.deepEqual(alarms(), [true,false]);
fixture.fresh = false;
assert.deepEqual(alarms(), [false,false]);
""")

    def test_roll_validity_does_not_depend_on_pitch_driver_feedback(self):
        self.run_frontend("""
fixture.data.ref_kind = 1;
fixture.data.span_valid = 0;
fixture.data.data_fresh = 0;
assert.equal(api.numeric(fixture, 'ugwrm', 'roll_percent'), 50);
assert.equal(api.numeric(fixture, 'ugwrm', 'pulse'), null);
fixture.data.roll_valid = 0;
assert.equal(api.numeric(fixture, 'ugwrm', 'roll_percent'), null);
fixture.data.roll_valid = 1;
fixture.fresh = false;
assert.equal(api.numeric(fixture, 'ugwrm', 'roll_percent'), null);
""")

    def test_operator_labels_distinguish_commands_and_uncalibrated_range(self):
        self.run_frontend("""
assert.equal(api.definition('ugctl', 'mode').label, 'PID 模式');
assert.equal(api.definition('ugctl', 'pump_enable').label, '泵启停指令');
assert.equal(api.definition('ugctl', 'pump_direction').label, '泵方向指令');
assert.equal(api.definition('ugctl', 'thrust_pct').label, '推进指令');
assert.equal(api.formatField('ugwrm', 'ref_kind', 1), '未校准范围');
assert.equal(api.formatField('ugwrm', 'ref_kind', 2), '校准参考');
""")

    def test_backend_pid_modes_and_feedback_flags_match_frontend(self):
        computed = ["depth", "pitch_deg", "displacement_mm", "depth_error", "pitch_error_deg",
                    "displacement_error_mm", "pitch_sp_deg", "target_displacement_mm"]
        cases = []

        def append_case(changes, reason, label):
            data = {**self.fixture["data"], **changes}
            expected = {key: (reason, label) for key in computed}
            expected.update(target_depth=(None, None), target_pitch_deg=(None, None))
            cases.append(self.quality_case("ugctl", data, expected))

        for mode in (0, 0.0):
            append_case({"mode": mode, "armed": 0, "fault": 1}, "pid_off", "PID 已关闭")
        for mode in (1, 2, 1.0, 2.0):
            append_case({"mode": mode}, None, None)
        for mode in (None, "1", True, False, -1, 3):
            append_case({"mode": mode}, "pid_mode_unknown", "PID 模式未知")
        for flag, bad_values in (
            ("armed", (None, 0, "1", True)),
            ("output_valid", (None, 0, "1", True)),
            ("fault", (None, 1, 9, "0", False)),
        ):
            for value in bad_values:
                append_case({flag: value}, "pid_feedback_inactive", "PID 反馈未更新")
            data = {key: value for key, value in self.fixture["data"].items() if key != flag}
            expected = {key: ("pid_feedback_inactive", "PID 反馈未更新") for key in computed}
            cases.append(self.quality_case("ugctl", data, expected))
        self.assert_quality_cases(cases)

    def test_backend_pitch_reference_and_feedback_match_frontend(self):
        base = {**self.fixture["data"], "fb_rpm": 12}
        cases = []
        configurations = [({}, None, None)]
        configurations.extend((
            ({"ref_kind": 1}, "worm_not_calibrated", "行程未校准"),
            ({"ref_kind": 1, "span_valid": 0, "data_fresh": 0}, "worm_not_calibrated", "行程未校准"),
            ({"ref_kind": 0}, "worm_reference_invalid", "校准参考未建立"),
            ({"ref_kind": None}, "worm_reference_invalid", "校准参考未建立"),
            ({"ref_kind": "2"}, "worm_reference_invalid", "校准参考未建立"),
            ({"span_valid": 0}, "worm_span_invalid", "行程参考未建立"),
            ({"span_valid": None}, "worm_span_validity_not_reported", "行程参考有效性未知"),
            ({"span_valid": True}, "worm_span_validity_not_reported", "行程参考有效性未知"),
            ({"span_valid": False}, "worm_span_validity_not_reported", "行程参考有效性未知"),
            ({"span_valid": "1"}, "worm_span_validity_not_reported", "行程参考有效性未知"),
            ({"data_fresh": 0}, "worm_feedback_stale", "驱动反馈过期"),
            ({"data_fresh": None}, "worm_feedback_validity_not_reported", "驱动反馈状态未知"),
            ({"data_fresh": True}, "worm_feedback_validity_not_reported", "驱动反馈状态未知"),
            ({"data_fresh": False}, "worm_feedback_validity_not_reported", "驱动反馈状态未知"),
            ({"data_fresh": "1"}, "worm_feedback_validity_not_reported", "驱动反馈状态未知"),
        ))
        for changes, reason, label in configurations:
            expected = {key: (reason, label) for key in ("stroke_percent", "mm_from_front")}
            fresh = changes.get("data_fresh", 1)
            if type(fresh) in (int, float) and fresh == 1:
                feedback = (None, None)
            elif type(fresh) in (int, float) and fresh == 0:
                feedback = ("worm_feedback_stale", "驱动反馈过期")
            else:
                feedback = ("worm_feedback_validity_not_reported", "驱动反馈状态未知")
            expected.update(pulse=feedback, fb_rpm=feedback, roll_percent=(None, None))
            cases.append(self.quality_case("ugwrm", {**base, **changes}, expected))
        self.assert_quality_cases(cases)

    def test_backend_roll_quality_is_independent_and_matches_frontend(self):
        base = {**self.fixture["data"], "ref_kind": 1, "span_valid": 0, "data_fresh": 0}
        cases = []
        for flag, reason, label in (
            (1, None, None), (1.0, None, None),
            (0, "roll_reference_invalid", "横滚轴参考未建立"),
            (None, "roll_validity_not_reported", "横滚轴参考有效性未知"),
            (True, "roll_validity_not_reported", "横滚轴参考有效性未知"),
            (False, "roll_validity_not_reported", "横滚轴参考有效性未知"),
            ("1", "roll_validity_not_reported", "横滚轴参考有效性未知"),
        ):
            cases.append(self.quality_case("ugwrm", {**base, "roll_valid": flag}, {
                "roll_percent": (reason, label),
                "stroke_percent": ("worm_not_calibrated", "行程未校准"),
                "pulse": ("worm_feedback_stale", "驱动反馈过期"),
            }))
        self.assert_quality_cases(cases)

    def test_backend_ekf_flags_and_readiness_match_frontend(self):
        cases = []
        for flags in (2, 2.0, 3, 0x80000002, 0xFFFFFFFF, 0, 1, 4, 0xFFFFFFFD,
                      None, "2", True, False, -2, 2.5, 0x100000002,
                      float("nan"), float("inf"), -float("inf")):
            if type(flags) in (int, float) and math.isfinite(flags) and int(flags) == flags and 0 <= flags <= 0xFFFFFFFF:
                ready = bool(int(flags) & 2)
                reason = None if ready else "ekf_not_valid"
                label = None if ready else "估计未就绪"
            else:
                ready = False
                reason, label = "ekf_validity_not_reported", "估计有效性未知"
            case = self.quality_case("ugekf", {"fl": flags, "depth": 2.35, "pitch_deg": -3}, {
                "depth": (reason, label), "pitch_deg": (reason, label),
            })
            case["ready"] = ready
            cases.append(case)
        case = self.quality_case("ugekf", {"depth": 2.35}, {
            "depth": ("ekf_validity_not_reported", "估计有效性未知"),
        })
        case["ready"] = False
        cases.append(case)
        self.assert_quality_cases(cases)

    def test_backend_non_finite_priority_and_frontend_stale_priority(self):
        cases = []
        for topic, key, changes in (
            ("ugekf", "depth", {"fl": 0}),
            ("ugctl", "depth", {"mode": 0}),
            ("ugwrm", "stroke_percent", {"ref_kind": 1}),
        ):
            for value in (float("nan"), float("inf"), -float("inf")):
                data = {**self.fixture["data"], **changes, key: value}
                case = self.quality_case(topic, data, {key: ("non_finite", "数值无效")})
                self.assertFalse(math.isfinite(data[key]), "原始故障值仍须保留")
                self.assertIsNone(case["sample"]["data"][key])
                cases.append(case)
        self.assert_quality_cases(cases)
        self.run_frontend("""
for (const entry of fixture) {
  entry.sample.fresh = false;
  for (const key of Object.keys(entry.expected)) {
    assert.equal(api.fieldIssue(entry.sample, entry.topic, key), '数据过期');
  }
  assert.equal(api.estimateReady(entry.sample), false);
}
""", cases)


if __name__ == "__main__":
    unittest.main()
