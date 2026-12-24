#!/usr/bin/env python3
"""用本地 Edge 无头浏览器验证桌面工作台，数据仅来自明确标记的本地测试夹具。"""

import argparse
import asyncio
import base64
import json
import math
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
from contextlib import contextmanager
from pathlib import Path

STATION_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(STATION_DIR))

import uvicorn
import websockets

from groundstation.app import create_app
from groundstation.gamepad_preview import GamepadPreview
from groundstation.models import LinkStatus
from groundstation.state_store import StateStore
from groundstation.legacy_telemetry import EKF_FIELDS, UGCTL_FIELDS, UGWRM_FIELDS, UGWRM_FIELDS_V2
from groundstation.session_recorder import disabled_recording_snapshot
from groundstation.session_catalog import SessionCatalog
from gamepad_control import GamepadSnapshot


def free_port():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        return listener.getsockname()[1]


def history_fixture(root):
    """生成52个小型历史夹具，只验证临时目录，不扫描用户真实实验记录。"""
    web, cli = Path(root) / "web", Path(root) / "cli"
    web.mkdir(); cli.mkdir()
    for index in range(51):
        name = "20261204_1200{:02d}_000000Z_fixture".format(index)
        directory = web / name
        directory.mkdir()
        events = [
            {"type": "session.started", "session_id": "history-fixture-{:02d}".format(index),
             "received_at": "2026-12-04T12:00:{:02d}Z".format(index)},
            {"type": "session.ended", "received_at": "2026-12-04T12:01:00Z",
             "complete": index != 50, "dropped_records": 2 if index == 50 else 0,
             "last_error": "本地夹具：两条记录未落盘" if index == 50 else None},
        ]
        (directory / "events.jsonl").write_text(
            "".join(json.dumps(event, ensure_ascii=False) + "\n" for event in events), encoding="utf-8")
        (directory / "battery_20261204_120000.csv").write_bytes(b"host_iso,filtered_mv\nfixture,24650\n")
    directory = cli / "20261203_120000_000000_cli"
    directory.mkdir()
    (directory / "session.json").write_text(json.dumps({
        "session_id": "cli-history-fixture", "started_iso": "2026-12-03T12:00:00Z",
        "stopped_iso": "2026-12-03T12:01:00Z", "complete": True,
        "dropped_records": 0, "last_error": None,
    }), encoding="utf-8")
    (directory / "commands.csv").write_bytes(b"source,success\nfixture,True\n")
    return SessionCatalog({"web": web, "cli": cli})


@contextmanager
def temporary_browser_profile():
    """浏览器子进程可能稍晚释放文件；只清理本次创建的临时配置目录。"""
    profile = tempfile.TemporaryDirectory(prefix="urgc-browser-")
    try:
        yield profile.name
    finally:
        for _ in range(20):
            try:
                profile.cleanup()
                break
            except OSError:
                time.sleep(0.2)
        else:
            print("临时浏览器配置尚被锁定，请稍后清理：" + profile.name, file=sys.stderr)


class DevTools:
    """按命令编号收取 CDP 应答，同时保留网络方法用于只读边界断言。"""

    def __init__(self, connection):
        self.connection = connection
        self.sequence = 0
        self.http_methods = []
        self.socket_urls = []

    async def call(self, method, **params):
        self.sequence += 1
        await self.connection.send(json.dumps({"id": self.sequence, "method": method, "params": params}))
        while True:
            result = json.loads(await asyncio.wait_for(self.connection.recv(), timeout=10))
            if result.get('method') == 'Network.webSocketCreated':
                self.socket_urls.append(result['params']['url'])
            if result.get('method') == 'Network.requestWillBeSent':
                self.http_methods.append(result['params']['request']['method'])
            if result.get("id") == self.sequence:
                if "error" in result:
                    raise RuntimeError(result["error"])
                return result.get("result", {})

    async def evaluate(self, expression):
        result = await self.call("Runtime.evaluate", expression=expression, returnByValue=True)
        if "exceptionDetails" in result:
            raise AssertionError(result["exceptionDetails"])
        return result.get("result", {}).get("value")

    async def view_point(self, mode):
        """用可点击区域取坐标，不能让图标或圆片截走指针。"""
        point = await self.evaluate("""(() => {
            const e = document.querySelector('[data-view-mode=""" + mode + """]');
            const r = e.getBoundingClientRect(), x = r.x + r.width / 2, y = r.y + r.height / 2;
            // 核对原始尺寸，在缩放后的屏幕坐标上做命中测试。
            return e.offsetWidth >= 32 && e.offsetHeight >= 32 && document.elementFromPoint(x, y) === e ? {x, y} : null;
        })()""")
        if not point:
            raise AssertionError("主画面选择区不可点击 " + mode)
        return point

    async def expect_view(self, mode, *, preview=False, focus_ring=None):
        state = await self.evaluate("""(() => {
            const rail = document.querySelector('.view-switch');
            return {mode:rail.querySelector('input:checked')?.value, map:!!document.querySelector('.relative-track'),
                    preview:rail.classList.contains('dragging'),
                    ring:getComputedStyle(rail).outlineStyle !== 'none',
                    center:parseFloat(getComputedStyle(rail).getPropertyValue('--thumb-x'))};
        })()""")
        if (state['mode'] != mode or state['map'] != (mode == 'map') or state['preview'] != preview
                or (focus_ring is not None and state['ring'] != focus_ring)
                or (not preview and state['center'] != (25 if mode == 'video' else 75))):
            raise AssertionError({'expected_view': mode, 'dragging': preview, 'focus_ring': focus_ring, 'actual': state})
        return state['center']


class LocalFixtureLink:
    """仅提供长文件名界面夹具，不打开任何设备端口或写记录文件。"""

    def start(self):
        pass

    def stop(self):
        pass

    def recording_snapshot(self):
        state = disabled_recording_snapshot()
        directory = str(STATION_DIR / 'plots' / 'LOCAL-TEST-FIXTURE-NO-FILES' / ('long-session-name-' * 12))
        state.update(enabled=True, status='recording', session_id='browser-verification-only',
                     directory=directory, raw_lines=30, rows={'ugekf': 10, 'ugctl': 10, 'ugwrm': 10},
                     files={topic: directory + '/' + topic + '_20261008_120000.csv' for topic in ('ugekf', 'ugctl', 'ugwrm')})
        return state


class LocalFixtureGamepad:
    """仅返回合成输入；不构造 XInputBackend，也不建立板端连接。"""

    def __init__(self, config, fixture_mode):
        self.config = config
        self.fixture_mode = fixture_mode
        self.running = False

    def start(self):
        self.running = True

    def stop(self):
        self.running = False

    def is_alive(self):
        return self.running

    def snapshot(self, index):
        mode = self.fixture_mode.get('gamepad', 'pressed')
        if index == 3 or (mode == 'only_first' and index != 0):
            return GamepadSnapshot(index=index, error="手柄未连接")
        sampled_at = time.monotonic() - (1.0 if mode == 'stale' and index == 0 else 0.0)
        values = {}
        if index == 0 and mode != 'released':
            values = dict(forward=1.0, button_y=True, dpad_left=True, right_trigger=1.0)
        elif index == 2:
            values = dict(button_b=True, right_trigger=1.0, rudder_center_seq=1)
        return GamepadSnapshot(index=index, connected=True, sample_time=sampled_at, **values)


def vehicle_fixture(case, snapshot):
    """只改本次测试返回的公开副本。八桨值按艇端已知样例给定，不在网页计算混控。"""
    if not case:
        return
    link = snapshot['device_link']
    # 明确测试两种断链快照和旧声明残留。上一艇的字段不能决定新的在线身份。
    if case == 'cleared':
        link.update(status='disconnected', session_id=None, peer=None)
        snapshot['telemetry'] = {}
        return
    if case == 'old-claim':
        snapshot['vehicle'] = {'model': 'AUV2', 'session_id': 'previous'}
        return
    if case == 'bad-snapshot':
        snapshot['schema_version'] = -1
        return
    if case == 'corrupt-extension':
        snapshot['auv_echo'] = {'malformed': True}
        return
    session = 'auv2-ui-test'
    control = 'sim-test'
    if case in ('stopped', 'restart', 'repeated', 'large', 'pad', 'pending', 'waiting', 'frozen-lost'):
        control += '-' + case
    if case in ('after-stop', 'empty-after-stop', 'other-control'):
        control += '-stopped'
    link.update(status='connected', session_id=session, peer='AUV2 LOCAL TEST ONLY')
    # 旧艇的数据故意留在夹具的 StateStore，确保切艇时前端不会认错会话。
    telemetry = snapshot['telemetry']
    pose = dict(telemetry['ugekf'], source='auv2', session_id=session, age_ms=8, fresh=True,
                quality={'status': 'valid', 'reasons': []}, invalid_fields={},
                data={'roll_deg': 4.2, 'pitch_deg': -1.8})
    snapshot['telemetry'] = {'auv_attitude': pose}
    if case in ('unknown', 'prefix'):
        snapshot['telemetry'] = {'ugfake': dict(pose, source='ethernet_tcp')} if case == 'prefix' else {}
        return
    identity = {'model': 'AUV2', 'session_id': session, 'control_session_id': control}
    snapshot['vehicle'] = identity
    # 正常样例模拟连续询问；repeated 故意用相同帧号和 0 ms 帧龄考验心跳去重。
    sequence = str(time.monotonic_ns() // 50_000_000)
    if case == 'large':
        sequence = '18446744073709551615'
    if case == 'repeated':
        sequence = '184'
    if case in ('pending', 'stopped'):
        # 等待停止确认和收到确认后都只有一次请求。不能持续发起新序号的停止。
        sequence = '185'
    if case.startswith('replay-'):
        identity['control_session_id'] = control = 'replay'
        if case == 'replay-active':
            sequence = '300'  # 先出现正常增长的高序号，再试图重放旧 active。
    if case == 'frozen-lost':
        sequence = '301'
    if case in ('after-stop', 'other-control'):
        sequence = '186'
    frame = dict(session_id=session, control_session_id=control, sequence=sequence, sent_sequence=sequence,
                 source='sim', action='hold', state='active', age_ms=8, stop_confirmed=False,
                 axes=[0, 0, 0, 550], thrusters=[0] * 4 + [-500, -500, 500, 500])
    snapshot['auv_echo'] = frame
    if case.startswith('single-'):
        # 单通道仅校核图层索引；不对应实际可用的单桨操纵。
        index = int(case.split('-')[1]) - 1
        frame.update(axes=[0] * 4, thrusters=[0] * 8)
        frame['thrusters'][index] = [1, -1, 999, -999, 1000, -1000, 500, -500][index]
    elif case == 'center':
        frame.update(axes=[0] * 4, thrusters=[0] * 8)
    elif case == 'diagonal':
        frame.update(axes=[550, 550, 0, 0], thrusters=[0, 1000, 0, 1000, 0, 0, 0, 0])
    elif case == 'extreme':
        frame.update(axes=[-999, 999, 999, -999], thrusters=[999, -999] * 4)
    elif case == 'stopped':
        frame.update(state='stopped', action='stop', axes=[0] * 4, thrusters=[0] * 8, stop_confirmed=True, age_ms=2000)
    elif case == 'pending':
        frame.update(action='stop', axes=[0] * 4)
    elif case == 'stale':
        frame.update(age_ms=150)
    elif case == 'mismatch':
        frame.update(sent_sequence='1')
    elif case in ('lost', 'replay-lost', 'frozen-lost'):
        frame.update(action='lost', state='lost', axes=[0] * 4, thrusters=[0] * 8)
    elif case == 'ready':
        frame.update(state='ready', action='idle', axes=[0] * 4, thrusters=[0] * 8)
    elif case in ('source', 'pad'):
        frame.update(source='pad')
    elif case == 'old-control':
        frame.update(control_session_id='previous')
    elif case == 'old-device':
        identity.update(session_id='previous')
    elif case == 'conflict':
        snapshot['telemetry']['ugctl'] = dict(pose, source='ethernet_tcp')
    elif case == 'short':
        frame.update(thrusters=[500] * 7)
    elif case == 'bad-axis':
        frame.update(axes=[0, 0, 0, 1001])
    elif case == 'bad-state':
        frame.update(state='ready')
    elif case == 'no-pose':
        snapshot['telemetry'] = {'ugekf': telemetry['ugekf']}
    elif case == 'other-control':
        frame.update(control_session_id='unannounced')
    elif case in ('waiting', 'missing', 'empty-after-stop'):
        snapshot.pop('auv_echo')
    elif case == 'disconnected':
        link.update(status='disconnected')
    elif case == 'repeated':
        frame.update(age_ms=0)


async def inspect_vehicles(cdp, mode, output):
    """在同一工作台切换状态快照。没有诊断开关、设备连接、手柄及写接口。"""
    async def wait_for(expression):
        for _ in range(80):
            if await cdp.evaluate(expression):
                return
            await asyncio.sleep(.045)
        raise AssertionError({'vehicle_timeout': expression,
                              'page': await cdp.evaluate('document.body.innerText.slice(0,900)')})

    async def click(selector):
        await cdp.evaluate('document.querySelector(' + json.dumps(selector) + ').click()')

    async def page(index):
        await click('.navigation nav button:nth-child(%d)' % index)
        await wait_for("!!document.querySelector('.navigation nav button:nth-child(%d).active')" % index)

    async def screenshot(name):
        await asyncio.sleep(.18)
        shot = await cdp.call('Page.captureScreenshot', format='png')
        (output / ('auv2-' + name + '.png')).write_bytes(base64.b64decode(shot['data']))

    async def check_frame(case, expected, *, page_index=2, valid=True, text='', timeout=False):
        mode['vehicle'] = case
        root = ('.auv-mapping' if page_index == 1 else '.auv-gamepad')
        await wait_for("!!document.querySelector('" + root + "')")
        # 给状态接口一次推送的时间，防止两个同为无效的样例误测成上一帧。
        await asyncio.sleep(.32 if timeout else .16)
        query = """(() => {
            const root = document.querySelector('%s');
            if (!root) return false;
            const model = root.querySelector('.auv-thrusters');
            return model?.dataset.valid === '%s'
                && [...model.querySelectorAll('[data-thruster-glow][data-lit=true]')].map(e=>+e.dataset.thrusterGlow).join() === '%s'
                && model.querySelectorAll('.thruster-val').length === 8
                && [...model.querySelectorAll('.thruster-val')].every(el => %s)
                && root.innerText.includes(%s) && !root.innerText.includes('‰');
        })()""" % (root, str(valid).lower(), ','.join(map(str, expected)),
                    "el.textContent.endsWith('%')" if valid else "el.textContent==='—'", json.dumps(text))
        await wait_for(query)
        if not expected and await cdp.evaluate(
                "!![...document.querySelectorAll('%s .thruster-glow')].find(e=>+getComputedStyle(e).opacity!==0)" % root):
            raise AssertionError('撤光没有立即生效 ' + case)

    await wait_for("document.querySelector('[data-testid=theme-toggle] + [data-model=Glider]') !== null")
    await cdp.call('Emulation.setDeviceMetricsOverride', width=1366, height=768, deviceScaleFactor=1, mobile=False)
    await screenshot('glider')
    # 等首帧期间可以隐藏旧内容，不能重建诊断页、清空用户的筛选。
    await page(4)
    await click('[data-topic=ugwrm]')
    await cdp.evaluate("""(() => {
        const input = document.querySelector('.diagnostic-view input')
        input.value = 'roll_valid'
        input.dispatchEvent(new Event('input', {bubbles:true}))
    })()""")
    mode['vehicle'] = 'unknown'
    await wait_for("!!document.querySelector('[data-model=unknown]') && !document.querySelector('.diagnostic-view')?.offsetWidth")
    mode.pop('vehicle')
    await wait_for("""!!document.querySelector('.diagnostic-view')?.offsetWidth &&
        !!document.querySelector('[data-topic=ugwrm].selected') &&
        document.querySelector('.diagnostic-view input').value === 'roll_valid'""")
    await page(1)
    # 未收到第一条 UG 遥测时暂时隐藏遥控，确认 Glider 后原本的固定状态仍在。
    await click('[data-home-tab=manual]')
    await wait_for("document.querySelector('[data-testid=manual-control]').dataset.pinned==='true'")
    mode['vehicle'] = 'unknown'
    await wait_for("!!document.querySelector('.awaiting-data') && !document.querySelector('.remote').offsetWidth")
    mode['vehicle'] = 'old-claim'
    await wait_for("""!!document.querySelector('[data-model=Glider]') &&
        document.querySelector('[data-testid=manual-control][data-pinned=true]').offsetWidth>0""")
    for error_case in ('bad-snapshot', 'corrupt-extension'):
        mode['vehicle'] = error_case
        await asyncio.sleep(.2)
        await wait_for("""!!document.querySelector('[data-model=Glider]') &&
            !!document.querySelector('[data-testid=manual-control][data-pinned=true]')""")
    mode.pop('vehicle')
    await click('[data-home-tab=manual]')
    await wait_for("document.querySelector('[data-testid=manual-control]').dataset.pinned==='false'")
    for case in ('unknown', 'prefix', 'old-device', 'conflict', 'disconnected'):
        mode['vehicle'] = case
        await asyncio.sleep(.16)
        await wait_for("""!!document.querySelector('[data-model=unknown]')
            && !document.querySelector('[data-testid=control-acquire],.auv-thrusters,[data-home-tab=calibration]')""")
    mode['vehicle'] = 'pitch'
    await wait_for("!!document.querySelector('[data-model=AUV2]') && !!document.querySelector('.auv-mapping')")
    await check_frame('pitch', [5, 6, 7, 8], page_index=1, text='推进器映射')
    await wait_for("""document.querySelector('[data-testid=home-attitude]').dataset.valid==='true'
        && !document.querySelector('[data-testid=control-acquire],[data-home-tab=calibration]')
        && !!document.querySelector('[data-home-tab=thrusters]')""")
    for tab in ('overview', 'navigation', 'sensors', 'thrusters'):
        await click('[data-home-tab=' + tab + ']')
        await wait_for("!!document.querySelector('[data-home-tab=" + tab + "][aria-pressed=true]')")
    await click('[data-testid=right-pin]')
    await wait_for("!!document.querySelector('[data-testid=right-open]')")
    await click('[data-testid=right-open]')
    await click('[data-testid=right-pin]')
    await wait_for("document.querySelector('#status-side').dataset.pinned==='true'")
    # 两种主题、两处模型、同一通道。故意保持轴值为零，网页若自行混控就会失败。
    for day in (False, True):
        if day:
            await click('[data-testid=theme-toggle]')
        for width, height in ((1280, 720), (1366, 768), (1920, 1080)):
            await cdp.call('Emulation.setDeviceMetricsOverride', width=width, height=height, deviceScaleFactor=1, mobile=False)
            for index in (1, 2):
                await page(index)
                await check_frame('pitch', [5, 6, 7, 8], page_index=index, text='机头下压')
                selector = '.auv-mapping' if index == 1 else '.auv-gamepad'
                await wait_for("document.querySelector('" + selector + " .auv-thrusters').dataset.theme==='" +
                               ('day' if day else 'dark') + "'")
                geometry = await cdp.evaluate("""(() => {
                    const root=document.querySelector('%s')
                    const boxes=[root.closest('.operation-content') || root, ...root.querySelectorAll('.thruster-cell,.panel,.model-stage,.thruster-val')];
                    return boxes.filter(b=>b.scrollWidth>b.clientWidth+2 || b.scrollHeight>b.clientHeight+2
                        || b.getBoundingClientRect().bottom>innerHeight+1)
                        .map(b=>[b.className,b.scrollWidth,b.clientWidth,b.scrollHeight,b.clientHeight]);
                })()""" % selector)
                if geometry:
                    raise AssertionError({'vehicle_overflow': [width, height, index, geometry]})
                await screenshot(('home' if index == 1 else 'gamepad') + '-' + str(width) + ('-day' if day else ''))
        for index in (1, 2):
            await page(index)
            for channel in range(1, 9):
                await check_frame('single-%d' % channel, [channel], page_index=index)
                await wait_for("""[...document.querySelectorAll('%s .thruster-val')].map(e=>e.innerText)
                    [%s]===%s""" % ('.auv-mapping' if index == 1 else '.auv-gamepad', channel - 1,
                                     json.dumps(['+0.1%', '−0.1%', '+99.9%', '−99.9%', '+100%', '−100%', '+50%', '−50%'][channel - 1])))
            await check_frame('extreme', list(range(1, 9)), page_index=index, text='−99.9%')
            await check_frame('ready', [], page_index=index, text='已回中，等待使能')
            await check_frame('center', [], page_index=index, text='0%')
            await check_frame('stale', [], page_index=index, valid=False, text='停止待确认')
    await click('[data-testid=theme-toggle]')
    await cdp.call('Emulation.setDeviceMetricsOverride', width=1366, height=768, deviceScaleFactor=1, mobile=False)
    await check_frame('center', [], text='双杆回中')
    await screenshot('center')
    await check_frame('diagonal', [2, 4], text='+100%')
    await screenshot('diagonal')
    await check_frame('pitch', [5, 6, 7, 8], text='+55%')
    await wait_for("""document.querySelector('[data-testid=sent-sequence]').textContent ===
        document.querySelector('[data-testid=echo-sequence]').textContent &&
        document.querySelector('[data-axis=RY]').textContent === '+55%' &&
        document.querySelector('[data-stick="1"]').getAttribute('transform').includes('-8.8')""")
    await check_frame('source', [], valid=False, text='来源或序号冲突')
    await check_frame('pad', [5, 6, 7, 8], text='手柄输入')
    for case, label in (('mismatch', '收发序号不符'), ('bad-state', '回显状态冲突'),
                        ('old-control', '回显会话不符'), ('short', '格式错误'),
                        ('bad-axis', '格式错误'), ('lost', '手柄输入中断，等待重新回中'),
                        ('missing', '回显中断，停止待确认'), ('waiting', '等待艇端回显'),
                        ('pending', '停止待确认'), ('stale', '停止待确认')):
        await check_frame(case, [], valid=False, text=label)
    await screenshot('stale')
    await check_frame('stopped', [], valid=False, text='已收到停止确认', timeout=True)
    await screenshot('stopped')
    await page(1)
    mode['vehicle'] = 'cleared'
    await wait_for("""document.querySelector('[data-testid=auv-last-receipt]')?.innerText.includes('#185')
        && document.querySelector('[data-testid=auv-last-receipt]').innerText.includes('艇端已确认停止')
        && !!document.querySelector('[data-model=unknown]') && !!document.querySelector('.awaiting-data')
        && !document.querySelector('.auv-thrusters,[data-home-tab=calibration]')""")
    await screenshot('stop-disconnected')
    await check_frame('restart', [5, 6, 7, 8], page_index=1)
    mode['vehicle'] = 'disconnected'
    await wait_for("""document.querySelector('[data-testid=auv-last-receipt]')?.innerText.includes('未收到停止确认')
        && !document.querySelector('.auv-thrusters') && !!document.querySelector('[data-model=unknown]')""")
    await screenshot('link-lost')
    # 停止回执的历史记录不能在后台离线时解释为艇当前仍在停止。
    await check_frame('stopped', [], page_index=1, valid=False, text='已收到停止确认')
    mode['vehicle'] = 'bad-snapshot'
    await asyncio.sleep(3.55)
    await wait_for("""document.querySelector('[data-testid=auv-last-receipt]')?.innerText.includes('后台离线，艇端状态未知')
        && document.querySelector('[data-testid=auv-last-receipt]').innerText.includes('#185')
        && !document.body.innerText.includes('已确认停止') && !document.body.innerText.includes('已收到停止确认')""")
    await screenshot('backend-lost')
    for conflict in ('after-stop', 'other-control'):
        await check_frame('restart', [5, 6, 7, 8], page_index=1)
        await check_frame('stopped', [], page_index=1, valid=False, text='已收到停止确认')
        await check_frame('empty-after-stop', [], page_index=1, valid=False, text='已收到停止确认')
        for case in (conflict, 'empty-after-stop', 'stopped'):
            await check_frame(case, [], page_index=1, valid=False, text='停止回执冲突，停止待确认')
        mode['vehicle'] = 'cleared'
        await wait_for("""document.querySelector('[data-testid=auv-last-receipt]')?.innerText.includes('停止回执冲突')
            && document.querySelector('[data-testid=auv-last-receipt]').innerText.includes('#186')
            && !document.body.innerText.includes('艇端已确认停止')""")
    await screenshot('stop-conflict')
    await check_frame('pitch', [5, 6, 7, 8], page_index=1)
    await page(2)
    await check_frame('replay-start', [5, 6, 7, 8])
    await check_frame('replay-lost', [], valid=False, text='手柄输入中断，等待重新回中')
    await screenshot('input-lost')
    await check_frame('replay-active', [], valid=False, text='来源或序号冲突')
    await check_frame('frozen-lost', [], valid=False, text='回显中断，停止待确认', timeout=True)
    await check_frame('repeated', [], valid=False, text='停止待确认', timeout=True)
    mode['vehicle'] = 'large'
    await wait_for("document.querySelector('[data-testid=echo-sequence]').textContent==='#18446744073709551615'")
    await check_frame('no-pose', [5, 6, 7, 8])
    await page(1)
    await wait_for("document.querySelector('[data-testid=home-attitude]').dataset.valid==='false'")
    await check_frame('pitch', [5, 6, 7, 8], page_index=1)
    for index in (3, 4, 5):
        await page(index)
        await asyncio.sleep(.15)
        if await cdp.evaluate("!!document.querySelector('[data-testid=control-acquire],.monitor-grid,[data-testid=start-calibration]')"):
            raise AssertionError('AUV2 误加载 H7 专属入口')
        if index != 5:
            await wait_for("!!document.querySelector('.auv-monitor')")
            await screenshot('monitor' if index == 3 else 'diagnostic')
    await page(1)
    mode['vehicle'] = 'old-claim'
    await wait_for("""!!document.querySelector('[data-model=Glider]') &&
        !!document.querySelector('[data-home-tab=calibration]') && !document.querySelector('.auv-thrusters')""")
    mode.pop('vehicle')
    if any('/ws/control' in url for url in cdp.socket_urls) or any(m not in ('GET', 'HEAD') for m in cdp.http_methods):
        raise AssertionError({'unexpected_connections': cdp.socket_urls, 'methods': cdp.http_methods})
    return {'vehicle_identity_and_return': True, 'views': 2, 'themes': 2, 'sizes': 3,
            'individual_channels': 8, 'age_and_stop': True, 'no_control_socket': True,
            'glider_filter_restored': True, 'offline_receipt_history': True, 'conflicted_stop': True}


async def inspect_page(cdp_url, url, output, server, fixture_mode, store):
    async with websockets.connect(cdp_url, max_size=20 * 1024 * 1024) as connection:
        cdp = DevTools(connection)
        await cdp.call("Page.enable")
        await cdp.call("Network.enable")
        await cdp.call("Page.navigate", url=url)
        for _ in range(100):
            if await cdp.evaluate("!!document.querySelector('[data-testid=workbench]')"):
                break
            await asyncio.sleep(0.1)
        else:
            raise AssertionError("工作台未加载，请先构建 frontend/dist")
        for _ in range(50):
            if await cdp.evaluate("document.querySelector('[data-testid=workbench]').dataset.coreLive === 'true'"):
                break
            await asyncio.sleep(0.1)
        else:
            raise AssertionError("工作台未收到测试遥测，不能验证断线转换")
        if not await cdp.evaluate("document.querySelector('nav button[aria-current=page]').textContent.trim() === '主页'"):
            raise AssertionError('默认页面不是主页')
        theme = await cdp.evaluate("""(() => {
            const active = getComputedStyle(document.querySelector('.navigation nav button.active'));
            return {background: getComputedStyle(document.body).backgroundColor,
                sidebar: document.querySelector('.workspace-label').textContent.trim(),
                tabs: [...document.querySelectorAll('.navigation nav button')].map(b => b.textContent.trim()),
                radius: active.borderRadius, leftBorder: active.borderLeftWidth, rightBorder: active.borderRightWidth,
                gradient: getComputedStyle(document.querySelector('.topbar')).backgroundImage};
        })()""")
        tabs = ['主页', '手柄输入', '运行监控', '遥测诊断', '会话记录']
        if theme['background'] != 'rgb(0, 0, 0)' or theme['sidebar'] != '工作台侧栏' or theme['tabs'] != tabs:
            raise AssertionError({'theme': theme})
        if any(theme[key] != '0px' for key in ('radius', 'leftBorder', 'rightBorder')) or 'linear-gradient' not in theme['gradient']:
            raise AssertionError({'theme': theme})
        results = [{'theme': theme}, await inspect_vehicles(cdp, fixture_mode, output)]
        if fixture_mode['vehicle_only']:
            print(json.dumps(results, ensure_ascii=False, indent=2))
            await cdp.call("Browser.close")
            return

        async def switch_theme(expected):
            await cdp.evaluate("document.querySelector('[data-testid=theme-toggle]').click()")
            await asyncio.sleep(.16)  # 等待按钮颜色过渡结束，不把中间帧当作最终颜色
            if await cdp.evaluate('document.documentElement.dataset.theme') != expected:
                raise AssertionError('主题切换未生效 ' + expected)
            if not await cdp.evaluate("""(() => {
                const button = document.querySelector('[data-testid=theme-toggle]');
                const dark = document.documentElement.dataset.theme === 'dark';
                return !button.textContent.trim() && button.ariaLabel === (dark ? '切换为日光浅灰' : '切换为紫黑')
                    && button.title === button.ariaLabel && !!button.querySelector('svg circle') === dark
                    && button.querySelector('svg path') && button.offsetWidth >= 32 && button.offsetHeight >= 32;
            })()"""):
                raise AssertionError('主题按钮的图标、名称或点击区域不符 ' + expected)

        async def reload_theme(expected):
            await cdp.evaluate('window.beforeReload = true')
            await cdp.call('Page.reload')
            for _ in range(50):
                await asyncio.sleep(.1)
                if await cdp.evaluate("""!window.beforeReload &&
                        document.querySelector('[data-testid=workbench]')?.dataset.coreLive === 'true'"""):
                    break
            else:
                raise AssertionError('刷新工作台后未恢复测试遥测')
            if await cdp.evaluate('document.documentElement.dataset.theme') != expected:
                raise AssertionError('主题初始化错误 ' + expected)

        async def daylight_shot(name):
            await switch_theme('daylight')
            shot = await cdp.call('Page.captureScreenshot', format='png')
            (output / (name + '-daylight.png')).write_bytes(base64.b64decode(shot['data']))
            await switch_theme('dark')

        # 仅在隔离的测试配置目录中刷新。禁用存储时，读取、写入两条路径都要能退回本页状态。
        await switch_theme('daylight')
        await reload_theme('daylight')
        blocked = await cdp.call('Page.addScriptToEvaluateOnNewDocument', source="""
            Object.defineProperty(window, 'localStorage', {get() { throw new DOMException('disabled', 'SecurityError') }})
        """)
        await reload_theme('dark')
        await switch_theme('daylight')
        await cdp.call('Page.removeScriptToEvaluateOnNewDocument', identifier=blocked['identifier'])
        await reload_theme('daylight')
        await switch_theme('dark')
        if not await cdp.evaluate("""document.querySelector('.ethernet-icon[aria-label=以太网]')?.getBoundingClientRect().width >= 20
                && getComputedStyle(document.querySelector('.situation-view')).backgroundColor === 'rgb(0, 0, 0)'"""):
            raise AssertionError('缺少网线图标或默认仪表底色异常')
        results.append({'theme_reload_and_storage_denied': True, 'ethernet_icon': True})

        # 原生键盘导航与减少动态效果独立于指针拖动。这里只用按键，不改 Vue 状态。
        if not await cdp.evaluate("""(() => {
            const group = document.querySelector('.view-switch[role=radiogroup]');
            const names = [...group.querySelectorAll('input[type=radio]')].map(e => e.title === e.ariaLabel && e.title);
            return names.join() === '视频,地图' && !group.innerText.trim() && group.querySelectorAll('svg').length === 2;
        })()"""):
            raise AssertionError('主画面选项缺少可访问名称或图标')
        await cdp.call('Emulation.setEmulatedMedia', features=[{'name': 'prefers-reduced-motion', 'value': 'reduce'}])
        await cdp.evaluate("document.querySelector('[data-view-mode=video]').focus()")
        for key, code, target in [('ArrowRight', 39, 'map'), ('ArrowLeft', 37, 'video')]:
            for kind in ('keyDown', 'keyUp'):
                await cdp.call('Input.dispatchKeyEvent', type=kind, key=key, code=key, windowsVirtualKeyCode=code)
            await cdp.expect_view(target, focus_ring=True)
            if (await cdp.evaluate("document.activeElement.dataset.viewMode") != target
                    or await cdp.evaluate("getComputedStyle(document.querySelector('.view-switch .thumb')).transitionDuration") != '0s'):
                raise AssertionError('键盘焦点或减少动态效果异常')
        await cdp.call('Emulation.setEmulatedMedia', features=[])
        await cdp.evaluate("document.activeElement.blur()")
        results.append({'icon_only_theme': True, 'view_radio_keyboard_and_reduced_motion': True})

        async def assert_estimator_ready(expected):
            state = await cdp.evaluate("""(() => {
                const e = document.querySelector('[data-testid=freshness-status]');
                return {ready: e?.dataset.ready, text: e?.textContent.trim()};
            })()""")
            if state['ready'] != str(expected).lower() or state['text'] != ('估计就绪' if expected else '估计未就绪'):
                raise AssertionError({'estimator_expected': expected, 'actual': state})

        async def panel_geometry():
            await asyncio.sleep(.22)  # 侧栏入场后读终值，避免把过渡帧当成画面缩放
            return await cdp.evaluate("""(() => {
                const rect = selector => document.querySelector(selector).getBoundingClientRect();
                const view = rect('.situation-view'), hud = rect('.attitude');
                const panel = rect('.operation-panel'), compass = rect('.heading-instrument');
                const strip = rect('.home-telemetry');
                return {x: view.x, width: view.width,
                    centered: Math.abs(hud.x+hud.width/2-view.x-view.width/2)<1,
                    clear: (!panel.width || compass.right <= panel.left) &&
                           compass.bottom <= strip.top + 1 && strip.bottom <= innerHeight + 1,
                    metrics: document.querySelectorAll('.home-metric').length};
            })()""")

        async def check_panels(width):
            async def press(test):
                await cdp.evaluate("document.querySelector('[data-testid=" + test + "]').click()")
                return await panel_geometry()

            pinned = await panel_geometry()
            for edge in ('right', 'left'):
                hidden = await press(edge + '-pin')
                floating = await press(edge + '-open')
                if hidden != floating or hidden['width'] <= pinned['width']:
                    raise AssertionError({'edge': edge, 'hidden': hidden, 'floating': floating, 'pinned': pinned})
                for geometry in (floating, pinned):
                    if not geometry['centered'] or not geometry['clear'] or geometry['metrics'] != 8:
                        raise AssertionError({'instrument_layout': geometry, 'edge': edge})
                # 真实指针进出临时面板；没有按键或点击时必须收起。
                await cdp.call('Input.dispatchMouseEvent', type='mouseMoved', x=width//2, y=254)
                await cdp.call('Input.dispatchMouseEvent', type='mouseMoved', x=width-42 if edge == 'right' else 40, y=250)
                await cdp.call('Input.dispatchMouseEvent', type='mouseMoved', x=width//2, y=266)
                await asyncio.sleep(.35)
                if not await cdp.evaluate("!!document.querySelector('[data-testid=" + edge + "-open]')"):
                    raise AssertionError('离开后侧栏没有收起 ' + edge)
                await press(edge + '-open')
                if await press(edge + '-pin') != pinned:
                    raise AssertionError('固定侧栏后没有恢复画幅 ' + edge)
            results.append({'both_panels_overlay_or_reserve': True, 'width': width})

        for width, height in ((1366, 768), (1920, 1080), (1280, 720)):
            await cdp.call("Emulation.setDeviceMetricsOverride", width=width, height=height, deviceScaleFactor=1, mobile=False)
            for tab in tabs:
                clicked = await cdp.evaluate(
                    "(() => { const button = [...document.querySelectorAll('nav button')].find(b => b.textContent.trim().endsWith("
                    + json.dumps(tab) + ")); if (!button) return false; button.click(); return true; })()"
                )
                if not clicked:
                    raise AssertionError("找不到工作台页签: " + tab)
                await asyncio.sleep(0.4)
                bounds = await cdp.evaluate("""(() => {
                    const d = document.documentElement, shell = document.querySelector('[data-testid=workbench]');
                    return {width: innerWidth, height: innerHeight, scrollWidth: d.scrollWidth, scrollHeight: d.scrollHeight,
                        shellHeight: shell.getBoundingClientRect().height, live: shell.dataset.coreLive};
                })()""")
                if bounds["scrollWidth"] > width + 1 or bounds["scrollHeight"] > height + 1:
                    raise AssertionError({"tab": tab, **bounds})
                # 开发方案和自证文案不再作为操作界面的常驻内容。
                redundant_copy = await cdp.evaluate("""(() => {
                    const text = document.body.innerText;
                    return ['设备概览 · 工作台入口', '布局预览', '点击分组查看方案',
                        '不会发送控制指令', '建议操作：', '建议独立调参',
                        '不把所有会动执行器', '此处不显示虚构', '不把未知显示为松开',
                        '本页不能改配置', '复用 GamepadConfig', 'LIVE FEED',
                        '— 表示未收到、已过期或字段无效'].filter(value => text.includes(value));
                })()""")
                if redundant_copy:
                    raise AssertionError({'redundant_copy': redundant_copy, 'tab': tab})
                results.append({"tab": tab, **bounds})
                # 切换的是显示偏好，页签、姿态变换、顶栏和整页尺寸不应变化。
                transform = await cdp.evaluate("document.querySelector('.pitch-ladder')?.getAttribute('transform')")
                await switch_theme('daylight')
                if not await cdp.evaluate("""(() => {
                    const root = document.documentElement, bar = document.querySelector('.topbar');
                    return root.scrollWidth <= innerWidth && root.scrollHeight <= innerHeight
                        && bar.scrollWidth <= bar.clientWidth && bar.querySelector('.remote').getBoundingClientRect().right <= innerWidth
                        && getComputedStyle(document.body).backgroundColor === 'rgb(236, 238, 241)'
                        && document.querySelector('[data-testid=theme-toggle]').ariaLabel === '切换为紫黑';
                })()""") or await cdp.evaluate("document.querySelector('nav [aria-current=page]').innerText.trim()") != tab:
                    raise AssertionError({'daylight_layout': tab, 'width': width})
                if tab == '主页':
                    if (not await cdp.evaluate("""(() => {
                        const css = selector => getComputedStyle(document.querySelector(selector));
                        return css('.situation-view').backgroundColor === 'rgb(255, 255, 255)'
                            && css('.pitch-ladder .horizon').stroke === 'rgb(21, 20, 27)'
                            && css('.vehicle-reticle').stroke === 'rgb(83, 16, 131)'
                            && css('.heading-pointer').fill === css('.vehicle-reticle').stroke;
                    })()""") or transform != await cdp.evaluate("document.querySelector('.pitch-ladder').getAttribute('transform')")):
                        raise AssertionError('浅色仪表颜色或姿态变化异常')
                if tab == '主页' or width == 1280:
                    screenshot = await cdp.call('Page.captureScreenshot', format='png')
                    (output / ('daylight-%s-%d.png' % (tab, width))).write_bytes(base64.b64decode(screenshot['data']))
                await switch_theme('dark')
                if tab == '主页':
                    if not await cdp.evaluate("document.querySelector('[data-testid=home-attitude]').dataset.valid === 'true'"):
                        raise AssertionError('主页姿态仪未使用有效估计')
                    screenshot = await cdp.call('Page.captureScreenshot', format='png')
                    (output / ('home-%dx%d-test-fixture.png' % (width, height))).write_bytes(base64.b64decode(screenshot['data']))
                    await check_panels(width)
                    if await cdp.evaluate("!!document.querySelector('[data-home-action]')"):
                        raise AssertionError('主页仍保留未实现的操作方案入口')
                    readouts = await cdp.evaluate("""['attitude', 'heading'].map(name => {
                        const e = document.querySelector('[data-testid=home-' + name + '-readout]');
                        if (!e) return {name, missing: true};
                        const r = e.getBoundingClientRect();
                        const texts = [e, ...e.querySelectorAll('*')].filter(node => [...node.childNodes].some(
                            child => child.nodeType === Node.TEXT_NODE && child.textContent.trim()));
                        return {name, svg: !!e.closest('svg'), width: r.width, height: r.height,
                            bottom: r.bottom, containerBottom: e.closest('.situation-view').getBoundingClientRect().bottom,
                            minFont: Math.min(...texts.map(node => parseFloat(getComputedStyle(node).fontSize)))};
                    })""")
                    if any(item.get('missing') or item['svg'] or item['minFont'] < 12 or
                           item['width'] <= 0 or item['height'] <= 0 or
                           item['bottom'] > item['containerBottom'] + 1 for item in readouts):
                        raise AssertionError({'home_readouts': readouts, 'width': width, 'height': height})
                    for action, panel in (('calibration', 'home-calibration-panel'),
                                          ('navigation', 'navigation-status'), ('rdss', 'rdss-status'),
                                          ('overview', 'home-status-panel')):
                        await cdp.evaluate("document.querySelector('[data-home-tab=" + action + "]').click()")
                        await asyncio.sleep(0.1)
                        clipped = await cdp.evaluate("""(() => {
                            const e = document.querySelector('.home-view');
                            return e.scrollWidth > e.clientWidth + 1 || e.scrollHeight > e.clientHeight + 1;
                        })()""")
                        if clipped:
                            raise AssertionError({'home_action_clipped': action, 'width': width, 'height': height})
                        panel_bounds = await cdp.evaluate("""(() => {
                            const e = document.querySelector('[data-testid=""" + panel + """ ]');
                            if (!e) return {missing: true};
                            const r = e.getBoundingClientRect();
                            const container = e.closest('.operation-content');
                            return {width: e.clientWidth, contentWidth: e.scrollWidth,
                                height: e.clientHeight, contentHeight: e.scrollHeight,
                                containerHeight: container.clientHeight, containerContentHeight: container.scrollHeight,
                                left: r.left, right: r.right, top: r.top, bottom: r.bottom};
                        })()""")
                        if (panel_bounds.get('missing') or
                                panel_bounds['contentHeight'] > panel_bounds['height'] + 1 or
                                panel_bounds['contentWidth'] > panel_bounds['width'] + 1 or
                                panel_bounds['containerContentHeight'] > panel_bounds['containerHeight'] + 1 or
                                panel_bounds['left'] < 0 or panel_bounds['right'] > width + 1 or
                                panel_bounds['top'] < 0 or panel_bounds['bottom'] > height + 1):
                            raise AssertionError({'home_panel_clipped': panel_bounds, 'panel': panel,
                                                  'width': width, 'height': height})
                        if action == 'calibration' and width == 1366:
                            if not await cdp.evaluate(r"""document.querySelector('[data-testid=start-calibration]')?.disabled &&
                                    /只读[\s\S]*退出后台[\s\S]*URGC-Control[.]cmd/.test(document.querySelector('[data-testid=calibration-hint]').innerText)"""):
                                raise AssertionError('只读模式没有正确提示先退出原后台')
                            screenshot = await cdp.call('Page.captureScreenshot', format='png')
                            (output / 'home-homing-test-fixture.png').write_bytes(base64.b64decode(screenshot['data']))
                            await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
                            await asyncio.sleep(.2)
                            if not await cdp.evaluate(r"""/退出后台[\s\S]*URGC-Control[.]cmd/.test(document.querySelector('.manual-details').innerText)
                                    && document.querySelector('[data-testid=control-acquire]')?.disabled"""):
                                raise AssertionError('遥控提示漏掉先退出只读后台，或错误开放了接管')
                            await cdp.evaluate("document.querySelector('.close-remote').click()")
                        if action in ('navigation', 'rdss'):
                            screenshot = await cdp.call('Page.captureScreenshot', format='png')
                            (output / ('home-%s-%dx%d-test-fixture.png' % (action, width, height))).write_bytes(base64.b64decode(screenshot['data']))
                    results.append({'home_readouts': readouts, 'home_panels_fit': True,
                                    'width': width, 'height': height})
                if tab == "运行监控":
                    tables = await cdp.evaluate("""[...document.querySelectorAll('.measurements-panel .panel-scroll, .actuator-panel .panel-scroll')].map(e => ({height: e.clientHeight, contentHeight: e.scrollHeight, width: e.clientWidth, contentWidth: e.scrollWidth}))""")
                    if len(tables) != 2 or any(item['contentHeight'] > item['height'] + 1 or item['contentWidth'] > item['width'] + 1 for item in tables):
                        raise AssertionError({'critical_tables_clipped': tables, 'width': width, 'height': height})
                    link_table = await cdp.evaluate("""(() => { const e = document.querySelector('.link-panel .panel-scroll'); return {width: e.clientWidth, contentWidth: e.scrollWidth, rows: e.querySelectorAll('tbody tr').length}; })()""")
                    if link_table['contentWidth'] > link_table['width'] + 1 or link_table['rows'] != 7:
                        raise AssertionError({'link_topics': link_table})
                    screenshot = await cdp.call("Page.captureScreenshot", format="png")
                    # 测试产物仅写入本次输出目录，不进入应用静态资源。
                    (output / ("workbench-%dx%d-test-fixture.png" % (width, height))).write_bytes(base64.b64decode(screenshot["data"]))
                if tab == '手柄输入':
                    panels = await cdp.evaluate("""(() => {
                        const names = ['input', 'intent'];
                        return names.map(name => {
                            const e = document.querySelector('[data-testid=gamepad-' + name + '-panel]');
                            if (!e) return {name, missing: true};
                            const r = e.getBoundingClientRect();
                            const clipped = [e, ...e.querySelectorAll('.panel-scroll')].some(
                                p => p.scrollWidth > p.clientWidth + 1 || p.scrollHeight > p.clientHeight + 1);
                            return {name, clipped, left: r.left, right: r.right, top: r.top, bottom: r.bottom};
                        });
                    })()""")
                    if any(panel.get('missing') or panel.get('clipped') or panel['left'] < 0 or
                           panel['right'] > width + 1 or panel['bottom'] > height + 1 for panel in panels):
                        raise AssertionError({'gamepad_panels_clipped': panels, 'width': width, 'height': height})
                    screenshot = await cdp.call('Page.captureScreenshot', format='png')
                    (output / ('gamepad-%dx%d-test-fixture.png' % (width, height))).write_bytes(base64.b64decode(screenshot['data']))
                    results.append({'gamepad_panels': panels, 'width': width, 'height': height})
                    details = await cdp.evaluate("""['config', 'mapping'].map(name => {
                        const e = document.querySelector('[data-testid=gamepad-' + name + '-panel]');
                        return {name, tag: e?.tagName, open: e?.open, summary: !!e?.querySelector('summary')};
                    })""")
                    if any(item['tag'] != 'DETAILS' or item['open'] or not item['summary'] for item in details):
                        raise AssertionError({'gamepad_details_not_collapsed': details})
                    for name in ('config', 'mapping'):
                        await cdp.evaluate("document.querySelector('[data-testid=gamepad-" + name + "-panel] summary').click()")
                        await asyncio.sleep(.1)
                        expanded = await cdp.evaluate("""(() => {
                            const details = document.querySelector('[data-testid=gamepad-""" + name + """-panel]');
                            const content = details.querySelector('.panel-scroll');
                            const r = details.getBoundingClientRect();
                            if (!content) return {missingContent: true};
                            content.scrollTop = content.scrollHeight;
                            const reached = content.scrollTop;
                            content.scrollTop = 0;
                            return {open: details.open, rows: content.querySelectorAll('tbody tr').length,
                                left: r.left, right: r.right, bottom: r.bottom, reached,
                                height: content.clientHeight, contentHeight: content.scrollHeight,
                                width: content.clientWidth, contentWidth: content.scrollWidth,
                                pageWidth: document.documentElement.scrollWidth,
                                pageHeight: document.documentElement.scrollHeight};
                        })()""")
                        if (expanded.get('missingContent') or not expanded['open'] or expanded['rows'] == 0 or
                                expanded['left'] < 0 or expanded['right'] > width + 1 or expanded['bottom'] > height + 1 or
                                expanded['contentWidth'] > expanded['width'] + 1 or expanded['height'] <= 0 or
                                expanded['pageWidth'] > width + 1 or expanded['pageHeight'] > height + 1 or
                                (expanded['contentHeight'] > expanded['height'] + 1 and expanded['reached'] == 0)):
                            raise AssertionError({'gamepad_detail': name, 'expanded': expanded,
                                                  'width': width, 'height': height})
                    # 两块详情可同时展开；详情滚动不应使实时输入和目标消失。
                    live_panels_fit = await cdp.evaluate("""['input', 'intent'].every(name => {
                        const e = document.querySelector('[data-testid=gamepad-' + name + '-panel]');
                        const r = e.getBoundingClientRect();
                        return r.height > 0 && r.top >= 0 && r.bottom <= innerHeight + 1;
                    })""")
                    if not live_panels_fit:
                        raise AssertionError('展开详情后实时手柄面板移出视口')
                    for name in ('config', 'mapping'):
                        await cdp.evaluate("document.querySelector('[data-testid=gamepad-" + name + "-panel] summary').click()")
                    results.append({'gamepad_details_expand_and_scroll': True, 'width': width, 'height': height})
                if tab == '遥测诊断':
                    await cdp.evaluate("document.querySelector('[data-testid=diagnostic-raw-toggle]').click()")
                    for topic, expected_field in (('ugekf', 'fl'), ('ugctl', 'target_depth'), ('ugwrm', 'stroke_percent'),
                                                  ('ugbat', 'filtered_mv'), ('ugrds', 'send_ok_count'), ('ugps', 'lat_e7'), ('ugio', 'uart_drop')):
                        await cdp.evaluate("document.querySelector('[data-topic=" + topic + "]').click()")
                        await asyncio.sleep(.1)
                        raw = await cdp.evaluate("JSON.parse(document.querySelector('[data-testid=diagnostic-raw]').textContent)")
                        if (raw.get('topic') != topic or expected_field not in (raw.get('sample') or {}).get('data', {}) or
                                'backend' in raw or 'telemetry' in raw):
                            raise AssertionError({'diagnostic_topic': topic, 'raw': raw})
                    await cdp.evaluate("document.querySelector('[data-testid=diagnostic-raw-toggle]').click()")
                    results.append({'diagnostic_raw_follows_topic': True, 'width': width, 'height': height})
                if tab == '会话记录':
                    await cdp.evaluate("[...document.querySelectorAll('.recording-tabs button')].find(b => b.textContent.trim() === '历史会话').click()")
                    for _ in range(60):
                        if await cdp.evaluate("document.querySelectorAll('.session-table tbody tr').length === 50 && document.querySelectorAll('.file-table tbody tr').length === 2"):
                            break
                        await asyncio.sleep(.05)
                    else:
                        raise AssertionError('历史会话列表或文件详情未加载')
                    history_bounds = await cdp.evaluate("""(() => {
                        const list = document.querySelector('.history-list');
                        list.scrollTop = list.scrollHeight;
                        const reached = list.scrollTop;
                        list.scrollTop = 0;
                        const rect = document.querySelector('.history-columns').getBoundingClientRect();
                        return {width: document.documentElement.scrollWidth, height: document.documentElement.scrollHeight,
                            right: rect.right, bottom: rect.bottom, listHeight: list.clientHeight, reached,
                            incomplete: document.querySelector('.session-table tbody tr').innerText.includes('不完整')};
                    })()""")
                    if (history_bounds['width'] > width + 1 or history_bounds['height'] > height + 1
                            or history_bounds['right'] > width + 1 or history_bounds['bottom'] > height + 1
                            or history_bounds['listHeight'] <= 0 or history_bounds['reached'] <= 0
                            or not history_bounds['incomplete']):
                        raise AssertionError({'history_layout': history_bounds})
                    screenshot = await cdp.call('Page.captureScreenshot', format='png')
                    (output / ('history-%dx%d-test-fixture.png' % (width, height))).write_bytes(base64.b64decode(screenshot['data']))
                    download = await cdp.evaluate("document.querySelector('.file-table a[download=\"battery_20261204_120000.csv\"]').getAttribute('href')")
                    with urllib.request.urlopen(url + download, timeout=3) as response:
                        if (response.read() != b"host_iso,filtered_mv\nfixture,24650\n"
                                or 'attachment' not in response.headers.get('Content-Disposition', '')):
                            raise AssertionError('历史下载内容或附件响应错误')
                    await cdp.evaluate("[...document.querySelectorAll('.history-pagination button')].find(b => b.textContent.trim() === '下一页').click()")
                    for _ in range(60):
                        if await cdp.evaluate("document.querySelectorAll('.session-table tbody tr').length === 2"):
                            break
                        await asyncio.sleep(.05)
                    else:
                        raise AssertionError('历史会话分页未切换')
                    await cdp.evaluate("document.querySelectorAll('.session-select')[1].click()")
                    for _ in range(60):
                        if await cdp.evaluate("!!document.querySelector('.file-table a[download=\"commands.csv\"]')"):
                            break
                        await asyncio.sleep(.05)
                    else:
                        raise AssertionError('CLI历史会话文件未加载')
                    await cdp.evaluate("[...document.querySelectorAll('.recording-tabs button')].find(b => b.textContent.trim() === '当前会话').click()")
                    results.append({'history_pagination_download_and_scroll': True, 'width': width, 'height': height})

        # 监测页使用独立样本有效位，旧协议回退与停流恢复可在浏览器中复验。
        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b => b.textContent.trim() === '主页').click()")
        fixture_mode['monitor_case'] = 'track'
        pos = await cdp.view_point('map')
        for kind, buttons in [('mousePressed', 1), ('mouseReleased', 0)]:
            await cdp.call('Input.dispatchMouseEvent', type=kind, button='left', buttons=buttons, clickCount=1, **pos)
        await cdp.expect_view('map')
        await asyncio.sleep(2.8)
        plotted = await cdp.evaluate("""(() => {
            const root = document.querySelector('.relative-track');
            return !!root?.querySelector('[data-testid=track-position]') &&
                root.innerText.includes('相对轨迹 · 无底图') &&
                [...root.querySelectorAll('path')].some(p => p.getAttribute('d').split('L').length>10) &&
                document.querySelector('.position-pair').dataset.aided === 'true';
        })()""")
        if not plotted or not (await panel_geometry())['clear']:
            raise AssertionError('本次 EKF 轨迹缺失或仪表未避让侧栏')
        screenshot = await cdp.call('Page.captureScreenshot', format='png')
        (output / 'map-1280-test-fixture.png').write_bytes(base64.b64decode(screenshot['data']))
        await daylight_shot('map-1280')
        if not await cdp.evaluate("!!document.querySelector('[data-testid=track-position]')"):
            raise AssertionError('主题切换后 EKF 当前位置丢失')
        # 断线残留的上一艇声明不属于本次 Glider 会话，不能把已画出的历史航迹清空。
        fixture_mode['vehicle'] = 'old-claim'
        store.set_link(LinkStatus.DISCONNECTED)
        await asyncio.sleep(.4)
        if not await cdp.evaluate("""(() => {
            const map=document.querySelector('.relative-track');
            const scale=map.querySelector('[data-testid=track-scale]').getBoundingClientRect();
            const warning=document.querySelector('.notice-bar')?.getBoundingClientRect();
            return !map.querySelector('[data-testid=track-position]') && map.innerText.includes('历史轨迹')
                && [...map.querySelectorAll('path')].some(p=>p.getAttribute('d').split('L').length>10)
                && warning && scale.bottom<warning.top;
        })()"""):
            raise AssertionError('断线后轨迹或比例尺不可见，或仍显示当前位置')
        fixture_mode.pop('vehicle')
        store.set_link(LinkStatus.CONNECTED, peer='LOCAL TEST FIXTURE', session_id='browser-verification-only')
        fixture_mode['monitor_case'] = 'gps_history'
        await asyncio.sleep(.45)
        if not await cdp.evaluate("document.querySelector('.position-pair.subdued')?.innerText.includes('11.80')"):
            raise AssertionError('失去 GPS 辅助时未保留灰色惯性位置')
        fixture_mode['monitor_case'] = 'gps_no_fix'
        await asyncio.sleep(.45)
        if await cdp.evaluate("!!document.querySelector('[data-testid=track-position]') || !document.querySelector('.position-pair').innerText.includes('—')"):
            raise AssertionError('原点无效时仍将历史轨迹当作当前位置')
        await cdp.evaluate("document.querySelector('[data-view-mode=video]').click()")
        fixture_mode['monitor_case'] = 'travel_outside'
        await asyncio.sleep(.45)
        if not await cdp.evaluate("""(() => {
            const text=document.querySelector('.notices')?.innerText || '';
            const pitch=document.querySelector('[data-testid=home-metric-stroke_percent]');
            const track=document.querySelector('[data-testid=pitch-track]');
            return document.querySelector('[data-testid=home-metric-roll_percent] .tone-bad')?.innerText.includes('-52.96')
                && pitch.innerText.includes('103.00') && !pitch.querySelector('.tone-bad')
                && track.textContent.includes('103.00%') && !track.querySelector('i') && !track.classList.contains('tone-bad')
                && text.includes('横滚轴低于标定下限 52.96%') && !text.includes('俯仰轴');
        })()"""):
            raise AssertionError('103% 应保留原值且不报警，横滚 −52.96% 应单独报警')
        screenshot = await cdp.call('Page.captureScreenshot', format='png')
        (output / 'travel-warning-1280-test-fixture.png').write_bytes(base64.b64decode(screenshot['data']))
        await cdp.evaluate("document.querySelector('[data-home-tab=calibration]').click()")
        fixture_mode['monitor_case'] = 'travel_alarm_threshold'
        await asyncio.sleep(.45)
        if not await cdp.evaluate("""(() => {
            const warnings=[...document.querySelectorAll('[data-testid=home-calibration-panel] dd.tone-bad')];
            const text=document.querySelector('.notices')?.innerText || '';
            return ['-5.00','105.00'].every(value=>warnings.some(e=>e.textContent.includes(value)))
                && text.includes('横滚轴低于标定下限 5.00%') && text.includes('俯仰轴高于标定上限 5.00%')
                && document.querySelectorAll('.worm-track.tone-bad').length===2
                && !document.querySelector('.worm-track i')
                && document.querySelectorAll('.home-metric .tone-bad').length===2;
        })()"""):
            raise AssertionError('−5% 和 105% 必须在侧栏、底栏、监控页与提醒中同时报警')
        screenshot = await cdp.call('Page.captureScreenshot', format='png')
        (output / 'travel-threshold-1280.png').write_bytes(base64.b64decode(screenshot['data']))
        for mode in ('daylight', 'dark'):
            await switch_theme(mode)
            if not await cdp.evaluate("""(() => {
                const alarms=[...document.querySelectorAll('.notice-bar.notice-alarm')];
                const red=getComputedStyle(document.querySelector('.home-metric .tone-bad')).color;
                const [r,g,b]=red.match(/[0-9]+/g).map(Number);
                return r>g+75 && r>b+75 && alarms.length===2 && alarms.every(el=>
                    getComputedStyle(el).color===red &&
                    getComputedStyle(el.querySelector('.notice-link')).textDecorationLine.includes('underline'));
            })()"""):
                raise AssertionError('行程报警与读数未同步标红，或诊断入口缺少下划线 ' + mode)
            if mode == 'daylight':
                screenshot = await cdp.call('Page.captureScreenshot', format='png')
                (output / 'travel-threshold-1280-daylight.png').write_bytes(base64.b64decode(screenshot['data']))
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b=>b.textContent.trim()==='运行监控').click()")
        await asyncio.sleep(.25)
        if not await cdp.evaluate("""[...document.querySelectorAll('.worm-track .outside-text')].every(e =>
                e.offsetWidth>0 && e.scrollWidth<=e.clientWidth && e.innerText.includes('5.00%'))"""):
            raise AssertionError('运行监控的越界值被截断')
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b=>b.textContent.trim()==='主页').click()")
        fixture_mode['monitor_case'] = 'travel_feedback_lost'
        await asyncio.sleep(.45)
        if not await cdp.evaluate("""(() => {
            const text = document.querySelector('.notices')?.innerText || '';
            return text.includes('俯仰轴位置未知（驱动反馈过期）') && text.includes('横滚轴位置未知（参考未建立）')
                && !text.includes('5.00%') && !document.querySelector('.home-metric .tone-bad, .worm-track i');
        })()"""):
            raise AssertionError('报警中失去位置反馈时丢失提醒或还在使用旧值')
        screenshot = await cdp.call('Page.captureScreenshot', format='png')
        (output / 'travel-feedback-lost-1280.png').write_bytes(base64.b64decode(screenshot['data']))
        await daylight_shot('travel-feedback-lost-1280')
        await cdp.evaluate("document.querySelector('.notice-alarm .notice-link').click()")
        if not await cdp.evaluate("!!document.querySelector('.diagnostic-view')"):
            raise AssertionError('报警中的诊断链接未打开遥测诊断')
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b=>b.textContent.trim()==='主页').click()")
        fixture_mode['monitor_case'] = 'travel_below_threshold'
        await asyncio.sleep(.45)
        if await cdp.evaluate("""!!document.querySelector('.worm-track.tone-bad, .worm-track i, .home-metric .tone-bad')
                || /标定|位置未知/.test(document.querySelector('.notices')?.innerText || '')"""):
            raise AssertionError('两轴回到距端点 4.99% 时仍显示报警或端点指针')
        results.append({'travel_threshold_inclusive': True, 'no_clamped_pointers': True,
                        'alarm_feedback_loss_and_recovery': True})
        fixture_mode['monitor_case'] = 'readonly_running'
        await asyncio.sleep(.45)
        if not await cdp.evaluate("""(() => {
            const hint=document.querySelector('[data-testid=calibration-hint]')?.innerText || '';
            return hint.includes('只读模式无法取消') && hint.includes('断网不会停止')
              && hint.includes('退出后台') && hint.indexOf('URGC-Control.cmd') > hint.indexOf('退出后台')
              && !document.querySelector('[data-testid=cancel-anywhere],[data-testid=cancel-calibration]')
              && document.querySelector('[data-testid=calibration-live]')?.innerText.includes('校准中');
        })()"""):
            raise AssertionError('正在校准时只读模式缺少停止说明，或错误授予取消权限')
        screenshot = await cdp.call('Page.captureScreenshot', format='png')
        (output / 'calibration-readonly-running-1280.png').write_bytes(base64.b64decode(screenshot['data']))
        results.append({'readonly_running_guidance': True, 'both_axis_warnings_in_side_panel': True})
        await cdp.evaluate("document.querySelector('[data-home-tab=overview]').click()")
        for mode, expected in (('low_battery', '电池低压预警'), ('critical_battery', '电池严重低压'), ('battery_invalid', '电池采样无效')):
            fixture_mode['monitor_case'] = mode
            await asyncio.sleep(4.4 if mode == 'low_battery' else .4)
            notice = await cdp.evaluate("document.querySelector('[data-testid=station-notice]')?.textContent ?? ''")
            if expected not in notice:
                raise AssertionError({'battery_case': mode, 'notice': notice})
            if await cdp.evaluate("!!document.querySelector('.notice-bar.notice-alarm')") != (mode == 'critical_battery'):
                raise AssertionError('电池预警与严重低压未区分颜色 ' + mode)
            if mode == 'low_battery':
                await cdp.evaluate("document.querySelector('.notice-close').click()")
                await asyncio.sleep(.35)
                if await cdp.evaluate("!!document.querySelector('.notice-bar') || !document.querySelector('.notice-restore')"):
                    raise AssertionError('收起的同一条告警被重复推送')
                await cdp.evaluate("document.querySelector('.notice-restore').click()")
                await asyncio.sleep(.15)
                if not await cdp.evaluate("!!document.querySelector('.notice-bar') && document.querySelector('.home-view').clientWidth>0"):
                    raise AssertionError('查看告警时丢失现场画面')
        results.append({'relative_track_and_axes': True, 'sticky_hide_and_restore': True})
        fixture_mode['monitor_case'] = 'valid'
        await asyncio.sleep(.4)
        if not await cdp.evaluate("document.querySelector('[data-testid=battery-status]').textContent.includes('24.50 V') && !document.querySelector('[data-testid=station-notice]')"):
            raise AssertionError('电池恢复后未清除告警')
        await cdp.evaluate("document.querySelector('[data-home-tab=navigation]').click()")
        for mode, source, state, latitude in (
                ('valid', 'UGEKF', '当前定位', '22.3456789°'),
                ('gps_history', 'UGEKF', '历史定位', '22.3456789°'),
                ('legacy_gps', 'UGPS', '当前定位', '22.3000000°'),
                ('gps_no_fix', 'UGEKF', '无有效定位', '—')):
            fixture_mode['monitor_case'] = mode
            await asyncio.sleep(.4)
            actual = await cdp.evaluate("""(() => ({
                source: document.querySelector('[data-testid=navigation-status] small').textContent,
                state: document.querySelector('[data-testid=navigation-measurement]').textContent,
                latitude: document.querySelector('[data-testid=navigation-latitude]').textContent,
            }))()""")
            if actual != {'source': source, 'state': state, 'latitude': latitude}:
                raise AssertionError({'navigation_case': mode, 'actual': actual})
        await cdp.evaluate("document.querySelector('[data-home-tab=rdss]').click()")
        if not await cdp.evaluate("document.querySelector('[data-testid=rdss-result]').textContent === '模块确认' && document.querySelector('[data-testid=rdss-cached-lat]').textContent === '22.3456789°'"):
            raise AssertionError('北斗缓存位置或模块回执未正确显示')
        fixture_mode['monitor_case'] = 'valid'
        await cdp.evaluate("document.querySelector('[data-home-tab=overview]').click()")
        results.append({'battery_navigation_rdss_recovery': True})

        # 核心在线、设备监听状态与估计器就绪分别判断。
        store.set_link(LinkStatus.STOPPED)
        await asyncio.sleep(.4)
        listener_stopped = await cdp.evaluate("""(() => ({
            coreLive: document.querySelector('[data-testid=workbench]').dataset.coreLive,
            device: document.querySelector('[data-testid=device-status]').dataset.status,
            notice: !!document.querySelector('[data-testid=station-notice]'),
        }))()""")
        if listener_stopped != {'coreLive': 'true', 'device': 'stopped', 'notice': False}:
            raise AssertionError({'listener_stopped': listener_stopped})
        await assert_estimator_ready(False)
        store.set_link(LinkStatus.CONNECTED, peer='LOCAL TEST FIXTURE', session_id='browser-verification-only')
        fixture_mode['case'] = 'not_ready'
        await asyncio.sleep(.4)
        if not store.read()[1]['state']['overall_fresh']:
            raise AssertionError('未就绪夹具没有保持三主题新鲜')
        await assert_estimator_ready(False)
        fixture_mode['case'] = 'ekf_only'
        await asyncio.sleep(.2)
        store.clear_session_telemetry()
        await asyncio.sleep(.4)
        if set(store.read()[1]['telemetry']) != {'ugekf'}:
            raise AssertionError('单估计主题夹具仍含其他遥测')
        await assert_estimator_ready(True)
        results.append({'listener_stopped_without_warning': True, 'fresh_topics_without_estimator_ready': True,
                        'estimator_ready_without_other_topics': True})
        fixture_mode['case'] = 'valid'
        await asyncio.sleep(.4)

        async def select_gamepad(index):
            await cdp.evaluate("document.querySelector('[data-testid=gamepad-slot-" + str(index) + "]').click()")
            await asyncio.sleep(.15)

        async def read_intent():
            return await cdp.evaluate("""(() => {
                const result = {};
                for (const key of ['left_percent', 'right_percent', 'pitch_rpm', 'roll_rpm', 'rudder_rate_deg_s']) {
                    const e = document.querySelector('[data-testid=gamepad-intent-' + key + ']');
                    result[key] = e && e.dataset.value !== '' ? Number(e.dataset.value) : null;
                }
                return result;
            })()""")

        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '手柄输入').click()")
        await asyncio.sleep(.1)
        await select_gamepad(0)
        pressed = await read_intent()
        if pressed != dict(left_percent=100, right_percent=100, pitch_rpm=-100, roll_rpm=300, rudder_rate_deg_s=30):
            raise AssertionError({'pressed_mapping': pressed})
        fixture_mode['gamepad'] = 'released'
        await asyncio.sleep(.4)
        released = await read_intent()
        if released != dict.fromkeys(pressed, 0):
            raise AssertionError({'released_mapping': released})
        fixture_mode['gamepad'] = 'pressed'
        await asyncio.sleep(.3)
        await select_gamepad(1)
        if await read_intent() != released:
            raise AssertionError('选择中立槽位后仍显示其他槽位运动意图')
        if await cdp.evaluate("!!document.querySelector('[data-testid=gamepad-slot-3]') || document.querySelector('.gamepad-slots').innerText.includes('手柄 0')"):
            raise AssertionError('仍显示不存在的手柄或内部编号')
        fixture_mode['gamepad'] = 'only_first'
        await asyncio.sleep(.4)
        if not await cdp.evaluate("!!document.querySelector('[data-testid=preview-connected]') && !document.querySelector('.gamepad-slots')"):
            raise AssertionError('仅剩一只其他手柄时未提供手动选择')
        if any(value is not None for value in (await read_intent()).values()):
            raise AssertionError('未连接槽位被显示成可用中立输入')
        # 切换页面不应偷偷选择另一只手柄。
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '主页').click()")
        await asyncio.sleep(.1)
        await cdp.evaluate("document.querySelector('[data-home-tab=overview]').click()")
        await asyncio.sleep(.1)
        if not await cdp.evaluate("document.querySelector('[data-testid=home-gamepad-summary]').innerText.includes('未选择预览手柄')"):
            raise AssertionError('有手柄可用时把过期预览误报成设备未连接')
        await cdp.evaluate("document.querySelector('[data-testid=home-gamepad-link]').click()")
        await asyncio.sleep(.1)
        if any(value is not None for value in (await read_intent()).values()):
            raise AssertionError('切换页面意外自动选择了已连接槽位')
        await cdp.evaluate("document.querySelector('[data-testid=preview-connected]').click()")
        await asyncio.sleep(.15)
        if await read_intent() != pressed:
            raise AssertionError('无法显式切回唯一已连接手柄')
        fixture_mode['gamepad'] = 'pressed'
        store.set_link(LinkStatus.DISCONNECTED, peer='LOCAL TEST FIXTURE')
        await asyncio.sleep(.4)
        if await read_intent() != pressed:
            raise AssertionError('板端断开错误阻断了本机手柄预览')
        store.set_link(LinkStatus.CONNECTED, peer='LOCAL TEST FIXTURE', session_id='browser-verification-only')
        fixture_mode['gamepad'] = 'stale'
        await asyncio.sleep(.5)
        if any(value is not None for value in (await read_intent()).values()):
            raise AssertionError('遥测持续更新时，陈旧手柄输入仍作为可用意图')
        await assert_estimator_ready(True)
        if not store.read()[1]['state']['overall_fresh']:
            raise AssertionError('手柄陈旧测试没有保持遥测新鲜，不能证明独立年龄判断')
        results.append({'gamepad_pressed': pressed, 'gamepad_released': released,
                        'slot_selection_persists': True, 'preview_without_board': True,
                        'stale_gamepad_with_live_telemetry_unavailable': True})
        fixture_mode['gamepad'] = 'pressed'
        await asyncio.sleep(.3)
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim().endsWith('运行监控')).click()")
        for case in ('missing_validity', 'non_finite', 'invalid_attitude', 'stopped_stream'):
            fixture_mode['case'] = case
            await asyncio.sleep(1.1)
            if case in ('missing_validity', 'stopped_stream'):
                await assert_estimator_ready(False)
            metric = 'pitch_deg' if case == 'invalid_attitude' else 'depth'
            unavailable = await cdp.evaluate("!!document.querySelector('[data-testid=metric-" + metric + "] .data-value.unavailable')")
            if not unavailable:
                raise AssertionError("故障数据仍作为正常深度显示: " + case)
            await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '主页').click()")
            await asyncio.sleep(0.1)
            if not await cdp.evaluate("!!document.querySelector('[data-testid=home-metric-" + metric + "] .data-value.unavailable')"):
                raise AssertionError('主页故障数值仍然正常显示: ' + case)
            if case != 'non_finite' and await cdp.evaluate("document.querySelector('[data-testid=home-attitude]').dataset.valid !== 'false'"):
                raise AssertionError('主页无效姿态仍驱动仪表: ' + case)
            results.append({'case': case, 'monitor_and_home_unavailable': unavailable})
            fixture_mode['case'] = 'valid'
            await asyncio.sleep(0.5)
            if await cdp.evaluate("!!document.querySelector('[data-testid=metric-depth] .data-value.unavailable')"):
                raise AssertionError("测试遥测恢复后深度未恢复")
        # 校准遥测缺失/无效时不显示假位置，pitch 反馈过期不影响有效 roll 估算。
        for case, expected_available in (('valid', True), ('legacy_wrm', False),
                ('invalid_roll', False), ('missing_roll_validity', False), ('pitch_stale', True)):
            fixture_mode['case'] = case
            await asyncio.sleep(.4)
            await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '主页').click()")
            await asyncio.sleep(.1)
            available = await cdp.evaluate("!document.querySelector('[data-testid=home-metric-roll_percent] .data-value.unavailable')")
            if available != expected_available:
                raise AssertionError({'roll_home_case': case, 'available': available})
            await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '运行监控').click()")
            await asyncio.sleep(.1)
            pointer = await cdp.evaluate("!!document.querySelector('[data-testid=roll-track] i')")
            if pointer != expected_available:
                raise AssertionError({'roll_track_case': case, 'pointer': pointer})
            results.append({'roll_case': case, 'available': available, 'pointer': pointer})
        # 无效 PID 计算结果与未校准行程只撤销展示，原始主题数据仍供诊断。
        for case, metric, topic, raw_value, expected_available in (
                ('valid', 'displacement_mm', 'ugctl', 90, True),
                ('pid_off', 'displacement_mm', 'ugctl', 90, False),
                ('pid_disarmed', 'displacement_mm', 'ugctl', 90, False),
                ('pid_output_invalid', 'displacement_mm', 'ugctl', 90, False),
                ('pid_fault', 'displacement_mm', 'ugctl', 90, False),
                ('wrm_observed_range', 'stroke_percent', 'ugwrm', 37.5, False),
                ('valid', 'stroke_percent', 'ugwrm', 0, True)):
            fixture_mode['case'] = case
            await asyncio.sleep(.4)
            await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b => b.textContent.trim() === '主页').click()")
            await asyncio.sleep(.1)
            available = await cdp.evaluate("!document.querySelector('[data-testid=home-metric-" + metric + "] .data-value.unavailable')")
            if available != expected_available:
                raise AssertionError({'quality_case': case, 'metric': metric, 'available': available})
            independent_values_available = await cdp.evaluate("""['roll_percent', 'depth'].every(key =>
                !document.querySelector('[data-testid=home-metric-' + key + '] .data-value.unavailable'))""")
            if not independent_values_available:
                raise AssertionError('PID 或俯仰轴质量错误影响了横滚轴/估计深度: ' + case)
            await assert_estimator_ready(True)
            if store.read()[1]['telemetry'][topic]['data'].get(metric) != raw_value:
                raise AssertionError('展示门控修改了原始遥测: ' + case)
            await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b => b.textContent.trim() === '遥测诊断').click()")
            await asyncio.sleep(.1)
            await cdp.evaluate("document.querySelector('[data-topic=" + topic + "]').click()")
            await cdp.evaluate("document.querySelector('[data-testid=diagnostic-raw-toggle]').click()")
            await asyncio.sleep(.1)
            raw = await cdp.evaluate("JSON.parse(document.querySelector('[data-testid=diagnostic-raw]').textContent)")
            if raw.get('topic') != topic or (raw.get('sample') or {}).get('data', {}).get(metric) != raw_value:
                raise AssertionError({'quality_case_raw_lost': case, 'raw': raw})
            results.append({'quality_case': case, 'metric': metric, 'available': available,
                            'raw_value_preserved': True, 'roll_and_estimate_independent': True})
        fixture_mode['case'] = 'valid'
        await asyncio.sleep(.4)
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '主页').click()")
        await asyncio.sleep(.1)
        server.should_exit = True
        for _ in range(60):
            live = await cdp.evaluate("document.querySelector('[data-testid=workbench]').dataset.coreLive")
            if live == "false":
                break
            await asyncio.sleep(0.1)
        else:
            raise AssertionError("后端关闭后工作台未撤销在线标识")
        results.append({"backend_closed_core_live": live})
        await asyncio.sleep(0.3)
        if not await cdp.evaluate("!!document.querySelector('[data-testid=metric-depth] .data-value.unavailable')"):
            raise AssertionError("核心断开后仍将深度显示为正常值")
        if not await cdp.evaluate("document.querySelector('[data-testid=home-attitude]').dataset.valid === 'false' && !document.querySelector('[data-testid=home-heading-pointer]')"):
            raise AssertionError('断开后主页仍显示有效姿态或航向指针')
        screenshot = await cdp.call("Page.captureScreenshot", format="png")
        (output / "home-disconnected-test-fixture.png").write_bytes(base64.b64decode(screenshot["data"]))
        await cdp.evaluate("[...document.querySelectorAll('nav button')].find(b => b.textContent.trim() === '手柄输入').click()")
        await asyncio.sleep(.1)
        if any(value is not None for value in (await read_intent()).values()):
            raise AssertionError('核心断开后仍保留可用手柄意图')
        results.append({'core_closed_gamepad_unavailable': True})
        if any(method not in ('GET', 'HEAD') for method in cdp.http_methods):
            raise AssertionError({'unexpected_write_request': cdp.http_methods})
        results.append({'only_read_requests': True, 'request_count': len(cdp.http_methods)})
        print(json.dumps(results, ensure_ascii=False, indent=2))
        try:
            await cdp.call("Browser.close")
        except websockets.exceptions.ConnectionClosed:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--edge", default=r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
    parser.add_argument("--output", type=Path, default=STATION_DIR.parent / ".buildtmp" / "urgc-workbench-check")
    parser.add_argument('--vehicle-only', action='store_true', help='只验证双艇识别、回显与切换')
    args = parser.parse_args()
    if not Path(args.edge).is_file():
        parser.error("未找到 Edge，请用 --edge 指定路径")
    args.output.mkdir(parents=True, exist_ok=True)
    fixture_mode = {'case': 'valid', 'gamepad': 'pressed', 'vehicle_only': args.vehicle_only}

    class LocalFixtureStore(StateStore):
        def read(self):
            generation, snapshot = super().read()
            vehicle_fixture(fixture_mode.get('vehicle'), snapshot)
            return generation, snapshot

    store = LocalFixtureStore()
    store.set_link(LinkStatus.CONNECTED, peer="LOCAL TEST FIXTURE", session_id="browser-verification-only")
    stopped = threading.Event()


    def publish_fixture():
        started = time.monotonic()
        while not stopped.wait(0.1):
            case = fixture_mode['case']
            if case == 'stopped_stream':
                continue
            seconds = time.monotonic() - started
            ekf = dict.fromkeys(EKF_FIELDS, 0)
            ekf.update(t_ms=int(seconds * 1000), fl=3, status=4, depth=2 + math.sin(seconds) * 0.1, roll_deg=12, pitch_deg=-5, yaw_deg=90)
            ekf.update(gps_flags=167, gps_state=2, gps_lat_e7=223456789, gps_lon_e7=1141234567,
                       gps_n=12.34, gps_e=-5.67, pN=11.8, pE=-5.2, gps_origin_id=3,
                       gps_rx_age_ms=100, gps_fuse_age_ms=150)
            ctl = dict.fromkeys(UGCTL_FIELDS, 0)
            ctl.update(schema=2, t_ms=ekf["t_ms"], target_depth=2, depth=ekf["depth"], depth_error=2-ekf["depth"],
                       mode=2, armed=1, output_valid=1, fault=0,
                       pitch_sp_deg=-5, pitch_deg=-5, displacement_mm=90, target_displacement_mm=90)
            wrm = dict.fromkeys(UGWRM_FIELDS, 0)
            wrm.update(schema=3, t_ms=ekf["t_ms"], span_valid=1, data_fresh=1, stroke_percent=0, mm_from_front=0, ref_kind=2, home_state=3,
                       roll_pulse=500, roll_pulse_min=0, roll_pulse_max=1000, roll_span_pulses=1000, roll_percent=50,
                       roll_valid=1, roll_home_state=6, calib_state=2, calib_hold=1)
            bat = dict(schema=1, seq=1, t_ms=ekf['t_ms'], valid=1, state=1, filtered_mv=24500,
                       battery_mv=24500, adc_raw=18000, sample_age_ms=20, error_count=0)
            rds = dict(schema=2, seq=1, t_ms=ekf['t_ms'], signal_good=1, ready_to_send=1, pending=0,
                       waiting_ack=0, last_result=3, tx_mode=1, has_cached_fix=1,
                       local_latitude_deg_e7=223456789, local_longitude_deg_e7=1141234567,
                       target_valid=0, attempt_count=5, send_ok_count=2)
            gps = dict(schema=2, seq=1, t_ms=ekf['t_ms'], flags=167, state=2, lat_e7=223000000,
                       lon_e7=1141000000, meas_n_mm=12000, meas_e_mm=9000, est_n_mm=11000,
                       est_e_mm=8500, origin_id=1, rx_age_ms=80, fuse_age_ms=100)
            io = dict(schema=1, seq=1, t_ms=ekf['t_ms'], uart_drop=0, max_gnss_wait_ms=25)
            monitor_case = fixture_mode.get('monitor_case', 'valid')
            if monitor_case == 'track':
                t = min(1, (time.monotonic() - fixture_mode.setdefault('path_start', time.monotonic()))/2.4)
                ekf.update(gps_origin_id=4, pN=21*t, pE=10*math.sin(2*math.pi*t)*math.sin(math.pi*t)+8*t)
            elif monitor_case == 'travel_outside':
                wrm.update(roll_percent=-52.96, stroke_percent=103)
            elif monitor_case == 'travel_alarm_threshold':
                wrm.update(roll_percent=-5, stroke_percent=105)
            elif monitor_case == 'travel_feedback_lost':
                wrm.update(roll_percent=-5, stroke_percent=105, data_fresh=0, roll_valid=0)
            elif monitor_case == 'travel_below_threshold':
                wrm.update(roll_percent=-4.99, stroke_percent=104.99)
            elif monitor_case == 'readonly_running':
                ctl.update(mode=0, armed=0, output_valid=0)
                wrm.update(calib_state=1, calib_hold=1, home_state=1, roll_home_state=1, roll_valid=0)
            elif monitor_case == 'low_battery':
                bat.update(state=2, filtered_mv=21900)
            elif monitor_case == 'critical_battery':
                bat.update(state=3, filtered_mv=20900)
            elif monitor_case == 'battery_invalid':
                bat.update(state=4, valid=0)
            elif monitor_case == 'gps_history':
                ekf.update(gps_flags=163, gps_state=3, gps_rx_age_ms=6000, gps_fuse_age_ms=6000)
            elif monitor_case == 'legacy_gps':
                ekf['gps_flags'] = None
            elif monitor_case == 'gps_no_fix':
                ekf.update(gps_flags=0, gps_state=0)
            if case == 'missing_validity':
                ekf.pop('fl')
            elif case == 'not_ready':
                ekf['fl'] = 1
            elif case == 'non_finite':
                ekf['depth'] = float('nan')
            elif case == 'invalid_attitude':
                ekf['pitch_deg'] = float('nan')
            elif case == 'legacy_wrm':
                wrm = {name: wrm[name] for name in UGWRM_FIELDS_V2}
                wrm['schema'] = 2
            elif case == 'invalid_roll':
                wrm['roll_valid'] = 0
            elif case == 'missing_roll_validity':
                wrm.pop('roll_valid')
            elif case == 'pitch_stale':
                wrm['data_fresh'] = 0
            elif case == 'pid_off':
                ctl['mode'] = 0
            elif case == 'pid_disarmed':
                ctl['armed'] = 0
            elif case == 'pid_output_invalid':
                ctl['output_valid'] = 0
            elif case == 'pid_fault':
                ctl['fault'] = 1
            elif case == 'wrm_observed_range':
                wrm.update(ref_kind=1, stroke_percent=37.5, mm_from_front=22.05)
            for topic, data in (("ugekf", ekf), ("ugctl", ctl), ("ugwrm", wrm),
                                ('ugbat', bat), ('ugrds', rds), ('ugps', gps), ('ugio', io)):
                if case == 'ekf_only' and topic != 'ugekf':
                    continue
                store.publish_telemetry(topic, data, session_id="browser-verification-only",
                                       stale_after_ms={'ugbat': 3000, 'ugrds': 2000, 'ugps': 3000, 'ugio': 2000}.get(topic, 500))

    publisher = threading.Thread(target=publish_fixture, daemon=True)
    publisher.start()
    port = free_port()
    preview = GamepadPreview(service_factory=lambda config: LocalFixtureGamepad(config, fixture_mode))
    history_directory = tempfile.TemporaryDirectory(prefix="urgc-history-fixture-")
    app = create_app(store, link_manager=LocalFixtureLink(), device_link_enabled=False, gamepad_preview=preview,
                     session_catalog=history_fixture(history_directory.name), control_enabled=False)
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error", timeout_graceful_shutdown=1))
    server_thread = threading.Thread(target=server.run, daemon=True)
    server_thread.start()
    browser = None
    with temporary_browser_profile() as profile:
        try:
            deadline = time.monotonic() + 10
            while not server.started and time.monotonic() < deadline:
                time.sleep(0.1)
            if not server.started:
                raise RuntimeError("本地测试 HTTP 服务未启动")
            debug_port = free_port()
            browser = subprocess.Popen(
                [args.edge, "--headless=new", "--disable-gpu", "--disable-breakpad", "--disable-crash-reporter", "--no-first-run", "--no-default-browser-check",
                 "--remote-debugging-port=" + str(debug_port), "--user-data-dir=" + profile, "about:blank"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            deadline = time.monotonic() + 15
            cdp_url = None
            while time.monotonic() < deadline:
                try:
                    with urllib.request.urlopen("http://127.0.0.1:%d/json/list" % debug_port, timeout=1) as response:
                        pages = json.load(response)
                    cdp_url = next(page["webSocketDebuggerUrl"] for page in pages if page["type"] == "page")
                    break
                except (OSError, StopIteration):
                    time.sleep(0.1)
            if cdp_url is None:
                raise RuntimeError("无头浏览器调试服务未启动")
            asyncio.run(inspect_page(cdp_url, "http://127.0.0.1:%d" % port, args.output, server, fixture_mode, store))
        finally:
            stopped.set()
            server.should_exit = True
            server_thread.join(5)
            if browser is not None:
                try:
                    browser.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    browser.terminate()
                    browser.wait(timeout=5)
            history_directory.cleanup()


if __name__ == "__main__":
    main()
