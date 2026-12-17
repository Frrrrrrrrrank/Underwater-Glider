#!/usr/bin/env python3
"""真实浏览器操作 URGC 控制页面；发送端只记录内存包，不连接机器人。"""

import argparse
import asyncio
import base64
from copy import deepcopy
import json
from pathlib import Path
import subprocess
import threading
import time
import urllib.request

from verify_groundstation_workbench import (
    DevTools, STATION_DIR, free_port, temporary_browser_profile,
    uvicorn, websockets,
)
from gamepad_control import GamepadSnapshot
from groundstation.app import create_app
from groundstation.gamepad_preview import GamepadPreview
from groundstation.models import LinkStatus
from groundstation.session_catalog import SessionCatalog
from groundstation.session_recorder import disabled_recording_snapshot
from groundstation.state_store import StateStore


SESSION = "browser-control-fixture"


class MemoryLink:
    """唯一发送端替身：完整经过控制服务，仅把包保存在内存。"""
    def __init__(self):
        self.lock = threading.Lock()
        self.commands = []
        self.events = []
        self.calibrations = []

    def start(self):
        pass

    def stop(self):
        pass

    def recording_snapshot(self):
        return disabled_recording_snapshot()

    def prepare_manual(self, session):
        return session == SESSION

    def record_control(self, session, event):
        with self.lock:
            self.events.append(deepcopy(event))

    def send_manual_packet(self, session, packet, *, latched=False, context=None, guard=None):
        success = session == SESSION and (guard is None or guard())
        result = {"success": success, "packet": deepcopy(packet), "error": None if success else "fixture guard",
                  "session_id": session, "context": deepcopy(context),
                  "host_iso": "fixture", "send_start_ns": time.monotonic_ns(), "send_end_ns": time.monotonic_ns()}
        with self.lock:
            self.commands.append({**result, "latched": latched, "context": deepcopy(context)})
        return result

    def rows(self):
        with self.lock:
            return deepcopy(self.commands)

    def send_worm_calibration(self, session_id, action, request_id, *, guard):
        if session_id != SESSION or not guard():
            return {'success': False, 'error': '夹具拒绝发送'}
        with self.lock:
            self.calibrations.append((action, request_id))
        return {'success': True, 'session_id': session_id, 'action': action, 'request_id': request_id}


class SyntheticGamepad:
    def __init__(self, config, values):
        self.config, self.values, self.running = config, values, False

    def start(self):
        self.running = True

    def stop(self):
        self.running = False

    def is_alive(self):
        return self.running

    def snapshot(self, index):
        return GamepadSnapshot(index=index, sample_time=time.monotonic(),
                               connected=self.values.get("connected", True) and index in self.values.get("indices", (0,)),
                               forward=self.values.get("forward", 0),
                               button_x=self.values.get("button_x", False))


async def wait_for(predicate, label, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = predicate()
        if asyncio.iscoroutine(result):
            result = await result
        if result:
            return result
        await asyncio.sleep(.03)
    raise AssertionError(label)


async def verify(cdp_url, url, output, service, link, gamepad_values, server, server_thread):
    async with websockets.connect(cdp_url, max_size=20 * 1024 * 1024) as connection:
        cdp = DevTools(connection)
        await cdp.call("Page.enable")
        await cdp.call("Network.enable")
        await cdp.call("Emulation.setFocusEmulationEnabled", enabled=True)
        await cdp.call("Page.navigate", url=url)
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=workbench]')?.dataset.coreLive === 'true'"), "页面未连接核心")
        await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
        results = []

        async def acquire():
            await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=control-acquire]') && !document.querySelector('[data-testid=control-acquire]').disabled"), "接管按钮未就绪")
            await cdp.evaluate("document.querySelector('[data-testid=control-acquire]').click()")
            try:
                await wait_for(lambda: service.snapshot()["phase"] == "ACTIVE", "控制未进入ACTIVE")
            except AssertionError:
                ui = await cdp.evaluate("document.querySelector('[data-testid=manual-control]')?.innerText")
                raise AssertionError({"acquire_state": service.snapshot(), "ui": ui, "events": link.events[-5:]})
            await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=jog-forward]') && !document.querySelector('[data-testid=jog-forward]').disabled"), "点动未启用")

        async def point(key):
            return await cdp.evaluate("""(() => { const e = document.querySelector('[data-testid=jog-""" + key + """ ]'); const r=e.getBoundingClientRect(); return {x:r.x+r.width/2,y:r.y+r.height/2}; })()""")

        async def mouse_down(key):
            pos = await point(key)
            await cdp.call("Input.dispatchMouseEvent", type="mousePressed", button="left", buttons=1, clickCount=1, **pos)

        async def mouse_up():
            # 指针离开按钮后仍由 pointer capture 交付松开事件。
            await cdp.call("Input.dispatchMouseEvent", type="mouseReleased", button="left", buttons=0, clickCount=1, x=600, y=100)

        async def click_theme(expected):
            # 隔离浏览器内让指针移出遥控区并转移焦点。element.click() 无法覆盖这条路径。
            pos = await cdp.evaluate("""(() => {
                const r = document.querySelector('[data-testid=theme-toggle]').getBoundingClientRect();
                return {x:r.left+r.width/2, y:r.top+r.height/2};
            })()""")
            await cdp.call('Input.dispatchMouseEvent', type='mouseMoved', **pos)
            await cdp.call('Input.dispatchMouseEvent', type='mousePressed', button='left', buttons=1, clickCount=1, **pos)
            await cdp.call('Input.dispatchMouseEvent', type='mouseReleased', button='left', buttons=0, clickCount=1, **pos)
            await asyncio.sleep(.25)
            if (await cdp.evaluate('document.documentElement.dataset.theme') != expected
                    or not await cdp.evaluate("document.activeElement?.dataset.testid==='theme-toggle' && document.hasFocus()")):
                raise AssertionError('主题按钮未获得焦点或切换失败 ' + expected)

        async def press_escape():
            for kind in ('keyDown', 'keyUp'):
                await cdp.call('Input.dispatchKeyEvent', type=kind, key='Escape', code='Escape', windowsVirtualKeyCode=27)

        async def drag_view(origin, target, *, cancel=None):
            """按住后越过分界线，先查圆片跟手且主画面未变，再松手或撤销。"""
            a, b = await cdp.view_point(origin), await cdp.view_point(target)
            await cdp.call('Input.dispatchMouseEvent', type='mousePressed', button='left', buttons=1, clickCount=1, **a)
            for fraction in (.5, .8):
                x = a['x'] + (b['x'] - a['x']) * fraction
                await cdp.call('Input.dispatchMouseEvent', type='mouseMoved', button='left', buttons=1, x=x, y=a['y'])
                position = await cdp.expect_view(origin, preview=True)
                expected = 25 + 50 * fraction if origin == 'video' else 75 - 50 * fraction
                if abs(position - expected) > 2:
                    raise AssertionError({'thumb': position, 'expected': expected})
                if cancel == 'blur' and fraction == .5:
                    await cdp.expect_view(origin, preview=True, focus_ring=False)
                    shot = await cdp.call('Page.captureScreenshot', format='png')
                    (output / 'view-drag-midpoint.png').write_bytes(base64.b64decode(shot['data']))
            if cancel == 'return':
                b = a
                await cdp.call('Input.dispatchMouseEvent', type='mouseMoved', button='left', buttons=1, **b)
            elif cancel == 'midpoint':
                b = {'x': (a['x'] + b['x']) / 2, 'y': a['y']}
            elif cancel == 'blur':
                await cdp.evaluate("window.dispatchEvent(new Event('blur'))")
                await cdp.expect_view(origin)
            elif cancel == 'navigate':
                await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.innerText.trim()==='运行监控').click()")
                if await cdp.evaluate("!!document.querySelector('.view-switch')"):
                    raise AssertionError('切离主页后选择器仍占用指针')
            elif cancel == 'escape':
                await press_escape()
                await cdp.expect_view(origin)
            await cdp.call('Input.dispatchMouseEvent', type='mouseReleased', button='left', buttons=0, clickCount=1, **b)
            if cancel == 'navigate':
                await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.innerText.trim()==='主页').click()")
            await asyncio.sleep(.2)  # 等松手后的兼容 click 和收尾动画都结束
            await cdp.expect_view(origin if cancel else target)

        async def check_header(action):
            bounds = await cdp.evaluate("""(() => {
                const bar = document.querySelector('.topbar');
                const remote = bar.querySelector('.remote').getBoundingClientRect();
                const button = document.querySelector('[data-testid=""" + action + """]');
                const r = button.getBoundingClientRect();
                return {width:innerWidth, fits:bar.scrollWidth<=bar.clientWidth && remote.right<=innerWidth
                    && r.width>0 && r.height>0 && r.left>=0 && r.right<=innerWidth && r.bottom<=innerHeight
                    && button.contains(document.elementFromPoint(r.x+r.width/2,r.y+r.height/2))};
            })()""")
            if not bounds['fits']:
                raise AssertionError({action: bounds})

        def last_packet():
            rows = link.rows()
            return rows[-1]["packet"] if rows else {}

        def moving():
            return any(last_packet().get(key, 0) for key in ("thrustmotor1se_speed_rpm", "thrustmotor2se_speed_rpm", "pitchmotor_enable", "rollmotor_enable"))

        async def stopped(label):
            await wait_for(lambda: not moving(), label)

        async def finished(label):
            await wait_for(lambda: service.snapshot()["phase"] == "FINISHED" and not service.snapshot()["occupied"], label)
            rows = link.rows()
            if len(rows) < 2 or [row["packet"]["eth_control_flag"] for row in rows[-2:]] != [1, 0] or not all(row["latched"] for row in rows[-2:]):
                raise AssertionError({"missing_neutral_release": rows[-2:]})
            await stopped(label)

        async def active_layout(name):
            for width, height in ((960, 600), (1920, 1080), (1366, 768), (1280, 720)):
                await cdp.call('Emulation.setDeviceMetricsOverride', width=width, height=height, deviceScaleFactor=1, mobile=False)
                await asyncio.sleep(.18)
                await check_header('control-exit')
                await cdp.view_point('video')
                await cdp.view_point('map')
                layout = await cdp.evaluate("""(() => {
                    const rect = sel => document.querySelector(sel).getBoundingClientRect();
                    const panel=rect('.manual-control'), exit=rect('.exit-control');
                    const strip=rect('.home-telemetry'), right=rect('.operation-panel');
                    const handle=document.querySelector('.handle');
                    return {inside:panel.left>=0 && panel.right<=innerWidth && panel.bottom<=strip.top &&
                                panel.bottom<=right.top+1 && strip.bottom<=innerHeight+1,
                            exit: document.elementFromPoint(exit.x+5,exit.y+5)?.closest('.exit-control')!=null,
                            text:handle.scrollWidth<=handle.clientWidth+1, handleWidth:handle.clientWidth,
                            textWidth:handle.scrollWidth};
                })()""")
                if not layout['inside'] or not layout['exit'] or not layout['text']:
                    raise AssertionError({name:layout, 'width': width})
                shot = await cdp.call('Page.captureScreenshot', format='png')
                (output / ('%s-%d.png' % (name, width))).write_bytes(base64.b64decode(shot['data']))
            results.append({name: '960/1280/1366/1920'})

        for width, height in ((1280, 720), (1366, 768), (1920, 1080)):
            await cdp.call("Emulation.setDeviceMetricsOverride", width=width, height=height, deviceScaleFactor=1, mobile=False)
            await asyncio.sleep(.2)
            bounds = await cdp.evaluate("""(() => { const d=document.documentElement, panel=document.querySelector('[data-testid=manual-control]');
                const strip=document.querySelector('.home-telemetry'), side=document.querySelector('.operation-panel');
                const r=panel.getBoundingClientRect(); return {width:d.scrollWidth,height:d.scrollHeight,right:r.right,bottom:r.bottom,
                  areaBottom:Math.min(strip.getBoundingClientRect().top, side.getBoundingClientRect().top)}; })()""")
            if bounds["width"] > width + 1 or bounds["height"] > height + 1 or bounds["right"] > width + 1 or bounds["bottom"] > bounds["areaBottom"] + 1:
                raise AssertionError({"control_layout": bounds, "width": width, "height": height})
            shot = await cdp.call("Page.captureScreenshot", format="png")
            (output / ("control-%dx%d-fixture.png" % (width, height))).write_bytes(base64.b64decode(shot["data"]))
            results.append({"layout": [width, height], "fits": True})

        await drag_view('video', 'map', cancel='blur')
        await drag_view('video', 'map', cancel='navigate')
        await drag_view('video', 'map', cancel='midpoint')
        await cdp.expect_view('video', focus_ring=False)
        # 触屏轻点未选中图标走原生单选切换，点当前选项不应改变画面。
        for mode in ('map', 'map', 'video'):
            p = await cdp.view_point(mode)
            await cdp.call('Input.dispatchTouchEvent', type='touchStart', touchPoints=[{**p, 'id': 4}])
            await cdp.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
            await asyncio.sleep(.2)
            await cdp.expect_view(mode)
        results.append({'view_drag_interrupted_without_switch': True})
        # 控件缩到一半后，两图标中心相距 18 px。短拖 10 px 已越过中点，
        # 但浏览器可能仍对起点补发一次轻点。紧接着的主动点选也必须生效。
        await cdp.evaluate("document.querySelector('.view-switch').style.zoom = '0.5'")
        a, b = await cdp.view_point('video'), await cdp.view_point('map')
        for kind, x in [('touchStart', a['x']), ('touchMove', a['x'] + .55 * (b['x'] - a['x']))]:
            await cdp.call('Input.dispatchTouchEvent', type=kind, touchPoints=[{'x': x, 'y': a['y'], 'id': 5}])
        await cdp.expect_view('video', preview=True)
        await cdp.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
        await asyncio.sleep(.12)
        await cdp.expect_view('map')
        await cdp.call('Input.dispatchTouchEvent', type='touchStart', touchPoints=[{**a, 'id': 6}])
        await cdp.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
        await cdp.expect_view('video')
        await cdp.evaluate("document.querySelector('.view-switch').style.removeProperty('zoom')")
        results.append({'short_touch_drag_and_next_tap': True})
        if link.rows():
            raise AssertionError("打开遥控页在接管前发送了命令")
        await acquire()
        await active_layout('active-jog')
        await click_theme('daylight')
        await mouse_down("forward")
        await wait_for(lambda: last_packet().get("thrustmotor1se_speed_rpm") == 20, "推进未按20%限幅")
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=jog-forward].held')"), '点动按下状态不可见')
        shot = await cdp.call("Page.captureScreenshot", format="png")
        (output / "jog-held-daylight-1280.png").write_bytes(base64.b64decode(shot['data']))
        await mouse_up()
        await stopped("松开推进未停止")
        await click_theme('dark')
        results.append({"hold_release": True, "default_limit": 20})

        # 短按和触摸取消直接走浏览器 Pointer 事件链。
        await mouse_down("pitch-front")
        await mouse_up()
        await asyncio.sleep(.25)
        await stopped("短按后残留俯仰轴输入")
        pos = await point("roll-positive")
        await cdp.call("Input.dispatchTouchEvent", type="touchStart", touchPoints=[{**pos, "id": 1, "radiusX": 1, "radiusY": 1}])
        await wait_for(lambda: last_packet().get("rollmotor_enable") == 1, "触摸按住未输出横滚")
        await cdp.call("Input.dispatchTouchEvent", type="touchCancel", touchPoints=[])
        await stopped("触摸取消未停止")
        results.append({"short_press_and_pointercancel": True})

        await mouse_down("forward")
        await wait_for(moving, "失焦测试未启动")
        await cdp.evaluate("window.dispatchEvent(new Event('blur'))")
        await finished("失焦未退出")
        await mouse_up()
        await acquire()
        if moving():
            raise AssertionError("再次接管自动恢复旧运动")
        await mouse_down("forward")
        await wait_for(moving, "再次接管后旧指针阻止输入")
        await mouse_up()
        await stopped("重新接管后松开未停止")
        results.append({"blur_reacquire_no_resume": True})

        await cdp.evaluate("Object.defineProperty(document, 'hidden', {configurable:true, value:true}); document.dispatchEvent(new Event('visibilitychange'))")
        await finished("隐藏页未退出")
        await cdp.evaluate("delete document.hidden")
        await acquire()
        await mouse_down("forward")
        await wait_for(moving, "页签切换前未推进")
        browser_id = service.snapshot()['control_id']
        await cdp.evaluate("document.querySelector('[data-home-tab=navigation]').click()")
        await stopped("网页按住时切换页签未停止")
        await mouse_up()
        # 触摸按住点动时，鼠标拖动到另一种画面才应结束点动。中途拖回不切换。
        touch = await point("forward")
        await cdp.call('Input.dispatchTouchEvent', type='touchStart', touchPoints=[{**touch, 'id': 2}])
        await wait_for(moving, "切换主画面前未推进")
        await drag_view('video', 'map', cancel='return')
        if not moving():
            raise AssertionError("拖回原处误结束网页点动")
        await drag_view('video', 'map')
        await cdp.expect_view('map', focus_ring=False)
        await stopped("网页按住时切换主画面未停止")
        await cdp.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
        await drag_view('map', 'video')
        results.append({'view_commit_ends_jog_without_releasing': True})
        await mouse_down("forward")
        await wait_for(moving, "工作台切换前未推进")
        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='运行监控').click()")
        await stopped("网页按住时切换工作台未停止")
        await mouse_up()
        if service.snapshot()["control_id"] != browser_id or not service.snapshot()["occupied"]:
            raise AssertionError("网页切页应停止点动并保留会话")
        await cdp.evaluate("document.querySelector('[data-testid=control-exit]').click()")
        await finished("显式退出失效")
        results.append({"hidden_exits_and_navigation_ends_jog": True})

        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='主页').click()")
        await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
        await acquire()
        await mouse_down("forward")
        await wait_for(moving, "租约测试未启动")
        # 阻塞浏览器主线程，核心仍须按自己的单调时钟退出。
        await cdp.evaluate("(() => {const end=performance.now()+900; while(performance.now()<end) {} return true;})()")
        await finished("页面停顿后操作者租约未退出")
        await mouse_up()
        results.append({"browser_pause_lease_expired": True})

        # 后台先释放，冻结过的页面另需一拍处理控制回报并恢复选择框。
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('.control-options select')"),
                       "页面恢复后未回到未接管状态")
        # 手柄输入仍来自核心托管的采样器；这里只替换采样设备。
        await cdp.evaluate("(() => {const e=document.querySelector('.control-options select'); e.value='gamepad'; e.dispatchEvent(new Event('change',{bubbles:true}));})()")
        await wait_for(lambda: cdp.evaluate("!document.querySelector('[data-testid=control-acquire]').disabled"), "手柄接管未就绪")
        if await cdp.evaluate("!!document.querySelector('[data-testid=control-gamepad],[data-testid=select-connected]')"):
            raise AssertionError("单手柄出现多余的选择器")
        gamepad_values["indices"] = (2,)
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=select-connected]') && document.querySelector('[data-testid=control-acquire]').disabled"), '仅剩另一手柄时自动换了控制源')
        await cdp.evaluate("document.querySelector('[data-testid=select-connected]').click()")
        await wait_for(lambda: cdp.evaluate("!document.querySelector('[data-testid=control-acquire]').disabled"), '未能显式选择唯一可用的手柄')
        # 预览仍停在刚拔掉的手柄上。打开遥控只能展开面板，不能改回旧槽位。
        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='手柄输入').click()")
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=preview-connected]')"), '未保留失联的预览选择')
        await cdp.evaluate("document.querySelector('.gamepad-view .details-link').click()")
        await asyncio.sleep(.15)
        if await cdp.evaluate("document.querySelector('[data-testid=control-acquire]').disabled"):
            raise AssertionError('预览覆盖了已明确选择的控制手柄')
        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='主页').click()")
        if service.snapshot()['occupied']:
            raise AssertionError('选择手柄不应自行发起接管')
        gamepad_values["indices"] = (0, 2)
        await wait_for(lambda: cdp.evaluate("""(() => {
          const select=document.querySelector('[data-testid=control-gamepad]');
          return select?.value==='2' && [...select.options].map(o=>o.text).join(',')==='手柄 1,手柄 3';
        })()"""), '显示编号与实际 XInput 槽位不一致')
        await cdp.evaluate("(() => {const e=document.querySelector('[data-testid=control-gamepad]'); e.value='0'; e.dispatchEvent(new Event('change',{bubbles:true}));})()")
        gamepad_values["indices"] = (0,)
        await wait_for(lambda: cdp.evaluate("!document.querySelector('[data-testid=control-gamepad]') && !document.querySelector('[data-testid=control-acquire]').disabled"), '仅有一只已选手柄时仍显示编号')
        await cdp.evaluate("document.querySelector('[data-testid=control-acquire]').click()")
        await wait_for(lambda: service.snapshot()["phase"] == "ACTIVE", "合成手柄未接管")
        gamepad_values["forward"] = 1
        await wait_for(moving, "手柄推进未映射")
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=command-values]')?.innerText.includes('+20%')"), "未展示真实写出的推进目标")
        await cdp.call("Emulation.setDeviceMetricsOverride", width=1280, height=720, deviceScaleFactor=1, mobile=False)
        gamepad_id = service.snapshot()['control_id']
        start = len(link.rows())
        await cdp.evaluate("document.querySelector('[data-home-tab=calibration]').click()")
        await asyncio.sleep(.3)
        if not await cdp.evaluate("document.querySelector('[data-testid=start-calibration]')?.disabled && document.querySelector('[data-testid=calibration-hint]')?.textContent.includes('退出接管')"):
            raise AssertionError('手柄接管期间校准入口未锁定')
        shot = await cdp.call("Page.captureScreenshot", format="png")
        (output / "active-gamepad-1280.png").write_bytes(base64.b64decode(shot["data"]))

        # 真正处于 ACTIVE 且持续推进时来回切换。后面还会检查整个区间内无释放包。
        for theme in ('daylight', 'dark'):
            await click_theme(theme)
            await check_header('control-exit')
            state = service.snapshot()
            if (state['control_id'] != gamepad_id or state['slot'] != 0 or state['phase'] != 'ACTIVE'
                    or not moving() or link.calibrations
                    or not await cdp.evaluate("""document.querySelector('[data-testid=command-values]')?.innerText.includes('+20%')
                        && document.querySelector('[data-testid=control-exit]')?.offsetWidth > 0""")):
                raise AssertionError({'theme_during_gamepad_control': theme, 'state': state})
            if theme == 'daylight':
                shot = await cdp.call("Page.captureScreenshot", format="png")
                (output / "active-gamepad-daylight-1280.png").write_bytes(base64.b64decode(shot["data"]))
        results.append({'theme_preserves_gamepad_id_slot_and_command': True})

        async def double_handle():
            await cdp.evaluate("document.querySelector('[data-testid=remote-handle]').dispatchEvent(new MouseEvent('dblclick',{bubbles:true}))")
        await double_handle()
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=sent-compact]')?.innerText.includes('+20%')"), "收起后丢失发出的指令")
        await active_layout('active-compact')
        rect = await cdp.evaluate("""(() => { const r=document.querySelector('[data-testid=remote-handle]').getBoundingClientRect();
            return {x:r.left+30,y:r.top+15}; })()""")
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", x=200, y=300)
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", **rect)
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=command-values]')"), "悬停未展开")
        if await cdp.evaluate("!!document.querySelector('[data-testid=control-acquire],.jog-grid')"):
            raise AssertionError("悬停展示了执行按钮")
        await click_theme('daylight')
        await check_header('control-exit')
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=sent-compact]')?.innerText.includes('+20%')"),
                       '悬停展开后切换主题未收回，或丢失手柄指令')
        state = service.snapshot()
        if state['control_id'] != gamepad_id or state['slot'] != 0 or state['phase'] != 'ACTIVE' or not moving():
            raise AssertionError({'theme_after_hover': state})
        await click_theme('dark')
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", **rect)
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=command-values]')"), '切回主题后悬停未展开')
        results.append({'theme_after_hover_keeps_gamepad': True})
        await double_handle()
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", x=200, y=300)
        await asyncio.sleep(.3)
        if not await cdp.evaluate("document.querySelector('[data-testid=manual-control]').dataset.pinned === 'true'"):
            raise AssertionError("双击后未固定")
        await double_handle()
        for tab in ('navigation', 'rdss', 'overview', 'calibration'):
            await cdp.evaluate("document.querySelector('[data-home-tab=" + tab + "]').click()")
            await asyncio.sleep(.18)
        await drag_view('video', 'map', cancel='escape')
        await drag_view('video', 'map')
        # 触摸拖动也必须到松手才切换。系统发出 pointercancel 时恢复原位。
        for ending in ('touchCancel', 'escape', 'touchEnd'):
            # 二合一电脑可以一边触控一边按 Esc，触摸前焦点可能在另一个控件上。
            await cdp.evaluate("document.querySelector('[data-testid=theme-toggle]').focus()")
            for event, mode in [('touchStart', 'map'), ('touchMove', 'video')]:
                p = await cdp.view_point(mode)
                await cdp.call('Input.dispatchTouchEvent', type=event, touchPoints=[{**p, 'id': 3}])
            await cdp.expect_view('map', preview=True)
            if ending == 'escape':
                await press_escape()
                await cdp.expect_view('map')
            await cdp.call('Input.dispatchTouchEvent', type='touchCancel' if ending == 'touchCancel' else 'touchEnd', touchPoints=[])
            await asyncio.sleep(.25)
            await cdp.expect_view('video' if ending == 'touchEnd' else 'map')
            state = service.snapshot()
            if state['control_id'] != gamepad_id or state['slot'] != 0 or state['phase'] != 'ACTIVE' or not moving():
                raise AssertionError('主画面切换中断手柄接管')
        results.append({'view_drag_and_cancel_keep_gamepad': True})
        for page in ('手柄输入', '运行监控', '遥测诊断', '会话记录', '主页'):
            await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='" + page + "').click()")
            if page == '手柄输入':
                if await cdp.evaluate("""!!document.querySelector('.gamepad-slots') ||
                        /手柄 *[0-9]|槽位/.test(document.querySelector('.manual-heading').innerText)"""):
                    raise AssertionError('单手柄仍显示内部编号')
                gamepad_values["indices"] = (0, 2)
                await wait_for(lambda: cdp.evaluate("""document.querySelector('[data-testid=gamepad-slot-0]')?.innerText.includes('手柄 1 · 接管中')
                    && document.querySelector('[data-testid=gamepad-slot-2]')?.innerText.includes('手柄 3')"""), '预览页没有标明正在接管的手柄')
                await cdp.evaluate("document.querySelector('[data-testid=gamepad-slot-2]').click()")
            await asyncio.sleep(.3)
            state = service.snapshot()
            if state["control_id"] != gamepad_id or state["slot"] != 0 or state["phase"] != "ACTIVE" or not moving():
                raise AssertionError({"lost_control_on_view": page, "state": state})
        if any(row['latched'] for row in link.rows()[start:]):
            raise AssertionError("站内操作发送了释放或中立锁存包")
        await cdp.evaluate("document.querySelector('[data-home-tab=overview]').click()")
        await wait_for(lambda: cdp.evaluate("""(() => {
            const row = document.querySelector('[data-testid=home-gamepad-summary]');
            return row?.dataset.slot==='0' && row.querySelector('span').innerText==='接管手柄 1'
              && document.querySelector('.manual-heading').innerText.includes('手柄 1')
              && document.querySelector('.remote-entry').innerText.includes('手柄 1');
        })()"""), '多手柄时主页和遥控未标出实际控制手柄')
        results.append({'single_gamepad_no_index': True, 'choose_input_before_takeover': True})
        results.append({"keep_id_and_slot_on_navigation": True, "hover_and_pin": True})
        gamepad_values["indices"] = (2,)
        await finished("手柄拔出未退出")
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=station-notice]')?.innerText.includes('手柄信号中断')"), "手柄断开原因未保留")
        if service.snapshot()["occupied"] or moving():
            raise AssertionError("控制手柄拔出后自动改用剩余手柄")
        gamepad_values.update(connected=True, forward=0, indices=(0,))
        await asyncio.sleep(.3)
        if service.snapshot()["occupied"] or moving():
            raise AssertionError("手柄重连自动恢复控制")
        results.append({"gamepad_disconnect_no_resume": True, "all_outputs": "memory_only"})
        await wait_for(lambda: cdp.evaluate("!document.querySelector('.notice-warning')"), "手柄恢复后异常未消失")
        for stop in ('short_drop', 'button_x', 'blur', 'hidden', 'device_change', 'exit'):
            if not await cdp.evaluate("document.querySelector('.manual-control').dataset.pinned === 'true'"):
                await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
            await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=control-acquire]')?.disabled===false"), "手柄按钮未恢复")
            await cdp.evaluate("document.querySelector('[data-testid=control-acquire]').click()")
            await wait_for(lambda: service.snapshot()['phase'] == 'ACTIVE', '手柄未接管 ' + stop)
            gamepad_values['forward'] = 1
            await wait_for(moving, '手柄未开始推进 ' + stop)
            if stop == 'short_drop':
                gamepad_values['connected'] = False
                await asyncio.sleep(.09)
                gamepad_values['connected'] = True
            elif stop == 'device_change':
                service.store.set_link(LinkStatus.CONNECTED, session_id='different-device', peer='SECOND FIXTURE')
            elif stop == 'button_x':
                gamepad_values['button_x'] = True
            elif stop == 'blur':
                await cdp.evaluate("window.dispatchEvent(new Event('blur'))")
            elif stop == 'hidden':
                await cdp.evaluate("Object.defineProperty(document, 'hidden', {configurable:true, value:true}); document.dispatchEvent(new Event('visibilitychange'))")
            else:
                await double_handle()
                await cdp.evaluate("document.querySelector('[data-testid=control-exit]').click()")
            await finished('未能退出手柄接管 ' + stop)
            if stop == 'device_change':
                await asyncio.sleep(.25)
                service.store.set_link(LinkStatus.CONNECTED, session_id=SESSION, peer='离线模拟设备')
            if stop == 'short_drop':
                await wait_for(lambda: cdp.evaluate("[...document.querySelectorAll('.notice-bar')].some(e=>e.innerText.includes('中断')&&e.innerText.includes('已退出接管'))"),'手柄瞬断丢失退出原因')
            gamepad_values.update(forward=0, button_x=False)
            await cdp.evaluate("delete document.hidden; document.dispatchEvent(new Event('visibilitychange'))")
            await asyncio.sleep(.26)
            if service.snapshot()['occupied'] or moving():
                raise AssertionError('恢复后自动重新接管 ' + stop)
            if stop == 'blur':
                if not await cdp.evaluate("document.querySelector('.notice-bar')?.innerText.includes('窗口失焦')"):
                    raise AssertionError('未说明失焦退出原因')
                await wait_for(lambda: cdp.evaluate("!document.querySelector('.notice-bar')"), '普通退出提醒未消失', timeout=6)
        results.append({'gamepad_exit_x_blur_hidden_exited': True, 'brief_notice_expires': True,
                        'short_disconnect_and_device_change': True, 'actual_slot_on_home': True})
        # 单次用户意图只允许一个动作。夹具通过独立的设备反馈推进，不用发送结果伪造成功。
        async def press(test):
            await cdp.evaluate("document.querySelector('[data-testid=" + test + "]').click()")

        async def check(expression, label):
            try:
                await wait_for(lambda: cdp.evaluate(expression), label)
            except AssertionError:
                raise AssertionError({label: await cdp.evaluate('document.body.innerText'),
                                     'requests': link.calibrations, 'status': service.snapshot()['calibration']})

        async def capture(name):
            await asyncio.sleep(.25)
            shot = await cdp.call('Page.captureScreenshot', format='png')
            (output / (name + '-1280.png')).write_bytes(base64.b64decode(shot['data']))

        async def click_then_switch(test):
            # 在同一个浏览器任务中完成点击和切出。控制握手的响应一定在失焦后才处理。
            await cdp.evaluate("""(() => {
                document.querySelector('[data-testid=""" + test + """]').click();
                Object.defineProperty(document,'hasFocus',{configurable:true,value:()=>false});
                Object.defineProperty(document,'hidden',{configurable:true,value:true});
                window.dispatchEvent(new Event('blur'));
                document.dispatchEvent(new Event('visibilitychange'));
            })()""")

        async def return_to_page():
            await cdp.evaluate("delete document.hidden; delete document.hasFocus; document.dispatchEvent(new Event('visibilitychange'))")

        await cdp.evaluate("document.querySelector('[data-home-tab=calibration]').click()")
        await check("document.querySelector('[data-testid=start-calibration]')?.disabled === false", '校准未就绪')
        await press('start-calibration')
        await check("document.querySelector('dialog').open && document.activeElement.dataset.testid==='calibration-back'", '确认框没有默认聚焦返回')
        await check("""(() => {
            const dialog=document.querySelector('dialog');
            return ['Calibration Process','离线模拟设备','俯仰轴和横滚轴将移动','断网或关闭网页不会停止校准','取消校准','核对艇端状态'].every(t=>dialog.innerText.includes(t))
                && !/。|无人|障碍物|FIXTURE/.test(dialog.innerText);
        })()""", '校准提示缺少操作对象或后果，或出现已删文案')
        await capture('calibration-confirm')
        await press('calibration-back')
        await asyncio.sleep(.15)
        if link.calibrations or await cdp.evaluate("document.querySelector('dialog').open"):
            raise AssertionError('确认前发送了校准动作或返回未关闭弹窗')
        await press('theme-toggle')
        await press('start-calibration')
        await check("document.querySelector('dialog').open && getComputedStyle(document.querySelector('dialog')).backgroundColor==='rgb(255, 255, 255)'",
                    '日光模式下确认框未跟随主题')
        await capture('calibration-confirm-daylight')
        gamepad_values['pid'] = True
        await check("!document.querySelector('dialog').open && document.querySelector('[data-testid=start-calibration]').disabled", 'PID 接管后旧对话框仍能提交')
        gamepad_values['pid'] = False
        await check("document.querySelector('[data-testid=start-calibration]')?.disabled === false", 'PID 解除后未恢复入口')
        await press('start-calibration')
        await click_then_switch('confirm-start')
        await check("document.querySelector('[data-testid=calibration-hint]')?.innerText.includes('未发送请求')", '开始握手期间失焦仍发送')
        await return_to_page()
        if link.calibrations:
            raise AssertionError('失焦导致的取消确认不应写出开始包')
        await press('start-calibration')
        await cdp.evaluate("(() => {const b=document.querySelector('[data-testid=confirm-start]'); b.click(); b.click();})()")
        await check("""document.querySelector('[data-testid=calibration-live]')?.innerText.includes('指令已下发，等待状态更新')
            && document.querySelector('[data-testid=calibration-hint]')?.innerText==='指令已下发，等待状态更新'
            && document.querySelector('[data-testid=calibration-report]').previousElementSibling.innerText==='上次回报'
            && document.querySelector('.topbar').scrollWidth<=document.querySelector('.topbar').clientWidth""", '未区分指令下发与艇端执行，或提示超出顶栏')
        await capture('calibration-pending')
        await cdp.evaluate("document.querySelector('[data-home-tab=overview]').click()")
        await check("document.querySelector('[data-testid=home-status-panel]')?.innerText.includes('上次校准回报')", '切到状态页仍把旧终态标为本次校准')
        await cdp.evaluate("document.querySelector('[data-home-tab=calibration]').click()")
        if len(link.calibrations) != 1 or link.calibrations[0][0] != 'start' or service.snapshot()['occupied']:
            raise AssertionError(('重复开始或取得了接管权', link.calibrations))
        # 超时先标为未确认。只有收到等待窗口之后的新报告，后台才会解除在途状态。
        # 因此和“未确认”同时检查开始与取消的资格，不能在计时器触发的第一拍就假定已解除。
        await check("""document.querySelector('[data-testid=calibration-hint]')?.innerText.includes('未确认')
            && !document.querySelector('[data-testid=cancel-anywhere],[data-testid=cancel-calibration]')
            && document.querySelector('[data-testid=start-calibration]')?.disabled===false""",
            '新报告仍为旧终态，未标明未确认或错误保留取消入口')
        if service.snapshot()['calibration']['busy']:
            raise AssertionError('后台仍在等开始回报时提前解除了互斥')
        await press('start-calibration')
        await press('confirm-start')
        await wait_for(lambda: len(link.calibrations) == 2, '新请求没有写出')
        running_wrm = dict(calib_state=1, calib_hold=1, home_state=1, roll_home_state=1, roll_valid=0)
        gamepad_values['wrm'] = running_wrm
        await check("document.querySelector('[data-testid=calibration-live]')?.innerText.includes('双轴校准中')", '未显示校准中')
        await check_header('cancel-anywhere')
        await capture('calibration-running-daylight')
        await cdp.call('Emulation.setDeviceMetricsOverride', width=960, height=600, deviceScaleFactor=1, mobile=False)
        await asyncio.sleep(.18)
        await check_header('cancel-anywhere')
        shot = await cdp.call('Page.captureScreenshot', format='png')
        (output / 'calibration-running-daylight-960.png').write_bytes(base64.b64decode(shot['data']))
        await click_theme('dark')
        await check_header('cancel-anywhere')
        await cdp.call('Emulation.setDeviceMetricsOverride', width=1280, height=720, deviceScaleFactor=1, mobile=False)
        results.append({'calibration_cancel_reachable_960_both_themes': True})
        if len(link.calibrations) != 2:
            raise AssertionError('切换主题时意外发出校准操作')
        await capture('calibration-running')
        await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
        await check("document.querySelector('[data-testid=control-acquire]')?.disabled", '校准中仍可以手动接管')
        await cdp.evaluate("document.querySelector('.close-remote').click()")
        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='遥测诊断').click()")
        gamepad_values['pause_wrm'] = True
        await check("document.querySelector('[data-testid=calibration-live]')?.innerText.includes('状态未知') && !!document.querySelector('[data-testid=cancel-anywhere]')", '停流后校准状态或取消入口错误')
        await click_then_switch('cancel-anywhere')
        await wait_for(lambda: len(link.calibrations) == 3, '跨页取消没有写出')
        await return_to_page()
        await asyncio.sleep(.3)
        if [r[0] for r in link.calibrations] != ['start','start','cancel'] or service.snapshot()['calibration']['phase'] != 'cancelling':
            raise AssertionError('取消写出被当成停止或次数不正确')
        gamepad_values.update(wrm=dict(calib_state=4, calib_fail=3, calib_hold=1, roll_valid=0), pause_wrm=False)
        await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='主页').click()")
        await check("""!document.querySelector('[data-testid=calibration-live]')
            && document.querySelector('[data-testid=home-calibration-panel]').textContent.includes('横滚参考失效解除保持并退出接管后重新校准')
            && !document.querySelector('[data-testid=home-calibration-panel]').innerText.includes('。')
            && document.querySelector('[data-testid=start-calibration]')?.disabled""", '晚到取消与保持处理错误')
        await capture('calibration-cancelled')
        results.append({'confirmation_and_pid_recheck': True, 'unchanged_report_not_ack': True,
                        'focus_loss_blocks_start_but_keeps_explicit_cancel': True,
                        'stale_cancel_from_diagnostic': True, 'late_cancel_hold': True})
        gamepad_values['wrm'] = {}
        await check("document.querySelector('[data-testid=start-calibration]')?.disabled===false", '解除校准保持后未就绪')
        await press('start-calibration')
        await press('confirm-start')
        await wait_for(lambda: len(link.calibrations) == 4, '自然完成用例未写出开始')
        gamepad_values['wrm'] = running_wrm
        await check("document.querySelector('[data-testid=calibration-live]')?.innerText.includes('双轴校准中')", '运行中保持位为 1 时状态错误')
        gamepad_values['wrm'] = dict(calib_hold=1)
        await check("""!document.querySelector('[data-testid=calibration-live],[data-testid=cancel-anywhere],[data-testid=cancel-calibration]')
            && document.querySelector('[data-testid=calibration-report]')?.innerText.includes('完成')
            && document.querySelector('[data-testid=calibration-hint]')?.innerText.includes('回中后重新接管')
            && document.querySelector('[data-testid=start-calibration]')?.disabled""", '自然完成后未保留保持或误开放操作')
        await capture('calibration-complete')
        if [r[0] for r in link.calibrations] != ['start','start','cancel','start'] or service.snapshot()['occupied']:
            raise AssertionError('自然完成后出现额外命令或自动接管')
        # 取消发出后艇端仍在运动。持续回报超过 1 秒，保留正在更新的阶段和显式重试入口。
        gamepad_values['wrm'] = running_wrm
        await check("!!document.querySelector('[data-testid=cancel-calibration]')", '新运行回报缺少取消入口')
        await press('cancel-calibration')
        await wait_for(lambda: len(link.calibrations) == 5, '未写出取消')
        gamepad_values['wrm'] = dict(running_wrm, home_state=2)
        await check("""(() => {
            const row=document.querySelector('[data-testid=calibration-report]');
            return row?.previousElementSibling.innerText==='艇端状态' && row.innerText.includes('校准中')
              && !row.closest('.awaiting-result')
              && document.querySelector('[data-testid=home-calibration-panel]').innerText.includes('慢速退出')
              && document.querySelector('[data-testid=calibration-hint]').innerText.includes('取消未确认')
              && !!document.querySelector('[data-testid=cancel-anywhere]');
        })()""", '取消未确认时淡化了运行回报或丢失重试入口')
        if len(link.calibrations) != 5 or link.calibrations[-1][0] != 'cancel':
            raise AssertionError('取消未确认时擅自重试')
        await capture('calibration-cancel-unconfirmed')
        results.append({'live_feedback_despite_cancel': True})
        results.append({'natural_completion_with_hold': True})
        gamepad_values['wrm'] = {}
        await check("document.querySelector('[data-testid=start-calibration]')?.disabled===false", '保持解除后未恢复校准入口')
        for end in ('reload','offline'):
            await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
            await check("!!document.querySelector('.control-options select')", '未打开输入选择框')
            await cdp.evaluate("(() => {const e=document.querySelector('.control-options select'); e.value='gamepad'; e.dispatchEvent(new Event('change',{bubbles:true}));})()")
            await check("document.querySelector('[data-testid=control-acquire]')?.disabled===false", '重新接管未就绪')
            await press('control-acquire')
            await wait_for(lambda: service.snapshot()['phase']=='ACTIVE', '退出试验接管失败')
            gamepad_values['forward'] = 1
            await wait_for(moving, '退出试验手柄未推进')
            if end == 'reload':
                await cdp.call('Page.reload')
            else:
                server.should_exit = True
            await finished('刷新或后台退出未释放接管 ' + end)
            gamepad_values['forward'] = 0
            if end == 'reload':
                await check("document.querySelector('[data-testid=workbench]')?.dataset.coreLive==='true' && !document.querySelector('.exit-control')", '刷新后恢复了旧接管')
        results.append({'reload_no_resume': True, 'backend_stop_while_controlling': True})
        # 先由服务器关闭各控制和状态连接，再关闭测试浏览器，避免强行中断 TCP。
        await check("document.querySelector('[data-testid=workbench]').dataset.coreLive === 'false'", '后台退出后仍显示在线')
        await asyncio.to_thread(server_thread.join, 5)
        if server_thread.is_alive() or server.server_state.tasks or server.server_state.connections:
            raise AssertionError("测试后台仍有连接或任务未退出")
        print(json.dumps(results, ensure_ascii=False, indent=2))
        try:
            await cdp.call("Browser.close")
        except websockets.exceptions.ConnectionClosed:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--edge", default=r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
    parser.add_argument("--output", type=Path, default=STATION_DIR.parent / ".buildtmp" / "urgc-control-check")
    args = parser.parse_args()
    if not Path(args.edge).is_file():
        parser.error("未找到 Edge")
    args.output.mkdir(parents=True, exist_ok=True)
    store, link, values = StateStore(), MemoryLink(), {}
    store.set_link(LinkStatus.CONNECTED, peer="离线模拟设备", session_id=SESSION)
    stopped = threading.Event()

    def publish():
        sequence = 0
        while not stopped.wait(.04):
            sequence += 1
            common = {"seq": sequence, "t_ms": sequence * 40}
            store.publish_telemetry("ugctl", {**common, "schema": 2, "mode": int(values.get('pid', False)), "armed": 0}, session_id=SESSION)
            if not values.get('pause_wrm'):
                store.publish_telemetry("ugwrm", {**common, "schema": 3, "calib_state": 2, "calib_hold": 0,
                    "calib_fail": 0, "home_state": 3, "home_fail": 0, "data_fresh": 1, "roll_home_state": 6,
                    "roll_home_fail": 0, "roll_valid": 1, "roll_percent": 50, "stroke_percent": .27,
                    "ref_kind": 2, "span_valid": 1, **values.get('wrm', {})}, session_id=SESSION)
            store.publish_telemetry("ugekf", {**common, "fl": 2, "status": 4, "roll_deg": 0,
                                              "pitch_deg": 0, "yaw_deg": 0}, session_id=SESSION)

    publisher = threading.Thread(target=publish, daemon=True)
    publisher.start()
    preview = GamepadPreview(service_factory=lambda config: SyntheticGamepad(config, values))
    app = create_app(store, link_manager=link, device_link_enabled=False, gamepad_preview=preview,
                     control_enabled=True, session_catalog=SessionCatalog({}))
    port = free_port()
    server = uvicorn.Server(uvicorn.Config(app, host="127.0.0.1", port=port, log_level="error", timeout_graceful_shutdown=1))
    server_thread = threading.Thread(target=server.run, daemon=True)
    server_thread.start()
    browser = None
    with temporary_browser_profile() as profile:
        try:
            deadline = time.monotonic() + 10
            while not server.started and time.monotonic() < deadline:
                time.sleep(.05)
            if not server.started:
                raise RuntimeError("本机夹具未启动")
            debug_port = free_port()
            browser = subprocess.Popen([args.edge, "--headless=new", "--disable-gpu", "--no-first-run",
                                        "--no-default-browser-check", "--remote-debugging-port=%d" % debug_port,
                                        "--user-data-dir=" + profile, "about:blank"],
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            cdp_url = None
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                try:
                    with urllib.request.urlopen("http://127.0.0.1:%d/json" % debug_port, timeout=1) as response:
                        targets = json.load(response)
                    pages = [target for target in targets if target.get("type") == "page"]
                    if pages:
                        cdp_url = pages[0]["webSocketDebuggerUrl"]
                        break
                except (OSError, ValueError):
                    time.sleep(.1)
            if not cdp_url:
                raise RuntimeError("Edge 调试页未启动")
            asyncio.run(verify(cdp_url, "http://127.0.0.1:%d" % port, args.output,
                               app.state.manual_control, link, values, server, server_thread))
        except Exception:
            print(json.dumps({"control_state": app.state.manual_control.snapshot(),
                              "recent_events": link.events[-8:], "recent_packets": link.rows()[-6:]},
                             ensure_ascii=False, indent=2))
            raise
        finally:
            server.should_exit = True
            server_thread.join(5)
            stopped.set()
            publisher.join(2)
            if browser is not None and browser.poll() is None:
                browser.terminate()
                try:
                    browser.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    browser.kill()
                    browser.wait(timeout=5)


if __name__ == "__main__":
    main()
