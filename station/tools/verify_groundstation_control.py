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
                               connected=self.values.get("connected", True),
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


async def verify(cdp_url, url, output, service, link, gamepad_values):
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

        if link.rows():
            raise AssertionError("打开遥控页在接管前发送了命令")
        await acquire()
        await mouse_down("forward")
        await wait_for(lambda: last_packet().get("thrustmotor1se_speed_rpm") == 20, "推进未按20%限幅")
        await mouse_up()
        await stopped("松开推进未停止")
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

        # 手柄输入仍来自核心托管的采样器；这里只替换采样设备。
        await cdp.evaluate("(() => {const e=document.querySelector('.control-options select'); e.value='gamepad'; e.dispatchEvent(new Event('change',{bubbles:true}));})()")
        await wait_for(lambda: cdp.evaluate("!document.querySelector('[data-testid=control-acquire]').disabled"), "手柄接管未就绪")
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
        shot = await cdp.call("Page.captureScreenshot", format="png")
        (output / "active-gamepad-1280.png").write_bytes(base64.b64decode(shot["data"]))

        async def double_handle():
            await cdp.evaluate("document.querySelector('[data-testid=remote-handle]').dispatchEvent(new MouseEvent('dblclick',{bubbles:true}))")
        await double_handle()
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=sent-compact]')?.innerText.includes('+20%')"), "收起后丢失发出的指令")
        rect = await cdp.evaluate("""(() => { const r=document.querySelector('[data-testid=remote-handle]').getBoundingClientRect();
            return {x:r.left+30,y:r.top+15}; })()""")
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", x=200, y=300)
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", **rect)
        await wait_for(lambda: cdp.evaluate("!!document.querySelector('[data-testid=command-values]')"), "悬停未展开")
        if await cdp.evaluate("!!document.querySelector('[data-testid=control-acquire],.jog-grid')"):
            raise AssertionError("悬停展示了执行按钮")
        await double_handle()
        await cdp.call("Input.dispatchMouseEvent", type="mouseMoved", x=200, y=300)
        await asyncio.sleep(.3)
        if not await cdp.evaluate("document.querySelector('[data-testid=manual-control]').dataset.pinned === 'true'"):
            raise AssertionError("双击后未固定")
        await double_handle()
        for tab in ('navigation', 'rdss', 'overview', 'calibration'):
            await cdp.evaluate("document.querySelector('[data-home-tab=" + tab + "]').click()")
            await asyncio.sleep(.18)
        for mode in ('map', 'video'):
            await cdp.evaluate("document.querySelector('[data-view-mode=" + mode + "]').click()")
            await asyncio.sleep(.24)
            if service.snapshot()['control_id'] != gamepad_id or not moving():
                raise AssertionError('主画面切换中断手柄接管')
        for page in ('手柄输入', '运行监控', '遥测诊断', '会话记录', '主页'):
            await cdp.evaluate("[...document.querySelectorAll('.navigation nav button')].find(b=>b.textContent.trim()==='" + page + "').click()")
            if page == '手柄输入':
                await cdp.evaluate("document.querySelectorAll('.gamepad-slots button')[1].click()")
            await asyncio.sleep(.3)
            state = service.snapshot()
            if state["control_id"] != gamepad_id or state["slot"] != 0 or state["phase"] != "ACTIVE" or not moving():
                raise AssertionError({"lost_control_on_view": page, "state": state})
        if any(row['latched'] for row in link.rows()[start:]):
            raise AssertionError("站内操作发送了释放或中立锁存包")
        results.append({"keep_id_and_slot_on_navigation": True, "hover_and_pin": True})
        gamepad_values["connected"] = False
        await finished("手柄拔出未退出")
        await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=station-notice]')?.innerText.includes('手柄信号中断')"), "手柄断开原因未保留")
        gamepad_values.update(connected=True, forward=0)
        await asyncio.sleep(.3)
        if service.snapshot()["occupied"] or moving():
            raise AssertionError("手柄重连自动恢复控制")
        results.append({"gamepad_disconnect_no_resume": True, "all_outputs": "memory_only"})
        await wait_for(lambda: cdp.evaluate("!document.querySelector('.notice-bar')"), "手柄恢复后异常未消失")
        for stop in ('button_x', 'blur', 'hidden', 'exit'):
            if not await cdp.evaluate("document.querySelector('.manual-control').dataset.pinned === 'true'"):
                await cdp.evaluate("document.querySelector('[data-home-tab=manual]').click()")
            await wait_for(lambda: cdp.evaluate("document.querySelector('[data-testid=control-acquire]')?.disabled===false"), "手柄按钮未恢复")
            await cdp.evaluate("document.querySelector('[data-testid=control-acquire]').click()")
            await wait_for(lambda: service.snapshot()['phase'] == 'ACTIVE', '手柄未接管 ' + stop)
            gamepad_values['forward'] = 1
            await wait_for(moving, '手柄未开始推进 ' + stop)
            if stop == 'button_x':
                gamepad_values['button_x'] = True
            elif stop == 'blur':
                await cdp.evaluate("window.dispatchEvent(new Event('blur'))")
            elif stop == 'hidden':
                await cdp.evaluate("Object.defineProperty(document, 'hidden', {configurable:true, value:true}); document.dispatchEvent(new Event('visibilitychange'))")
            else:
                await double_handle()
                await cdp.evaluate("document.querySelector('[data-testid=control-exit]').click()")
            await finished('未能退出手柄接管 ' + stop)
            gamepad_values.update(forward=0, button_x=False)
            await cdp.evaluate("delete document.hidden; document.dispatchEvent(new Event('visibilitychange'))")
            await asyncio.sleep(.26)
            if service.snapshot()['occupied'] or moving():
                raise AssertionError('恢复后自动重新接管 ' + stop)
            if stop == 'blur':
                if not await cdp.evaluate("document.querySelector('.notice-bar')?.innerText.includes('窗口失焦')"):
                    raise AssertionError('未说明失焦退出原因')
                await wait_for(lambda: cdp.evaluate("!document.querySelector('.notice-bar')"), '普通退出提醒未消失', timeout=6)
        results.append({'gamepad_exit_x_blur_hidden_exited': True, 'brief_notice_expires': True})
        print(json.dumps(results, ensure_ascii=False, indent=2))
        await cdp.call('Page.navigate', url='about:blank')
        await asyncio.sleep(.35)
        await cdp.call("Browser.close")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--edge", default=r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe")
    parser.add_argument("--output", type=Path, default=STATION_DIR.parent / ".buildtmp" / "urgc-control-check")
    args = parser.parse_args()
    if not Path(args.edge).is_file():
        parser.error("未找到 Edge")
    args.output.mkdir(parents=True, exist_ok=True)
    store, link, values = StateStore(), MemoryLink(), {}
    store.set_link(LinkStatus.CONNECTED, peer="IN-MEMORY FIXTURE", session_id=SESSION)
    stopped = threading.Event()

    def publish():
        sequence = 0
        while not stopped.wait(.04):
            sequence += 1
            common = {"seq": sequence, "t_ms": sequence * 40}
            store.publish_telemetry("ugctl", {**common, "schema": 2, "mode": 0, "armed": 0}, session_id=SESSION)
            store.publish_telemetry("ugwrm", {**common, "schema": 3, "calib_state": 2, "calib_hold": 0,
                                              "home_state": 3, "data_fresh": 1}, session_id=SESSION)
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
                               app.state.manual_control, link, values))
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
