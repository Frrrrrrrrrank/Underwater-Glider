#!/usr/bin/env python3
"""一键启动器回归：随机回环端口、禁用设备与手柄，不打开浏览器。"""

import gc
import http.client
import json
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import weakref
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


STATION_DIR = Path(__file__).resolve().parents[1]
if str(STATION_DIR) not in sys.path:
    sys.path.insert(0, str(STATION_DIR))

from groundstation.launcher import (  # noqa: E402
    CoreController, HOST, SERVICE_NAME, LaunchStatus, make_server, probe_health, run_window, validate_installation,
)


def wait_until(predicate, timeout_s=3.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return bool(predicate())


class FakeServer:
    """显式控制启动和退出时刻，以复现竞争与耗时收尾。"""

    def __init__(self):
        self.started = False
        self.should_exit = False
        self.config = SimpleNamespace(app=SimpleNamespace(state=SimpleNamespace(shutdown_errors=[])))
        self.start_gate = threading.Event()
        self.start_gate.set()
        self.stop_gate = threading.Event()
        self.stop_gate.set()
        self.entered = threading.Event()
        self.closed = threading.Event()

    def run(self, *, sockets):
        self.entered.set()
        self.start_gate.wait(5)
        self.started = True
        while not self.should_exit:
            time.sleep(0.01)
        self.stop_gate.wait(5)
        self.closed.set()


class HealthProbeTests(unittest.TestCase):
    def probe(self, payload, status=200):
        connection = Mock()
        response = connection.getresponse.return_value
        response.status = status
        response.read.return_value = payload
        with patch("groundstation.launcher.http.client.HTTPConnection", return_value=connection):
            result = probe_health(12345)
        connection.close.assert_called_once()
        connection.request.assert_called_once_with(
            "GET", "/api/v1/health", headers={"Connection": "close"})
        return result

    def test_requires_service_status_and_exact_schema(self):
        good = {"service": SERVICE_NAME, "schema_version": 1, "status": "ok"}
        self.assertEqual(self.probe(json.dumps(good).encode()), "urgc")
        for changes in ({"service": "other"}, {"schema_version": True},
                        {"schema_version": 2}, {"status": "starting"}):
            with self.subTest(changes=changes):
                self.assertEqual(self.probe(json.dumps({**good, **changes}).encode()), "other")

    def test_rejects_redirect_html_oversize_and_non_object(self):
        for payload, status in ((b"{}", 302), (b"<html>", 200),
                                (b"x" * 65537, 200), (b"[]", 200)):
            with self.subTest(status=status, size=len(payload)):
                self.assertEqual(self.probe(payload, status), "other")

    def test_unreachable_is_not_an_existing_core(self):
        connection = Mock()
        connection.request.side_effect = OSError("unreachable")
        with patch("groundstation.launcher.http.client.HTTPConnection", return_value=connection):
            self.assertEqual(probe_health(12345), "unreachable")
        connection.close.assert_called_once()


    def test_auv2_reuse_checks_target_mode_slot_and_terminal_state(self):
        from groundstation.launcher import _match_running_core, requested_profile
        env = {"URGC_VEHICLE": "auv2", "URGC_AUV2_HOST": "192.168.58.2",
               "URGC_AUV2_ID": "auv2-lab", "URGC_AUV2_MANUAL": "pad"}
        with patch.dict(os.environ, env, clear=True):
            profile = requested_profile()
            good = {"launch_profile": profile, "device_link_enabled": True,
                    "gamepad_enabled": True, "manual_restart_required": False}
            self.assertEqual(_match_running_core(good), "urgc")
            self.assertEqual(_match_running_core({}), "legacy")
            self.assertEqual(_match_running_core(good | {"manual_restart_required": True}), "ended")
            for key in ("gamepad_enabled", "device_link_enabled"):
                self.assertEqual(_match_running_core(good | {key: False}), "mismatch")
            for changes in ({"vehicle": "glider"}, {"manual": "off"}, {"manual": "sim"},
                            {"manual": "execute"}, {"host": "192.168.58.3"},
                            {"origin": "sim"}, {"port": 8811}, {"manual_port": 17883},
                            {"vehicle_id": "other"}, {"pad_index": 1}, {"pad_index": False}):
                with self.subTest(changes=changes):
                    self.assertEqual(_match_running_core(good | {"launch_profile": profile | changes}),
                                     "mismatch")

    def test_glider_read_only_control_and_auv2_cannot_share_one_core(self):
        from groundstation.launcher import _match_running_core, requested_profile
        with patch.dict(os.environ, {}, clear=True):
            owner = {"launch_profile": requested_profile(), "device_link_enabled": True,
                     "gamepad_enabled": True}
            self.assertEqual(_match_running_core(owner), "urgc")
            os.environ["URGC_CONTROL_ENABLED"] = "1"
            self.assertEqual(_match_running_core(owner), "mismatch")
            control = owner | {"launch_profile": requested_profile()}
            os.environ["URGC_CONTROL_ENABLED"] = "0"
            self.assertEqual(_match_running_core(control), "mismatch")
            os.environ.update(URGC_VEHICLE="auv2", URGC_AUV2_HOST="192.168.58.2",
                              URGC_AUV2_ID="auv2-lab")
            self.assertEqual(_match_running_core(owner), "mismatch")


@unittest.skipUnless(os.name == "nt", "使用 Windows cmd.exe 验证三个双击入口")
class WindowsEntryTests(unittest.TestCase):
    def test_entry_profiles_do_not_inherit_actuation_or_a_disabled_pad(self):
        # 仅替换临时副本启动 pythonw 的一行。实际执行环境选择和 call，不开 GUI 或设备连接。
        with tempfile.TemporaryDirectory(prefix="URGC entry ") as tmp:
            folder = Path(tmp)
            fake = folder / ".venv" / "Scripts" / "pythonw.exe"
            fake.parent.mkdir(parents=True)
            fake.touch()
            for name in ("URGC.cmd", "URGC-Control.cmd", "URGC-AUV2.cmd"):
                source = (STATION_DIR / name).read_text(encoding="ascii")
                if name == "URGC.cmd":
                    start = r'start "URGC" "%~dp0.venv\Scripts\pythonw.exe" -B -m groundstation.launcher'
                    self.assertEqual(source.count(start), 1)
                    source = source.replace(start, "set URGC_")
                (folder / name).write_text(source, encoding="ascii")
            env = {key: value for key, value in os.environ.items() if not key.startswith("URGC_")}
            env.update(URGC_VEHICLE="auv2", URGC_CONTROL_ENABLED="1", URGC_AUV2_MANUAL="execute",
                       URGC_AUV2_MANUAL_PORT="17883", URGC_GAMEPAD_ENABLED="0", URGC_AUV2_PAD="3",
                       URGC_AUV2_HOST="127.0.0.1", URGC_AUV2_ORIGIN="sim", URGC_DEVICE_LINK_ENABLED="0")
            for command, vehicle, control, manual in (
                    ("URGC.cmd", "glider", "0", None), ("URGC-Control.cmd", "glider", "1", None),
                    ("URGC-AUV2.cmd", "auv2", "0", "pad"),
                    ("URGC-AUV2.cmd sim", "auv2", "0", "sim"),
                    ("URGC-AUV2.cmd off", "auv2", "0", "off")):
                with self.subTest(command=command):
                    run = subprocess.run([os.environ["COMSPEC"], "/d", "/v:off", "/c",
                                          *(".\\" + command).split()],
                                         cwd=folder, env=env, capture_output=True, text=True, timeout=5)
                    self.assertEqual(run.returncode, 0, run.stderr)
                    values = dict(line.split("=", 1) for line in run.stdout.splitlines()
                                  if line.startswith("URGC_") and "=" in line)
                    self.assertEqual(values["URGC_AUV2_POWER_BUTTON"], "1" if manual == "pad" else "0")
                    self.assertEqual(values["URGC_VEHICLE"], vehicle)
                    self.assertEqual(values["URGC_CONTROL_ENABLED"], control)
                    if manual:
                        for key, value in {"MANUAL": manual, "MANUAL_PORT": "17882", "PORT": "8810",
                                           "HOST": "192.168.58.2", "ORIGIN": "live",
                                           "ID": "auv2-lab", "PAD": "0"}.items():
                            self.assertEqual(values["URGC_AUV2_" + key], value)
                        self.assertEqual(values["URGC_DEVICE_LINK_ENABLED"], "1")
                        self.assertEqual(values["URGC_GAMEPAD_ENABLED"], "1")
            run = subprocess.run([os.environ["COMSPEC"], "/d", "/c", r".\URGC-AUV2.cmd", "execute"],
                                 cwd=folder, env=env, capture_output=True, text=True, timeout=5)
            self.assertEqual(run.returncode, 2)
            self.assertNotIn("URGC_VEHICLE=", run.stdout)


class InstallationTests(unittest.TestCase):
    def test_missing_dist_reports_build_instruction(self):
        with tempfile.TemporaryDirectory(prefix="urgc-launcher-") as directory:
            with self.assertRaisesRegex(RuntimeError, "npm run build"):
                validate_installation(Path(directory))

    def test_missing_dependency_reports_project_python(self):
        with patch("groundstation.launcher.importlib.import_module", side_effect=ImportError("fastapi")):
            with self.assertRaisesRegex(RuntimeError, "requirements.txt"):
                validate_installation(STATION_DIR)

    def test_server_disables_terminal_logging_and_uses_single_worker(self):
        try:
            import uvicorn
        except ImportError:
            self.skipTest("需要 station/.venv 的 Uvicorn")
        with patch.object(uvicorn, "Server") as server, patch.object(uvicorn, "Config") as config:
            make_server(12345)
        kwargs = config.call_args.kwargs
        self.assertFalse(isinstance(config.call_args.args[0], str))
        self.assertEqual(kwargs["host"], HOST)
        self.assertEqual(kwargs["workers"], 1)
        self.assertIsNone(kwargs["log_config"])
        self.assertEqual(kwargs["lifespan"], "on")
        server.assert_called_once()

    def test_auv2_windows_websocket_shutdown_backend_is_scoped_to_auv2(self):
        for vehicle, protocol in (("glider", "auto"), ("auv2", "websockets")):
            with self.subTest(vehicle=vehicle), patch.dict(os.environ, {
                    "URGC_VEHICLE": vehicle, "URGC_AUV2_HOST": "127.0.0.1",
                    "URGC_AUV2_ID": "auv2-lab", "URGC_CONTROL_ENABLED": "0"}):
                server = make_server(12345)
                self.assertEqual(server.config.ws, protocol)
                self.assertEqual(server.config.host, "127.0.0.1")


class CoreControllerTests(unittest.TestCase):
    def setUp(self):
        self.controllers = []
        self.servers = []

    def tearDown(self):
        for server in self.servers:
            server.start_gate.set()
            server.stop_gate.set()
        for controller in self.controllers:
            controller.request_stop()
        for controller in self.controllers:
            self.assertTrue(controller.wait(4), "测试核心未退出")

    def controller(self, **kwargs):
        server = kwargs.pop("server", FakeServer())
        self.servers.append(server)
        defaults = dict(port=0, startup_timeout_s=1, reuse_timeout_s=0.1,
                        preflight=lambda _: None, server_factory=lambda _: server,
                        health_probe=lambda _: "urgc")
        defaults.update(kwargs)
        controller = CoreController(**defaults)
        self.controllers.append(controller)
        return controller, server

    def test_start_and_graceful_stop(self):
        controller, server = self.controller()
        controller.start()
        self.assertTrue(wait_until(lambda: controller.snapshot().phase == "running"))
        self.assertNotEqual(controller.port, 0)
        self.assertTrue(controller.url.startswith("http://127.0.0.1:"))
        controller.request_stop()
        self.assertTrue(controller.wait(2))
        self.assertTrue(server.closed.is_set())
        self.assertEqual(controller.snapshot().phase, "stopped")

    def test_start_is_idempotent(self):
        factory = Mock(return_value=FakeServer())
        controller, _ = self.controller(server_factory=factory)
        controller.start()
        controller.start()
        self.assertTrue(wait_until(lambda: controller.snapshot().phase == "running"))
        factory.assert_called_once()

    def test_cancel_before_start_never_constructs_core(self):
        factory = Mock()
        controller, _ = self.controller(server_factory=factory)
        controller.request_stop()
        controller.start()
        self.assertTrue(controller.wait(2))
        factory.assert_not_called()
        self.assertEqual(controller.snapshot().phase, "stopped")

    def test_stop_during_startup_waits_for_started_before_should_exit(self):
        controller, server = self.controller()
        server.start_gate.clear()
        controller.start()
        self.assertTrue(server.entered.wait(1))
        controller.request_stop()
        self.assertFalse(server.should_exit)
        server.start_gate.set()
        self.assertTrue(controller.wait(2))
        self.assertTrue(server.closed.is_set())

    def test_startup_timeout_reports_error_without_claiming_finished(self):
        controller, server = self.controller(startup_timeout_s=0.05)
        server.start_gate.clear()
        controller.start()
        self.assertTrue(wait_until(lambda: controller.snapshot().phase == "error"))
        self.assertIn("超时", controller.snapshot().message)
        self.assertTrue(controller.alive)
        self.assertFalse(server.should_exit)
        server.start_gate.set()
        self.assertTrue(controller.wait(2))
        self.assertTrue(server.closed.is_set())
        self.assertEqual(controller.snapshot().phase, "error")

    def test_stop_timeout_keeps_ownership_until_actual_exit(self):
        controller, server = self.controller()
        server.stop_gate.clear()
        controller.start()
        self.assertTrue(wait_until(lambda: controller.snapshot().phase == "running"))
        controller.request_stop()
        self.assertFalse(controller.wait(0.05))
        self.assertEqual(controller.snapshot().phase, "stopping")
        server.stop_gate.set()
        self.assertTrue(controller.wait(2))

    def test_shutdown_errors_are_not_reported_as_clean_stop(self):
        controller, server = self.controller()
        controller.start()
        self.assertTrue(wait_until(lambda: controller.snapshot().phase == "running"))
        server.config.app.state.shutdown_errors = ["日志写入失败", "输入线程停止异常"]
        controller.request_stop()
        self.assertTrue(controller.wait(2))
        self.assertEqual(controller.snapshot().phase, "error")
        self.assertIn("日志写入失败", controller.snapshot().message)
        self.assertIn("输入线程停止异常", controller.snapshot().message)

    def test_missing_installation_releases_reserved_port_and_never_loads_core(self):
        factory = Mock()
        controller, _ = self.controller(
            server_factory=factory, preflight=Mock(side_effect=RuntimeError("missing dependency")))
        controller.start()
        self.assertTrue(controller.wait(2))
        self.assertEqual(controller.snapshot().phase, "error")
        factory.assert_not_called()
        with socket.socket() as check:
            check.bind((HOST, controller.port))

    def test_server_system_exit_is_reported_to_window(self):
        server = FakeServer()
        server.run = Mock(side_effect=SystemExit(1))
        controller, _ = self.controller(server=server)
        controller.start()
        self.assertTrue(controller.wait(2))
        self.assertEqual(controller.snapshot().phase, "error")

    def test_existing_instance_is_reused_without_loading_or_stopping_it(self):
        with socket.socket() as existing:
            existing.bind((HOST, 0))
            existing.listen()
            preflight, factory = Mock(), Mock()
            controller, _ = self.controller(port=existing.getsockname()[1],
                                            preflight=preflight, server_factory=factory)
            controller.start()
            self.assertTrue(controller.wait(2))
            self.assertEqual(controller.snapshot().phase, "existing")
            controller.request_stop()
            preflight.assert_not_called()
            factory.assert_not_called()
            self.assertGreater(existing.fileno(), -1)

    def test_unknown_port_owner_is_reported_without_loading_core(self):
        with socket.socket() as existing:
            existing.bind((HOST, 0))
            existing.listen()
            factory = Mock()
            controller, _ = self.controller(port=existing.getsockname()[1],
                                            server_factory=factory, health_probe=lambda _: "other")
            controller.start()
            self.assertTrue(controller.wait(2))
            self.assertEqual(controller.snapshot().phase, "error")
            self.assertIn("占用", controller.snapshot().message)
            factory.assert_not_called()

    def test_racing_second_launch_waits_for_existing_health(self):
        with socket.socket() as existing:
            existing.bind((HOST, 0))
            existing.listen()
            probe = Mock(side_effect=["unreachable", "urgc"])
            factory = Mock()
            controller, _ = self.controller(port=existing.getsockname()[1],
                                            server_factory=factory, health_probe=probe,
                                            reuse_timeout_s=1)
            controller.start()
            self.assertTrue(controller.wait(2))
            self.assertEqual(controller.snapshot().phase, "existing")
            factory.assert_not_called()


class RealCoreIntegrationTests(unittest.TestCase):
    def test_real_core_health_duplicate_launch_and_shutdown_on_random_loopback_port(self):
        try:
            import uvicorn
            from groundstation.app import create_app
            from groundstation.gamepad_preview import GamepadPreview
        except ImportError:
            self.skipTest("需要 station/.venv 的 Web 依赖")

        app = create_app(device_link_enabled=False, gamepad_preview=GamepadPreview(enabled=False))
        def factory(port):
            return uvicorn.Server(uvicorn.Config(
                app, host=HOST, port=port, log_config=None, access_log=False,
                lifespan="on", timeout_graceful_shutdown=1))

        owner = CoreController(port=0, preflight=lambda _: None, server_factory=factory)
        second = None
        try:
            owner.start()
            self.assertTrue(wait_until(lambda: owner.snapshot().phase == "running", 5), owner.snapshot())
            connection = http.client.HTTPConnection(HOST, owner.port, timeout=2)
            try:
                connection.request("GET", "/api/v1/health")
                response = connection.getresponse()
                health = json.loads(response.read())
            finally:
                connection.close()
            self.assertEqual(health["service"], SERVICE_NAME)
            self.assertFalse(health["device_link_enabled"])
            blocked_factory = Mock(side_effect=AssertionError("重复实例不得创建核心"))
            # 禁用设备的离线核心不能被在线启动器复用，拒绝时不影响原核心。
            with patch.dict(os.environ, {"URGC_DEVICE_LINK_ENABLED": "1"}):
                mismatch = CoreController(port=owner.port, server_factory=blocked_factory)
                mismatch.start()
                self.assertTrue(mismatch.wait(2))
                self.assertEqual(mismatch.snapshot().phase, "error")
                self.assertIn("退出核心", mismatch.snapshot().message)
            with patch.dict(os.environ, {"URGC_DEVICE_LINK_ENABLED": "0", "URGC_GAMEPAD_ENABLED": "0"}):
                second = CoreController(port=owner.port, server_factory=blocked_factory)
                second.start()
                self.assertTrue(second.wait(2))
                self.assertEqual(second.snapshot().phase, "existing")
            second.request_stop()
            self.assertEqual(probe_health(owner.port), "urgc")
            blocked_factory.assert_not_called()
        finally:
            if second is not None:
                second.request_stop()
                self.assertTrue(second.wait(3))
            owner.request_stop()
            self.assertTrue(owner.wait(5))
        self.assertEqual(owner.snapshot().phase, "stopped")
        self.assertEqual(probe_health(owner.port, timeout_s=0.1), "unreachable")


class WindowSmokeTests(unittest.TestCase):
    def test_hidden_management_window_opens_page_and_closes_owned_core(self):
        try:
            import tkinter as tk
        except ImportError:
            self.skipTest("当前 Python 未安装 Tk")
        try:
            root = tk.Tk()
            root.withdraw()
        except tk.TclError as exc:
            self.skipTest("当前环境无法建立 Tk 窗口：{}".format(exc))
        server = FakeServer()
        controller = CoreController(port=0, preflight=lambda _: None,
                                    server_factory=lambda _: server, health_probe=lambda _: "urgc")
        # 窗口始终隐藏；模拟关闭按钮，浏览器调用替换为桩。
        def close_window():
            root.tk.call(root.protocol("WM_DELETE_WINDOW"))

        def opened_page(_url):
            root.after(100, close_window)
            return True

        root.after(5000, close_window)
        root_factory = browser = None
        try:
            with patch.object(tk, "Tk", return_value=root) as root_factory, \
                    patch("groundstation.launcher.webbrowser.open", side_effect=opened_page) as browser:
                run_window(controller, Path("unused-test-log.log"))
            browser.assert_called_once_with(controller.url)
            root_factory.return_value = None
            browser.side_effect = None
            self.assertTrue(controller.wait(2))
            self.assertEqual(controller.snapshot().phase, "stopped")
        finally:
            if root_factory is not None:
                root_factory.return_value = None
            if browser is not None:
                browser.side_effect = None
            controller.request_stop()
            self.assertTrue(controller.wait(3))
            try:
                root.destroy()
            except tk.TclError:
                pass
            root = None
            close_window = None
            opened_page = None
            gc.collect()

    def test_shutdown_error_keeps_window_and_log_button_until_user_confirms(self):
        try:
            import tkinter as tk
        except ImportError:
            self.skipTest("当前 Python 未安装 Tk")
        try:
            root = tk.Tk()
            root.withdraw()
        except tk.TclError as exc:
            self.skipTest("当前环境无法建立 Tk 窗口：{}".format(exc))
        server = FakeServer()
        server.config.app.state.shutdown_errors = ["测试记录收尾失败"]
        controller = CoreController(port=0, preflight=lambda _: None,
                                    server_factory=lambda _: server, health_probe=lambda _: "urgc")
        observed = {}

        def close_window():
            root.tk.call(root.protocol("WM_DELETE_WINDOW"))

        def inspect_and_confirm():
            observed["exists"] = bool(root.winfo_exists())
            for frame in root.winfo_children():
                for child in frame.winfo_children():
                    if isinstance(child, tk.Button):
                        observed[child.cget("text")] = child.cget("state")
            close_window()

        def wait_for_stop():
            if controller.alive:
                root.after(50, wait_for_stop)
            else:
                # 留出一次管理窗轮询，确认它没有自动消失。
                root.after(200, inspect_and_confirm)

        def opened_page(_url):
            root.after(100, close_window)
            root.after(150, wait_for_stop)
            return True

        root.after(5000, root.destroy)
        root_factory = browser = None
        try:
            with patch.object(tk, "Tk", return_value=root) as root_factory, \
                    patch("groundstation.launcher.webbrowser.open", side_effect=opened_page) as browser:
                run_window(controller, Path("unused-test-log.log"))
            root_factory.return_value = None
            browser.side_effect = None
            self.assertTrue(controller.wait(2))
            self.assertEqual(controller.snapshot().phase, "error")
            self.assertTrue(observed.get("exists"))
            self.assertEqual(observed.get("关闭窗口"), "normal")
            self.assertEqual(observed.get("查看运行日志"), "normal")
            self.assertEqual(observed.get("打开地面站"), "disabled")
        finally:
            if root_factory is not None:
                root_factory.return_value = None
            if browser is not None:
                browser.side_effect = None
            controller.request_stop()
            self.assertTrue(controller.wait(3))
            try:
                root.destroy()
            except tk.TclError:
                pass
            root = None
            close_window = None
            opened_page = None
            wait_for_stop = None
            inspect_and_confirm = None
            gc.collect()


def window_gc_child():
    """子进程复现：关闭三个管理窗后，第一次额外 GC 必须发生在后台线程。"""
    if os.name == "nt":
        import ctypes
        # 失败时向父测试返回退出码，不弹 Windows 崩溃对话框阻塞测试。
        ctypes.windll.kernel32.SetErrorMode(0x0002 | 0x8000)
    import tkinter as tk
    import groundstation.launcher as launcher

    originals = tk.Tk, tk.PhotoImage, tk.StringVar, launcher.webbrowser.open
    references = []

    def hidden_root():
        value = originals[0]()
        value.withdraw()
        references.append(weakref.ref(value))
        value.after(5000, value.quit)
        return value

    def tracked_image(*args, **kwargs):
        value = originals[1](*args, **kwargs)
        references.append(weakref.ref(value))
        return value

    def tracked_variable(*args, **kwargs):
        value = originals[2](*args, **kwargs)
        references.append(weakref.ref(value))
        return value

    class ExistingCore:
        station_dir = STATION_DIR
        url = "http://127.0.0.1:1"
        alive = False

        def start(self):
            pass

        def snapshot(self):
            return LaunchStatus("existing", "已有核心", self.url)

    gc.disable()
    try:
        tk.Tk, tk.PhotoImage, tk.StringVar = hidden_root, tracked_image, tracked_variable
        launcher.webbrowser.open = lambda _url: True
        for _ in range(3):
            run_window(ExistingCore(), Path("unused-test-log.log"))
    finally:
        tk.Tk, tk.PhotoImage, tk.StringVar, launcher.webbrowser.open = originals
    # 此处不进行主线程补救回收：清理责任必须由生产 run_window 完成。
    collector = threading.Thread(target=gc.collect, name="post-window-background-gc")
    collector.start()
    collector.join(5)
    if collector.is_alive() or any(reference() is not None for reference in references):
        raise AssertionError("管理窗口退出后仍保留 Tk 对象或后台回收未完成")
    print("TK_BACKGROUND_GC_OK")


class WindowLifetimeTests(unittest.TestCase):
    def test_closed_windows_are_safe_for_later_background_collection(self):
        result = subprocess.run(
            [sys.executable, "-X", "utf8", "-B", str(Path(__file__).resolve()), "--window-gc-child"],
            capture_output=True, text=True, encoding="utf-8", timeout=25,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn("TK_BACKGROUND_GC_OK", result.stdout)
        self.assertNotIn("main thread is not in main loop", result.stderr)
        self.assertNotIn("Tcl_AsyncDelete", result.stderr)


if __name__ == "__main__":
    if "--window-gc-child" in sys.argv:
        window_gc_child()
    else:
        unittest.main()
