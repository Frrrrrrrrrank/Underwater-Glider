"""URGC 本机启动管理：复用既有核心，或托管一个可正常退出的核心。"""

from __future__ import annotations

import http.client
import gc
import importlib
import json
import logging
import os
import socket
import sys
import threading
import time
import webbrowser
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any, Callable, Optional


STATION_DIR = Path(__file__).resolve().parents[1]
HOST = "127.0.0.1"
PORT = 8000
SERVICE_NAME = "UnderwaterRobotGroundControl"
HEALTH_SCHEMA_VERSION = 1
LOGGER = logging.getLogger(__name__)


def _requested_flag(name: str, default: bool) -> bool:
    raw = os.getenv(name)
    return default if raw is None else raw.strip().lower() not in {"0", "false", "no", "off"}


def requested_profile() -> dict:
    """按这次启动的环境解析目标，不导入 app 或创建网络、手柄线程。"""
    vehicle = os.getenv("URGC_VEHICLE", "glider").lower()
    control = _requested_flag("URGC_CONTROL_ENABLED", False)
    if vehicle == "auv2":
        if control:
            raise ValueError("AUV2 和滑翔机控制入口不得同时启用")
        from .auv2_link import Settings
        return Settings.from_env().launch_profile()
    if vehicle != "glider":
        raise ValueError("URGC_VEHICLE 仅支持 glider 或 auv2")
    return {"vehicle": vehicle, "manual": "control" if control else "off",
            "host": os.getenv("URGC_DEVICE_HOST", "192.168.57.100"),
            "port": int(os.getenv("URGC_DEVICE_PORT", "8800"))}


def _match_running_core(data: dict) -> str:
    """旧核心没有艇型或已结束操纵时不能复用。只报告原因，不对它发退出或接管指令。"""
    profile = data.get("launch_profile")
    if not isinstance(profile, dict):
        return "legacy"
    expected = requested_profile()
    if any(type(profile.get(key)) is not type(value) or profile[key] != value
           for key, value in expected.items()):
        return "mismatch"
    if data.get("device_link_enabled") is not _requested_flag("URGC_DEVICE_LINK_ENABLED", True):
        return "mismatch"
    needs_pad = (expected["vehicle"] == "glider" or expected["manual"] in ("pad", "dry", "execute"))
    if data.get("gamepad_enabled") is not (needs_pad and _requested_flag("URGC_GAMEPAD_ENABLED", True)):
        return "mismatch"
    if expected["vehicle"] == "auv2":
        if data.get("power_active"):
            return "power_active"
        if data.get("manual_restart_required") is not False:
            return "ended"
    return "urgc"


def probe_health(port: int, timeout_s: float = 0.4, *, match_launch: bool = False) -> str:
    """仅直连本机，不跟随代理/重定向；区分 URGC、其他服务与尚未应答。"""
    connection = http.client.HTTPConnection(HOST, port, timeout=timeout_s)
    try:
        connection.request("GET", "/api/v1/health", headers={"Connection": "close"})
        response = connection.getresponse()
        payload = response.read(65537)
        if response.status != 200 or len(payload) > 65536:
            return "other"
        try:
            data = json.loads(payload)
        except (ValueError, UnicodeError):
            return "other"
        if (isinstance(data, dict) and data.get("service") == SERVICE_NAME
                and type(data.get("schema_version")) is int
                and data["schema_version"] == HEALTH_SCHEMA_VERSION
                and data.get("status") == "ok"):
            return _match_running_core(data) if match_launch else "urgc"
        return "other"
    except (OSError, http.client.HTTPException):
        return "unreachable"
    finally:
        connection.close()


def validate_installation(station_dir: Path) -> None:
    """缺少依赖或前端成品时直接给出可操作的错误，不启动设备线程。"""
    if not (station_dir / "frontend" / "dist" / "index.html").is_file():
        raise RuntimeError("未找到网页成品。请在 station/frontend 执行 npm run build。")
    for name in ("uvicorn", "fastapi"):
        try:
            importlib.import_module(name)
        except ImportError as exc:
            raise RuntimeError(
                "地面站依赖不完整。请在 station 执行：\n"
                r".\.venv\Scripts\python.exe -m pip install -r groundstation/requirements.txt"
            ) from exc


def make_server(port: int) -> Any:
    """关闭 Uvicorn 的终端日志配置，以兼容 pythonw 的空 stdout/stderr。"""
    import uvicorn
    from .app import app

    return uvicorn.Server(uvicorn.Config(
        # 保留显式应用对象，退出后读取 lifespan 汇总的收尾错误。
        app, host=HOST, port=port, workers=1,
        # Windows 上同时关网页和核心时，当前 Uvicorn 的自动实现可能重复发关闭帧，
        # 抛出 InvalidState 并打断 lifespan 收尾。AUV2 双击入口使用已验证的 websockets 实现。
        ws="websockets" if os.getenv("URGC_VEHICLE", "glider").lower() == "auv2" else "auto",
        log_config=None, log_level="info", access_log=False,
        lifespan="on", timeout_graceful_shutdown=5,
    ))


@dataclass(frozen=True)
class LaunchStatus:
    phase: str
    message: str
    url: str


class CoreController:
    """后台管理启动/停止；不依赖 Tk，便于无设备的回环集成测试。"""

    def __init__(self, station_dir: Path = STATION_DIR, *, port: int = PORT,
                 startup_timeout_s: float = 15.0, reuse_timeout_s: float = 3.0,
                 server_factory: Callable[[int], Any] = make_server,
                 preflight: Callable[[Path], None] = validate_installation,
                 health_probe: Optional[Callable[[int], str]] = None) -> None:
        if type(port) is not int or not 0 <= port <= 65535:
            raise ValueError("端口必须是 0～65535 的整数")
        if startup_timeout_s <= 0 or reuse_timeout_s < 0:
            raise ValueError("启动等待时间必须大于零，复用等待时间不得为负")
        self.station_dir = Path(station_dir)
        self.port = port
        self._startup_timeout_s = startup_timeout_s
        self._reuse_timeout_s = reuse_timeout_s
        self._server_factory = server_factory
        self._preflight = preflight
        # 自己持有监听套接字时只检查启动完成。端口已占用时必须核对别的进程实际使用的配置。
        self._health_probe = health_probe or probe_health
        self._reuse_probe = health_probe or (lambda port: probe_health(port, match_launch=True))
        self._lock = threading.Lock()
        self._status = LaunchStatus("idle", "准备启动", self.url)
        self._worker: Optional[threading.Thread] = None
        self._server: Any = None
        self._stop_requested = threading.Event()
        self._finished = threading.Event()
        self._failed = False

    @property
    def url(self) -> str:
        return "http://{}:{}".format(HOST, self.port)

    @property
    def alive(self) -> bool:
        return self._worker is not None and self._worker.is_alive()

    def snapshot(self) -> LaunchStatus:
        with self._lock:
            return self._status

    def _set_status(self, phase: str, message: str) -> None:
        with self._lock:
            self._status = LaunchStatus(phase, message, self.url)

    def _fail(self, message: str) -> None:
        self._failed = True
        LOGGER.error(message)
        self._set_status("error", message)

    def start(self) -> None:
        # 一个管理窗只负责一次启动；再次打开 URGC.cmd 会创建新的管理窗。
        if self._worker is not None:
            return
        self._set_status("starting", "正在启动核心…")
        self._worker = threading.Thread(target=self._run, name="urgc-core", daemon=False)
        self._worker.start()

    def request_stop(self) -> None:
        self._stop_requested.set()
        server = self._server
        # Uvicorn 启动途中直接置 should_exit 可能跳过 lifespan.shutdown；
        # 因此先登记请求，待 startup 完整结束后由观察线程提交退出。
        if server is not None and server.started:
            server.should_exit = True
        if self.alive and not self._failed:
            self._set_status("stopping", "正在退出核心并收尾记录…")

    def wait(self, timeout_s: float) -> bool:
        if self._worker is not None:
            self._worker.join(timeout_s)
        return not self.alive

    def _reuse_existing(self) -> bool:
        self._set_status("starting", "正在检查已运行的核心…")
        deadline = time.monotonic() + self._reuse_timeout_s
        while not self._stop_requested.is_set():
            result = self._reuse_probe(self.port)
            if result == "urgc":
                self._set_status("existing", "核心已在运行，正在打开网页。")
                return True
            if result in ("legacy", "mismatch", "ended", "power_active"):
                reason = {
                    "legacy": "已运行的旧版 URGC 无法核对艇型。",
                    "mismatch": "已运行的 URGC 与本次艇型、地址或手柄模式不一致。",
                    "ended": "本次操纵已结束，原后台只能继续看艇况。",
                    "power_active": "已有 AUV2 动力会话。请先在原页面退出动力并核对停止回执。",
                }[result]
                self._fail(reason if result == "power_active" else reason +
                           "请在原管理窗口点「退出核心」，或在原终端按 Ctrl+C，再双击本入口。仅关网页无效。")
                return False
            if result == "other" or time.monotonic() >= deadline:
                break
            self._stop_requested.wait(0.1)
        if self._stop_requested.is_set():
            self._set_status("stopped", "已取消启动")
        else:
            self._fail("端口 {} 已被占用，且未确认是 URGC。请检查原有程序。".format(self.port))
        return False

    def _watch_startup(self) -> None:
        deadline = time.monotonic() + self._startup_timeout_s
        while not self._finished.wait(0.05):
            server = self._server
            if server is None:
                continue
            if server.started:
                if self._stop_requested.is_set():
                    server.should_exit = True
                    return
                if self._health_probe(self.port) == "urgc":
                    if self._stop_requested.is_set():
                        server.should_exit = True
                    else:
                        profile = requested_profile()
                        if profile["vehicle"] == "auv2":
                            mode = {"pad": "Windows 手柄回显，槽位 " + str(profile["pad_index"]),
                                    "sim": "模拟输入回显", "off": "仅接收艇况",
                                    "dry": "独立空跑", "execute": "执行模式"}[profile["manual"]]
                            if profile.get("power_button"):
                                mode = f"手柄槽位 {profile['pad_index']} · 网页管理动力"
                            self._set_status("running", f"AUV2 · {profile['host']} · {mode}")
                        else:
                            mode = "允许手动控制" if profile["manual"] == "control" else "只读"
                            self._set_status("running", f"Glider · 核心运行中 · {mode}")
                    return
            if not self._failed and time.monotonic() >= deadline:
                self._fail("启动等待超时，正在等待核心收尾；详情见运行日志。")
                self.request_stop()

    def _run(self) -> None:
        listener: Optional[socket.socket] = None
        try:
            if self._stop_requested.is_set():
                self._set_status("stopped", "已取消启动")
                return
            listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            try:
                listener.bind((HOST, self.port))
                listener.listen(128)
            except OSError:
                listener.close()
                listener = None
                self._reuse_existing()
                return
            self.port = listener.getsockname()[1]
            self._preflight(self.station_dir)
            if self._stop_requested.is_set():
                self._set_status("stopped", "已取消启动")
                return
            self._server = self._server_factory(self.port)
            watcher = threading.Thread(target=self._watch_startup,
                                       name="urgc-startup-watch", daemon=True)
            watcher.start()
            LOGGER.info("启动本机核心 %s", self.url)
            self._server.run(sockets=[listener])
            application = getattr(getattr(self._server, "config", None), "app", None)
            shutdown_errors = getattr(getattr(application, "state", None), "shutdown_errors", [])
            if shutdown_errors:
                self._fail("核心已退出，但收尾有错误：\n" + "\n".join(str(item) for item in shutdown_errors))
            elif not self._failed:
                if self._stop_requested.is_set():
                    self._set_status("stopped", "核心已退出")
                else:
                    self._fail("核心启动失败或意外退出，请查看运行日志。")
        except BaseException as exc:
            # Uvicorn 导入/启动失败也可能抛 SystemExit；同样交还窗口显示。
            LOGGER.exception("核心启动或运行失败")
            self._fail(str(exc) or type(exc).__name__)
        finally:
            if listener is not None:
                listener.close()
            self._finished.set()


def configure_logging(station_dir: Path) -> Path:
    """每次启动单独留日志，pythonw 下的异常也有可查看位置。"""
    directory = station_dir / "logs" / "launcher"
    directory.mkdir(parents=True, exist_ok=True)
    filename = "urgc_{}_{}.log".format(datetime.now().strftime("%Y%m%d_%H%M%S_%f"), os.getpid())
    path = directory / filename
    stream = path.open("x", encoding="utf-8", buffering=1)
    if sys.stdout is None:
        sys.stdout = stream
    if sys.stderr is None:
        sys.stderr = stream
    logging.basicConfig(level=logging.INFO, stream=stream,
                        format="%(asctime)s %(levelname)s %(name)s: %(message)s", force=True)
    return path


def show_fatal_error(message: str) -> None:
    """Tk 本身不可用时，Windows 仍能显示启动失败原因。"""
    if os.name == "nt":
        import ctypes
        ctypes.windll.user32.MessageBoxW(None, message, "URGC 启动失败", 0x10)
    elif sys.stderr is not None:
        print(message, file=sys.stderr)


class _LauncherWindow:
    """主线程独占全部 Tk 对象，退出时逐项释放，不依赖任意线程的 GC。"""

    def __init__(self, controller: CoreController, log_path: Path) -> None:
        self.controller = controller
        self.log_path = log_path
        self.root = None
        self.icon = None
        self.status_text = None
        self.url_text = None
        self.hint_text = None
        self.buttons = None
        self.open_button = None
        self.stop_button = None
        self.closing = False
        self.close_started = 0.0
        self.opened = False

    def run(self) -> None:
        import tkinter as tk

        self.root = tk.Tk()
        self.root.title("URGC")
        self.root.geometry("500x300")
        self.root.minsize(460, 280)
        self.root.configure(bg="#080808")
        self.root.option_add("*Font", ("Microsoft YaHei", 10))
        icon_path = self.controller.station_dir / "frontend" / "dist" / "Redbird.png"
        if icon_path.is_file():
            try:
                self.icon = tk.PhotoImage(master=self.root, file=str(icon_path))
                self.root.iconphoto(True, self.icon)
            except tk.TclError:
                LOGGER.warning("无法加载 Redbird 窗口图标", exc_info=True)
        tk.Label(self.root, text="URGC", font=("Microsoft YaHei", 20, "bold"),
                 bg="#352044", fg="white", anchor="w", padx=18, pady=10).pack(fill="x")
        self.status_text = tk.StringVar(master=self.root, value="正在启动核心…")
        tk.Label(self.root, textvariable=self.status_text, bg="#080808", fg="#eeeeee",
                 anchor="w", justify="left", wraplength=455).pack(fill="x", padx=18, pady=(15, 5))
        self.hint_text = tk.StringVar(master=self.root, value="关闭此窗口将退出核心。网页可以单独关闭。")
        tk.Label(self.root, textvariable=self.hint_text,
                 bg="#080808", fg="#a0a0a0", anchor="w").pack(fill="x", padx=18)
        self.url_text = tk.StringVar(master=self.root, value=self.controller.url)
        tk.Label(self.root, textvariable=self.url_text, bg="#080808", fg="#79b0db",
                 anchor="w").pack(fill="x", padx=18, pady=5)
        self.buttons = tk.Frame(self.root, bg="#080808")
        self.buttons.pack(side="bottom", fill="x", padx=18, pady=15)
        self.open_button = tk.Button(self.buttons, text="打开地面站", command=self.open_page, state="disabled")
        self.open_button.pack(side="left")
        tk.Button(self.buttons, text="查看运行日志", command=self.open_log).pack(side="left", padx=8)
        self.stop_button = tk.Button(self.buttons, text="退出核心", command=self.close_window)
        self.stop_button.pack(side="right")
        self.root.protocol("WM_DELETE_WINDOW", self.close_window)
        self.controller.start()
        self.root.after(100, self.poll)
        self.root.mainloop()

    def open_page(self) -> bool:
        try:
            if webbrowser.open(self.controller.url):
                return True
        except Exception:
            LOGGER.exception("打开浏览器失败")
        self.status_text.set("未能自动打开浏览器，请手动访问下面的网址。")
        return False

    def show_exit_error(self) -> None:
        self.closing = False
        self.status_text.set(self.controller.snapshot().message)
        self.open_button.configure(state="disabled")
        self.stop_button.configure(text="关闭窗口", state="normal")

    def close_window(self) -> None:
        if not self.controller.alive:
            if self.closing and self.controller.snapshot().phase == "error":
                # 收尾失败先展示结果；再次关闭才作为用户确认。
                self.show_exit_error()
                return
            self.root.quit()
            return
        self.closing = True
        self.close_started = time.monotonic()
        self.controller.request_stop()
        self.stop_button.configure(state="disabled")

    def open_log(self) -> None:
        try:
            os.startfile(str(self.log_path))
        except OSError as exc:
            LOGGER.exception("打开运行日志失败")
            self.status_text.set("无法打开日志：{}".format(exc))

    def poll(self) -> None:
        state = self.controller.snapshot()
        self.url_text.set(state.url)
        if not self.opened or self.closing or state.phase not in {"running", "existing"}:
            self.status_text.set(state.message)
        if state.phase in {"running", "existing"} and not self.closing:
            self.open_button.configure(state="normal")
            if state.phase == "existing":
                self.hint_text.set("已有核心请从原启动入口退出。")
            if not self.opened:
                self.opened = True
                if self.open_page() and state.phase == "existing":
                    self.root.quit()
                    return
            if state.phase == "existing":
                self.stop_button.configure(text="关闭窗口")
        if self.closing:
            if not self.controller.alive:
                if state.phase == "error":
                    self.show_exit_error()
                else:
                    self.root.quit()
                    return
            elif time.monotonic() - self.close_started > 10:
                self.status_text.set("退出尚未完成，正在等待记录/连接收尾。可查看运行日志。")
        elif state.phase in {"error", "stopped"} and not self.controller.alive:
            self.open_button.configure(state="disabled")
            self.stop_button.configure(text="关闭窗口", state="normal")
        self.root.after(100, self.poll)

    def dispose(self) -> None:
        """取消 Tcl 回调并在创建线程释放图像/变量，随后销毁唯一解释器。"""
        import tkinter as tk

        if self.controller.alive:
            self.controller.request_stop()
        if self.root is not None:
            try:
                for timer in self.root.tk.splitlist(self.root.tk.call("after", "info")):
                    self.root.after_cancel(timer)
            except tk.TclError:
                # 外部关闭已经销毁窗口时仍需释放剩余 Python 资源。
                pass
            self.icon = None
            self.status_text = None
            self.url_text = None
            self.hint_text = None
            try:
                self.root.destroy()
            except tk.TclError:
                pass
        self.open_button = None
        self.stop_button = None
        self.buttons = None
        self.root = None


def run_window(controller: CoreController, log_path: Path) -> None:
    if threading.current_thread() is not threading.main_thread():
        raise RuntimeError("URGC 管理窗口必须在主线程运行")
    window = _LauncherWindow(controller, log_path)
    try:
        window.run()
    finally:
        window.dispose()
        # 解释器引用已断开；残余 Tk 包装器也在主线程回收，不留给收包线程。
        window = None
        gc.collect()


def main() -> int:
    log_path: Optional[Path] = None
    try:
        log_path = configure_logging(STATION_DIR)
        run_window(CoreController(), log_path)
        return 0
    except Exception as exc:
        LOGGER.exception("启动管理窗口失败")
        message = "无法启动 URGC：{}".format(exc)
        if log_path is not None:
            message += "\n日志：{}".format(log_path)
        show_fatal_error(message)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
