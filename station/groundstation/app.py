"""URGC FastAPI 状态、历史记录与显式启用的手动控制入口。"""

from __future__ import annotations

import asyncio
import logging
import os
import json
import uuid
from urllib.parse import urlsplit
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Optional

from fastapi import FastAPI, Request, Response, WebSocket, WebSocketDisconnect, HTTPException, Query
from fastapi.responses import FileResponse
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles

from .ethernet_link import EthernetRealtimeLink
from .gamepad_preview import GamepadPreview
from .models import SCHEMA_VERSION, utc_now_iso
from .state_store import StateStore
from .session_recorder import SessionRecorder, disabled_recording_snapshot
from .session_catalog import SessionCatalog
from .control_service import ManualControlService, ControlError
from .auv2_link import Auv2Link, Settings as Auv2Settings


LOGGER = logging.getLogger(__name__)


def _environment_flag(name: str, default: bool) -> bool:
    value = os.getenv(name)
    if value is None:
        return default
    return value.strip().lower() not in {"0", "false", "no", "off"}


def create_app(
    store: Optional[StateStore] = None,
    *,
    link_manager: Optional[EthernetRealtimeLink] = None,
    device_link_enabled: Optional[bool] = None,
    gamepad_preview: Optional[GamepadPreview] = None,
    control_enabled: Optional[bool] = None,
    session_catalog: Optional[SessionCatalog] = None,
) -> FastAPI:
    """创建可注入 StateStore 的应用，便于后续测试与核心集成。"""

    vehicle_mode = os.getenv("URGC_VEHICLE", "glider").lower()
    if vehicle_mode not in ("glider", "auv2"):
        raise ValueError("URGC_VEHICLE 仅支持 glider 或 auv2")
    auv = Auv2Settings.from_env() if vehicle_mode == "auv2" else None
    station_store = store or (StateStore(required_topics=("auv_estimator", "auv_attitude"))
                              if auv else StateStore())
    input_preview = gamepad_preview if gamepad_preview is not None else GamepadPreview(
        enabled=_environment_flag("URGC_GAMEPAD_ENABLED", True)
        and (not auv or auv.manual in ("pad", "dry", "execute"))
    )
    if device_link_enabled is None:
        device_link_enabled = _environment_flag("URGC_DEVICE_LINK_ENABLED", True)
    if auv:
        if link_manager is not None or control_enabled or _environment_flag("URGC_CONTROL_ENABLED", False):
            raise ValueError("AUV2 和滑翔机控制入口不得同时启用")
        link_manager = Auv2Link(station_store, auv, input_preview) if device_link_enabled else None
        control_enabled = False
    elif link_manager is None and device_link_enabled:
        link_manager = EthernetRealtimeLink(
            station_store,
            host=os.getenv("URGC_DEVICE_HOST", "192.168.57.100"),
            port=int(os.getenv("URGC_DEVICE_PORT", "8800")),
            raw_capture_enabled=_environment_flag("URGC_RAW_CAPTURE_ENABLED", False),
            recorder=(
                SessionRecorder(Path(os.getenv(
                    "URGC_LOG_DIR", str(Path(__file__).resolve().parents[1] / "logs" / "sessions")
                ))) if _environment_flag("URGC_RECORDING_ENABLED", True) else None
            ),
        )

    if control_enabled is None:
        control_enabled = _environment_flag("URGC_CONTROL_ENABLED", False)
    manual_control = ManualControlService(station_store, None if auv else link_manager, input_preview,
                                          enabled=control_enabled)
    # 在创建后台时保存配置。稍后再打开另一个 CMD 不会让已运行的核心切艇或切模式。
    if auv:
        launch_profile = auv.launch_profile()
    else:
        host, port = (link_manager.configured_endpoint if isinstance(link_manager, EthernetRealtimeLink)
                      else (os.getenv("URGC_DEVICE_HOST", "192.168.57.100"),
                            int(os.getenv("URGC_DEVICE_PORT", "8800"))))
        launch_profile = {"vehicle": "glider", "manual": "control" if manual_control.enabled else "off",
                          "host": host, "port": port}
    station_dir = Path(__file__).resolve().parents[1]
    catalog = session_catalog or SessionCatalog({
        "web": Path(os.getenv("URGC_LOG_DIR", str(station_dir / "logs" / "sessions"))),
        "cli": station_dir / "logs" / "control" / "experiments",
    }, active=getattr(link_manager, "recording_snapshot", None))

    async def public_state(snapshot):
        if auv and link_manager is not None:
            link_manager.decorate(snapshot)
        elif auv:
            snapshot["auv_manual"] = auv.idle_manual_status()
            snapshot["auv_echo"] = None
        snapshot["gamepad"] = input_preview.snapshot()
        snapshot["control"] = await asyncio.to_thread(manual_control.snapshot)
        if snapshot["control"]["calibration"]["enabled"]:
            snapshot["state"]["capabilities"]["worm_calibration"] = True
        if manual_control.enabled:
            snapshot["backend"]["mode"] = "manual_control"
            snapshot["state"]["command_capability"] = "manual"
            snapshot["state"]["capabilities"]["realtime_control"] = True
        return snapshot

    @asynccontextmanager
    async def lifespan(_application: FastAPI):
        _application.state.shutdown_errors = []
        try:
            input_preview.start()
            if link_manager is not None:
                link_manager.start()
            manual_control.start()
            yield
        finally:
            errors = _application.state.shutdown_errors

            def remember_error(message: str) -> None:
                if message not in errors:
                    errors.append(message)
                    LOGGER.error("%s", message)

            # 一个组件停止失败时仍要停止另一个组件，且保留错误供启动窗口展示。
            # 先在设备连接仍可用时停止控制，再关闭唯一接收者与记录器。
            components = (("手动控制", manual_control), ("设备链路", link_manager), ("手柄采样", input_preview))
            for label, component in components:
                if component is None:
                    continue
                try:
                    component.stop()
                except Exception as exc:
                    remember_error("{}停止失败：{}".format(label, str(exc) or type(exc).__name__))

            # stop 的有界 join 返回不代表 daemon 已结束；持有生命周期直到实际退出。
            while True:
                pending = False
                for label, component in components:
                    if component is None:
                        continue
                    try:
                        pending = bool(getattr(component, "shutdown_pending", False)) or pending
                    except Exception as exc:
                        remember_error("{}收尾状态读取失败：{}".format(label, str(exc) or type(exc).__name__))
                if not pending:
                    break
                await asyncio.sleep(0.1)

            if link_manager is not None:
                try:
                    read_recording = getattr(link_manager, "recording_snapshot", None)
                    recording = read_recording() if read_recording is not None else {}
                    if recording.get("status") == "error":
                        remember_error("会话记录未完整收尾：{}".format(
                            recording.get("last_error") or "请检查记录文件"))
                except Exception as exc:
                    remember_error("记录收尾状态读取失败：{}".format(str(exc) or type(exc).__name__))
            try:
                input_error = getattr(input_preview, "shutdown_error", None)
                if input_error:
                    remember_error(str(input_error))
                if manual_control.shutdown_error:
                    remember_error(manual_control.shutdown_error)
            except Exception as exc:
                remember_error("手柄收尾错误读取失败：{}".format(str(exc) or type(exc).__name__))

    app = FastAPI(
        title="UnderwaterRobotGroundControl",
        version="0.1.0",
        description="URGC 遥测与手动控制核心；常驻服务拥有唯一设备连接。",
        lifespan=lifespan,
    )
    app.state.station_store = station_store
    app.state.device_link = link_manager
    app.state.gamepad_preview = input_preview
    app.state.shutdown_errors = []
    app.state.manual_control = manual_control
    app.state.session_catalog = catalog

    # 仅允许本机 Vite 开发服务器跨域访问；正式构建由同一 FastAPI 进程托管。
    app.add_middleware(
        CORSMiddleware,
        allow_origins=["http://127.0.0.1:5173", "http://localhost:5173"],
        allow_credentials=False,
        allow_methods=["GET"],
        allow_headers=["*"],
    )

    power_button = bool(auv and auv.power_button and link_manager is not None)
    preview_reconnect = bool(auv and not power_button and auv.manual in ("pad", "sim")
                             and link_manager is not None)

    if power_button:
        @app.websocket("/api/v1/auv2/power")
        async def power_session(ws: WebSocket):
            # 浏览器只能确认这一次连接和退出。逐桨量、肩键、X 均从后台 XInput 采样，
            # 不允许网页传轴值、发解锁请求、修改目标主机，或自动恢复驾驶。
            local = {"127.0.0.1", "::1", "localhost"}
            scheme = "https" if ws.url.scheme == "wss" else "http"
            if (ws.client is None or ws.client.host not in local or ws.url.hostname not in local
                    or ws.headers.get("origin") != f"{scheme}://{ws.url.netloc}"):
                await ws.close(code=1008)
                return
            await ws.accept()
            owner = None
            incoming = None
            try:
                text = await asyncio.wait_for(ws.receive_text(), timeout=2.)
                body = json.loads(text) if len(text) <= 240 else None
                if not isinstance(body, dict) or set(body) != {"session_id", "attempt"}:
                    raise ValueError("只能确认当前艇况和回显编号")
                session, attempt = body["session_id"], body["attempt"]
                if not isinstance(session, str) or not session or type(attempt) is not int or attempt < 1:
                    raise ValueError("艇况或回显编号无效")
                # 网页收到 accepted 才会发送 keep。在读文件期间关闭或退出，
                # 要取消这次确认，不能等读完再开一个无人持有的动力会话。
                incoming = asyncio.create_task(ws.receive_text())
                owner = await link_manager.connect_power(session, attempt, cancelled=incoming.done)
                await ws.send_json({"accepted": True})
                while owner.shutdown_pending:
                    # 关闭页面或丢失网页连接也退出。此心跳只维持页面，不替代艇端 150 ms 检查。
                    event = await asyncio.wait_for(incoming, timeout=2.)
                    if event != "keep":
                        break
                    incoming = asyncio.create_task(ws.receive_text())
            except (WebSocketDisconnect, asyncio.TimeoutError, KeyError, RuntimeError):
                return
            except (ValueError, RecursionError) as exc:
                reason = str(exc) if type(exc) is ValueError else "动力连接请求格式错误"
                if incoming is None or not incoming.done():
                    await ws.send_json({"error": reason})
            finally:
                if owner is not None:
                    link_manager.exit_power(owner)
                if incoming is not None:
                    incoming.cancel()
                    await asyncio.gather(incoming, return_exceptions=True)
                try:
                    await ws.close()
                except (WebSocketDisconnect, RuntimeError):
                    pass

        @app.post("/api/v1/auv2/power/exit", status_code=202)
        async def power_exit(request: Request):
            # 任一本机同源工作台都可以停止，哪怕此时收不到新的遥测。
            local = {"127.0.0.1", "::1", "localhost"}
            if (request.client is None or request.client.host not in local
                    or request.url.hostname not in local
                    or request.headers.get("origin") != f"{request.url.scheme}://{request.url.netloc}"):
                raise HTTPException(403, "仅允许从本机 URGC 页面退出")
            link_manager.exit_power()
            return {"requested": True}

    if preview_reconnect:
        @app.post("/api/v1/auv2/gamepad/connect", status_code=202)
        async def reconnect_pad(request: Request, body: dict) -> dict:
            # 只允许本机同源页面发起。Vite 开发模式也通过已有 /api 代理，不放宽 CORS。
            loopback = {"127.0.0.1", "::1", "localhost"}
            if (request.client is None or request.client.host not in loopback
                    or request.url.hostname not in loopback
                    or request.headers.get("origin") != f"{request.url.scheme}://{request.url.netloc}"):
                raise HTTPException(403, "仅允许从本机 URGC 页面连接")
            session, attempt = body.get("session_id"), body.get("attempt")
            if (set(body) != {"session_id", "attempt"} or not isinstance(session, str)
                    or not session or type(attempt) is not int or attempt < 1):
                raise HTTPException(422, "需要当前艇况会话和回显连接编号")
            try:
                number = await asyncio.to_thread(link_manager.reconnect_pad, session, attempt)
            except ValueError as exc:
                raise HTTPException(409, str(exc)) from exc
            # 已受理不等于已连接，是否收到了回显仍以同一轮快照为准。
            return {"attempt": number}

    @app.get("/api/v1/health")
    async def health() -> dict:
        generation, snapshot = station_store.read()
        if auv and link_manager is not None:
            link_manager.decorate(snapshot)
        return {
            "status": "ok",
            "schema_version": SCHEMA_VERSION,
            "generated_at": utc_now_iso(),
            "service": "UnderwaterRobotGroundControl",
            "mode": "manual_control" if manual_control.enabled else snapshot["backend"]["mode"],
            "generation": generation,
            "device_link_status": snapshot["device_link"]["status"],
            "device_link_enabled": link_manager is not None,
            "launch_profile": launch_profile,
            "gamepad_enabled": bool(getattr(input_preview, "enabled", False)),
            "power_active": snapshot.get("auv_power", {}).get("phase", "preview") != "preview",
            "manual_restart_required": (not preview_reconnect and not power_button
                                        and snapshot.get("auv_manual", {}).get("restart_required", False)),
        }

    @app.get("/api/v1/state")
    async def state(response: Response) -> dict:
        response.headers["Cache-Control"] = "no-store"
        _generation, snapshot = station_store.read()
        return await public_state(snapshot)

    @app.get("/api/v1/input/gamepad")
    async def gamepad(response: Response) -> dict:
        response.headers["Cache-Control"] = "no-store"
        return input_preview.snapshot()

    @app.get("/api/v1/recording")
    async def recording() -> dict:
        return link_manager.recording_snapshot() if link_manager else disabled_recording_snapshot()

    @app.get("/api/v1/sessions")
    async def sessions(offset: int = Query(0, ge=0), limit: int = Query(50, ge=1, le=100)) -> dict:
        return await asyncio.to_thread(catalog.list, offset=offset, limit=limit)

    @app.get("/api/v1/sessions/{source}/{name}")
    async def session_detail(source: str, name: str) -> dict:
        try:
            return await asyncio.to_thread(catalog.detail, source, name)
        except FileNotFoundError:
            raise HTTPException(404, "未找到会话") from None

    @app.get("/api/v1/sessions/{source}/{name}/files/{filename}")
    async def session_file(source: str, name: str, filename: str):
        try:
            path = await asyncio.to_thread(catalog.file, source, name, filename)
        except FileNotFoundError:
            raise HTTPException(404, "未找到记录文件") from None
        return FileResponse(path, filename=path.name, media_type="application/octet-stream",
                            headers={"Cache-Control": "no-store"})

    @app.websocket("/api/v1/ws/control")
    async def websocket_control(websocket: WebSocket) -> None:
        if auv:
            # 该路由只服务 H7。AUV2 通过独立连接确认，网页不能发送杆量。
            await websocket.close(code=1008)
            return
        # 浏览器必须来自本机工作台；任意网站不能借本机端口发控制消息。
        try:
            origin = urlsplit(websocket.headers.get("origin", ""))
            origin_allowed = (origin.scheme in {"http", "https"}
                and origin.hostname in {"127.0.0.1", "localhost", "::1"}
                and not origin.path and not origin.query and not origin.fragment
                and origin.username is None
                and origin.port in {websocket.url.port or 80, 5173})
        except ValueError:
            origin_allowed = False
        if not origin_allowed:
            await websocket.close(code=1008)
            return
        owner = uuid.uuid4().hex
        await websocket.accept()
        try:
            await websocket.send_json({"type": "control.hello", "data": await asyncio.to_thread(manual_control.snapshot, owner)})
            while True:
                error = None
                calibration = False
                try:
                    text = await asyncio.wait_for(websocket.receive_text(), timeout=0.2)
                    if len(text) > 8192:
                        await websocket.close(code=1009)
                        return
                    message = json.loads(text)
                    calibration = isinstance(message, dict) and message.get("op") == "calibration"
                    await asyncio.to_thread(manual_control.handle, owner, message)
                except asyncio.TimeoutError:
                    pass
                except (ValueError, ControlError) as exc:
                    error = str(exc) or "控制消息格式错误"
                    if not calibration:
                        await asyncio.to_thread(manual_control.release, owner, error)
                result = {"type": "control.state", "error": error,
                          "data": await asyncio.to_thread(manual_control.snapshot, owner)}
                if calibration:
                    # 等待请求期间也会有周期性的 control.state；只有本条与动作一一对应。
                    result.update(type="calibration.result", request_id=message.get("request_id"))
                await websocket.send_json(result)
        except WebSocketDisconnect:
            return
        finally:
            await asyncio.to_thread(manual_control.release, owner, "控制连接已关闭")

    @app.websocket("/api/v1/ws/state")
    async def websocket_state(websocket: WebSocket) -> None:
        await websocket.accept()
        generation, snapshot = station_store.read()
        await public_state(snapshot)
        await websocket.send_json({"type": "state.snapshot", "data": snapshot})

        loop = asyncio.get_running_loop()
        auv_due = None
        try:
            while True:
                # 上一份快照已确认本次连接为 AUV2 时，用 50 ms 给 150 ms 的回显有效期留余量。
                # 旧艇、无身份、断线和来源冲突沿用 100 ms。这里只调整网页读数，不调设备收发。
                link = snapshot["device_link"]
                session = link["session_id"]
                vehicle = snapshot.get("vehicle")
                is_auv2 = (
                    link["status"] == "connected" and isinstance(session, str) and session.strip()
                    and isinstance(vehicle, dict) and vehicle.get("model") == "AUV2"
                    and vehicle.get("session_id") == session
                    and not any(
                        sample.get("session_id") == session
                        and sample.get("source") in ("ethernet_tcp", "cli_ethernet_tcp")
                        for sample in snapshot["telemetry"].values()
                    )
                )
                cycle_started = loop.time()
                if is_auv2:
                    # 按固定时刻取最新值，避免把每次序列化、发送和 Windows 唤醒延迟累加。
                    # 整拍已错过就重新计时，不追发旧帧。取数和推送都在同一个协程中。
                    if auv_due is None or auv_due <= cycle_started:
                        auv_due = cycle_started + 0.05
                    await asyncio.sleep(auv_due - cycle_started)
                    auv_due += 0.05
                else:
                    auv_due = None
                    await asyncio.to_thread(station_store.wait_for_change, generation, 0.1)
                    # 旧艇的遥测提前唤醒也要等到本周期结束。重新读数不增加 generation。
                    await asyncio.sleep(max(0.0, 0.1 - (loop.time() - cycle_started)))
                next_generation, snapshot = station_store.read()
                await public_state(snapshot)
                if next_generation != generation:
                    generation = next_generation
                    await websocket.send_json(
                        {"type": "state.snapshot", "data": snapshot}
                    )
                else:
                    await websocket.send_json(
                        {
                            "type": "heartbeat",
                            "generated_at": snapshot["generated_at"],
                            "generation": generation,
                            "data": snapshot,
                        }
                    )
        except WebSocketDisconnect:
            return

    frontend_dist = Path(__file__).resolve().parents[1] / "frontend" / "dist"
    if frontend_dist.is_dir():
        # API/WS 路由必须先注册，最后才把根路径交给单页应用。
        app.mount("/", StaticFiles(directory=str(frontend_dist), html=True), name="frontend")
    else:

        @app.get("/", include_in_schema=False)
        async def root() -> dict:
            return {
                "service": "UnderwaterRobotGroundControl",
                "short_name": "URGC",
                "mode": "read_only_telemetry",
                "frontend": "not_built",
                "state_url": "/api/v1/state",
                "docs_url": "/docs",
            }

    return app


app = create_app()
