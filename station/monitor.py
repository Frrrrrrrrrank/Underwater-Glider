#!/usr/bin/env python3
"""第二终端只读面板：只向本机快照桥发送 GET，不接触设备连接或控制命令。"""

from __future__ import annotations

import argparse
from collections.abc import Mapping
from http.client import HTTPException
import json
import math
import os
import shutil
import sys
import time
import unicodedata
from urllib.error import URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener


try:
    from .gps_telemetry import ugps_invalid_fields
    from .ekf_telemetry import (ekf_gps_invalid_fields, ekf_baro_invalid_fields,
                                EKF_GPS_STALE_MS, EKF_BARO_STALE_MS, format_ekf_pressure)
except ImportError:
    from gps_telemetry import ugps_invalid_fields
    from ekf_telemetry import (ekf_gps_invalid_fields, ekf_baro_invalid_fields,
                               EKF_GPS_STALE_MS, EKF_BARO_STALE_MS, format_ekf_pressure)


DEFAULT_PORT = 8801
DEFAULT_URL = f"http://127.0.0.1:{DEFAULT_PORT}/snapshot"
REFRESH_SECONDS = 0.2
MAX_SNAPSHOT_BYTES = 256 * 1024

_LINK_NAMES = {
    "connected": "已连接", "waiting": "等待板端", "disconnected": "已断开",
    "stopped": "未启动", "error": "链路错误",
}
_PID_MODES = {0: "OFF", 1: "PITCH_HOLD", 2: "DEPTH_CASCADE"}
_PID_PHASES = {0: "下潜", 1: "上浮"}
_PID_FAULTS = {
    0: "无", 1: "未ARM", 2: "命令超时", 3: "参数无效", 4: "参数CRC不符",
    5: "EKF无效", 6: "深度过期", 7: "命令无效", 8: "算法拒绝", 9: "位移无效",
}
_CORE_FAULTS = {
    0: "无", 1: "未ARM", 2: "EKF无效", 3: "配置无效", 4: "命令无效",
    5: "周期无效", 6: "深度无效", 7: "位移无效",
}
_PITCH_STATES = {0: "未校准", 1: "趋近机头", 2: "退出机头", 3: "完成", 4: "失败"}
_ROLL_STATES = {
    0: "未校准", 1: "趋近PB3", 2: "退出PB3", 3: "趋近PB5",
    4: "退出PB5", 5: "返回50%", 6: "完成", 7: "失败",
}
_CALIB_STATES = {0: "未校准", 1: "校准中", 2: "双轴完成", 3: "失败", 4: "已取消"}
_CALIB_FAILURES = {0: "无", 1: "pitch失败", 2: "roll失败", 3: "已取消", 4: "PID接管"}
_RDSS_RESULTS = {
    0: "空闲", 1: "待发", 2: "等待模块回执", 3: "模块确认",
    4: "模块拒绝", 5: "回执超时", 6: "UART错误",
}
_INVALID_REASONS = {
    "non_finite": "非有限数", "ekf_not_valid": "EKF无效",
    "worm_feedback_stale": "反馈过期", "worm_feedback_unknown": "反馈状态未知",
    "worm_span_invalid": "跨度无效", "worm_span_unknown": "跨度状态未知",
    "worm_reference_unavailable": "无有效参考", "roll_reference_invalid": "未标定",
    "roll_reference_unknown": "参考未知", "battery_invalid": "电池数据无效",
    "battery_sample_stale": "采样过期", "battery_sample_age_unknown": "采样年龄未知",
    "local_fix_unavailable": "无缓存定位", "target_coordinate_unavailable": "目标无效",
    "coordinate_out_of_range": "坐标无效",
    "gps_origin_unavailable": "无地理原点", "gps_not_anchored": "尚未锚定",
    "gps_covariance_unavailable": "协方差无效", "gps_measurement_unavailable": "无有效测量",
    "gps_innovation_unavailable": "无有效创新", "gps_never_fused": "尚未融合",
    "gps_age_unknown": "年龄未知",
    "gps_velocity_untrusted": "速度尚不可信",
    "gps_velocity_measurement_unavailable": "无有效速度测量",
    "gps_velocity_covariance_unavailable": "速度协方差无效",
    "gps_velocity_innovation_unavailable": "无有效速度创新",
    "gps_recovery_unavailable": "尚无恢复记录",
    "gps_recovery_value_unavailable": "该恢复值无效",
    "gps_not_reported": "旧协议未上报", "gps_measurement_stale": "定位历史值",
    "imu_baro_not_reported": "旧协议未上报", "imu_baro_unavailable": "无有效气压",
    "imu_baro_invalid_value": "气压数值无效", "imu_baro_stale": "气压历史值",
    "imu_baro_age_unknown": "气压年龄未知",
}


def _mapping(value):
    return value if isinstance(value, Mapping) else {}


def _number(value):
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _missing(reason):
    return f"--（{reason}）"


def _rudder_lines(snapshot, error):
    """只在有发送记录时占一行；保留指令与历史状态。"""
    link = _mapping(_mapping(snapshot).get("device_link"))
    command = _mapping(_mapping(_mapping(snapshot).get("commands")).get("rudder"))
    if not command:
        return []
    angle, age = command.get("angle_deg"), command.get("age_ms")
    reason = ("接口不可用" if error else
              "旧连接记录" if command.get("session_id") != link.get("session_id") else
              "数值无效" if not _number(angle) or abs(angle) > 45 else "")
    if reason:
        return [f"尾舵指令：--  {reason}"]
    status = ("历史/断开" if link.get("status") != "connected" else
              "已发送" if command.get("fresh") is True else "历史/超龄")
    authority = "释放" if command.get("eth_control_flag") == 0 else "直控"
    age_text = f"{age:.0f}ms" if _number(age) and age >= 0 else "--"
    return [f"尾舵指令：{angle:+.2f}°  {authority}  {status}  {age_text}"]


class _Topic:
    """按字段判断有效性，不能因为 pitch 无效就抹掉独立有效的 roll。"""

    def __init__(self, snapshot, name, error):
        self.link = _mapping(_mapping(snapshot).get("device_link"))
        self.sample = _mapping(_mapping(_mapping(snapshot).get("telemetry")).get(name))
        self.data = _mapping(self.sample.get("data"))
        self.invalid = _mapping(self.sample.get("invalid_fields"))
        if error or not isinstance(snapshot, Mapping):
            self.reason = "接口不可用"
        elif self.link.get("status") != "connected":
            self.reason = "板端未连接"
        elif not self.sample:
            self.reason = "未收到"
        elif self.sample.get("fresh") is not True:
            self.reason = "数据过期"
        elif (self.link.get("session_id") is not None and
              self.sample.get("session_id") != self.link.get("session_id")):
            self.reason = "旧连接数据"
        else:
            self.reason = ""

    def field(self, name, formatter=str, gate=""):
        reason = self.reason or gate
        if not reason and name in self.invalid:
            invalid = self.invalid[name]
            reason = _INVALID_REASONS.get(invalid, "字段无效") if isinstance(invalid, str) else "字段无效"
        value = self.data.get(name)
        if not reason:
            reason = "未上报" if value is None else ""
        if not reason and not _number(value):
            reason = "数值无效"
        if reason:
            return _missing(reason)
        return formatter(value)

    def enum(self, name, choices, gate=""):
        def label(value):
            if int(value) != value:
                return _missing("枚举无效")
            return choices.get(int(value), f"未知({int(value)})")
        return self.field(name, label, gate)

    def age(self):
        if self.reason:
            return self.reason
        age = self.sample.get("age_ms")
        quality = _mapping(self.sample.get("quality")).get("status")
        label = {"valid": "有效", "invalid": "部分无效", "unknown": "质量未知"}.get(quality, "质量未知")
        return f"{int(age)}ms/{label}" if _number(age) and age >= 0 else f"年龄未知/{label}"



_GPS_STATES = {0: "等待定位", 1: "质量观察", 2: "融合中", 3: "失锁推算",
               4: "重新捕获", 5: "等待EKF"}
_GPS_STATES_V2 = {0: "等待定位", 1: "仅位置锚定", 2: "连续跟踪", 3: "推算不可信",
                  4: "重新捕获", 5: "等待EKF"}


def _ekf_sensor_topic(snapshot, error):
    """使用 UGEKF 自身快照与质量；仅样本超龄可显示为历史，断链仍由 _Topic 隐藏。"""
    topic = _Topic(snapshot, "ugekf", error)
    topic.invalid = {name: reason for name, reason in topic.invalid.items()
                     if reason not in ("gps_measurement_stale", "imu_baro_stale")}
    for rule in (ekf_gps_invalid_fields, ekf_baro_invalid_fields):
        for field, reason in rule(topic.data, include_stale=False).items():
            topic.invalid.setdefault(field, reason)
    return topic


def _value(topic, name, formatter=str, gate=""):
    """保留字段有效性判断，将重复的缺值说明缩成占位符。"""
    text = topic.field(name, formatter, gate)
    return "--" if text.startswith("--") else text


def _enum(topic, name, choices, gate=""):
    text = topic.enum(name, choices, gate)
    return "--" if text.startswith("--") else text


def _position_topic(snapshot, error):
    """优先使用 UGEKF 定位；旧固件整组回退到 UGPS，避免混用原点。"""
    topic = _ekf_sensor_topic(snapshot, error)
    gps = _Topic(snapshot, "ugps", error)
    if topic.data.get("gps_flags") is not None or not gps.sample:
        return topic
    aliases = {
        "gps_lat_e7": "lat_e7", "gps_lon_e7": "lon_e7",
        "gps_n": "meas_n_mm", "gps_e": "meas_e_mm",
        "pN": "est_n_mm", "pE": "est_e_mm", "gps_flags": "flags",
        "gps_state": "state", "gps_origin_id": "origin_id",
        "gps_rx_age_ms": "rx_age_ms", "gps_fuse_age_ms": "fuse_age_ms",
    }
    invalid = dict(gps.invalid)
    invalid.update(ugps_invalid_fields(gps.data))
    original = gps.data
    gps.data = {name: original.get(source) for name, source in aliases.items()}
    gps.invalid = {name: invalid[source] for name, source in aliases.items() if source in invalid}
    for name in ("gps_n", "gps_e", "pN", "pE"):
        if _number(gps.data[name]):
            gps.data[name] /= 1000
    # UGPS 的水平估计有效性已由自身 flags 判断，不混用另一帧的 EKF 标志。
    gps.data["fl"] = 2
    gps.data["_states"] = _GPS_STATES_V2 if original.get("schema") == 2 else _GPS_STATES
    return gps


def _ekf_position_lines(snapshot, error):
    """定位最多四行；没有有效坐标时合并成一行状态。"""
    topic = _position_topic(snapshot, error)
    data = topic.data
    if topic.reason:
        return [f"GPS：{topic.reason}"]
    flags, fl = data.get("gps_flags"), data.get("fl")
    age, fused = data.get("gps_rx_age_ms"), data.get("gps_fuse_age_ms")
    historical = not _number(age) or age > EKF_GPS_STALE_MS or data.get("gps_state") in (3, 4)
    gate = "" if type(fl) is int and fl & 2 else "EKF无效"
    state = _enum(topic, "gps_state", data.get("_states", _GPS_STATES_V2))
    latitude = _value(topic, "gps_lat_e7", lambda n: f"{n / 1e7:+.7f}°")
    longitude = _value(topic, "gps_lon_e7", lambda n: f"{n / 1e7:+.7f}°")
    n = _value(topic, "pN", lambda n: f"{n:+.3f}", gate)
    e = _value(topic, "pE", lambda n: f"{n:+.3f}", gate)
    if latitude == longitude == n == e == "--":
        return [f"GPS：{state if state != '--' else '未上报'}  定位/水平位置暂无有效数据"]
    anchored = type(flags) is int and flags & 2
    aiding = (anchored and flags & 4 and data.get("gps_state") in (1, 2)
              and _number(fused) and 0 <= fused <= 5000)
    label = gate or ("原点未知" if flags is None else "未锚定" if not anchored else
                     "辅助" if aiding else "推算")
    lines = [f"GPS：{state}  原点={_value(topic, 'gps_origin_id')}  "
             f"接收={_value(topic, 'gps_rx_age_ms', lambda n: f'{n}ms')}  "
             f"融合={_value(topic, 'gps_fuse_age_ms', lambda n: f'{n}ms')}"]
    if latitude != "--" or longitude != "--":
        lines.append(f"GPS经纬度：{latitude}, {longitude}  {'历史' if historical else '当前'}")
    lines.append(f"EKF XY(m 北/东)：{n}, {e}  {label}")
    gn, ge = (_value(topic, name, lambda n: f"{n:+.3f}") for name in ("gps_n", "gps_e"))
    if gn != "--" or ge != "--":
        lines.append(f"GPS XY(m 北/东)：{gn}, {ge}  {'历史' if historical else '当前'}")
    return lines


def _imu_baro_lines(snapshot, error):
    """四个气压原值合并为两行，年龄用于区分当前与历史。"""
    topic = _ekf_sensor_topic(snapshot, error)
    if topic.reason:
        return [f"IMU气压：{topic.reason}"]
    values = [_value(topic, name, lambda n: f"{n:.3f}") for name in (
        "imu_baro_pressure", "imu_baro_pressure_contrast", "imu_baro_temperature", "imu_baro_height")]
    if all(value == "--" for value in values):
        return ["IMU气压：" + ("未上报" if topic.data.get("imu_baro_valid") is None else "无有效数据")]
    age = topic.data.get("imu_baro_age_ms")
    label = "历史" if not _number(age) or age > EKF_BARO_STALE_MS else "当前"
    return [f"IMU气压：{values[0]}  参考：{values[1]}  {label}",
            f"IMU温度：{values[2]}  高度：{values[3]}  "
            f"龄={_value(topic, 'imu_baro_age_ms', lambda n: f'{n}ms')}（原值）"]


def display_width(text):
    """按常见终端的中文双列规则计宽；组合符号不单独占列。"""
    return sum(0 if unicodedata.combining(ch) else
               2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1
               for ch in text)


def _fit_line(text, width):
    # 接口错误等文本也不得向终端注入控制字符或移动光标。
    text = "".join(ch if not unicodedata.category(ch).startswith("C") else "?" for ch in text)
    if display_width(text) <= width:
        return text
    result = []
    columns = 0
    for ch in text:
        size = display_width(ch)
        if columns + size > max(0, width - 1):
            break
        result.append(ch)
        columns += size
    return "".join(result) + "…"


def render_panel(snapshot, *, width=100, endpoint=DEFAULT_URL, error=None):
    """紧凑监视面板：状态合并，诊断计数留在快照和日志中。"""
    width = max(1, int(width))
    ekf, ctl, wrm, bat, rdss = (_Topic(snapshot, name, error) for name in
                               ("ugekf", "ugctl", "ugwrm", "ugbat", "ugrds"))
    link = _mapping(_mapping(snapshot).get("device_link"))
    status = "接口不可用" if error or not isinstance(snapshot, Mapping) else _LINK_NAMES.get(link.get("status"), "未知")
    experiment = _mapping(_mapping(snapshot).get("experiment"))
    recording = ""
    if experiment:
        state = experiment.get("status")
        state = {"recording": "记录中", "active": "记录中", "idle": "未开始记录",
                 "stopped": "记录停止", "closed": "记录结束", "error": "记录错误",
                 "degraded": "记录有丢失", "starting": "记录启动中"}.get(state, "记录未知") if isinstance(state, str) else "记录未知"
        drops = experiment.get("dropped_records")
        drop_text = str(drops) if type(drops) is int and drops >= 0 else "--"
        recording = " | 记录状态未知" if error else f" | {state} 丢记录={drop_text}"
    lines = [f"滑翔机 | {status}{recording}"]
    # 只有实际报错时额外占一行，正常时不展示长路径和说明。
    if error:
        lines.append(f"接口错误：{error}")
    elif experiment.get("last_error"):
        lines.append(f"记录错误：{experiment['last_error']}")

    fl = ekf.data.get("fl")
    gate = "" if type(fl) is int and fl & 2 else "EKF无效"
    note = ekf.reason or gate
    angles = [_value(ekf, name, lambda n: f"{n:+.2f}°", gate) for name in ("pitch_deg", "roll_deg", "yaw_deg")]
    lines.append(f"姿态：Pitch {angles[0]}  Roll {angles[1]}  Yaw {angles[2]}" + (f"  {note}" if note else ""))
    battery_age = bat.data.get("sample_age_ms")
    battery_gate = ("无效" if bat.data.get("valid") != 1 else
                    "过期" if not _number(battery_age) or not 0 <= battery_age <= 500 else "")
    voltage = _value(bat, "filtered_mv", lambda n: f"{n / 1000:.3f} V", battery_gate)
    lines.append(f"深度：{_value(ekf, 'depth', lambda n: f'{n:.3f} m', gate)}  电池：{voltage}")
    lines.extend(_ekf_position_lines(snapshot, error))
    lines.extend(_imu_baro_lines(snapshot, error))
    if ekf.data.get("pressure_status") is not None:
        lines.append(f"水压：{ekf.reason}" if ekf.reason else format_ekf_pressure(ekf.data))

    ref = wrm.data.get("ref_kind")
    pitch_gate = ("反馈过期" if wrm.data.get("data_fresh") != 1 else
                  "跨度无效" if wrm.data.get("span_valid") != 1 else
                  "无有效参考" if ref not in (1, 2) else "")
    old = wrm.data.get("schema") == 2
    roll_gate = "未上报" if old else "未标定" if wrm.data.get("roll_valid") != 1 else ""
    pitch = _value(wrm, "stroke_percent", lambda n: f"{n:.2f}%", pitch_gate)
    roll = _value(wrm, "roll_percent", lambda n: f"{n:.2f}%", roll_gate)
    pitch_note = wrm.reason or pitch_gate or ("校准" if ref == 2 else "观测")
    roll_note = wrm.reason or roll_gate or "估算"
    lines.append(f"轴位：Pitch {pitch}({pitch_note})  Roll {roll}({roll_note})")
    calib = _enum(wrm, "calib_state", _CALIB_STATES, "未上报" if old else "")
    detail = ""
    if not wrm.reason and not old:
        if wrm.data.get("calib_fail") not in (None, 0):
            detail = "  " + _enum(wrm, "calib_fail", _CALIB_FAILURES)
        elif wrm.data.get("calib_state") == 1:
            detail = "  P:" + _enum(wrm, "home_state", _PITCH_STATES) + " R:" + _enum(wrm, "roll_home_state", _ROLL_STATES)
        elif wrm.data.get("calib_hold") == 1:
            detail = "  等待中立"
    lines.append(f"校准：{calib}{detail}")
    def limit(bit):
        return _value(wrm, "limit_bits", lambda n: ("触发" if int(n) & (1 << bit) == 0 else "释放")
                      if int(n) == n and 0 <= n <= 15 else "--")
    lines.append(f"限位：P头 {limit(1)} P尾 {limit(3)} R0% {limit(0)} R100% {limit(2)}")

    mode = _enum(ctl, "mode", _PID_MODES)
    pid_status = f"PID：{mode}  ARM={_value(ctl, 'armed')}  故障={_enum(ctl, 'fault', _PID_FAULTS)}"
    if not ctl.reason and ctl.data.get("core_fault") not in (None, 0):
        pid_status += f"  核心={_enum(ctl, 'core_fault', _CORE_FAULTS)}"
    lines.append(pid_status + (f"  {ctl.reason}" if ctl.reason else ""))
    active = not ctl.reason and ctl.data.get("mode") in (1, 2) and ctl.data.get("armed") == 1
    if active:
        setpoint_gate = "" if ctl.data.get("output_valid") == 1 else "无有效输出"
        phase = (_enum(ctl, "phase", _PID_PHASES)
                 if ctl.data.get("mode") == 2 and not setpoint_gate else "")
        lines.append(f"PID目标：{phase} 深度 {_value(ctl, 'target_depth', lambda n: f'{n:.3f}m')}  "
                     f"Pitch {_value(ctl, 'target_pitch_deg', lambda n: f'{n:+.2f}°')}  "
                     f"设定 {_value(ctl, 'pitch_sp_deg', lambda n: f'{n:+.2f}°', setpoint_gate)}"
                     + (f" {setpoint_gate}" if setpoint_gate else ""))
    lines.append(f"北斗：{_enum(rdss, 'signal_good', {0: '弱/无', 1: '良好'})}  "
                 f"短信={_enum(rdss, 'last_result', _RDSS_RESULTS)}" + (f"  {rdss.reason}" if rdss.reason else ""))
    lines.extend(_rudder_lines(snapshot, error))
    return "\n".join(_fit_line(line, width) for line in lines)


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        raise ValueError("本机快照接口不允许重定向")


def fetch_snapshot(url=DEFAULT_URL, timeout=0.4):
    """仅 GET 本机 /snapshot；禁用代理和重定向，不可能改连设备地址。"""
    parsed = urlsplit(url)
    if (parsed.scheme != "http" or parsed.hostname != "127.0.0.1" or
            parsed.path != "/snapshot" or parsed.query or parsed.fragment or
            parsed.username is not None or parsed.password is not None):
        raise ValueError("仅允许 http://127.0.0.1:<port>/snapshot")
    if parsed.port is not None and not 1 <= parsed.port <= 65535:
        raise ValueError("端口必须为1..65535")
    opener = build_opener(ProxyHandler({}), _NoRedirect())
    request = Request(url, headers={"Accept": "application/json"}, method="GET")
    with opener.open(request, timeout=timeout) as response:
        payload = response.read(MAX_SNAPSHOT_BYTES + 1)
    if len(payload) > MAX_SNAPSHOT_BYTES:
        raise ValueError("快照过大")
    snapshot = json.loads(payload.decode("utf-8"))
    if (not isinstance(snapshot, dict) or snapshot.get("schema_version") != 1 or
            not isinstance(snapshot.get("device_link"), dict) or
            not isinstance(snapshot.get("telemetry"), dict)):
        raise ValueError("快照格式不兼容")
    return snapshot


class _TerminalPanel:
    """只重写变化行，进入时清屏一次；所有退出路径恢复光标和原终端模式。"""

    def __init__(self, stream):
        self.stream = stream
        self.previous = []
        self.console_mode = None
        self.geometry = None

    def __enter__(self):
        if os.name == "nt":
            import ctypes
            from ctypes import wintypes
            kernel = ctypes.WinDLL("kernel32", use_last_error=True)
            kernel.GetStdHandle.argtypes = [wintypes.DWORD]
            kernel.GetStdHandle.restype = wintypes.HANDLE
            kernel.GetConsoleMode.argtypes = [wintypes.HANDLE, ctypes.POINTER(wintypes.DWORD)]
            kernel.SetConsoleMode.argtypes = [wintypes.HANDLE, wintypes.DWORD]
            handle = kernel.GetStdHandle(-11)
            mode = wintypes.DWORD()
            if not kernel.GetConsoleMode(handle, ctypes.byref(mode)):
                raise OSError("无法读取终端模式；请用 Windows Terminal 或 --once")
            if not kernel.SetConsoleMode(handle, mode.value | 0x0004):
                raise OSError("无法启用 ANSI；请用 Windows Terminal 或 --once")
            self.console_mode = kernel, handle, mode.value
        try:
            self.stream.write("\x1b[?1049h\x1b[?25l\x1b[2J\x1b[H")
            self.stream.flush()
        except BaseException:
            # __enter__ 未成功时 Python 不会自动调用 __exit__。
            try:
                self.__exit__()
            except OSError:
                pass
            raise
        return self

    def draw(self, panel, height, width=100):
        geometry = max(1, width), max(1, height)
        width, height = geometry
        if self.geometry is not None and self.geometry != geometry:
            # 只在窗口尺寸改变时清理；不能用旧行缓存向缩小后的屏幕外写入。
            self.stream.write("\x1b[H\x1b[J")
            self.previous = []
        self.geometry = geometry
        lines = panel.splitlines()
        if len(lines) > height:
            lines = lines[:max(0, height - 1)] + [_fit_line("终端过矮，请增大窗口以显示完整面板。", width)]
        output = []
        for index in range(min(height, max(len(lines), len(self.previous)))):
            line = lines[index] if index < len(lines) else ""
            if index >= len(self.previous) or self.previous[index] != line:
                output.append(f"\x1b[{index + 1};1H{line}\x1b[K")
        self.stream.write("".join(output))
        self.stream.flush()
        self.previous = lines

    def __exit__(self, *_):
        try:
            self.stream.write("\x1b[?25h\x1b[?1049l")
            self.stream.flush()
        finally:
            if self.console_mode:
                kernel, handle, mode = self.console_mode
                kernel.SetConsoleMode(handle, mode)


def _port(text):
    value = int(text)
    if not 1 <= value <= 65535:
        raise argparse.ArgumentTypeError("端口必须为1..65535")
    return value


def main(argv=None):
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=_port, default=DEFAULT_PORT, help="本机快照端口（默认8801）")
    parser.add_argument("--once", action="store_true", help="输出一次纯文本后退出，可用于管道或排查")
    args = parser.parse_args(argv)
    endpoint = f"http://127.0.0.1:{args.port}/snapshot"

    def read_panel(width):
        try:
            snapshot = fetch_snapshot(endpoint)
            return render_panel(snapshot, width=width, endpoint=endpoint), 0
        except (OSError, URLError, HTTPException, ValueError) as exc:
            # 请求失败时不复用前一帧，清掉所有旧值；下次刷新自动重试。
            return render_panel(None, width=width, endpoint=endpoint, error=str(exc)), 1

    try:
        if args.once or not sys.stdout.isatty():
            panel, status = read_panel(100)
            print(panel)
            return status
        with _TerminalPanel(sys.stdout) as terminal:
            while True:
                started = time.monotonic()
                columns, rows = shutil.get_terminal_size((100, 30))
                panel, _ = read_panel(max(1, columns - 1))
                terminal.draw(panel, max(1, rows - 1), max(1, columns - 1))
                time.sleep(max(0.0, REFRESH_SECONDS - (time.monotonic() - started)))
    except KeyboardInterrupt:
        return 0
    except OSError as exc:
        print(f"监视终端不可用：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

