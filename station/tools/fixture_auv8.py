#!/usr/bin/env python3
"""八桨 AUV 有线只读摘要夹具：只在本机回环端口提供确定的仿真报文。

用途
----
Jetson 上的 ``rov_groundstation_bridge`` 尚未接入真实传感器时，用本夹具检验
台站 ``ExternalSource(mode="rov")`` 到页面的映射、时效、断链和记录。报文
``origin`` 固定为 ``fixture``，台站也只允许夹具来源连接回环地址，所以实艇配置
不会误接到这里。夹具不读取客户端任何字节，也没有执行器接口；推进器字段
只是仿真占位，``actuation`` 明确写 ``none_fixture``。

线协议（逐行 JSON，UTF-8，``\\n`` 结尾，单行 < 256 KiB）
------------------------------------------------------
顶层::

    v              协议版本，固定 1
    vehicle_id     艇标识，默认 "auv8-test"
    vehicle_type   "auv8"
    origin         "fixture"
    boot_id        本次夹具“启动”标识；restart() 后更换，seq 从 0 重新计
    seq            每个发送周期加 1；断链期间仍递增，用于台站统计缺帧
    source_time_s  夹具仿真时钟，单位 s，从本次 boot 起算；与台站时钟未同步
    time_base      仿真时钟说明（样本的 clock_domain 为 ``fixture_sim``）
    frames         坐标约定（机体 FLU，局部 home_ENU，深度向下为正）
    units          单位约定（SI：m、m/s、rad、rad/s、Pa）
    samples        {传感器名: 样本}
    required       台站判定“整体有效”所需的传感器名列表

每个样本::

    data            传感器值，字段名带单位后缀
    source_stamp_ns 该传感器最近一次更新时的仿真时刻，十进制纳秒字符串
    clock_domain    源时刻的时基，夹具固定 ``fixture_sim``
    age_ms          发送时 source_stamp_ns 距当前仿真时刻的整数毫秒
    stale_after_ms  该传感器的过期阈值 (ms)
    fresh           age_ms <= stale_after_ms
    invalid_fields  {字段: 原因}；上游判无效但保留诊断值
    quality         {"status": "valid"|"invalid", "reasons": [...]}

与 ROS 网关（``rov_groundstation_bridge`` 的 SummaryCache/bridge_node）同名同义的
部分：样本 ``source_stamp_ns``/``clock_domain``/``quality``，以及 ``navigation``
（``status``、布尔 ``ready``、``readiness_blocker``；未 READY 时 quality 为 invalid，
原因即 status）、``pose``（``frame``、``x_m``…``qw``）、``velocity``（``frame``、
``vx_mps``…）。夹具另给 ``imu``、``pressure``、``dvl`` 与 ``thrusters``、``gps`` 诊断。

仿真运动
--------
在 home 原点附近以 2 m 半径、0.3 m/s 的速度绕圆，深度 1.5 m 恒定。所有值只由
``(boot 内 tick 数, 周期)`` 决定，同一序号的报文内容可重现；墙钟只决定发送节奏。

用法
----
``python tools/fixture_auv8.py`` 后按提示设置台站环境变量即可；交互命令见
``help``。``--at 5:stall:dvl`` 等参数可编排定时场景。
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import math
import select
import socket
import sys
import threading
import time
import uuid
from copy import deepcopy
from typing import Dict, List, Optional


# ---------------------------------------------------------------------------
# 常量：传感器清单与默认时限
# ---------------------------------------------------------------------------

PROTOCOL_VERSION = 1
DEFAULT_PORT = 8810
DEFAULT_RATE_HZ = 5.0
DEFAULT_VEHICLE_ID = "auv8-test"

# 各传感器的过期阈值 (ms)。与 Jetson 网关拟用值同量级，均可在构造时覆盖。
DEFAULT_STALE_AFTER_MS = {
  "imu": 500,
  "pressure": 500,
  "dvl": 1000,
  "navigation": 500,
  "pose": 500,
  "velocity": 500,
  "thrusters": 500,
  "gps": 3000,
}

# 台站判定整体有效所需的传感器；推进器和水面 GPS 只作诊断，不阻塞。
DEFAULT_REQUIRED = ("imu", "pressure", "dvl", "navigation")

# 源时刻时基名，与网关 source_clock 参数（ros / sim）并列；台站与页面只显示，不与墙钟相减。
CLOCK_DOMAIN = "fixture_sim"

# 仿真运动参数：绕圆半径 (m)、速度 (m/s)、恒定深度 (m，向下为正)。
CIRCLE_RADIUS_M = 2.0
CIRCLE_SPEED_MPS = 0.3
CRUISE_DEPTH_M = 1.5

# 静水压力换算：p = p_atm + rho * g * depth。
ATMOSPHERE_PA = 101325.0
WATER_DENSITY_KGPM3 = 1000.0
GRAVITY_MPS2 = 9.80665

# 场景可注入的畸形帧类型，供台站拒收测试复现。
MALFORMED_KINDS = (
  "garbage",        # 非 JSON 文本
  "nan",            # 数据含 NaN（标准 JSON 不允许）
  "negative_age",   # age_ms 为负
  "bad_sample",     # 样本缺 data
  "bad_seq",        # seq 为字符串
  "oversize",       # 单行超过 256 KiB，帧界失步
  "wrong_version",  # v != 1
  "wrong_vehicle",  # vehicle_id 与台站配置不符
)


def _require_loopback(host):
  """夹具只允许监听本机回环；远程演示请用 SSH 端口转发。"""
  try:
    address = ipaddress.ip_address("127.0.0.1" if host == "localhost" else host)
  except ValueError as exc:
    raise ValueError("夹具只接受回环 IP 或 localhost") from exc
  if not address.is_loopback:
    raise ValueError("夹具只允许监听本机回环地址")
  return str(address)


def _new_boot_id():
  """启动标识：fixture- 前缀 + 12 位十六进制，可读且每次不同。"""
  return "fixture-" + uuid.uuid4().hex[:12]


class Auv8Fixture:
  """5 Hz 八桨仿真摘要服务器。

  线程
  ----
  - ``_accept_loop``：接受客户端；断链窗口内立即关闭新连接。
  - ``_produce_loop``：按周期生成一帧并广播；也执行定时场景。

  内部状态（均受 ``_lock`` 保护）
  ------------------------------
  - ``_boot_id`` / ``_tick``：当前启动与帧序号，tick 即 seq。
  - ``_last[sensor]``：每个传感器最近一次更新的样本（停流时冻结）。
  - ``_stalled`` / ``_omitted``：停流（保留旧值、年龄增长）与完全缺席。
  - ``_dvl_locked``：DVL 对底锁定；失锁时样本仍新鲜但速度判无效。
  - ``_nav_ready`` / ``_nav_status``：导航就绪及诊断状态，未就绪时 navigation 判无效。
  - ``_link_down_until`` / ``_hold_until``：断链窗口与“连接保持但不发帧”窗口。
  - ``_pending``：待插入的重复帧或畸形帧。
  """

  def __init__(self, host="127.0.0.1", port=DEFAULT_PORT, rate_hz=DEFAULT_RATE_HZ,
               vehicle_id=DEFAULT_VEHICLE_ID, boot_id=None,
               stale_after_ms=None, required=DEFAULT_REQUIRED):
    if not 0.5 <= float(rate_hz) <= 100.0:
      raise ValueError("发送频率应在 0.5–100 Hz")
    self.host_ = _require_loopback(host)
    self.port_ = int(port)
    self.period_s_ = 1.0 / float(rate_hz)
    self.vehicle_id_ = str(vehicle_id)
    self.stale_after_ms_ = dict(DEFAULT_STALE_AFTER_MS)
    if stale_after_ms:
      self.stale_after_ms_.update(stale_after_ms)
    self.required_ = list(required)

    self.lock_ = threading.RLock()
    self.stopping_ = threading.Event()
    self.boot_id_ = boot_id or _new_boot_id()
    self.tick_ = 0
    self.last_ = {}
    self.stalled_ = set()
    self.omitted_ = set()
    self.dvl_locked_ = True
    self.nav_ready_ = True
    self.nav_status_ = "READY"
    # 仿真时钟以整数纳秒推进，源时刻字符串无浮点误差。
    self.period_ns_ = int(round(1e9 / float(rate_hz)))
    self.link_down_until_ = 0.0
    self.hold_until_ = 0.0
    self.pending_ = []
    self.schedule_ = []
    self.started_monotonic_ = None

    self.clients_ = []
    self.listener_ = None
    self.threads_ = []

    # 统计量：台站“无写入”检查读取 client_bytes_received。
    self.frames_sent_ = 0
    self.client_bytes_received_ = 0
    self.clients_accepted_ = 0
    self.slow_clients_dropped_ = 0

  # -------------------------------------------------------------------------
  # 生命周期
  # -------------------------------------------------------------------------

  @property
  def address(self):
    """实际监听地址；port=0 时由系统分配。"""
    if self.listener_ is None:
      return (self.host_, self.port_)
    return self.listener_.getsockname()[:2]

  def start(self):
    """绑定端口并启动接受与生产线程，返回实际地址。"""
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
      # Windows 上防止第二个进程抢占同一端口。
      listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
    listener.bind((self.host_, self.port_))
    listener.listen(4)
    listener.settimeout(0.1)
    self.listener_ = listener
    self.started_monotonic_ = time.monotonic()
    for target, name in ((self._acceptLoop, "fixture-accept"),
                         (self._produceLoop, "fixture-produce")):
      thread = threading.Thread(target=target, name=name, daemon=True)
      thread.start()
      self.threads_.append(thread)
    return self.address

  def stop(self):
    """停止线程并关闭所有连接。"""
    self.stopping_.set()
    for thread in self.threads_:
      thread.join(2.0)
    self.threads_ = []
    self._closeClients()
    if self.listener_ is not None:
      self.listener_.close()
      self.listener_ = None

  # -------------------------------------------------------------------------
  # 场景控制：可在任意线程调用
  # -------------------------------------------------------------------------

  def stall(self, sensor):
    """该传感器停止更新：继续发送冻结的旧值，age_ms 随仿真时间增长。"""
    self._checkSensor(sensor)
    with self.lock_:
      self.stalled_.add(sensor)

  def resume(self, sensor):
    """恢复传感器更新，同时取消 omit。"""
    self._checkSensor(sensor)
    with self.lock_:
      self.stalled_.discard(sensor)
      self.omitted_.discard(sensor)

  def omit(self, sensor):
    """该传感器从报文中消失，模拟网关从未收到它。"""
    self._checkSensor(sensor)
    with self.lock_:
      self.omitted_.add(sensor)

  def setDvlLock(self, locked):
    """DVL 对底锁定开关。失锁时样本仍新鲜，速度/高度字段判无效。"""
    with self.lock_:
      self.dvl_locked_ = bool(locked)

  def setNavigation(self, ready, status=None):
    """导航就绪开关。status 对应网关 navigation.data.status（融合诊断 message）。"""
    with self.lock_:
      self.nav_ready_ = bool(ready)
      self.nav_status_ = str(status or ("READY" if ready else "WAIT_DVL"))

  def dropLink(self, duration_s):
    """整条有线链路中断 duration_s：立即关闭连接，期间拒绝新连接；seq 照常递增。"""
    with self.lock_:
      self.link_down_until_ = time.monotonic() + float(duration_s)
    self._closeClients()

  def hold(self, duration_s):
    """TCP 保持但不发任何帧，用于检验台站的有效心跳超时。"""
    with self.lock_:
      self.hold_until_ = time.monotonic() + float(duration_s)

  def restart(self, drop_connection=True):
    """模拟网关进程重启：新 boot_id、seq 归零、传感器历史清空。"""
    with self.lock_:
      self.boot_id_ = _new_boot_id()
      self.tick_ = 0
      self.last_ = {}
    if drop_connection:
      self._closeClients()

  def duplicateNext(self, count=1):
    """下一次发送后再重发同一帧 count 次（同 boot、同 seq）。"""
    with self.lock_:
      self.pending_.append(("duplicate", int(count)))

  def injectMalformed(self, kind):
    """在下一周期前插入一条畸形帧；kind 见 MALFORMED_KINDS。"""
    if kind not in MALFORMED_KINDS:
      raise ValueError("未知畸形帧类型: {}".format(kind))
    with self.lock_:
      self.pending_.append(("malformed", kind))

  def scheduleAt(self, at_s, action, argument=None):
    """在夹具启动后 at_s 秒执行动作，供命令行 --at 编排场景。"""
    with self.lock_:
      self.schedule_.append((float(at_s), action, argument))
      self.schedule_.sort(key=lambda item: item[0])

  def status(self):
    """供交互命令和测试读取的统计。"""
    with self.lock_:
      return {
        "boot_id": self.boot_id_, "seq": self.tick_, "clients": len(self.clients_),
        "stalled": sorted(self.stalled_), "omitted": sorted(self.omitted_),
        "dvl_locked": self.dvl_locked_, "nav_ready": self.nav_ready_,
        "nav_status": self.nav_status_, "frames_sent": self.frames_sent_,
        "clients_accepted": self.clients_accepted_,
        "client_bytes_received": self.client_bytes_received_,
        "slow_clients_dropped": self.slow_clients_dropped_,
      }

  @property
  def client_bytes_received(self):
    with self.lock_:
      return self.client_bytes_received_

  # -------------------------------------------------------------------------
  # 报文生成（纯计算，可单独测试）
  # -------------------------------------------------------------------------

  def _checkSensor(self, sensor):
    if sensor not in self.stale_after_ms_:
      raise ValueError("未知传感器: {}".format(sensor))

  @staticmethod
  def motionAt(t_s):
    """返回仿真时刻 t_s 的运动真值。

    逆时针绕圆，圆心 (0, R)，t=0 位于 home 原点，初始航向 +x（东）。
      角速度  w = v / R
      位置    x = R sin(w t),  y = R (1 - cos(w t)),  z = -depth
      航向    yaw = w t（ENU，自 +x 逆时针为正，弧度，未包角）
      机体速度 FLU：前向 v，侧向 0，垂向 0
      向心加速度 a_y(body) = v^2 / R（指向左侧，+Y）
    """
    w_radps = CIRCLE_SPEED_MPS / CIRCLE_RADIUS_M
    angle_rad = w_radps * t_s
    yaw_rad = math.atan2(math.sin(angle_rad), math.cos(angle_rad))
    return {
      "x_m": CIRCLE_RADIUS_M * math.sin(angle_rad),
      "y_m": CIRCLE_RADIUS_M * (1.0 - math.cos(angle_rad)),
      "z_m": -CRUISE_DEPTH_M,
      "depth_m": CRUISE_DEPTH_M,
      "yaw_rad": yaw_rad,
      "yaw_rate_radps": w_radps,
      "vx_world_mps": CIRCLE_SPEED_MPS * math.cos(angle_rad),
      "vy_world_mps": CIRCLE_SPEED_MPS * math.sin(angle_rad),
      "v_body_fwd_mps": CIRCLE_SPEED_MPS,
      "a_body_left_mps2": CIRCLE_SPEED_MPS * CIRCLE_SPEED_MPS / CIRCLE_RADIUS_M,
    }

  def _sensorData(self, sensor, t_s):
    """按传感器生成 (data, invalid_fields, 额外无效原因)。数值保留 6 位小数，避免浮点噪声。"""
    m = self.motionAt(t_s)

    def r6(value):
      return round(value, 6)

    invalid = {}
    reasons = []
    if sensor == "imu":
      data = {
        "roll_rad": 0.0, "pitch_rad": 0.0, "yaw_rad": r6(m["yaw_rad"]),
        "gyro_radps": [0.0, 0.0, r6(m["yaw_rate_radps"])],
        # 加计含重力反作用：静止水平时 +Z 读 +g。
        "accel_mps2": [0.0, r6(m["a_body_left_mps2"]), GRAVITY_MPS2],
        "attitude_frame": "home_ENU_to_body_FLU",
      }
    elif sensor == "pressure":
      pressure_pa = ATMOSPHERE_PA + WATER_DENSITY_KGPM3 * GRAVITY_MPS2 * m["depth_m"]
      data = {
        "pressure_pa": r6(pressure_pa), "temperature_c": 18.0,
        # 夹具不设水面零点，与网关一样只保留 Pa；深度见 pose.z_m（ENU，向上为正）。
        "surface_reference_pa": None,
      }
    elif sensor == "dvl":
      data = {
        "velocity_body_mps": [r6(m["v_body_fwd_mps"]), 0.0, 0.0],
        "altitude_m": r6(10.0 - m["depth_m"]),
        "bottom_lock": self.dvl_locked_,
        "fom_mps": 0.002 if self.dvl_locked_ else 0.0,
        "velocity_frame": "body_FLU",
      }
      if not self.dvl_locked_:
        invalid = {"velocity_body_mps": "dvl_bottom_lock_lost",
                   "altitude_m": "dvl_bottom_lock_lost"}
    elif sensor == "navigation":
      # 与网关一致：status 为融合诊断 message，ready 为布尔，未就绪时整样本判无效。
      data = {
        "status": self.nav_status_, "ready": self.nav_ready_,
        "readiness_blocker": None if self.nav_ready_ else self.nav_status_.lower(),
      }
      if not self.nav_ready_:
        reasons = [self.nav_status_]
    elif sensor == "pose":
      # 网关 pose：home 系 ENU 位置与四元数；夹具只有偏航，q = (0, 0, sin(yaw/2), cos(yaw/2))。
      half_yaw = 0.5 * m["yaw_rad"]
      data = {
        "frame": "home",
        "x_m": r6(m["x_m"]), "y_m": r6(m["y_m"]), "z_m": r6(m["z_m"]),
        "qx": 0.0, "qy": 0.0, "qz": r6(math.sin(half_yaw)), "qw": r6(math.cos(half_yaw)),
      }
    elif sensor == "velocity":
      # 网关 velocity：机体系 FLU 线速度（对应 state/velocity_body）。
      data = {
        "frame": "body_FLU",
        "vx_mps": r6(m["v_body_fwd_mps"]), "vy_mps": 0.0, "vz_mps": 0.0,
      }
    elif sensor == "thrusters":
      # 只是仿真占位：夹具没有执行器，任何时候都不会驱动推进器。
      data = {
        "command_norm": [0.0] * 8, "armed": False, "actuation": "none_fixture",
        "count": 8,
      }
    elif sensor == "gps":
      # 水下无定位；保留占位字段并明确判无效。
      data = {"fix_valid": False, "latitude_deg": None, "longitude_deg": None,
              "satellites": 0}
      invalid = {"latitude_deg": "gps_underwater_no_fix",
                 "longitude_deg": "gps_underwater_no_fix"}
    else:
      raise ValueError(sensor)
    return data, invalid, reasons

  def buildFrame(self):
    """生成当前 tick 的一帧并推进 tick。调用方须持有锁或保证单线程。

    停流传感器沿用 _last 中的冻结样本，只重算 age/fresh；
    省略传感器不进入 samples。
    """
    with self.lock_:
      seq = self.tick_
      stamp_ns = seq * self.period_ns_
      t_s = round(stamp_ns / 1e9, 6)
      samples = {}
      for sensor, stale_ms in self.stale_after_ms_.items():
        if sensor in self.omitted_:
          continue
        if sensor not in self.stalled_ or sensor not in self.last_:
          data, invalid, reasons = self._sensorData(sensor, t_s)
          reasons = sorted(set(invalid.values()) | set(reasons))
          self.last_[sensor] = {
            "data": data,
            "source_stamp_ns": str(stamp_ns), "clock_domain": CLOCK_DOMAIN,
            "invalid_fields": invalid,
            "quality": {"status": "invalid" if reasons else "valid", "reasons": reasons},
          }
        sample = deepcopy(self.last_[sensor])
        # 年龄按仿真时钟计算：同一时钟域内相减才有意义。
        age_ms = (stamp_ns - int(sample["source_stamp_ns"])) // 1_000_000
        sample["age_ms"] = age_ms
        sample["stale_after_ms"] = stale_ms
        sample["fresh"] = age_ms <= stale_ms
        samples[sensor] = sample
      frame = {
        "v": PROTOCOL_VERSION,
        "vehicle_id": self.vehicle_id_,
        "vehicle_type": "auv8",
        "origin": "fixture",
        "boot_id": self.boot_id_,
        "seq": seq,
        "source_time_s": t_s,
        "time_base": "fixture_sim_s: seconds since fixture boot, not synchronized with station",
        "frames": {"body": "FLU", "local": "home_ENU",
                   "depth": "m, positive down, fixture surface zero"},
        "units": "SI: m, m/s, m/s^2, rad, rad/s, Pa, degC",
        "samples": samples,
        "required": list(self.required_),
      }
      self.tick_ += 1
      return frame

  def _malformedLine(self, kind):
    """按类型生成一条畸形行（bytes，已含换行）。"""
    with self.lock_:
      base = {"v": 1, "vehicle_id": self.vehicle_id_, "vehicle_type": "auv8",
              "origin": "fixture", "boot_id": self.boot_id_, "seq": self.tick_,
              "required": list(self.required_),
              "samples": {"imu": {"data": {}, "age_ms": 0, "stale_after_ms": 500,
                                  "fresh": True}}}
    if kind == "garbage":
      return b"this is not json\n"
    if kind == "nan":
      # json.dumps 默认允许 NaN，正好产生非标准 JSON 的 "NaN"。
      base["samples"]["imu"]["data"] = {"yaw_rad": float("nan")}
      return (json.dumps(base) + "\n").encode("utf-8")
    if kind == "negative_age":
      base["samples"]["imu"]["age_ms"] = -5
    elif kind == "bad_sample":
      base["samples"]["imu"] = {"age_ms": 0}
    elif kind == "bad_seq":
      base["seq"] = "7"
    elif kind == "oversize":
      return b"{" + b" " * (256 * 1024 + 16) + b"}\n"
    elif kind == "wrong_version":
      base["v"] = 2
    elif kind == "wrong_vehicle":
      base["vehicle_id"] = "someone-else"
    return (json.dumps(base, allow_nan=False) + "\n").encode("utf-8")

  # -------------------------------------------------------------------------
  # 网络
  # -------------------------------------------------------------------------

  def _closeClients(self):
    with self.lock_:
      clients, self.clients_ = self.clients_, []
    for client in clients:
      try:
        client.close()
      except OSError:
        pass

  def _acceptLoop(self):
    while not self.stopping_.is_set():
      try:
        connection, _peer = self.listener_.accept()
      except (socket.timeout, OSError):
        continue
      with self.lock_:
        link_down = time.monotonic() < self.link_down_until_
        if not link_down:
          # 发送使用非阻塞：慢客户端直接断开，不能拖慢生产线程。
          connection.setblocking(False)
          self.clients_.append(connection)
          self.clients_accepted_ += 1
      if link_down:
        connection.close()

  def _drainClientInput(self):
    """统计客户端写来的字节（应为 0），并剔除已关闭的连接。夹具不解析这些字节。"""
    with self.lock_:
      clients = list(self.clients_)
    if not clients:
      return
    try:
      readable, _, _ = select.select(clients, [], [], 0)
    except (OSError, ValueError):
      readable = clients
    for client in readable:
      try:
        data = client.recv(4096)
      except BlockingIOError:
        continue
      except OSError:
        data = b""
      with self.lock_:
        if data:
          self.client_bytes_received_ += len(data)
        elif client in self.clients_:
          self.clients_.remove(client)
          client.close()

  def _broadcast(self, payload):
    """把同一份字节发给所有客户端；发不完的（慢或已断开）直接关闭。"""
    with self.lock_:
      clients = list(self.clients_)
    for client in clients:
      try:
        sent = client.send(payload)
        complete = sent == len(payload)
        if not complete:
          with self.lock_:
            self.slow_clients_dropped_ += 1
      except (BlockingIOError, OSError):
        complete = False
      if not complete:
        with self.lock_:
          if client in self.clients_:
            self.clients_.remove(client)
        try:
          client.close()
        except OSError:
          pass

  def _runSchedule(self):
    """执行到期的定时场景。"""
    elapsed = time.monotonic() - self.started_monotonic_
    due = []
    with self.lock_:
      while self.schedule_ and self.schedule_[0][0] <= elapsed:
        due.append(self.schedule_.pop(0))
    for _at, action, argument in due:
      applyCommand(self, action, argument)

  def _produceLoop(self):
    next_time = time.monotonic()
    while not self.stopping_.is_set():
      self._runSchedule()
      self._drainClientInput()
      with self.lock_:
        pending, self.pending_ = self.pending_, []
        holding = time.monotonic() < self.hold_until_
      for kind, argument in pending:
        if kind == "malformed":
          self._broadcast(self._malformedLine(argument))
      frame = self.buildFrame()
      payload = (json.dumps(frame, ensure_ascii=False, allow_nan=False,
                            separators=(",", ":")) + "\n").encode("utf-8")
      if not holding:
        self._broadcast(payload)
        with self.lock_:
          self.frames_sent_ += 1
        for kind, argument in pending:
          if kind == "duplicate":
            for _ in range(argument):
              self._broadcast(payload)
      next_time += self.period_s_
      delay = next_time - time.monotonic()
      if delay < -self.period_s_:
        # 机器卡顿后不补发积压帧，重新对齐节拍。
        next_time = time.monotonic()
        delay = 0.0
      self.stopping_.wait(max(0.0, delay))


# ---------------------------------------------------------------------------
# 命令解析：交互输入与 --at 共用
# ---------------------------------------------------------------------------

HELP_TEXT = """命令：
  stall <传感器>      停止更新，旧值年龄增长   resume <传感器>   恢复更新
  omit <传感器>       报文中删除该传感器       dvl lock|unlock   DVL 对底锁定
  nav ready|<状态>    导航 READY 或给出未就绪状态（如 nav WAIT_DVL）
  drop <秒>           整链断开并拒绝重连        hold <秒>         连接保持但不发帧
  restart             新 boot_id、seq 归零     dup [次数]        重发下一帧
  bad <类型>          插入畸形帧：{kinds}
  status              查看统计                  quit              退出
传感器：{sensors}""".format(kinds=", ".join(MALFORMED_KINDS),
                           sensors=", ".join(DEFAULT_STALE_AFTER_MS))


def applyCommand(fixture, action, argument=None):
  """执行一条场景命令；未知命令抛 ValueError。"""
  if action == "stall":
    fixture.stall(argument)
  elif action == "resume":
    fixture.resume(argument)
  elif action == "omit":
    fixture.omit(argument)
  elif action == "dvl":
    if argument not in ("lock", "unlock"):
      raise ValueError("dvl 只接受 lock/unlock")
    fixture.setDvlLock(argument == "lock")
  elif action == "nav":
    if not argument:
      raise ValueError("nav 需要 ready 或未就绪状态名")
    fixture.setNavigation(argument == "ready", None if argument == "ready" else argument)
  elif action == "drop":
    fixture.dropLink(float(argument or 3.0))
  elif action == "hold":
    fixture.hold(float(argument or 2.0))
  elif action == "restart":
    fixture.restart()
  elif action == "dup":
    fixture.duplicateNext(int(argument or 1))
  elif action == "bad":
    fixture.injectMalformed(argument)
  else:
    raise ValueError("未知命令: {}".format(action))


def parseAt(text):
  """解析 --at 秒:动作[:参数]。"""
  parts = text.split(":", 2)
  if len(parts) < 2:
    raise argparse.ArgumentTypeError("格式应为 秒:动作[:参数]")
  try:
    at_s = float(parts[0])
  except ValueError as exc:
    raise argparse.ArgumentTypeError("时间应为秒数") from exc
  return at_s, parts[1], parts[2] if len(parts) > 2 else None


def main(argv=None):
  parser = argparse.ArgumentParser(description="八桨 AUV 有线只读摘要夹具（仅本机回环）")
  parser.add_argument("--host", default="127.0.0.1", help="回环地址，默认 127.0.0.1")
  parser.add_argument("--port", type=int, default=DEFAULT_PORT)
  parser.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ, help="发送频率 Hz")
  parser.add_argument("--vehicle-id", default=DEFAULT_VEHICLE_ID)
  parser.add_argument("--at", type=parseAt, action="append", default=[],
                      help="定时场景，如 5:stall:dvl、8:resume:dvl、12:drop:3、20:restart")
  parser.add_argument("--no-stdin", action="store_true", help="不读取交互命令")
  args = parser.parse_args(argv)

  fixture = Auv8Fixture(args.host, args.port, args.rate, args.vehicle_id)
  for at_s, action, argument in args.at:
    fixture.scheduleAt(at_s, action, argument)
  host, port = fixture.start()
  print("[夹具] 八桨仿真摘要 origin=fixture，监听 {}:{}，{:.1f} Hz，boot_id={}".format(
    host, port, args.rate, fixture.status()["boot_id"]))
  print("[夹具] 台站启动前设置：URGC_SOURCE=rov URGC_ORIGIN=fixture URGC_VEHICLE_TYPE=auv8 "
        "URGC_VEHICLE_ID={} URGC_ROV_HOST=127.0.0.1 URGC_ROV_PORT={}".format(
          args.vehicle_id, port))
  try:
    if args.no_stdin:
      while True:
        time.sleep(1.0)
    print(HELP_TEXT)
    for line in sys.stdin:
      words = line.split()
      if not words:
        continue
      if words[0] in ("quit", "exit"):
        break
      if words[0] == "help":
        print(HELP_TEXT)
        continue
      if words[0] == "status":
        print(json.dumps(fixture.status(), ensure_ascii=False))
        continue
      try:
        applyCommand(fixture, words[0], words[1] if len(words) > 1 else None)
        print("[夹具] 已执行:", " ".join(words))
      except ValueError as exc:
        print("[夹具] 命令错误:", exc)
  except KeyboardInterrupt:
    pass
  finally:
    fixture.stop()
    print("[夹具] 已停止")
  return 0


if __name__ == "__main__":
  sys.exit(main())
