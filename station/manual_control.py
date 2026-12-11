"""CLI 与 URGC 共用的手动接管逻辑；本模块不访问 socket 或采样设备。"""

from dataclasses import dataclass
import math
from typing import Optional

try:
    from .gamepad_control import (
        ControlTarget, GamepadConfig, GamepadSnapshot,
        is_gamepad_neutral, map_gamepad_to_target,
    )
except ImportError:
    from gamepad_control import (
        ControlTarget, GamepadConfig, GamepadSnapshot,
        is_gamepad_neutral, map_gamepad_to_target,
    )


RUDDER_LIMIT_DEG = 45.0
RUDDER_MAX_DT_S = 0.10


def _clamp(value, low, high):
    return max(low, min(high, value))


def default_auto_packet():
    """连续直控的全中立目标；不启动泵或任何校准。"""
    return {
        "pitchmotor_enable": 0, "pitchmotor_speed_rpm": 0,
        "rollmotor_enable": 0, "rollmotor_speed_rpm": 0,
        "thrustmotor_direction": 0, "thrustmotor_direction2": 0,
        "thrustmotor1se_speed_rpm": 0, "thrustmotor2se_speed_rpm": 0,
        "backup_for_thrust": 0, "pump_direction": 0, "pump_on_off": 0,
        "ask_for_status": 0, "eth_control_flag": 1, "rudder_angle_cdeg": 0,
    }


def neutral_release_packets():
    """依次为 CONTROL19 锁存中立、释放；发送顺序与间隔由唯一发送者负责。"""
    neutral = default_auto_packet()
    neutral.pop("rudder_angle_cdeg")
    release = dict(neutral, eth_control_flag=0)
    return neutral, release


def build_auto_packet(target, config, rudder_angle_cdeg=0):
    """把既有混控意图及尾舵目标角填入 CONTROL21，保留电机顺序/极性。"""
    packet = default_auto_packet()
    speeds = (target.left_percent, target.right_percent)
    if not config.motor1_is_left:
        speeds = speeds[::-1]
    for speed, direction, speed_key, direction_key in zip(
            speeds, (config.motor1_forward_dir, config.motor2_forward_dir),
            ('thrustmotor1se_speed_rpm', 'thrustmotor2se_speed_rpm'),
            ('thrustmotor_direction', 'thrustmotor_direction2')):
        if not math.isfinite(speed) or abs(speed) > config.max_percent:
            raise ValueError('推进目标必须为限幅内的有限百分比')
        magnitude = min(int(round(abs(speed))), int(config.max_percent))
        packet[speed_key] = magnitude
        packet[direction_key] = (direction if speed >= 0 else 1 - direction) if magnitude else 0
    if (target.pitch_enable not in (0, 1) or
            target.pitch_rpm not in (-config.pitch_rpm, 0, config.pitch_rpm) or
            bool(target.pitch_enable) != bool(target.pitch_rpm)):
        raise ValueError('pitch 目标使能与转速不一致')
    packet['pitchmotor_enable'] = target.pitch_enable
    packet['pitchmotor_speed_rpm'] = target.pitch_rpm
    if (target.roll_enable not in (0, 1) or
            target.roll_rpm not in (-config.roll_rpm, 0, config.roll_rpm) or
            bool(target.roll_enable) != bool(target.roll_rpm)):
        raise ValueError('roll 目标使能与转速不一致')
    packet['rollmotor_enable'] = target.roll_enable
    packet['rollmotor_speed_rpm'] = target.roll_rpm
    if (type(rudder_angle_cdeg) is not int or
            abs(rudder_angle_cdeg) > round(RUDDER_LIMIT_DEG * 100)):
        raise ValueError('尾舵目标必须为 ±4500 内的整数百分之一度')
    packet['rudder_angle_cdeg'] = rudder_angle_cdeg
    return packet


def update_rudder(state, target, sample, config, dt):
    """仅 ACTIVE 调用：扳机速度积分为位置，B 回中后等待 B/LT/RT 全松。"""
    old_rate = state['rate_deg_s']
    center_event = (sample.rudder_center_seq != state['center_seq'] or
                    (target.rudder_center and not state['center_held']))
    state['center_seq'] = sample.rudder_center_seq
    state['center_held'] = target.rudder_center
    rate = 0.0
    if center_event or target.rudder_center:
        state['angle_deg'] = 0.0
        state['wait_release'] = True
    elif state['wait_release']:
        if (sample.left_trigger <= config.trigger_deadzone and
                sample.right_trigger <= config.trigger_deadzone):
            state['wait_release'] = False
    else:
        rate = target.rudder_rate_deg_s
        state['angle_deg'] = _clamp(
            state['angle_deg'] + rate * _clamp(dt, 0.0, RUDDER_MAX_DT_S),
            -RUDDER_LIMIT_DEG, RUDDER_LIMIT_DEG)
        if ((rate > 0 and state['angle_deg'] >= RUDDER_LIMIT_DEG) or
                (rate < 0 and state['angle_deg'] <= -RUDDER_LIMIT_DEG)):
            rate = 0.0
    state['rate_deg_s'] = rate
    # 扳机松开保持非零角度，因此按速度归零而非角度归零立即发送。
    force_send = center_event or (old_rate != 0.0 and rate == 0.0)
    return int(round(state['angle_deg'] * 100)), force_send


def check_ready(ctl_status, wrm_status, after_ctl, after_wrm, now, timeout_s):
    """观察本次准备之后的新状态；不是单条命令的执行 ACK。"""
    for status, generation in ((ctl_status, after_ctl), (wrm_status, after_wrm)):
        current, row, received_at = status
        if current <= generation or row is None or received_at is None:
            return False, ''
        age = now - received_at
        if not math.isfinite(age) or age < 0 or age > timeout_s:
            return False, '板端遥测已过期'
    ctl, wrm = ctl_status[1], wrm_status[1]
    if wrm.get('schema') == 3:
        if wrm.get('calib_state') == 1:
            return False, '双轴正在校准；请先执行 calibstop，观察结束后重新进入'
        if wrm.get('calib_state') not in (0, 2, 3, 4):
            return False, '双轴校准状态未知'
        if wrm.get('calib_hold') not in (0, 1):
            return False, '校准后接管状态未知'
        if wrm['calib_hold'] == 1:
            return False, ''
    elif wrm.get('home_state') in (1, 2):
        return False, '蜗杆正在回零；请先执行 calibstop，观察结束后重新进入'
    elif wrm.get('home_state') not in (0, 3, 4):
        return False, '蜗杆回零状态未知'
    return ctl.get('mode') == 0 and ctl.get('armed') == 0, ''


@dataclass(frozen=True)
class ManualControlStep:
    """一拍决策；订阅须先成功，才允许提交同拍的 packet。"""
    phase: str
    subscribe: bool = False
    packet: Optional[dict] = None
    finished: bool = False
    reason: str = ''


class ManualControlSession:
    """无阻塞接管状态机；一次实例只服务一次接管，终止后必须重新创建。"""

    def __init__(self, initial, config=None, *, now):
        if not isinstance(initial, GamepadSnapshot):
            raise ValueError('initial 必须是 GamepadSnapshot')
        self.config = config or GamepadConfig()
        if not isinstance(self.config, GamepadConfig):
            raise ValueError('config 必须是 GamepadConfig')
        if type(initial.index) is not int or initial.index not in (0, 1, 2, 3):
            raise ValueError('手柄槽位必须是 0 到 3 的整数')
        if type(now) not in (int, float) or not math.isfinite(now):
            raise ValueError('控制时刻必须有限')
        self.controller_index = initial.index
        self._exit_seq, self._loss_seq = initial.exit_seq, initial.loss_seq
        self.phase = 'WAIT_CENTER'
        self.reason = ''
        self.control_attempted = False
        self.rudder = {'angle_deg': 0.0, 'rate_deg_s': 0.0,
                       'center_seq': initial.rudder_center_seq,
                       'center_held': False, 'wait_release': False}
        self.target = ControlTarget()
        self._after_ctl = self._after_wrm = 0
        self._deadline = self._next_send = 0.0
        self._last_loop = now
        self._last_packet = None
        self._pending_packet = None
        self._sending = False

    @property
    def finished(self):
        return self.phase == 'FINISHED'

    def _result(self, *, subscribe=False, packet=None):
        return ManualControlStep(self.phase, subscribe, packet, self.finished, self.reason)

    def stop(self, reason):
        """终止仅撤销后续意图；中立/释放由连接的唯一发送者完成。"""
        if not self.finished:
            self.phase = 'FINISHED'
            self.reason = reason
            self._pending_packet = None
            self._sending = False
        return self._result()

    def begin_send(self):
        """紧贴 sendall 前调用：部分发送也必须在退出时尝试中立/释放。"""
        if self.finished or self._pending_packet is None or self._sending:
            raise RuntimeError('没有可提交的控制包')
        self.control_attempted = True
        self._sending = True

    def complete_send(self, success, *, now):
        """确认本机发送结果，只有成功发送才推进心跳时刻。"""
        if self.finished:
            return
        if not self._sending or self._pending_packet is None:
            raise RuntimeError('控制包尚未开始发送')
        if not success:
            self.stop('发送失败')
            return
        if (type(now) not in (int, float) or not math.isfinite(now)
                or now < self._last_loop):
            self.stop('控制时钟无效')
            return
        self._last_packet = self._pending_packet
        self._pending_packet = None
        self._sending = False
        self._next_send = now + self.config.send_period_s

    def step(self, sample, ctl_status, wrm_status, *, now,
             service_alive=True, link_active=True, exit_requested=False):
        """以同一单调时钟推进；调用者先取全部快照，再取 now。"""
        if self.finished:
            return self._result()
        if self._pending_packet is not None:
            return self.stop('上一条控制发送结果未返回')
        if not link_active:
            return self.stop('控制板连接已断开')
        if not isinstance(sample, GamepadSnapshot):
            return self.stop('输入样本格式错误')
        if any(type(value) is not int or value < 0 for value in (
                sample.exit_seq, sample.loss_seq, sample.rudder_center_seq)):
            return self.stop('输入事件序号无效')
        if exit_requested or sample.button_x or sample.exit_seq != self._exit_seq:
            return self.stop('X/ESC 退出')
        if (not service_alive or not sample.connected or
                sample.index != self.controller_index or sample.loss_seq != self._loss_seq):
            return self.stop('手柄断开、采集失败或连接曾中断；重新进入才能接管')
        if any(type(value) not in (int, float) or not math.isfinite(value)
               for value in (now, sample.sample_time)):
            return self.stop('输入时刻无效')
        age = now - sample.sample_time
        if not math.isfinite(age) or age < 0 or age > self.config.input_timeout_s:
            return self.stop('手柄输入样本过期')
        dt = now - self._last_loop
        if not math.isfinite(dt) or dt < 0:
            return self.stop('控制时钟无效')
        if self.phase != 'WAIT_CENTER' and dt > self.config.input_timeout_s:
            return self.stop('控制循环发生长时间停顿')
        self._last_loop = now
        try:
            self.target = map_gamepad_to_target(sample, self.config)
            centered = is_gamepad_neutral(sample, self.config)
        except (ValueError, TypeError, OverflowError) as exc:
            return self.stop('输入或控制异常：{}'.format(exc))
        subscribe = False
        if self.phase == 'WAIT_CENTER':
            if not centered:
                return self._result()
            self._after_ctl, self._after_wrm = ctl_status[0], wrm_status[0]
            self.phase = 'PREPARING'
            self._deadline = now + self.config.prepare_timeout_s
            self._next_send = now
            subscribe = True
        ready, rejection = check_ready(ctl_status, wrm_status, self._after_ctl,
                                       self._after_wrm, now, self.config.telemetry_timeout_s)
        if rejection:
            return self.stop(rejection)
        if self.phase == 'ACTIVE' and not ready:
            return self.stop('板端 PID 状态不再满足直控条件')
        if self.phase == 'PREPARING':
            if ready and centered and self.control_attempted:
                self.phase = 'ACTIVE'
                dt = 0.0
                self.rudder['center_seq'] = sample.rudder_center_seq
                self._next_send = now
            elif now >= self._deadline:
                return self.stop('准备超时；未观察到所需状态或手柄未回中')
        angle, rudder_force = 0, False
        if self.phase == 'ACTIVE':
            angle, rudder_force = update_rudder(self.rudder, self.target, sample, self.config, dt)
        packet = build_auto_packet(
            self.target if self.phase == 'ACTIVE' else ControlTarget(), self.config, angle)
        force_stop = self._last_packet is not None and any(
            self._last_packet[key] != 0 and packet[key] == 0 for key in (
                'thrustmotor1se_speed_rpm', 'thrustmotor2se_speed_rpm',
                'pitchmotor_enable', 'rollmotor_enable'))
        if force_stop or rudder_force or now >= self._next_send:
            self._pending_packet = dict(packet)
            return self._result(subscribe=subscribe, packet=packet)
        return self._result(subscribe=subscribe)
