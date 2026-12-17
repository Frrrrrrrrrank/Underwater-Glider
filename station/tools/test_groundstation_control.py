"""网页控制会话及唯一发送者的离线回归，不监听设备端口。"""

from copy import deepcopy
from dataclasses import replace
import asyncio
import json
from pathlib import Path
import socket
import sys
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gamepad_control import GamepadConfig, GamepadSnapshot
from groundstation.control_service import ControlError, ManualControlService
from groundstation.ethernet_link import EthernetRealtimeLink
from groundstation.models import LinkStatus
from groundstation.state_store import StateStore
from manual_control import default_auto_packet
from ugcp_protocol import MSG_CONTROL19_LATCHED, MSG_CONTROL21_STREAM, MSG_WORM_CALIB, parse_frame

try:
    from groundstation.app import create_app
except ModuleNotFoundError as exc:
    if exc.name not in {'fastapi', 'starlette'}:
        raise
    create_app = None


def browser_input(**changes):
    value = dict(left_x=0.0, forward=0.0, left_trigger=0.0, right_trigger=0.0,
                 button_y=False, button_a=False, dpad_left=False, dpad_right=False,
                 button_b=False)
    value.update(changes)
    return value


def calibration_report(**changes):
    row = dict(schema=3, calib_state=2, calib_fail=0, calib_hold=0, data_fresh=1,
               home_state=3, home_fail=0, roll_home_state=6, roll_home_fail=0, roll_valid=1)
    row.update(changes)
    return row


def calibration_request(status, action='start', index=1):
    msg = dict(op='calibration', action=action, request_id='%032x' % index, seq=1,
               device_session_id=status['device_session_id'], revision=status['revision'])
    if action == 'start':
        msg['confirmed'] = True
    return msg


class FakeClock:
    now = 10.0

    def __call__(self):
        return self.now


class FakeGamepad:
    config = GamepadConfig()

    def __init__(self, clock):
        self.clock = clock
        self.alive = True
        self.changes = {}

    def control_sample(self, index):
        sample = GamepadSnapshot(index=index, connected=True, sample_time=self.clock())
        return replace(sample, **self.changes), self.alive


class FakeLink:
    def __init__(self):
        self.commands = []
        self.events = []
        self.prepared = []
        self.fail_motion = False
        self.raise_neutral = False
        self.raise_event = False

    def prepare_manual(self, session_id):
        self.prepared.append(session_id)
        return True

    def recording_snapshot(self):
        return {'status': 'disabled', 'session_id': None}

    def record_control(self, session_id, event):
        if self.raise_event:
            raise OSError('模拟事件记录失败')
        self.events.append(deepcopy(event))

    def send_manual_packet(self, session_id, packet, *, latched=False, context=None, guard=None):
        if guard is not None and not guard():
            return {'success': False, 'error': '发送前控制会话已失效'}
        command = dict(session_id=session_id, packet=dict(packet), latched=latched,
                       context=deepcopy(context), success=True, error=None)
        self.commands.append(command)
        if latched and packet['eth_control_flag'] and self.raise_neutral:
            raise OSError('模拟中立发送异常')
        if not latched and self.fail_motion and any(packet[key] for key in (
                'pitchmotor_enable', 'rollmotor_enable', 'thrustmotor1se_speed_rpm',
                'thrustmotor2se_speed_rpm', 'rudder_angle_cdeg')):
            command.update(success=False, error='模拟发送失败')
        return dict(command)


class FakeSocket:
    def __init__(self, fail=False):
        self.frames = []
        self.fail = fail
        self.closed = False

    def sendall(self, frame):
        if self.fail:
            raise socket.error('模拟部分发送失败')
        self.frames.append(parse_frame(frame))

    def shutdown(self, mode):
        self.closed = True

    def close(self):
        self.closed = True


class ControlServiceTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.store = StateStore(clock=self.clock)
        self.store.set_link(LinkStatus.CONNECTED, session_id='device-one')
        self.gamepad = FakeGamepad(self.clock)
        self.link = FakeLink()
        self.service = ManualControlService(self.store, self.link, self.gamepad,
                                             enabled=True, clock=self.clock)
        self.publish()
        self.seq = 0

    def publish(self, *, ctl=None, wrm=None):
        fields = {'seq': int(round(self.clock() * 1000)), 't_ms': int(round(self.clock() * 1000))}
        self.store.publish_telemetry('ugctl', dict(fields, **(ctl or {'mode': 0, 'armed': 0})),
                                     session_id='device-one')
        self.store.publish_telemetry('ugwrm', dict(fields, **(wrm or {
            'schema': 3, 'calib_state': 0, 'calib_hold': 0})), session_id='device-one')

    def acquire(self, source='browser', owner='page-one', **changes):
        value = {'op': 'acquire', 'seq': 0, 'source': source, 'slot': 0,
                 'max_percent': 20, 'device_session_id': 'device-one'}
        if source == 'browser':
            value['input'] = browser_input()
        value.update(changes)
        return self.service.handle(owner, value)

    def heartbeat(self, owner='page-one', **changes):
        self.seq += 1
        message = {'op': 'heartbeat', 'seq': self.seq}
        if self.service.snapshot()['source'] == 'browser':
            message['input'] = browser_input(**changes)
        return self.service.handle(owner, message)

    def active(self, source='browser'):
        self.acquire(source)
        self.service.tick()
        self.clock.now += .1
        self.publish()
        self.heartbeat()
        self.service.tick()
        self.assertEqual(self.service.snapshot()['phase'], 'ACTIVE')

    def assert_released(self):
        state = self.service.snapshot('page-one')
        self.assertEqual(state['phase'], 'FINISHED')
        self.assertFalse(state['occupied'])
        self.assertFalse(state['owned'])
        releases = [item['packet']['eth_control_flag'] for item in self.link.commands if item['latched']]
        self.assertEqual(releases[-2:], [1, 0])

    def test_sent_summary_decodes_only_matching_written_packets(self):
        self.gamepad.config = replace(self.gamepad.config, motor1_is_left=False,
                                      motor1_forward_dir=1, motor2_forward_dir=0)
        self.active()
        self.heartbeat(forward=1, button_y=True, dpad_left=True)
        self.service.tick()
        # 刚更新的输入还没写出，界面应仍显示上一拍的中立指令。
        self.assertEqual(self.service._last_command['packet']['pitchmotor_enable'], 0)
        self.clock.now += .1
        self.publish()
        self.service.tick()
        event = self.service._last_command
        event['send_end_ns'] = int(self.clock() * 1e9)
        event['packet'].update(thrustmotor1se_speed_rpm=8, thrustmotor_direction=0,
                               thrustmotor2se_speed_rpm=16, thrustmotor_direction2=0,
                               rudder_angle_cdeg=-350)
        summary = self.service.snapshot()['sent_summary']
        self.assertEqual((summary['left_pct'], summary['right_pct']), (16, -8))
        self.assertEqual((summary['pitch_rpm'], summary['roll_rpm']), (-100, 300))
        self.assertEqual(summary['rudder_deg'], -3.5)
        self.clock.now += .36
        self.assertAlmostEqual(self.service.snapshot()['sent_summary']['age_ms'], 360, delta=1)
        for change in ({'success': False}, {'session_id': 'other'}, {'context': {}},
                       {'send_end_ns': None}, {'packet': {}},
                       {'packet': {**event['packet'], 'rollmotor_enable': 0}}):
            with self.subTest(change=change), patch.dict(event, change):
                self.assertIsNone(self.service.snapshot()['sent_summary'])
        self.service.release('page-one')
        self.assertIsNone(self.service.snapshot()['sent_summary'])

    def test_disabled_and_wrong_device_cannot_acquire(self):
        self.service.enabled = False
        with self.assertRaises(ControlError):
            self.acquire()
        self.service.enabled = True
        with self.assertRaises(ControlError):
            self.acquire(device_session_id='old-device')
        self.assertEqual(self.link.commands, [])

    def test_one_owner_and_one_input_source_per_session(self):
        self.active()
        with self.assertRaises(ControlError):
            self.acquire('gamepad', owner='page-two')
        with self.assertRaises(ControlError):
            self.heartbeat('page-two', forward=1)
        self.service.release('page-two')
        self.assertTrue(self.service.snapshot('page-one')['owned'])
        self.assertEqual(self.service.snapshot()['source'], 'browser')

    def test_sequence_and_malformed_heartbeat_do_not_extend_lease(self):
        self.active()
        deadline = self.service._deadline
        for seq, value in ((self.seq, browser_input()),
                           (self.seq + 1, browser_input(forward=float('nan'))),
                           (self.seq + 1, browser_input(button_a=1)),
                           (True, browser_input())):
            with self.subTest(sequence=seq, value=value), self.assertRaises(ControlError):
                self.service.handle('page-one', {'op': 'heartbeat', 'seq': seq, 'input': value})
            self.assertEqual(self.service._deadline, deadline)

    def test_lease_timeout_finishes_and_heartbeat_cannot_recover(self):
        self.active()
        self.clock.now += .501
        with patch('groundstation.control_service.time.sleep'):
            self.service.tick()
        self.assert_released()
        with self.assertRaises(ControlError):
            self.heartbeat(forward=1)
        self.assertFalse(self.service.snapshot()['occupied'])

    def test_short_press_release_is_not_replayed_after_next_tick(self):
        self.active()
        before = len(self.link.commands)
        self.clock.now += .02
        self.heartbeat(button_y=True)
        self.clock.now += .01
        self.heartbeat()
        self.service.tick()
        self.assertTrue(all(command['packet']['pitchmotor_enable'] == 0
                            for command in self.link.commands[before:]))

    def test_release_of_active_pitch_does_not_wait_for_heartbeat(self):
        self.active()
        self.clock.now += .11
        self.heartbeat(button_y=True)
        self.service.tick()
        self.assertEqual(self.link.commands[-1]['packet']['pitchmotor_speed_rpm'], -100)
        self.clock.now += .02
        self.heartbeat()
        self.service.tick()
        self.assertEqual(self.link.commands[-1]['packet']['pitchmotor_enable'], 0)

    def test_short_b_press_preserves_event_between_ticks(self):
        self.active()
        self.clock.now += .11
        self.heartbeat(right_trigger=1)
        self.service.tick()
        self.assertGreater(self.link.commands[-1]['packet']['rudder_angle_cdeg'], 0)
        self.clock.now += .01
        self.heartbeat(button_b=True)
        self.clock.now += .01
        self.heartbeat()
        self.service.tick()
        self.assertEqual(self.link.commands[-1]['packet']['rudder_angle_cdeg'], 0)

    def test_device_reconnect_and_long_pause_are_terminal(self):
        self.active()
        self.store.clear_session_telemetry()
        self.store.set_link(LinkStatus.CONNECTED, session_id='device-two')
        with patch('groundstation.control_service.time.sleep'):
            self.service.tick()
        self.assert_released()
        self.assertIn('设备连接已变化', self.service.snapshot()['reason'])
        self.setUp()
        self.active()
        self.clock.now += .3
        self.heartbeat(forward=1)
        with patch('groundstation.control_service.time.sleep'):
            self.service.tick()
        self.assert_released()
        self.assertIn('长时间停顿', self.service.snapshot()['reason'])

    def test_send_failure_attempts_both_neutral_and_release(self):
        self.active()
        self.link.fail_motion = True
        self.clock.now += .11
        self.heartbeat(forward=1)
        with patch('groundstation.control_service.time.sleep'):
            self.service.tick()
        self.assert_released()
        motion = [item for item in self.link.commands if item['packet']['thrustmotor1se_speed_rpm']]
        self.assertEqual(len(motion), 1)

    def test_gamepad_loss_event_and_browser_injection_rejected(self):
        self.active('gamepad')
        with self.assertRaises(ControlError):
            self.service.handle('page-one', {'op': 'heartbeat', 'seq': 2, 'input': browser_input()})
        self.gamepad.changes = {'loss_seq': 1}
        with patch('groundstation.control_service.time.sleep'):
            self.service.tick()
        self.assert_released()

    def test_recording_exception_cannot_block_neutral_release(self):
        self.active()
        self.link.raise_event = True
        with patch('groundstation.control_service.time.sleep'):
            self.service.release('page-one')
        self.assert_released()

    def test_neutral_exception_still_attempts_release_and_clears_owner(self):
        self.active()
        self.link.raise_neutral = True
        with patch('groundstation.control_service.time.sleep'):
            self.service.release('page-one')
        self.assert_released()
        self.assertIn('失败', self.service.snapshot()['reason'])

    def test_stopped_service_rejects_new_acquisition(self):
        self.service.stop()
        with self.assertRaises(ControlError):
            self.acquire()
        self.assertFalse(self.service.snapshot()['occupied'])

    def test_subscription_failure_never_attempts_control(self):
        self.acquire()
        with patch.object(self.link, 'prepare_manual', return_value=False):
            self.service.tick()
        self.assertEqual(self.link.commands, [])
        self.assertFalse(self.service.snapshot()['occupied'])
        self.assertIn('订阅', self.service.snapshot()['reason'])

    def test_duplicate_state_does_not_satisfy_new_feedback_requirement(self):
        self.acquire()
        self.service.tick()
        old = self.store.control_observation()
        self.clock.now += .1
        self.heartbeat()
        for topic, observation in zip(('ugctl', 'ugwrm'), old[1:]):
            self.store.publish_telemetry(topic, observation[1], session_id='device-one')
        self.service.tick()
        self.assertEqual(self.service.snapshot()['phase'], 'PREPARING')
        self.clock.now += .1
        self.publish()
        self.heartbeat()
        self.service.tick()
        self.assertEqual(self.service.snapshot()['phase'], 'ACTIVE')

    def test_worker_input_exception_releases_and_stops_cleanly(self):
        self.active('gamepad')
        finished = threading.Event()
        original = self.link.record_control

        def observe(session_id, event):
            original(session_id, event)
            if event.get('type') == 'control.finished':
                finished.set()

        with patch.object(self.gamepad, 'control_sample', side_effect=RuntimeError('模拟采样异常')):
            with patch.object(self.link, 'record_control', side_effect=observe):
                self.service.start()
                try:
                    self.assertTrue(finished.wait(2))
                finally:
                    self.service.stop()
        self.assertFalse(self.service.shutdown_pending)
        self.assert_released()
        self.assertIn('模拟采样异常', self.service.snapshot()['reason'])


class CalibrationTests(unittest.TestCase):
    """真实组帧与控制服务，加一个不能联网的内存 socket。时间和设备反馈均手工推进。"""
    def setUp(self):
        self.fixture = ControlServiceTests()
        self.fixture.setUp()
        self.service, self.clock = self.fixture.service, self.fixture.clock
        self.store = self.fixture.store
        self.link = EthernetRealtimeLink(self.store)
        self.socket = FakeSocket()
        self.link._set_connection(self.socket, 'device-one')
        self.service.link = self.link
        self.publish()

    def publish(self, dt=.2, ctl=None, **changes):
        self.clock.now += dt
        self.fixture.publish(wrm=calibration_report(**changes), ctl=ctl)
        return self.state()

    def state(self):
        return self.service.snapshot()['calibration']

    def send(self, action='start', index=1, **changes):
        msg = calibration_request(self.state(), action, index)
        msg.update(changes)
        return self.service.handle('window-2', msg)['calibration']

    def test_confirmation_device_mode_and_schema_are_required(self):
        self.assertTrue(self.state()['can_start'])
        for i, change in enumerate((dict(confirmed=False), dict(confirmed=1), dict(action='write'),
                                    dict(device_session_id='old'), dict(revision='old'), dict(payload=1),
                                    dict(request_id='bad'), dict(request_id=[1])), start=1):
            with self.subTest(change=change), self.assertRaises(ControlError):
                self.send(index=i, **change)
        self.service.enabled = False
        self.assertFalse(self.state()['enabled'])
        with self.assertRaises(ControlError):
            self.send()
        self.service.enabled = True
        for i, change in enumerate((dict(schema=2), dict(calib_state=1), dict(calib_state=True),
                                   dict(calib_hold=1), dict(calib_hold=None), dict(roll_valid=-1),
                                   dict(ctl={'mode': 0, 'armed': 1}), dict(ctl={'mode': 1, 'armed': 0}),
                                   dict(ctl={'mode': False, 'armed': 0})), start=20):
            self.assertFalse(self.publish(**change)['can_start'])
            with self.assertRaises(ControlError):
                self.send(index=i)
        self.assertEqual(self.socket.frames, [])

    def test_old_or_expired_sample_never_starts(self):
        self.clock.now += .501
        with self.assertRaises(ControlError):
            self.send()
        for topic in ('ugctl', 'ugwrm'):
            self.publish()
            row = {'mode': 0, 'armed': 0} if topic == 'ugctl' else calibration_report()
            self.store.publish_telemetry(topic, row, session_id='old')
            self.assertFalse(self.state()['can_start'])
            self.store.publish_telemetry(topic, row, session_id='device-one', stale_after_ms=10)
            self.clock.now += .011
            self.assertFalse(self.state()['can_start'])
        self.assertEqual(self.socket.frames, [])

    def test_start_once_excludes_manual_and_identical_replies_do_not_confirm(self):
        first = calibration_request(self.state())
        pending = self.send()
        self.assertTrue(pending['can_cancel'])
        self.assertFalse(self.service.snapshot()['occupied'])
        for msg in (first, calibration_request(pending, index=2)):
            with self.assertRaises(ControlError):
                self.service.handle('other', msg)
        with self.assertRaises(ControlError):
            self.fixture.acquire()
        self.assertEqual(self.publish()['phase'], 'pending')
        self.assertEqual(self.publish(dt=.85)['phase'], 'unconfirmed')
        self.assertFalse(self.state()['can_cancel'])
        self.assertTrue(self.state()['can_start'])
        with self.assertRaises(ControlError):
            self.send()
        self.assertEqual(len(self.socket.frames), 1)
        self.assertEqual(self.socket.frames[0][0::2], (MSG_WORM_CALIB, bytes([1])))

    def test_live_owner_and_old_dialog_cannot_start(self):
        old = calibration_request(self.state())
        self.fixture.acquire()
        with self.assertRaises(ControlError):
            self.send(index=2)
        self.assertTrue(self.service.snapshot('page-one')['owned'])
        self.service.release('page-one')
        with self.assertRaises(ControlError):
            self.service.handle('other', old)
        self.assertEqual(self.socket.frames, [])

    def test_running_and_stale_cancel_single_write_then_terminal(self):
        self.link._send_stream_mask(self.socket, 13)
        self.send()
        status = self.publish(calib_state=1, calib_hold=1, home_state=1, roll_home_state=1, roll_valid=0)
        self.assertEqual(status['phase'], 'running')
        self.clock.now += .7
        self.assertFalse(self.state()['fresh'])
        self.assertTrue(self.state()['can_cancel'])
        self.assertEqual(self.send('cancel', 2)['phase'], 'cancelling')
        self.service.release('window-2')
        self.service.tick()
        self.assertTrue(self.state()['busy'])
        with self.assertRaises(ControlError):
            self.send('cancel', 3)
        self.assertEqual(self.publish(calib_state=4, calib_fail=3, calib_hold=1, roll_valid=0)['phase'], 'reported')
        self.assertFalse(self.state()['can_cancel'])
        self.assertFalse(self.state()['can_start'])
        self.assertEqual([f[0::2] for f in self.socket.frames[1:]], [(MSG_WORM_CALIB, bytes([1])), (MSG_WORM_CALIB, bytes([0]))])
        sequences = [f[1] for f in self.socket.frames]
        self.assertEqual(sequences, list(range(sequences[0], sequences[0]+3)))

    def test_no_report_after_start_allows_cancel_but_no_automatic_retry(self):
        self.send()
        self.clock.now += 3
        self.service.tick()
        self.assertTrue(self.state()['can_cancel'])
        self.assertEqual(self.state()['phase'], 'unconfirmed')
        self.send('cancel', 2)
        self.clock.now += 2
        self.service.tick()
        self.assertEqual(self.state()['phase'], 'cancel_unconfirmed')
        self.assertTrue(self.state()['busy'])
        with self.assertRaises(ControlError):
            self.fixture.acquire()
        self.assertEqual(len(self.socket.frames), 2)

    def test_cancel_before_first_running_report_invalidates_old_reference(self):
        # 5 Hz 回报可能只看见取消后的总状态。两分轴仍为完成不能盖掉取消。
        self.assertTrue(self.send()['can_cancel'])
        self.assertEqual(self.send('cancel', 2)['phase'], 'cancelling')
        status = self.publish(calib_state=4, calib_fail=3, calib_hold=1, roll_valid=0,
                              home_state=3, roll_home_state=6)
        self.assertEqual(status['phase'], 'reported')
        self.assertFalse(status['busy'])
        self.assertFalse(status['can_cancel'])
        self.assertFalse(status['can_start'])
        self.assertEqual(status['request_id'], '%032x' % 2)
        self.assertEqual([frame[2] for frame in self.socket.frames], [b'\x01', b'\x00'])

    def test_explicit_cancel_retry_only_after_new_running_report(self):
        running = dict(calib_state=1, calib_hold=1, home_state=1, roll_home_state=1, roll_valid=0)
        self.send()
        self.publish(**running)
        self.send('cancel', 2)
        self.clock.now += 1.1
        self.service.tick()
        self.assertEqual(self.state()['phase'], 'cancel_unconfirmed')
        self.assertFalse(self.state()['can_cancel'])
        with self.assertRaises(ControlError):
            self.send('cancel', 3)
        fresh = self.publish(**running)
        self.assertTrue(fresh['busy'])
        self.assertTrue(fresh['can_cancel'])
        self.assertEqual(len(self.socket.frames), 2)
        self.assertEqual(self.send('cancel', 4)['phase'], 'cancelling')
        with self.assertRaises(ControlError):
            self.send('cancel', 4)
        self.assertEqual([frame[2] for frame in self.socket.frames], [b'\x01', b'\x00', b'\x00'])

    def test_quick_failure_requires_neutral_reacquire_for_hold(self):
        self.send()
        failure = dict(calib_state=3, calib_fail=1, home_state=4, home_fail=1, calib_hold=1, roll_valid=0)
        status = self.publish(**failure)
        self.assertEqual(status['phase'], 'reported')
        self.assertFalse(status['can_cancel'])
        self.assertFalse(status['can_start'])
        self.assertFalse(self.service.snapshot()['occupied'])
        self.fixture.acquire()
        self.service.tick()
        self.publish(**failure)
        self.fixture.heartbeat()
        self.service.tick()
        self.assertEqual(self.service.snapshot()['phase'], 'PREPARING')
        self.publish(**{**failure, 'calib_hold': 0})
        self.fixture.heartbeat()
        self.service.tick()
        self.assertEqual(self.service.snapshot()['phase'], 'ACTIVE')

    def test_finish_between_click_and_send_suppresses_late_cancel(self):
        self.send()
        self.publish(calib_state=1, calib_hold=1, home_state=2, roll_home_state=2, roll_valid=0)
        sender = self.link.send_worm_calibration
        def late(*args, **kw):
            # 等待发送锁时刚好完成。只推送数据，不提前触发服务的观察函数。
            self.clock.now += .2
            self.fixture.publish(wrm=calibration_report(calib_hold=1))
            return sender(*args, **kw)
        with patch.object(self.link, 'send_worm_calibration', side_effect=late):
            with self.assertRaisesRegex(ControlError, '状态已变化'):
                self.send('cancel', 2)
        self.assertEqual(len(self.socket.frames), 1)
        self.assertFalse(self.state()['can_cancel'])

    def test_new_device_discards_pending_and_rejects_old_cancel(self):
        self.send()
        cancel = calibration_request(self.state(), 'cancel', index=2)
        self.store.set_link(LinkStatus.DISCONNECTED)
        self.assertFalse(self.state()['can_cancel'])
        self.store.set_link(LinkStatus.CONNECTED, session_id='device-two')
        self.link._set_connection(self.socket, 'device-two')
        self.assertFalse(self.state()['can_start'])
        self.assertFalse(self.state()['busy'])
        self.store.publish_telemetry('ugwrm', calibration_report(calib_state=1), session_id='device-two')
        self.assertTrue(self.state()['can_cancel'])
        with self.assertRaises(ControlError):
            self.service.handle('old-tab', cancel)
        self.assertEqual(len(self.socket.frames), 1)

    def test_send_error_closes_link_and_recording_error_does_not_replay(self):
        self.socket.fail = True
        with self.assertRaises(ControlError):
            self.send()
        self.assertTrue(self.socket.closed)
        self.assertEqual(self.socket.frames, [])
        self.assertTrue(self.state()['busy'])
        self.assertEqual(self.state()['phase'], 'unconfirmed')
        self.store.set_link(LinkStatus.DISCONNECTED)
        self.assertFalse(self.state()['can_start'])
        self.store.set_link(LinkStatus.CONNECTED, session_id='device-one')
        self.publish()
        self.socket = FakeSocket()
        self.link._set_connection(self.socket, 'device-one')
        class BrokenRecorder:
            def record_control(self, _event):
                raise OSError('模拟校准记录失败')
        self.link._recorder = BrokenRecorder()
        self.assertTrue(self.send(index=2)['busy'])
        self.assertIn('记录失败', self.service.snapshot()['recording_error'])
        self.assertEqual(len(self.socket.frames), 1)

    def test_record_only_transitions_and_rejections_under_current_connection(self):
        class Recorder:
            def __init__(self):
                self.events = []

            def record_control(self, event):
                self.events.append(deepcopy(event))
        recorder = self.link._recorder = Recorder()
        self.send()
        self.publish(calib_state=1)
        self.publish(calib_state=1)
        self.publish(calib_state=2, calib_hold=1)
        with self.assertRaises(ControlError):
            self.send('cancel', 2)
        self.assertEqual([e['type'] for e in recorder.events],
                         ['calibration.requested', 'calibration.command', 'calibration.observed',
                          'calibration.observed', 'calibration.requested', 'calibration.rejected'])
        self.assertTrue(all(e['session_id'] == 'device-one' for e in recorder.events))


class ManualSenderTests(unittest.TestCase):
    def setUp(self):
        self.store = StateStore()
        self.link = EthernetRealtimeLink(self.store)
        self.socket = FakeSocket()
        self.link._set_connection(self.socket, 'one')

    def test_wrong_session_and_revoked_guard_send_no_bytes(self):
        result = self.link.send_manual_packet('old', default_auto_packet())
        self.assertFalse(result['success'])
        result = self.link.send_manual_packet('one', default_auto_packet(), guard=lambda: False)
        self.assertFalse(result['success'])
        self.assertEqual(self.socket.frames, [])

    def test_partial_send_closes_connection_and_reports_actual_attempt(self):
        self.socket.fail = True
        result = self.link.send_manual_packet('one', default_auto_packet())
        self.assertFalse(result['success'])
        self.assertTrue(self.socket.closed)
        self.assertIsNotNone(result['sequence'])
        self.assertIsNotNone(result['send_start_ns'])
        self.assertIsNotNone(result['send_end_ns'])

    def test_subscriptions_and_manual_commands_share_sequence_and_send_lock(self):
        self.link._send_stream_mask(self.socket, 13)
        self.assertTrue(self.link.send_manual_packet('one', default_auto_packet())['success'])
        self.link._send_stream_mask(self.socket, 61)
        sequences = [frame[1] for frame in self.socket.frames]
        self.assertEqual(sequences, list(range(sequences[0], sequences[0] + 3)))

    def test_record_failure_does_not_change_successful_send_result(self):
        class BrokenRecorder:
            def record_control(self, event):
                raise OSError('模拟记录队列异常')

        self.link._recorder = BrokenRecorder()
        result = self.link.send_manual_packet('one', default_auto_packet())
        self.assertTrue(result['success'])
        self.assertEqual(len(self.socket.frames), 1)
        self.assertTrue(result.get('recording_error'))

    def test_waiting_motion_is_discarded_when_release_revokes_owner(self):
        # 使用真实服务和发送锁，模拟运动意图在订阅发送之后等待锁。
        fixture = ControlServiceTests('test_short_press_release_is_not_replayed_after_next_tick')
        fixture.setUp()
        fixture.link = self.link
        self.link._store = fixture.store
        self.link._connection_session = 'device-one'
        fixture.service = ManualControlService(fixture.store, self.link, fixture.gamepad,
                                               enabled=True, clock=fixture.clock)
        fixture.active()
        self.socket.frames.clear()
        fixture.clock.now += .11
        fixture.heartbeat(forward=1)
        waiting = threading.Event()
        original = self.link.send_manual_packet

        def observed(*args, **kwargs):
            if not kwargs.get('latched', False):
                waiting.set()
            return original(*args, **kwargs)

        errors = []

        def invoke(function):
            try:
                function()
            except BaseException as exc:
                errors.append(exc)

        with patch.object(self.link, 'send_manual_packet', side_effect=observed):
            self.link._send_lock.acquire()
            tick = threading.Thread(target=lambda: invoke(fixture.service.tick))
            release = threading.Thread(target=lambda: invoke(lambda: fixture.service.release('page-one')))
            try:
                tick.start()
                self.assertTrue(waiting.wait(2))
                release.start()
                self.assertTrue(fixture.service._revoked.wait(2))
            finally:
                self.link._send_lock.release()
                tick.join(3)
                if release.ident is not None:
                    release.join(3)
        self.assertFalse(tick.is_alive())
        self.assertFalse(release.is_alive())
        self.assertEqual(errors, [])
        self.assertTrue(self.socket.frames)
        self.assertTrue(all(frame[0] == MSG_CONTROL19_LATCHED for frame in self.socket.frames))
        self.assertEqual([frame[2][-1] for frame in self.socket.frames], [1, 0])
        self.assertFalse(fixture.service.snapshot()['occupied'])


class AsgiWebSocket:
    """调用真实 ASGI 应用与路由，仅传输层使用内存队列。"""

    def __init__(self, app, *, origin='http://127.0.0.1:8000'):
        self.app = app
        self.origin = origin
        self.incoming = asyncio.Queue()
        self.outgoing = asyncio.Queue()
        self.task = None

    async def start(self):
        headers = [(b'host', b'127.0.0.1:8000')]
        if self.origin is not None:
            headers.append((b'origin', self.origin.encode('ascii')))
        scope = {'type': 'websocket', 'asgi': {'version': '3.0'}, 'scheme': 'ws',
                 'path': '/api/v1/ws/control', 'raw_path': b'/api/v1/ws/control',
                 'query_string': b'', 'headers': headers,
                 'client': ('127.0.0.1', 12345), 'server': ('127.0.0.1', 8000),
                 'root_path': '', 'subprotocols': []}
        await self.incoming.put({'type': 'websocket.connect'})
        self.task = asyncio.create_task(self.app(scope, self.incoming.get, self.outgoing.put))
        return await asyncio.wait_for(self.outgoing.get(), 2)

    async def state(self):
        event = await asyncio.wait_for(self.outgoing.get(), 2)
        if event['type'] != 'websocket.send':
            raise AssertionError(event)
        return json.loads(event['text'])

    async def send(self, message):
        await self.incoming.put({'type': 'websocket.receive', 'text': json.dumps(message)})
        return await self.state()

    async def close(self):
        if self.task is not None and not self.task.done():
            await self.incoming.put({'type': 'websocket.disconnect', 'code': 1000})
        if self.task is not None:
            await asyncio.wait_for(self.task, 2)


@unittest.skipIf(create_app is None, '需要 FastAPI')
class ControlWebSocketTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.fixture = ControlServiceTests('test_short_press_release_is_not_replayed_after_next_tick')
        self.fixture.setUp()
        self.app = create_app(self.fixture.store, link_manager=self.fixture.link,
                              gamepad_preview=self.fixture.gamepad,
                              device_link_enabled=False, control_enabled=True)
        self.service = self.app.state.manual_control
        self.service.clock = self.fixture.clock
        self.connections = []

    async def asyncTearDown(self):
        for ws in self.connections:
            await ws.close()

    async def connect(self, **kwargs):
        ws = AsgiWebSocket(self.app, **kwargs)
        self.connections.append(ws)
        event = await ws.start()
        return ws, event

    async def acquire(self, ws):
        return await ws.send({'op': 'acquire', 'seq': 0, 'source': 'browser',
            'slot': 0, 'device_session_id': 'device-one', 'max_percent': 20,
            'input': browser_input()})

    async def active(self):
        ws, event = await self.connect()
        self.assertEqual(event['type'], 'websocket.accept')
        await ws.state()
        state = await self.acquire(ws)
        self.assertTrue(state['data']['owned'])
        self.service.tick()
        self.fixture.clock.now += .1
        self.fixture.publish()
        await ws.send({'op': 'heartbeat', 'seq': 1, 'input': browser_input()})
        self.service.tick()
        self.assertEqual(self.service.snapshot()['phase'], 'ACTIVE')
        return ws

    async def test_origin_filter_rejects_external_missing_and_malformed_origins(self):
        for origin in (None, 'https://example.com:8000', 'http://127.0.0.1:9000',
                       'http://user@localhost:8000', 'http://localhost:8000/path',
                       'http://localhost:notaport'):
            with self.subTest(origin=origin):
                ws, event = await self.connect(origin=origin)
                self.assertEqual(event, {'type': 'websocket.close', 'code': 1008, 'reason': ''})
                await ws.close()
        self.assertFalse(self.service.snapshot()['occupied'])

    async def test_disconnect_releases_owned_control(self):
        ws = await self.active()
        await ws.close()
        self.assertFalse(self.service.snapshot()['occupied'])
        self.assertEqual([item['packet']['eth_control_flag'] for item in self.fixture.link.commands
                          if item['latched']], [1, 0])

    async def test_second_socket_cannot_takeover_or_release_first_owner(self):
        first = await self.active()
        second, _ = await self.connect(origin='http://localhost:5173')
        initial = await second.state()
        self.assertFalse(initial['data']['owned'])
        self.assertTrue(initial['data']['occupied'])
        rejection = await self.acquire(second)
        self.assertIn('已有操作者', rejection['error'])
        self.assertTrue(rejection['data']['occupied'])
        await second.close()
        self.assertTrue(self.service.snapshot()['occupied'])
        reply = await first.send({'op': 'heartbeat', 'seq': 2, 'input': browser_input()})
        self.assertTrue(reply['data']['owned'])

    async def test_calibration_reply_is_correlated_and_one_shot_socket_has_no_lease(self):
        link = EthernetRealtimeLink(self.fixture.store)
        sock = FakeSocket()
        link._set_connection(sock, 'device-one')
        self.service.link = link
        self.fixture.clock.now += .2
        self.fixture.publish(wrm=calibration_report())
        ws, _ = await self.connect()
        message = calibration_request((await ws.state())['data']['calibration'])
        response = await ws.send(message)
        self.assertEqual(response['type'], 'calibration.result')
        self.assertEqual(response['request_id'], message['request_id'])
        self.assertIsNone(response['error'])
        await ws.close()
        self.assertFalse(self.service.snapshot()['occupied'])
        self.assertTrue(self.service.snapshot()['calibration']['can_cancel'])
        self.assertEqual(len(sock.frames), 1)

    async def test_invalid_json_ends_owned_session(self):
        ws = await self.active()
        await ws.incoming.put({'type': 'websocket.receive', 'text': '{broken'})
        result = await ws.state()
        self.assertTrue(result['error'])
        self.assertFalse(result['data']['occupied'])
        self.assertEqual(result['data']['phase'], 'FINISHED')

    async def test_oversized_message_closes_and_releases(self):
        ws = await self.active()
        await ws.incoming.put({'type': 'websocket.receive', 'text': 'x' * 8193})
        result = await asyncio.wait_for(ws.outgoing.get(), 2)
        self.assertEqual(result['type'], 'websocket.close')
        self.assertEqual(result['code'], 1009)
        await ws.close()
        self.assertFalse(self.service.snapshot()['occupied'])

    async def test_control_disabled_is_explicit_and_does_not_send(self):
        self.app = create_app(self.fixture.store, link_manager=self.fixture.link,
                              gamepad_preview=self.fixture.gamepad,
                              device_link_enabled=False, control_enabled=False)
        ws, event = await self.connect()
        self.assertEqual(event['type'], 'websocket.accept')
        self.assertFalse((await ws.state())['data']['enabled'])
        result = await self.acquire(ws)
        self.assertIn('控制未启用', result['error'])
        self.assertEqual(self.fixture.link.commands, [])

    async def test_snapshot_wait_does_not_block_asgi_event_loop(self):
        # 控制线程持锁期间，事件循环仍须处理断连/释放等其他任务。
        locked, release = threading.Event(), threading.Event()
        released_in_time = []

        def hold_control_lock():
            with self.service._lock:
                locked.set()
                released_in_time.append(release.wait(1.5))

        holder = threading.Thread(target=hold_control_lock)
        holder.start()
        self.assertTrue(locked.wait(1))

        async def other_request():
            await asyncio.sleep(.01)
            release.set()

        other = asyncio.create_task(other_request())
        try:
            ws, event = await self.connect()
            self.assertEqual(event['type'], 'websocket.accept')
            await ws.state()
            await other
        finally:
            release.set()
            holder.join(2)
            await other
        self.assertEqual(released_in_time, [True])


if __name__ == '__main__':
    unittest.main()
