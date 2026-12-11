"""共享接管服务离线回归；不打开设备连接或真实手柄。"""

from dataclasses import replace
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from gamepad_control import GamepadConfig, GamepadSnapshot
from manual_control import ManualControlSession, neutral_release_packets
from ugcp_protocol import pack_control21_payload, pack_control_payload


def sample(now, **changes):
    return GamepadSnapshot(index=0, connected=True, sample_time=now, **changes)


def statuses(now, generation=2, *, ctl=None, wrm=None):
    return ((generation, ctl or {'mode': 0, 'armed': 0}, now),
            (generation, wrm or {'schema': 3, 'calib_state': 0, 'calib_hold': 0}, now))


class ManualSessionTests(unittest.TestCase):
    def new_session(self):
        return ManualControlSession(sample(10.0), now=10.0)

    def accept(self, session, now, decision):
        self.assertIsNotNone(decision.packet)
        session.begin_send()
        session.complete_send(True, now=now)
        return pack_control21_payload(**decision.packet)

    def active(self):
        session = self.new_session()
        first = session.step(sample(10), *statuses(10, 1), now=10)
        self.assertTrue(first.subscribe)
        self.assertEqual(first.phase, 'PREPARING')
        self.accept(session, 10, first)
        second = session.step(sample(10.1), *statuses(10.1), now=10.1)
        self.assertFalse(second.subscribe)
        self.assertEqual(second.phase, 'ACTIVE')
        self.accept(session, 10.1, second)
        return session

    def test_no_initial_command_until_individual_inputs_are_released(self):
        for changes in ({'forward': 1.0}, {'dpad_left': True, 'dpad_right': True},
                        {'left_trigger': 1.0, 'right_trigger': 1.0}, {'button_b': True}):
            with self.subTest(changes=changes):
                session = self.new_session()
                decision = session.step(sample(10, **changes), *statuses(10), now=10)
                self.assertEqual(decision.phase, 'WAIT_CENTER')
                self.assertFalse(decision.subscribe)
                self.assertIsNone(decision.packet)
                self.assertFalse(session.control_attempted)

    def test_new_feedback_and_successful_neutral_are_required_before_active(self):
        session = self.new_session()
        self.accept(session, 10, session.step(sample(10), *statuses(10, 4), now=10))
        # 同代缓存即使接收时间很新也不能满足本次接管。
        decision = session.step(sample(10.1), *statuses(10.1, 4), now=10.1)
        self.assertEqual(decision.phase, 'PREPARING')
        self.accept(session, 10.1, decision)
        decision = session.step(sample(10.2), *statuses(10.2, 5), now=10.2)
        self.assertEqual(decision.phase, 'ACTIVE')

    def test_pending_send_requires_completion_and_cannot_resume(self):
        session = self.new_session()
        session.step(sample(10), *statuses(10), now=10)
        result = session.step(sample(10.02), *statuses(10.02), now=10.02)
        self.assertTrue(result.finished)
        self.assertIn('发送结果', result.reason)
        self.assertFalse(session.control_attempted)
        self.assertTrue(session.step(sample(10.1), *statuses(10.1, 3), now=10.1).finished)

    def test_partial_or_failed_send_requires_cleanup_and_no_retry(self):
        session = self.active()
        result = session.step(sample(10.21, forward=1), *statuses(10.21), now=10.21)
        self.assertGreater(result.packet['thrustmotor1se_speed_rpm'], 0)
        session.begin_send()
        session.complete_send(False, now=10.21)
        self.assertTrue(session.control_attempted)
        self.assertTrue(session.finished)
        result = session.step(sample(10.22, forward=1), *statuses(10.22), now=10.22)
        self.assertIsNone(result.packet)

    def test_pitch_and_roll_release_preempts_next_heartbeat(self):
        session = self.active()
        moving = session.step(sample(10.21, button_y=True, dpad_left=True),
                              *statuses(10.21), now=10.21)
        packet = self.accept(session, 10.21, moving)
        self.assertEqual(struct.unpack_from('<i', packet, 1)[0], -100)
        self.assertEqual(struct.unpack_from('<i', packet, 6)[0], 300)
        stop = session.step(sample(10.23), *statuses(10.23), now=10.23)
        packet = self.accept(session, 10.23, stop)
        self.assertEqual(packet[0:10], bytes(10))
        idle = session.step(sample(10.25), *statuses(10.25), now=10.25)
        self.assertIsNone(idle.packet)

    def test_rudder_hold_and_short_center_event_share_existing_mapping(self):
        session = self.active()
        moving = session.step(sample(10.21, right_trigger=1), *statuses(10.21), now=10.21)
        self.accept(session, 10.21, moving)
        held = session.step(sample(10.23), *statuses(10.23), now=10.23)
        self.accept(session, 10.23, held)
        self.assertEqual(held.packet['rudder_angle_cdeg'], 300)
        centered = session.step(sample(10.25, right_trigger=1, rudder_center_seq=1),
                                *statuses(10.25), now=10.25)
        self.accept(session, 10.25, centered)
        self.assertEqual(centered.packet['rudder_angle_cdeg'], 0)
        self.assertTrue(session.rudder['wait_release'])
        for at in (10.27, 10.29):
            step = session.step(sample(at, right_trigger=1, rudder_center_seq=1),
                                *statuses(at), now=at)
            self.assertIsNone(step.packet)
            self.assertEqual(session.rudder['angle_deg'], 0)

    def test_pid_calibration_and_stale_feedback_revoke_active(self):
        for changes in ({'ctl': {'mode': 1, 'armed': 1}},
                        {'wrm': {'schema': 3, 'calib_state': 1, 'calib_hold': 0}},
                        {'wrm': {'schema': 3, 'calib_state': 2, 'calib_hold': 1}}):
            with self.subTest(changes=changes):
                session = self.active()
                result = session.step(sample(10.12, button_y=True),
                                      *statuses(10.12, **changes), now=10.12)
                self.assertTrue(result.finished)
                self.assertIsNone(result.packet)
        session = self.active()
        result = session.step(sample(10.12), *statuses(8), now=10.12)
        self.assertTrue(result.finished)
        self.assertIn('遥测已过期', result.reason)

    def test_calibration_hold_can_clear_during_preparation(self):
        session = self.new_session()
        self.accept(session, 10, session.step(sample(10), *statuses(10, 1), now=10))
        waiting = session.step(sample(10.1), *statuses(10.1, wrm={
            'schema': 3, 'calib_state': 2, 'calib_hold': 1}), now=10.1)
        self.assertEqual(waiting.phase, 'PREPARING')
        self.accept(session, 10.1, waiting)
        self.assertEqual(session.step(sample(10.2), *statuses(10.2, 3), now=10.2).phase, 'ACTIVE')

    def test_all_input_loss_paths_are_terminal_without_automatic_reentry(self):
        for changes, flags in (({'exit_seq': 1}, {}), ({'loss_seq': 1}, {}),
                               ({'connected': False}, {}), ({'index': 1}, {}),
                               ({'sample_time': 9.0}, {}), ({}, {'service_alive': False}),
                               ({}, {'link_active': False}), ({}, {'exit_requested': True})):
            with self.subTest(changes=changes, flags=flags):
                session = self.active()
                bad = replace(sample(10.12), **changes)
                result = session.step(bad, *statuses(10.12), now=10.12, **flags)
                self.assertTrue(result.finished)
                self.assertIsNone(result.packet)
                self.assertTrue(session.step(sample(10.14), *statuses(10.14), now=10.14).finished)

    def test_long_pause_and_invalid_clock_do_not_catch_up_rudder(self):
        for now in (10.4, 9.9, float('nan'), float('inf'), True):
            with self.subTest(now=now):
                session = self.active()
                result = session.step(sample(now, right_trigger=1), *statuses(10.1), now=now)
                self.assertTrue(result.finished)
                self.assertEqual(session.rudder['angle_deg'], 0)

    def test_new_session_resets_rudder_after_exit(self):
        previous = self.active()
        self.accept(previous, 10.21, previous.step(
            sample(10.21, right_trigger=1), *statuses(10.21), now=10.21))
        self.assertGreater(previous.rudder['angle_deg'], 0)
        previous.stop('用户退出')
        fresh = self.new_session()
        self.assertEqual(fresh.rudder['angle_deg'], 0)
        self.assertFalse(fresh.rudder['wait_release'])
        self.assertFalse(fresh.control_attempted)

    def test_neutral_release_preserve_legacy_wire_bytes(self):
        neutral, release = neutral_release_packets()
        self.assertEqual(pack_control_payload(**neutral), bytes(18) + b'\x01')
        self.assertEqual(pack_control_payload(**release), bytes(19))


if __name__ == '__main__':
    unittest.main()
