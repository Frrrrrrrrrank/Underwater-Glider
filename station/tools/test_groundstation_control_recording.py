"""真实记录队列保存控制发送结果；只使用内存socket，不访问设备。"""

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from groundstation.ethernet_link import EthernetRealtimeLink
from groundstation.session_recorder import SessionRecorder
from groundstation.state_store import StateStore
from manual_control import default_auto_packet, neutral_release_packets


class Socket:
    def __init__(self, fail=False):
        self.fail, self.frames, self.closed = fail, [], False

    def sendall(self, frame):
        self.frames.append(frame)
        if self.fail:
            raise OSError("injected partial send")

    def shutdown(self, *_):
        self.closed = True

    def close(self):
        self.closed = True


class ControlRecordingTests(unittest.TestCase):
    def exercise(self, root, fail=False):
        recorder = SessionRecorder(Path(root))
        recorder.begin_session("device-session", "test-peer")
        link = EthernetRealtimeLink(StateStore(), recorder=recorder)
        connection = Socket(fail)
        link._set_connection(connection, "device-session")
        link.record_control("device-session", {"type": "control.acquired", "control_id": "operator"})
        context = {"input": {"button_y": True}, "control_id": "operator"}
        packet = default_auto_packet()
        packet.update(pitchmotor_enable=1, pitchmotor_speed_rpm=100)
        result = link.send_manual_packet("device-session", packet, context=context)
        # 提交后调用者再改变输入，不能污染异步写盘的数据。
        context["input"]["button_y"] = False
        packet["pitchmotor_speed_rpm"] = 999
        if not fail:
            for neutral in neutral_release_packets():
                link.send_manual_packet("device-session", neutral, latched=True)
        recorder.end_session("test_complete")
        recorder.stop()
        directory = Path(recorder.snapshot()["directory"])
        events = [json.loads(line) for line in (directory / "control.jsonl").read_text(encoding="utf-8").splitlines()]
        return result, connection, events, recorder.snapshot()

    def test_success_input_and_neutral_release_are_persisted(self):
        with tempfile.TemporaryDirectory() as root:
            result, connection, events, state = self.exercise(root)
            self.assertTrue(result["success"])
            self.assertEqual(len(connection.frames), 3)
            self.assertEqual(len(events), 4)
            sent = events[1]
            self.assertTrue(sent["context"]["input"]["button_y"])
            self.assertEqual(sent["packet"]["pitchmotor_speed_rpm"], 100)
            self.assertEqual(sent["session_id"], "device-session")
            self.assertGreaterEqual(sent["send_end_ns"], sent["send_start_ns"])
            self.assertEqual([row["packet"]["eth_control_flag"] for row in events[2:]], [1, 0])
            self.assertEqual(state["rows"]["control"], 4)
            self.assertEqual(state["dropped_records"], 0)

    def test_partial_send_is_saved_as_failure_and_closes_socket(self):
        with tempfile.TemporaryDirectory() as root:
            result, connection, events, _ = self.exercise(root, fail=True)
            self.assertFalse(result["success"])
            self.assertTrue(connection.closed)
            self.assertEqual(events[1]["error"], "injected partial send")
            self.assertFalse(events[1]["success"])

    def test_old_session_cannot_send_or_write_into_new_session(self):
        with tempfile.TemporaryDirectory() as root:
            recorder = SessionRecorder(Path(root))
            recorder.begin_session("new-session", "test-peer")
            link = EthernetRealtimeLink(StateStore(), recorder=recorder)
            connection = Socket()
            link._set_connection(connection, "new-session")
            result = link.send_manual_packet("old-session", default_auto_packet())
            link.record_control("old-session", {"type": "old-event"})
            recorder.end_session("test_complete")
            recorder.stop()
            self.assertFalse(result["success"])
            self.assertEqual(connection.frames, [])
            self.assertNotIn("control", recorder.snapshot()["files"])


if __name__ == "__main__":
    unittest.main()
