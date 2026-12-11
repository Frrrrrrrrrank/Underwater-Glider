"""跨仓回归。仅当显式选用本机隔离的 ROS 域时才启动夹具和 rosbag。"""
import json
import os
import signal
import socket
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from groundstation.external_source import ExternalSource
from groundstation.mission_client import MissionClient
from groundstation.state_store import StateStore


def eventually(read, predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = read()
        if predicate(value):
            return value
        time.sleep(0.05)
    raise AssertionError(f"等待超时，最后状态 {value!r}")


def free_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


@unittest.skipUnless(os.getenv("URGC_ROS_INTEGRATION") == "1", "需要本机 ROS 2 Jazzy 实验环境")
class WiredRosIntegration(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"), "LOCALHOST")
        self.assertNotIn(os.getenv("ROS_DOMAIN_ID"), (None, "", "0"))
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def launch(self, *args):
        proc = subprocess.Popen(["ros2", *args], start_new_session=True,
                                stdout=subprocess.DEVNULL)
        def stop():
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        self.addCleanup(stop)
        return stop

    def mission_setup(self, origin="fixture"):
        port = free_port()
        self.db = Path(self.tmp.name) / "test.sqlite3"
        self.stop_server = self.launch("launch", "rov_bringup", "wired_mission.launch", f"origin:={origin}",
                                       f"port:={port}", f"database:={self.db}", "fixture_duration_s:=300.0")
        self.client = MissionClient("auv8", origin, port)
        self.client.start()
        self.addCleanup(self.client.stop)
        eventually(self.client.snapshot, lambda s: s["connected"], 15)
        return port

    def goal(self):
        return dict(op="start", request_id="r1", mission_id="m1",
                    goal=dict(frame_id="home", x_m=1.0, y_m=0.0, z_m=-0.5))

    def test_explicit_stop_reconnect_and_ledger(self):
        port = self.mission_setup()
        cmd = self.goal()
        accepted = self.client.command(cmd)
        self.assertEqual(accepted["mission"]["state"], "accepted", accepted)
        self.assertEqual(self.client.command(cmd), accepted)
        eventually(self.client.snapshot, lambda s: s["mission"] and s["mission"]["state"] == "running")
        self.client.stop()
        replacement = MissionClient("auv8", "fixture", port)
        replacement.start()
        self.addCleanup(replacement.stop)
        eventually(replacement.snapshot, lambda s: s["connected"])
        status = replacement.command(dict(op="query", mission_id="m1"))
        self.assertEqual(status["mission"]["goal"], cmd["goal"])
        reply = replacement.command(dict(op="stop", mission_id="m1", request_id="s1"))
        self.assertEqual(reply["mission"]["state"], "stopping")
        eventually(replacement.snapshot, lambda s: s["mission"]["state"] == "stopped")
        with sqlite3.connect(self.db) as ledger:
            states = [json.loads(row[0])["state"] for row in ledger.execute("SELECT body FROM events ORDER BY n")]
        self.assertEqual(states, ["accepted", "running", "stopping", "stopped"])
        print("fixture m1", cmd["goal"], states, flush=True)

    def test_live_without_executor(self):
        self.mission_setup("live")
        self.assertEqual(self.client.command(self.goal())["reason"], "executor_unavailable")

    def test_process_restart_and_reconciliation(self):
        port = self.mission_setup()
        before = self.client.snapshot()["boot_id"]
        self.assertTrue(self.client.command(self.goal())["ok"])
        self.stop_server()
        eventually(self.client.snapshot, lambda s: not s["connected"])
        self.launch("launch", "rov_bringup", "wired_mission.launch", "origin:=fixture",
                    f"port:={port}", f"database:={self.db}", "fixture_duration_s:=300.0")
        new = eventually(self.client.snapshot, lambda s: s["connected"] and s["boot_id"] != before)
        self.assertEqual(new["mission"]["state"], "unknown_after_restart")
        self.assertEqual(new["mission"]["mission_id"], "m1")
        self.assertEqual(new["mission"]["recovery"], "none")
        self.assertTrue(self.client.command(dict(op="stop_active", request_id="restart-stop"))["ok"])
        result = eventually(self.client.snapshot, lambda s: s["mission"]["state"] == "stopped")
        self.assertEqual(result["mission"]["stop_ack"], "confirmed")

    @unittest.skipUnless(os.getenv("URGC_WALL_TIMEOUT_TEST") == "1", "显式启用 120 秒实时时钟试验")
    def test_disconnected_for_two_real_minutes(self):
        port = self.mission_setup()
        self.assertTrue(self.client.command(self.goal())["ok"])
        self.client.stop()
        start = time.monotonic()
        def history():
            with sqlite3.connect(self.db) as db:
                return [json.loads(row[0]) for row in db.execute("SELECT body FROM events ORDER BY n")]
        time.sleep(118)
        self.assertEqual(history()[-1]["state"], "running")
        events = eventually(history, lambda rows: rows[-1]["recovery"] == "surfaced", 12)
        self.assertEqual([(e["state"], e["recovery"]) for e in events[-3:]],
                         [("stopping", "requested"), ("terminated", "surfacing"), ("terminated", "surfaced")])
        rejoined = MissionClient("auv8", "fixture", port)
        rejoined.start()
        self.addCleanup(rejoined.stop)
        eventually(rejoined.snapshot, lambda s: s["connected"])
        self.assertEqual(rejoined.command(dict(op="query", mission_id="m1"))["mission"], events[-1])
        print("fixture m1", round(time.monotonic()-start, 2), "s after disconnect", events[-1]["reason"], flush=True)

    def test_fusion_readiness_qualifies_pose(self):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        from geometry_msgs.msg import PoseStamped

        port = free_port()
        self.launch("launch", "rov_bringup", "wired_telemetry.launch", "origin:=sim", f"port:={port}")
        store = StateStore()
        with patch.dict(os.environ, URGC_ROV_PORT=str(port), URGC_VEHICLE_ID="hippo",
                        URGC_ROV_HOST="127.0.0.1", URGC_VEHICLE_TYPE="hippo4", URGC_ORIGIN="sim"):
            source = ExternalSource(store, "rov")
        source.start()
        self.addCleanup(source.stop)
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node("urgc_readiness_verification")
        self.addCleanup(node.destroy_node)
        pose_pub = node.create_publisher(PoseStamped, "/uuv00/state/pose", 5)
        diag_pub = node.create_publisher(DiagnosticArray, "/uuv00/state/diagnostics", 5)
        eventually(lambda: min(pose_pub.get_subscription_count(), diag_pub.get_subscription_count()),
                   lambda count: count > 0)
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = 1.25
        pose.pose.orientation.w = 1.0
        sample = lambda: store.read()[1]["telemetry"].get("pose", {})
        def send_pose():
            pose.header.stamp = node.get_clock().now().to_msg()
            pose_pub.publish(pose)
            return sample()
        def diagnostic(ready):
            array = DiagnosticArray()
            array.header.stamp = node.get_clock().now().to_msg()
            item = DiagnosticStatus()
            item.message = "READY" if ready else "WAIT_FRESH_PRESSURE"
            item.values = [KeyValue(key="ready", value="true" if ready else "false")]
            array.status = [item]
            diag_pub.publish(array)
            return send_pose()
        invalid = eventually(lambda: diagnostic(False),
                             lambda p: "navigation_not_ready" in p.get("quality", {}).get("reasons", []))
        self.assertEqual(invalid["quality"]["status"], "invalid")
        self.assertEqual(invalid["data"]["x_m"], 1.25)
        eventually(lambda: diagnostic(True), lambda p: p.get("quality", {}).get("status") == "valid")
        stale = eventually(send_pose, lambda p: "navigation_stale" in p.get("quality", {}).get("reasons", []))
        self.assertTrue(stale["fresh"])
        self.assertEqual(stale["quality"]["status"], "invalid")

    @unittest.skipUnless(os.getenv("URGC_HIPPO_BAG"), "需要已有 Hippo odometry 录包")
    def test_hippo_bag_matches_same_frame_and_sensor_stall(self):
        import rclpy
        import rosbag2_py
        from nav_msgs.msg import Odometry
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import FluidPressure

        bag = os.environ["URGC_HIPPO_BAG"]
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
        reader.set_filter(rosbag2_py.StorageFilter(topics=["/uuv00/odometry"]))
        originals = {}
        while reader.has_next():
            _, data, _ = reader.read_next()
            message = deserialize_message(data, Odometry)
            stamp = message.header.stamp
            originals[str(stamp.sec * 10**9 + stamp.nanosec)] = message
        self.assertTrue(originals)
        port = free_port()
        stop_gateway = self.launch("launch", "rov_bringup", "wired_telemetry.launch",
                                   "origin:=bag", "source_clock:=sim", "use_odometry:=true", f"port:={port}")
        def dial():
            try:
                return socket.create_connection(("127.0.0.1", port), timeout=2.0)
            except OSError:
                return None
        # 第一条 SSH 转发仍半开时，新的只读连接可以恢复。读端提交控制字节会被关闭。
        with eventually(dial, bool) as first, first.makefile("rb") as old:
            self.assertEqual(json.loads(old.readline())["origin"], "bag")
            with dial() as second, second.makefile("rb") as incoming:
                self.assertEqual(json.loads(incoming.readline())["origin"], "bag")
                second.sendall(b'{"op":"start"}\n')
                while incoming.readline():
                    pass
            while old.readline():
                pass
        store = StateStore()
        with patch.dict(os.environ, URGC_ROV_PORT=str(port), URGC_VEHICLE_ID="hippo",
                        URGC_ROV_HOST="127.0.0.1", URGC_VEHICLE_TYPE="hippo4", URGC_ORIGIN="bag"):
            source = ExternalSource(store, "rov")
        source.start()
        self.addCleanup(source.stop)
        read = lambda: store.read()[1]
        eventually(read, lambda s: s["device_link"]["status"] == "connected", 15)
        rclpy.init()
        self.addCleanup(rclpy.shutdown)
        node = rclpy.create_node("urgc_bag_verification")
        self.addCleanup(node.destroy_node)
        publisher = node.create_publisher(FluidPressure, "/uuv00/pressure", 5)
        eventually(publisher.get_subscription_count, lambda count: count > 0)
        def gateway_edges():
            # 从话题端点识别节点，兼容没有任何发布端点的节点在 Jazzy 图查询中返回不存在。
            is_gateway = lambda item: item.node_name == "wired_telemetry" and item.node_namespace == "/uuv00"
            subscriptions, publications = [], []
            for name, _ in node.get_topic_names_and_types():
                if any(map(is_gateway, node.get_subscriptions_info_by_topic(name))):
                    subscriptions.append(name)
                if any(map(is_gateway, node.get_publishers_info_by_topic(name))):
                    publications.append(name)
            return subscriptions, publications
        _, publications = eventually(gateway_edges, lambda edges: "/uuv00/odometry" in edges[0])
        self.assertEqual(publications, [])
        self.launch("bag", "play", bag, "--topics", "/uuv00/odometry", "--rate", "2")
        frame = eventually(read, lambda s: s["telemetry"].get("pose", {}).get("fresh", False), 18)
        sample = frame["telemetry"]["pose"]
        original = originals[sample["source_stamp_ns"]]
        pos = original.pose.pose.position
        data = sample["data"]
        self.assertEqual((data["x_m"], data["y_m"], data["z_m"]), (pos.x, pos.y, pos.z))
        self.assertEqual(data["frame"], original.header.frame_id)
        self.assertEqual(sample["clock_domain"], "sim")
        self.assertEqual(frame["telemetry"]["velocity"]["data"]["vx_mps"], original.twist.twist.linear.x)
        self.assertIn("navigation", frame["state"]["missing_topics"])
        pressure = FluidPressure()
        pressure.header.stamp = node.get_clock().now().to_msg()
        pressure.fluid_pressure = 100650.0
        publisher.publish(pressure)
        eventually(read, lambda s: s["telemetry"].get("pressure", {}).get("fresh"))
        stalled = eventually(read, lambda s: "pressure" in s["state"]["stale_topics"] and s["telemetry"]["pose"]["fresh"])
        self.assertEqual(stalled["device_link"]["status"], "connected")
        stop_gateway()
        lost = eventually(read, lambda s: s["device_link"]["status"] == "disconnected")
        self.assertFalse(lost["state"]["overall_fresh"])
        print("Hippo bag", len(originals), "timestamps; matched", sample["source_stamp_ns"], data,
              "pressure stale while pose fresh; then vehicle disconnected", flush=True)


if __name__ == "__main__":
    unittest.main()
