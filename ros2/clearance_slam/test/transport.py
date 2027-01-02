"""Exercise installed executables and their ROS interfaces in private namespaces."""

import os
import signal
import subprocess
import tempfile
import time
import unittest
from contextlib import contextmanager
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from clearance_slam.srv import PushKeyframe, PushScan
from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

BIN = Path(get_package_prefix("clearance_slam")) / "lib/clearance_slam"


@contextmanager
def running(*args):
    with tempfile.TemporaryDirectory() as tmp:
        proc = subprocess.Popen(args, cwd=tmp, start_new_session=True)
        try:
            yield
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()


def room(k):
    """Revisit the same sequence of rooms after a simulated 25 cm XY drift."""
    rng = np.random.default_rng(k % 12)
    planes = []
    for axis in range(3):
        for sign in (-1, 1):
            pts = rng.uniform([-5, -5, -2], [5, 5, 2], (1000, 3))
            pts[:, axis] = sign * (5 if axis != 2 else 2)
            planes.append(pts)
    req = PushScan.Request(index=k)
    header = Header(frame_id="clearance_body")
    header.stamp.sec = 10 + 6 * k
    req.cloud = create_cloud_xyz32(header, np.vstack(planes).astype(np.float32))
    req.odometry.header.frame_id = "clearance_odom"
    req.odometry.header.stamp.sec = header.stamp.sec
    req.odometry.child_frame_id = header.frame_id
    req.odometry.pose.pose.orientation.w = 1.0
    req.odometry.pose.pose.position.x = 0.25 if k >= 10 else 0.0
    return req


class Transport(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.try_shutdown)
        self.ns = f"/p6_{os.getpid()}_{self._testMethodName}"
        self.node = rclpy.create_node("probe", namespace=self.ns)
        self.addCleanup(self.node.destroy_node)

    def call(self, client, req):
        self.assertTrue(client.wait_for_service(timeout_sec=15))
        future = client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=15)
        self.assertTrue(future.done())
        return future.result()

    def wait(self, ready):
        end = time.monotonic() + 8
        while not ready() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(ready())

    def test_topics_and_retry(self):
        poses, transforms, tf = [], [], []
        for topic, kind, out in (
            ("clearance_graph/pose", PoseStamped, poses),
            ("clearance_graph/correction", TransformStamped, transforms),
            ("test_tf", TFMessage, tf),
        ):
            self.node.create_subscription(kind, topic, out.append, 10)
        with running(
            str(BIN / "graph_node"),
            "--ros-args",
            "-r",
            f"__ns:={self.ns}",
            "-r",
            f"/tf:={self.ns}/test_tf",
            "-p",
            "publish_tf:=true",
            "-p",
            "max_keyframes:=1",
        ):
            self.wait(
                lambda: all(
                    self.node.count_publishers(topic)
                    for topic in ("clearance_graph/pose", "clearance_graph/correction", "test_tf")
                )
            )
            push = self.node.create_client(PushKeyframe, "clearance_graph/push")
            reset = self.node.create_client(Trigger, "clearance_graph/reset")
            req = PushKeyframe.Request()
            self.assertFalse(self.call(push, req).success)
            req.header.frame_id = "clearance_odom"
            req.header.stamp.sec = 31
            result = self.call(push, req)
            self.assertTrue(result.success)
            self.wait(lambda: poses and transforms and tf)
            self.assertEqual(poses, [result.pose])
            self.assertEqual(transforms, [result.correction])
            self.assertEqual(tf[0].transforms, [result.correction])
            self.assertFalse(self.call(push, req).success)
            self.assertTrue(self.call(reset, Trigger.Request()).success)
            self.assertTrue(self.call(push, req).success)
            self.wait(lambda: len(poses) >= 2)
            self.assertEqual(len(poses), 2)

    def test_scans(self):
        self.room_replay("graph", 1)

    def test_parallel_scans_and_incremental_graph(self):
        self.room_replay("isam2", 4)

    def test_adaptive_release(self):
        self.room_replay("isam2", 4, "adaptive")

    def room_replay(self, mode, workers, verification="fixed"):
        cfg = Path(get_package_share_directory("clearance_slam")) / "config" / f"{mode}.yaml"
        with running(
            "ros2",
            "launch",
            "clearance_slam",
            "scans.launch.xml",
            f"namespace:={self.ns}",
            f"config:={cfg}",
            f"workers:={workers}",
            f"verification:={verification}",
        ):
            client = self.node.create_client(PushScan, "clearance_scans/push")
            bad = room(0)
            bad.odometry.header.stamp.sec += 1
            self.assertFalse(self.call(client, bad).success)
            bad = room(0)
            bad.cloud.header.frame_id = "lidar"
            self.assertFalse(self.call(client, bad).success)
            accepted = []
            for k in range(20):
                res = self.call(client, room(k))
                self.assertTrue(res.success, res.reason)
                if res.has_candidate:
                    self.assertEqual(res.query + (1 if verification == "adaptive" else 2), k)
                if res.decision == PushKeyframe.Response.HORIZONTAL:
                    accepted.append((res.anchor, res.query))
            print("Accepted room closures", accepted, flush=True)
            expected = [(2, 14), (3, 15), (4, 16), (5, 17)]
            if verification == "adaptive":
                expected.append((6, 18))
            self.assertEqual(accepted, expected)
            self.assertEqual(res.loop_count, len(accepted))
            self.assertLess(res.pose.pose.position.x, 0.25)


if __name__ == "__main__":
    unittest.main(verbosity=2)
