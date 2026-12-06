"""Position feedback from FAST-LIO for the known level, east-facing X500 spawn."""
from collections import deque
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from rclpy.qos import QoSProfile


class LioFeedback:
    def __init__(self, floor_aiding=False, scan_callback=None):
        rclpy.init()
        self.node = rclpy.create_node("warehouse_lio_feedback")
        self.sample = None
        self.stamp = -1
        self.scan = None
        self.floor_aiding = floor_aiding
        self.floor_updates = 0
        self.scan_callback = scan_callback
        self.pose_callback = None
        self.max_age = 1.5 if scan_callback else 0.8
        self.clouds = deque(maxlen=6)
        if floor_aiding or scan_callback:
            self.node.create_subscription(PointCloud2, "/warehouse/points", self.receive_scan, 5)
        self.node.create_subscription(Odometry, "/Odometry", self.receive, QoSProfile(depth=1))

    def close(self):
        self.node.destroy_node()
        rclpy.try_shutdown()

    def receive_scan(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        received_ns = time.monotonic_ns()
        xyz = point_cloud2.read_points_numpy(msg, field_names=["x", "y", "z"])
        stamp += 100_000_000
        if self.scan_callback:
            self.clouds.append((stamp, xyz, received_ns))
        # Keep nearby downward returns. These are the rays that can reach the floor.
        candidates = xyz[(xyz[:, 2] < -0.10) & (np.linalg.norm(xyz, axis=1) < 4)]
        self.scan = stamp, candidates

    def floor_height(self, stamp, orientation, height):
        if self.scan is None or abs(stamp - self.scan[0]) > 120_000_000:
            return height
        q = orientation
        world_up_in_body = np.array([
            2 * (q.x * q.z - q.y * q.w),
            2 * (q.y * q.z + q.x * q.w),
            1 - 2 * (q.x**2 + q.y**2),
        ])
        # The lidar is 0.12 m above the IMU. A vertical surface intercepts a
        # downward ray before it reaches the floor, giving a smaller height.
        heights = -(self.scan[1] @ world_up_in_body + 0.12 * world_up_in_body[2])
        plausible = heights[(heights > height - 0.25) & (heights < height + 0.25)]
        if len(plausible) < 30:
            return height
        floor = float(np.percentile(plausible, 95))
        # Reject a quantile supported by a few isolated rays.
        if np.count_nonzero(np.abs(plausible - floor) < 0.025) < 30:
            return height
        self.floor_updates += 1
        return floor

    def receive(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp <= self.stamp:
            return
        if (msg.header.frame_id, msg.child_frame_id) != ("camera_init", "body"):
            raise ValueError("Unexpected FAST-LIO odometry frames")
        p = msg.pose.pose.position
        # FAST-LIO starts at the stationary IMU. X500 skid geometry places
        # its base_link 0.227 m above the floor. Initial yaw is specified by spawn.
        xyz = [p.x, p.y, p.z + 0.227]
        if self.floor_aiding:
            xyz[2] = self.floor_height(stamp, msg.pose.pose.orientation, xyz[2])
        if not all(map(math.isfinite, xyz)):
            raise ValueError("Non-finite odometry")
        self.sample = time.monotonic(), xyz
        self.stamp = stamp
        self.attitude = msg.pose.pose.orientation
        if self.scan_callback and self.clouds:
            scan_stamp, cloud, received_ns = min(self.clouds, key=lambda scan: abs(scan[0] - stamp))
            if abs(stamp - scan_stamp) <= 50_000_000:
                self.scan_callback(scan_stamp, cloud, xyz, self.attitude, received_ns)
        if self.pose_callback:
            self.pose_callback(stamp, xyz, self.attitude)

    def wait_ready(self, timeout=15):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.sample is not None:
                return
        raise RuntimeError("No FAST-LIO estimate at the stationary spawn")

    def position(self, allow_stale=False):
        rclpy.spin_once(self.node, timeout_sec=0)
        if self.floor_aiding or self.scan_callback:
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.sample is None or time.monotonic() - self.sample[0] > self.max_age:
            if allow_stale:
                return None
            raise RuntimeError("Missing or stale FAST-LIO odometry")
        return self.sample[1]
