#!/usr/bin/env python3
"""Synchronous ROS 2 adapter for deskewed LiDAR keyframes and estimated poses."""

import json
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from clearance_slam.srv import PushKeyframe, PushScan
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs_py.point_cloud2 import read_points_numpy

from slam.geometric_gate import AdjacentScans
from slam.graph import relative, wrap
from slam.height_check import estimate, patches
from slam.observability import curvature, spectrum
from slam.place_index import context_feature, context_match, yaw_deg
from slam.place_registration import grid_seed
from slam.ros_keyframe import request
from slam.temporal_gate import PENDING, WINDOWS, TemporalGate, dispatch, verdict
from slam.transfer_loops import icp, project, yaw


@dataclass
class Sample:
    time: float
    pose: np.ndarray
    odom: np.ndarray
    tilt: Rotation
    scan: np.ndarray
    reserve: np.ndarray
    descriptor: tuple


def decode(msg):
    cloud, odom = msg.cloud, msg.odometry
    t = cloud.header.stamp
    if (
        cloud.header.frame_id != "clearance_body"
        or odom.child_frame_id != "clearance_body"
        or odom.header.frame_id != "clearance_odom"
        or odom.header.stamp != t
        or t.sec < 0
        or t.nanosec >= 10**9
    ):
        raise ValueError("expected synchronized clearance_odom and clearance_body frames")
    if (
        cloud.height != 1
        or not 100 <= cloud.width <= 100000
        or cloud.row_step != cloud.width * cloud.point_step
        or len(cloud.data) != cloud.row_step
    ):
        raise ValueError("expected 100 to 100000 packed points")
    points = read_points_numpy(cloud, field_names=["x", "y", "z"]).astype(float)
    if points.shape != (cloud.width, 3) or not np.isfinite(points).all():
        raise ValueError("invalid XYZ cloud")
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    quat = [q.x, q.y, q.z, q.w]
    if not abs(np.linalg.norm(quat) - 1) < 1e-6 or not np.isfinite([p.x, p.y, p.z]).all():
        raise ValueError("invalid odometry")
    rotation = Rotation.from_quat(quat)
    angle = yaw(rotation)
    tilt = Rotation.from_euler("z", -angle) * rotation
    pose = np.eye(4)
    pose[:3, :3] = rotation.as_matrix()
    pose[:3, 3] = [p.x, p.y, p.z]
    idx = np.unique(np.floor(points / 0.6), axis=0, return_index=True)[1]
    scan = points[idx].astype(np.float32)
    if len(scan) < 100:
        raise ValueError("fewer than 100 occupied voxels")
    reserve = patches(tilt.apply(np.delete(points, idx, axis=0).astype(np.float32)))
    return Sample(
        t.sec + t.nanosec * 1e-9,
        pose,
        np.array([p.x, p.y, p.z, angle]),
        tilt,
        scan,
        reserve,
        context_feature(scan),
    )


def detect(frames, cutoff, pool, policy="fixed"):
    """Only the received prefix is visible, even for a deferred query."""
    delay = WINDOWS[policy]
    j = len(frames) - 1 - delay
    if j < 6 or frames[j].time - frames[0].time < 20:
        return None
    stamps = np.array([f.time for f in frames])
    features = [f.descriptor for f in frames]
    best = context_match(stamps, features, j)
    if best is None or best.scores[0] < cutoff:
        return None
    i = int(best.indices[0])
    a, b = frames[i], frames[j]
    left, right = a.scan.astype(float), b.scan.astype(float)
    fit = icp(left, right, grid_seed(left, right, yaw_deg(best.shifts[0])), 0.6)
    if fit is None:
        return None
    z = project(fit[0], a.tilt, b.tilt)
    data = {
        "stamps": stamps,
        "odom": np.array([f.odom for f in frames]),
        "tilt": np.array([f.tilt.as_quat() for f in frames]),
    }
    cache = {f"scan{k}": f.scan for k, f in enumerate(frames)}
    cache.update(stamps=stamps, poses=np.array([f.pose for f in frames]))
    adjacent = AdjacentScans(data, cache)
    gate = TemporalGate(adjacent)
    try:
        if not adjacent.check(i, j, z, past=policy == "past").accepted:
            return None
        votes = gate.check(i, j, z, j + delay, pool=pool, lookahead=delay)
    finally:
        # The cached bound methods form cycles. Release point arrays immediately.
        gate.surfaces.cache_clear()
        adjacent.neighbours.cache_clear()
        adjacent.center.cache_clear()
        cache.clear()
    decision = verdict(policy, votes)
    if decision is PENDING:
        return PENDING
    if not decision:
        return None
    h, _ = curvature(a.tilt.apply(left), b.tilt.apply(right), z)
    delta = relative(a.odom, b.odom)
    vote = estimate(a.reserve, b.reserve, delta[:2], delta[3], dispersion=True)
    return {"start": i, "end": j, "transform": z}, spectrum(h)[2], vote


class ScanNode(Node):
    def __init__(self):
        super().__init__("clearance_scans")
        cfg = Path(get_package_share_directory("clearance_slam")) / "config"
        self.cutoff = json.loads((cfg / "calibration.json").read_text())["threshold"]
        self.noise = json.loads((cfg / "model.json").read_text())
        workers = self.declare_parameter("workers", 4, ParameterDescriptor(read_only=True)).value
        if not 1 <= workers <= 4:
            raise ValueError("workers must be between 1 and 4")
        self.pool = (
            ThreadPoolExecutor(max_workers=workers, thread_name_prefix="scan") if workers > 1 else None
        )
        self.policy = self.declare_parameter(
            "verification", "fixed", ParameterDescriptor(read_only=True)
        ).value
        if self.policy not in WINDOWS:
            raise ValueError("unknown verification policy")
        self.pending = False
        self.frames = []
        self.failed = False
        self.client = self.create_client(
            PushKeyframe, "clearance_graph/push", callback_group=MutuallyExclusiveCallbackGroup()
        )
        self.service = self.create_service(PushScan, "~/push", self.process)

    def process(self, msg, reply):
        try:
            if self.failed:
                raise ValueError("uncertain graph state, restart both nodes")
            if msg.index != len(self.frames) or msg.index >= 2000:
                raise ValueError("invalid index or full session")
            f = decode(msg)
            sigma = 0.0
            if self.frames:
                prev = self.frames[-1]
                dt = f.time - prev.time
                if dt <= 0:
                    raise ValueError("non-increasing stamp")
                rate = abs(np.degrees(wrap(f.odom[3] - prev.odom[3]))) / dt
                sigma = self.noise["turn_rad" if rate >= self.noise["rate_dps"] else "low_rad"]
            frames = [*self.frames, f]
            candidate, pending = dispatch(
                self.policy, self.pending, lambda mode: detect(frames, self.cutoff, self.pool, mode)
            )
            req = request(msg.index, f.time, f.odom, sigma, candidate)
            req.header.stamp = msg.cloud.header.stamp
            if not self.client.wait_for_service(timeout_sec=5):
                raise RuntimeError("graph service unavailable")
            # A lost response leaves the commit state unknown. Never retry blindly.
            self.failed = True
            response = self.client.call(req, timeout_sec=30)
            if response is None:
                raise TimeoutError("no graph response, restart both nodes")
            self.failed = False
            if not response.success:
                raise ValueError(response.reason)
            self.frames.append(f)
            self.pending = pending
            reply.has_candidate = req.has_candidate
            reply.anchor, reply.query = req.candidate.anchor, req.candidate.query
            reply.decision = response.decision
            reply.loop_count = response.loop_count
            reply.pose = response.pose
            reply.success = True
        except Exception as exc:  # noqa: BLE001 - report malformed ROS requests to their sender
            reply.reason = f"{type(exc).__name__} {exc}"
            self.get_logger().warning(reply.reason)
        return reply


def main():
    rclpy.init()
    node = ScanNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node.pool is not None:
            node.pool.shutdown(wait=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
