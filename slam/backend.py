"""Geometrically verified loop closure with an odometry-independent map correction."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import Edge, compose, correction, optimize, relative, rotate, wrap
from slam.registration import Scan, descriptor_match, register, scan_points


@dataclass
class Keyframe:
    stamp: int
    odom: np.ndarray
    scan: Scan
    travel: float


class PoseGraph:
    def __init__(self):
        self.frames = []
        self.poses = []
        self.edges = []
        self.events = []
        self.map_from_odom = np.zeros(4)
        self.pending = None
        self.last_loop_travel = -np.inf
        self.revision = 0

    def ingest(self, stamp, cloud, position, quat, lidar_offset):
        rotation = Rotation.from_quat(quat)
        yaw = np.arctan2(rotation.as_matrix()[1, 0], rotation.as_matrix()[0, 0])
        odom = np.r_[position, yaw]
        if self.frames:
            previous = self.frames[-1]
            delta = relative(previous.odom, odom)
            moved = np.linalg.norm(delta[:3])
            if moved < 0.50 and abs(delta[3]) < 0.32:
                return False
        else:
            moved = 0.0
        cloud = rotate(rotation.apply(cloud + lidar_offset), -yaw)
        cloud = scan_points(cloud)
        if len(cloud) < 100:
            return False
        travel = self.frames[-1].travel + moved if self.frames else moved
        frame = Keyframe(stamp, odom, Scan(cloud), travel)
        i = len(self.frames)
        self.frames.append(frame)
        if i:
            self.edges.append(Edge(i - 1, i, delta, np.array([0.060, 0.060, 0.058, 0.030])))
            self.poses.append(compose(self.poses[-1], delta))
        else:
            self.poses.append(odom.copy())
        self.detect(i)
        return True

    def detect(self, i):
        frame = self.frames[i]
        if frame.travel - self.last_loop_travel < 2.0:
            return
        found = []
        for j, old in enumerate(self.frames[:i]):
            if frame.travel - old.travel < 6.5 or frame.stamp - old.stamp < 12_000_000_000:
                continue
            initial = relative(old.odom, frame.odom)
            if np.linalg.norm(initial[:3]) > 1.25:
                continue
            similarity, yaw = descriptor_match(old.scan, frame.scan, initial[3])
            found.append((similarity, j, yaw, initial))
        matches = []
        for similarity, j, coarse_yaw, initial in sorted(found, key=lambda row: -row[0])[:4]:
            if similarity < 0.44:
                self.events.append(dict(keyframe=i, anchor=j, stamp_ns=frame.stamp,
                                        descriptor=similarity, result="descriptor"))
                continue
            result = register(self.frames[j].scan, frame.scan, initial)
            if result.reason != "verified" and abs(wrap(coarse_yaw - initial[3])) > 0.04:
                proposal = initial.copy()
                proposal[3] = coarse_yaw
                alternate = register(self.frames[j].scan, frame.scan, proposal)
                if (alternate.reason == "verified"
                        and abs(wrap(alternate.pose[3] - initial[3])) <= 0.28):
                    result = alternate
            event = dict(keyframe=i, anchor=j, stamp_ns=frame.stamp, descriptor=similarity,
                         overlap=result.overlap, rmse_m=float(result.rmse) if np.isfinite(result.rmse) else None,
                         information_ratio=result.information_ratio, result=result.reason)
            self.events.append(event)
            if result.reason == "verified":
                match_pose = compose(self.frames[j].odom, result.pose)
                matches.append((result.rmse, j, result.pose, match_pose, event))
        if not matches:
            self.pending = None
            return
        matches.sort(key=lambda m: m[0])
        error, anchor, transform, pose, event = matches[0]
        for other in matches[1:]:
            if other[0] - error < 0.025 and np.linalg.norm(other[3][:3] - pose[:3]) > 0.35:
                event["result"] = "ambiguous"
                self.pending = None
                return
        update = correction(frame.odom, pose)
        pending = self.pending
        self.pending = (i, anchor, update)
        if (pending is None or i - pending[0] > 2 or abs(anchor - pending[1]) > 4
                or np.linalg.norm(update[:3] - pending[2][:3]) > 0.24
                or abs(wrap(update[3] - pending[2][3])) > 0.10):
            event["result"] = "awaiting_confirmation"
            return

        old_pose = self.poses[i].copy()
        edge = Edge(anchor, i, transform, np.array([0.045, 0.045, 0.050, 0.035]), loop=True)
        new_poses = optimize(self.poses, [*self.edges, edge])
        adjustment = float(np.linalg.norm(new_poses[-1, :3] - old_pose[:3]))
        if not np.isfinite(new_poses).all() or adjustment > 0.75:
            event["result"] = "optimization_gate"
            return
        self.edges.append(edge)
        self.poses = list(new_poses)
        self.map_from_odom = correction(frame.odom, self.poses[i])
        self.revision += 1
        self.last_loop_travel = frame.travel
        self.pending = None
        event.update(result="accepted", revision=self.revision, map_correction=self.map_from_odom.tolist(),
                     map_jump_m=adjustment,
                     odom_pose_before=frame.odom.tolist(), odom_pose_after=frame.odom.tolist())

    def export(self, destination):
        raw = np.array([f.odom for f in self.frames]).reshape(-1, 4)
        stamps = np.array([f.stamp for f in self.frames], dtype=np.int64)
        flat_cloud = np.concatenate([f.scan.points for f in self.frames]) if self.frames else np.empty((0, 3))
        offsets = np.r_[0, np.cumsum([len(f.scan.points) for f in self.frames])]
        np.savez_compressed(destination / "pose-graph.npz", stamps_ns=stamps, odom=raw,
                            optimized=np.asarray(self.poses).reshape(-1, 4),
                            cloud=flat_cloud.astype(np.float32), offsets=offsets)
        return dict(keyframes=len(stamps), accepted_loops=self.revision,
                    map_from_odom=self.map_from_odom.tolist(), candidates=self.events)
