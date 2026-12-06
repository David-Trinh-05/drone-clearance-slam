"""Run the graph in a background worker and publish its independent TF branch."""
from concurrent.futures import ThreadPoolExecutor
import json
import time

import numpy as np
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation
from tf2_ros import TransformBroadcaster

from slam.backend import PoseGraph


class LiveGraph:
    def __init__(self, node, output):
        self.output = output
        self.graph = PoseGraph()
        self.broadcaster = TransformBroadcaster(node)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="loop-closure")
        self.future = None
        self.skipped = 0
        self.enabled = False
        self.last_scan = -1
        self.latest = (0, np.zeros(4))
        self.keyframe_ms = []
        self.failure = None
        self.node = node

    def start(self):
        self.enabled = True

    def complete(self):
        future, self.future = self.future, None
        try:
            added, duration, revision, transform = future.result()
        except Exception as error:
            self.enabled = False
            self.failure = f"{type(error).__name__}: {error}"
            self.node.get_logger().error(f"Loop closure disabled after a worker error: {self.failure}")
            return
        if added:
            self.keyframe_ms.append(duration)
        self.latest = revision, transform

    def observe(self, stamp, cloud, position, q):
        if not self.enabled or stamp <= self.last_scan:
            return
        self.last_scan = stamp
        if self.future:
            if not self.future.done():
                self.skipped += 1
                return
            self.complete()
            if not self.enabled:
                return
        quat = [q.x, q.y, q.z, q.w]

        def update():
            start = time.monotonic()
            added = self.graph.ingest(stamp, cloud, position, quat, [0, 0, 0.12])
            return added, (time.monotonic() - start) * 1000, self.graph.revision, self.graph.map_from_odom.copy()

        self.future = self.worker.submit(update)

    def publish(self, stamp, position, q):
        _, pose = self.latest
        rotation = Rotation.from_euler("z", pose[3]).as_quat()
        transforms = []
        for parent, child, xyz, orientation in (
            ("clearance_map", "clearance_odom", pose[:3], rotation),
            ("clearance_odom", "clearance_body", position, (q.x, q.y, q.z, q.w)),
        ):
            transform = TransformStamped()
            transform.header.stamp.sec, transform.header.stamp.nanosec = divmod(stamp, 10**9)
            transform.header.frame_id, transform.child_frame_id = parent, child
            translation = transform.transform.translation
            translation.x, translation.y, translation.z = map(float, xyz)
            quaternion = transform.transform.rotation
            quaternion.x, quaternion.y, quaternion.z, quaternion.w = map(float, orientation)
            transforms.append(transform)
        self.broadcaster.sendTransform(transforms)

    def finish(self):
        self.worker.shutdown(wait=True)
        if self.future:
            self.complete()
        summary = self.graph.export(self.output)
        summary.update(skipped_busy_scans=self.skipped, keyframe_worker_ms=self.keyframe_ms,
                       worker_failure=self.failure)
        (self.output / "loop-report.json").write_text(json.dumps(summary, indent=2) + "\n")
