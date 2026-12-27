#!/usr/bin/env python3
"""Feed a fresh node a stationary sequence with two synthetic loop candidates."""

import rclpy
from clearance_slam.srv import PushKeyframe


def main():
    rclpy.init()
    node = rclpy.create_node("clearance_demo")
    try:
        client = node.create_client(PushKeyframe, "clearance_graph/push")
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError("start graph.launch.xml in the same namespace first")
        for k in range(71):
            req = PushKeyframe.Request(index=k, yaw_sigma_rad=0.0013)
            req.header.stamp.sec = k + 1
            req.header.frame_id = "clearance_odom"
            if k in (62, 64):
                req.has_candidate = True
                c = req.candidate
                c.anchor, c.query = k - 62, k - 2
                c.relative_pose[2] = 0.25
                c.information = [0.7 if i % 5 == 0 else 0.0 for i in range(16)]
                c.height_m, c.mad_m = 0.22, 0.02
                c.sectors, c.support, c.runner_up = 6, 60, 10
            future = client.call_async(req)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            if not future.done():
                raise TimeoutError(k)
            reply = future.result()
            if not reply.success:
                raise RuntimeError(f"keyframe {k} rejected ({reply.reason})")
            if k >= 62:
                print(f"frame {k}  loops {reply.loop_count}  z {reply.pose.pose.position.z:.4f} m")
            if k == 62 and reply.decision != reply.REJECTED:
                raise RuntimeError("accepted the first proposal without a peer")
            if k == 64 and not (reply.decision == reply.VERTICAL and 0 < reply.step_m <= 0.0500001):
                raise RuntimeError("unexpected vertical correction")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
