"""Replay SBS 01 through both ROS nodes using timed returns and estimated odometry."""

import argparse
import os
import signal
import subprocess
from pathlib import Path
from time import perf_counter_ns

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from clearance_slam.srv import PushScan
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointField

from slam.adaptive_front import ARCHIVE
from slam.cross_data import graph
from slam.cross_study import position_errors
from slam.deskew import Motion
from slam.robust_report import rows, write
from slam.ros_metrics import counters, process_id
from slam.ros_replay import vector


def message(k, stamp, points, pose):
    req = PushScan.Request(index=k)
    cloud, odom = req.cloud, req.odometry
    t = cloud.header.stamp
    t.sec = int(stamp)
    t.nanosec = round((float(stamp) - t.sec) * 1e9)
    cloud.header.frame_id = odom.child_frame_id = "clearance_body"
    odom.header.frame_id = "clearance_odom"
    odom.header.stamp = t
    cloud.height, cloud.width = 1, len(points)
    cloud.fields = [
        PointField(name=n, offset=8 * i, datatype=PointField.FLOAT64, count=1) for i, n in enumerate("xyz")
    ]
    cloud.point_step, cloud.row_step = 24, 24 * len(points)
    cloud.data = np.asarray(points, dtype="<f8").tobytes()
    p, q = odom.pose.pose.position, odom.pose.pose.orientation
    p.x, p.y, p.z = map(float, pose[:3, 3])
    q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose[:3, :3]).as_quat())
    return req


def play(node, sweep_path, out, launcher, timings=None):
    client = node.create_client(PushScan, "clearance_scans/push")
    if not client.wait_for_service(timeout_sec=20):
        raise TimeoutError("scan service unavailable")
    with np.load(sweep_path) as f:
        sweeps = dict(f)
    with np.load(ARCHIVE / "sbs_01.npz") as f:
        track = dict(f)
    if not np.array_equal(track["stamps"], sweeps["stamps"]):
        raise ValueError("different scan timeline")
    motion = Motion(np.loadtxt("results/odometry/sbs_01.csv", delimiter=",", skiprows=1))
    log, output, profile = [], [], []
    if timings:
        folder = Path(get_package_prefix("clearance_slam")) / "lib/clearance_slam"
        pid = process_id(launcher, folder / "scan_node")
        initial = counters(pid)
    for k, stamp in enumerate(track["stamps"]):
        span = slice(*sweeps["start"][k : k + 2])
        xyz, stats = motion.compensate(
            sweeps["xyz"][span].astype(float) + sweeps["lever"],
            sweeps["offset_ns"][span],
            sweeps["duration_ns"][k],
            stamp,
            full_cloud=True,
        )
        req = message(k, stamp, xyz, track["poses"][k])
        start = perf_counter_ns()
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=60)
        elapsed = (perf_counter_ns() - start) / 1e6
        if not future.done():
            raise TimeoutError(k)
        res = future.result()
        if not res.success:
            raise RuntimeError((k, res.reason))
        if res.pose.header.stamp != req.cloud.header.stamp or res.pose.header.frame_id != "clearance_map":
            raise ValueError("wrong pose header")
        pose = res.pose.pose
        output.append(vector(pose.position, pose.orientation))
        log.append(
            {
                "k": k,
                "returns": len(xyz),
                "deskewed": stats["covered"],
                "anchor": res.anchor if res.has_candidate else "",
                "query": res.query if res.has_candidate else "",
                "decision": res.decision,
                "loops": res.loop_count,
            }
        )
        if timings:
            metrics = counters(pid)
            metrics["cpu_s"] -= initial["cpu_s"]
            profile.append({"k": k, "elapsed_ms": elapsed, "candidate": int(res.has_candidate), **metrics})
        if k % 20 == 0:
            print(k, "frames received through this index", flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    write(out, log)
    if timings:
        timings.parent.mkdir(parents=True, exist_ok=True)
        write(timings, profile)
    expected = [
        (int(r["i"]), int(r["j"]))
        for r in rows(ARCHIVE / "events.csv")
        if r["name"] == "sbs_01" and r["case"] == "recorded"
    ]
    found = [(r["anchor"], r["query"]) for r in log if r["anchor"] != ""]
    errors = position_errors("sbs_01", np.array(output), graph(track), track)
    rmse = float(np.sqrt(np.mean(errors**2)))
    print(
        len(log),
        "keyframes",
        sum(r["returns"] for r in log),
        "returns",
        len(found),
        "proposals",
        len(set(expected) & set(found)),
        "matching pairs",
        log[-1]["loops"],
        "insertions",
        rmse,
        "RMSE (m)",
    )
    score = next(
        r
        for r in rows(ARCHIVE / "scores.csv")
        if (r["name"], r["case"], r["policy"]) == ("sbs_01", "recorded", "adaptive")
    )
    if (
        found != expected
        or log[-1]["loops"] != int(score["inserted"])
        or abs(rmse - float(score["rmse_m"])) > 1e-6
    ):
        raise ValueError("scan replay differs from archived proposals or score")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sweeps", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--timings", type=Path)
    parser.add_argument("--workers", type=int, choices=(1, 2, 3, 4))
    args = parser.parse_args()
    launch_args = [f"workers:={args.workers}"] if args.workers else []
    ns = f"scans_{os.getpid()}"
    proc = subprocess.Popen(
        ["ros2", "launch", "clearance_slam", "scans.launch.xml", f"namespace:={ns}", *launch_args],
        start_new_session=True,
    )
    try:
        rclpy.init(args=[])
        node = rclpy.create_node("scan_client", namespace=ns)
        try:
            play(node, args.sweeps, args.output, proc.pid, args.timings)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


if __name__ == "__main__":
    main()
