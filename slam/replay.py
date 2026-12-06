"""Reconstruct the graph from NTU VIRAL Ouster data and recorded FAST-LIO odometry."""
import argparse
import json
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation, Slerp

from odometry.evaluate import evaluate, trajectory
from slam.backend import PoseGraph
from slam.graph import correction, rotate

LIDAR = "/os1_cloud_node1/points"
LIDAR_TO_BODY = [-0.050, 0.0, 0.055]


def scan_array(message):
    fields = {f.name: f for f in message.fields}
    names = ["x", "y", "z", "t"]
    endian = ">" if message.is_bigendian else "<"
    dtype = np.dtype(dict(names=names, offsets=[fields[name].offset for name in names],
                          formats=[endian + code for code in ("f4", "f4", "f4", "u4")],
                          itemsize=message.point_step))
    return np.ndarray((message.height, message.width), dtype=dtype, buffer=message.data,
                      strides=(message.row_step, message.point_step))


def replay(bag, estimate):
    graph = PoseGraph()
    base = estimate[0, 0]
    times = estimate[:, 0] - base
    rotations = Slerp(times, Rotation.from_quat(estimate[:, 4:]))

    def pose(t):
        return np.stack([np.interp(t, times, p) for p in estimate[:, 1:4].T], axis=-1)

    with AnyReader([bag]) as reader:
        topics = [c for c in reader.connections if c.topic == LIDAR]
        if not topics:
            raise ValueError(f"Bag lacks {LIDAR}")
        for connection, _, payload in reader.messages(connections=topics):
            msg = reader.deserialize(payload, connection.msgtype)
            points = scan_array(msg).ravel()
            start = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - base
            end = start + points["t"].max() * 1e-9
            if start < times[0] or end > times[-1]:
                continue
            i = np.searchsorted(times, start, side="right") - 1
            j = np.searchsorted(times, end)
            if np.diff(times[i:j+1]).max(initial=0) > 0.23:
                continue
            position, attitude = pose(end), rotations(end)
            if graph.frames:
                previous = graph.frames[-1].odom
                yaw = np.arctan2(attitude.as_matrix()[1, 0], attitude.as_matrix()[0, 0])
                heading = (yaw - previous[3] + np.pi) % (2*np.pi) - np.pi
                if np.linalg.norm(position - previous[:3]) < 0.50 and abs(heading) < 0.32:
                    continue
            points = points[::3]
            sample_times = start + points["t"] * 1e-9
            xyz = np.column_stack([points[k] for k in ("x", "y", "z")]) + LIDAR_TO_BODY
            world = pose(sample_times) + rotations(sample_times).apply(xyz)
            cloud = attitude.inv().apply(world - position) - LIDAR_TO_BODY
            graph.ingest(int(round((end + base) * 1e9)), cloud, position, attitude.as_quat(), LIDAR_TO_BODY)
    return graph


def corrected_trajectory(estimate, graph):
    if not graph.frames:
        raise ValueError("No matched graph keyframes")
    key_times = np.array([frame.stamp * 1e-9 for frame in graph.frames])
    corrections = np.array([correction(frame.odom, optimized)
                            for frame, optimized in zip(graph.frames, graph.poses)])
    corrected = estimate.copy()
    yaw = np.interp(estimate[:, 0], key_times, np.unwrap(corrections[:, 3]))
    translation = np.column_stack([np.interp(estimate[:, 0], key_times, x) for x in corrections[:, :3].T])
    corrected[:, 1:4] = rotate(estimate[:, 1:4], yaw) + translation
    corrected[:, 4:] = (Rotation.from_euler("z", yaw) * Rotation.from_quat(estimate[:, 4:])).as_quat()
    return corrected


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original_bag", type=Path)
    parser.add_argument("sensor_bag", type=Path)
    parser.add_argument("odometry_csv", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--inject-drift", type=float, nargs=4, metavar=("X", "Y", "Z", "YAW"),
                        default=[0, 0, 0, 0], help="linear drift added across the sequence, in metres and radians")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    estimate = np.loadtxt(args.odometry_csv, delimiter=",", skiprows=1)
    span = (estimate[:, 0] - estimate[0, 0]) / (estimate[-1, 0] - estimate[0, 0])
    drift = span[:, None] * args.inject_drift
    estimate[:, 1:4] += drift[:, :3]
    estimate[:, 4:] = (Rotation.from_euler("z", drift[:, 3]) * Rotation.from_quat(estimate[:, 4:])).as_quat()
    reference = trajectory(args.original_bag, "/leica/pose/relative")
    graph = replay(args.sensor_bag, estimate)
    corrected = corrected_trajectory(estimate, graph)
    report = graph.export(args.output)
    report.update(injected_end_drift_xyz_yaw=args.inject_drift, odometry=evaluate(estimate, reference), optimized=evaluate(corrected, reference))
    (args.output / "replay-report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps({k: report[k] for k in ("keyframes", "accepted_loops", "odometry", "optimized")}, indent=2))
