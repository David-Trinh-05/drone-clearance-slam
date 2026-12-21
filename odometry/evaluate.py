"""Evaluate the estimated body trajectory against NTU VIRAL Leica prism positions."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

PRISM_IN_BODY = [-0.293656, -0.012288, -0.273095]
MAX_GAP_S = 0.25
LIDAR = "/os1_cloud_node1/points"
IMU = "/imu/imu"


def trajectory(bag, topic, odometry=False):
    from rosbags.highlevel import AnyReader

    rows = []
    with AnyReader([bag]) as reader:
        connections = [c for c in reader.connections if c.topic == topic]
        if not connections:
            raise ValueError(f"Missing topic {topic} in {bag}")
        for c, _, data in reader.messages(connections=connections):
            msg = reader.deserialize(data, c.msgtype)
            pose = msg.pose.pose if odometry else msg.pose
            t = msg.header.stamp
            p, q = pose.position, pose.orientation
            rows.append([t.sec + t.nanosec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
    rows = np.asarray(rows)
    if len(rows) < 3 or np.any(np.diff(rows[:, 0]) <= 0) or not np.isfinite(rows).all():
        raise ValueError(f"Invalid or out-of-order trajectory on {topic}")
    return rows


def sensor_timing(bag):
    from rosbags.highlevel import AnyReader

    stamps = {LIDAR: [], IMU: []}
    max_offsets = []
    with AnyReader([bag]) as reader:
        connections = [c for c in reader.connections if c.topic in stamps]
        if {c.topic for c in connections} != set(stamps):
            raise ValueError("The dataset must contain the horizontal Ouster and body IMU topics")
        for c, _, data in reader.messages(connections=connections):
            msg = reader.deserialize(data, c.msgtype)
            t = msg.header.stamp
            stamps[c.topic].append(t.sec * 10**9 + t.nanosec)
            if c.topic == LIDAR:
                field = next(f for f in msg.fields if f.name == "t")
                if field.datatype != 6 or field.count != 1:
                    raise ValueError("Expected a uint32 point time in nanoseconds")
                point_times = np.ndarray(
                    (msg.height, msg.width),
                    dtype=">u4" if msg.is_bigendian else "<u4",
                    buffer=msg.data,
                    offset=field.offset,
                    strides=(msg.row_step, msg.point_step),
                )
                max_offsets.append(int(point_times.max()))
    result = {}
    for name, topic in (("lidar", LIDAR), ("imu", IMU)):
        periods = np.diff(stamps[topic])
        if not len(periods) or np.any(periods <= 0):
            raise ValueError(f"Insufficient data or non-increasing timestamps on {topic}")
        result[name] = dict(messages=len(stamps[topic]),
                            median_period_ms=float(np.median(periods) / 1e6),
                            max_period_ms=float(np.max(periods) / 1e6))
    scan_end = np.array(stamps[LIDAR]) + max_offsets
    result["scan_end_within_imu_span"] = int(np.count_nonzero(
        (scan_end >= stamps[IMU][0]) & (scan_end <= stamps[IMU][-1])
    ))
    result["median_scan_time_span_ms"] = float(np.median(max_offsets) / 1e6)
    return result


def aligned_errors(estimate, truth):
    """Return matched times and rigidly aligned position residuals in metres."""
    times = estimate[:, 0]
    prism = estimate[:, 1:4] + Rotation.from_quat(estimate[:, 4:]).apply(PRISM_IN_BODY)
    j = np.searchsorted(times, truth[:, 0]).clip(1, len(times) - 1)
    valid = ((truth[:, 0] >= times[0]) & (truth[:, 0] <= times[-1])
             & (times[j] - times[j-1] <= MAX_GAP_S))
    t = truth[valid, 0]
    gt = truth[valid, 1:4]
    est = np.column_stack([np.interp(t, times, values) for values in prism.T])
    if len(est) < 3 or np.linalg.matrix_rank(est - est.mean(axis=0)) < 2:
        raise ValueError("Insufficient trajectory overlap or motion for SE(3) alignment")
    x, y = est - est.mean(axis=0), gt - gt.mean(axis=0)
    u, _, vt = np.linalg.svd(x.T @ y)
    correction = np.diag([1., 1., np.linalg.det(u @ vt)])
    err = x @ u @ correction @ vt - y
    return t, err


def evaluate(estimate, truth):
    times = estimate[:, 0]
    t, err = aligned_errors(estimate, truth)
    dist = np.linalg.norm(err, axis=1)
    # Compare displacement vectors one second apart within continuous tracked intervals.
    k = np.searchsorted(t, t + 1.).clip(1, len(t)-1)
    segment = np.cumsum(np.r_[0, np.diff(t) > MAX_GAP_S])
    usable = (t[k] >= t + 1.) & (segment == segment[k])
    next_err = np.column_stack([np.interp(t[usable] + 1., t, values) for values in err.T])
    relative = np.linalg.norm(next_err - err[usable], axis=1)
    if not len(relative):
        raise ValueError("Insufficient continuous tracking for 1 s displacement error")
    return dict(odometry_poses=len(estimate), duration_s=float(times[-1]-times[0]),
                gt_samples=len(truth), matched_samples=len(t), displacement_pairs=len(relative),
                odometry_max_gap_s=float(np.max(np.diff(times))),
                ate_rmse_m=float(np.sqrt(np.mean(dist**2))), ate_p95_m=float(np.percentile(dist, 95)),
                displacement_rmse_1s_m=float(np.sqrt(np.mean(relative**2))))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original_bag", type=Path)
    parser.add_argument("odometry_bag", type=Path)
    parser.add_argument("--save-estimate", type=Path)
    args = parser.parse_args()
    estimate = trajectory(args.odometry_bag, "/Odometry", True)
    truth = trajectory(args.original_bag, "/leica/pose/relative")
    report = evaluate(estimate, truth)
    report["input_timing"] = sensor_timing(args.original_bag)
    if args.save_estimate:
        np.savetxt(args.save_estimate, estimate, delimiter=",", fmt="%.9f",
                   header="stamp_s,x_m,y_m,z_m,qx,qy,qz,qw", comments="")
    print(json.dumps(report, indent=2))
