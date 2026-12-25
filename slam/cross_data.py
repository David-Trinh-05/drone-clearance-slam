"""Normalize keyframes for the cross-dataset study, keeping evaluation labels separate."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from odometry.evaluate import MAX_GAP_S, trajectory
from slam.transfer_data import reference
from slam.transfer_loops import yaw

FLIGHTS = ("eee_02", "eee_03")
HOLDOUT = "nya_01"
VIRAL = (*FLIGHTS, HOLDOUT)
VALIDATION = "sbs_02"
ALL_FLIGHTS = (*VIRAL, VALIDATION)
ADAPTIVE_TEST = "sbs_01"
EVALUATION = (*ALL_FLIGHTS, ADAPTIVE_TEST)
TRANSFER = ("math", *FLIGHTS)
ROUTES = ("kitti06", "kitti00", *TRANSFER)
ARCHIVE = Path("results/slam/cross")


def covered(times, stamps):
    if len(times) < 2 or not np.all(np.diff(times) > 0):
        raise ValueError("invalid sample times")
    j = np.searchsorted(times, stamps).clip(1, len(times) - 1)
    return (stamps >= times[0]) & (stamps <= times[-1]) & (times[j] - times[j - 1] <= MAX_GAP_S)


def interpolate(samples, stamps):
    return np.column_stack([np.interp(stamps, samples[:, 0], axis) for axis in samples[:, 1:4].T])


def flight(bag, name):
    from rosbags.highlevel import AnyReader

    from slam.replay import LIDAR, LIDAR_TO_BODY, scan_array

    estimate = np.loadtxt(f"results/odometry/{name}.csv", delimiter=",", skiprows=1)
    times = estimate[:, 0]
    scans, stamps = {}, []
    with AnyReader([bag]) as reader:
        channels = [c for c in reader.connections if c.topic == LIDAR]
        if not channels:
            raise ValueError(LIDAR)
        for k, (channel, _, payload) in enumerate(reader.messages(connections=channels)):
            if k % 10:
                continue
            msg = reader.deserialize(payload, channel.msgtype)
            points = scan_array(msg).ravel()
            t = msg.header.stamp
            end = t.sec + t.nanosec * 1e-9 + points["t"].max() * 1e-9
            if not covered(times, end):
                continue
            xyz = np.column_stack([points[a] for a in "xyz"]).astype(float)
            r = np.linalg.norm(xyz, axis=1)
            body = xyz[(r >= 2) & (r < 80)] + LIDAR_TO_BODY
            _, ids = np.unique(np.floor(body / 0.6), axis=0, return_index=True)
            scans[f"scan{len(stamps)}"] = body[ids].astype(np.float32)
            stamps.append(end)
    stamps = np.asarray(stamps)
    poses = np.tile(np.eye(4), (len(stamps), 1, 1))
    poses[:, :3, 3] = interpolate(estimate, stamps)
    poses[:, :3, :3] = Slerp(times, Rotation.from_quat(estimate[:, 4:]))(stamps).as_matrix()
    return dict(poses=poses, stamps=stamps, **scans)


def graph(track):
    poses, stamps = track["poses"], track["stamps"]
    attitudes = Rotation.from_matrix(poses[:, :3, :3])
    headings = yaw(attitudes)
    tilt = Rotation.from_euler("z", -headings) * attitudes
    return {"odom": np.c_[poses[:, :3, 3], headings], "tilt": tilt.as_quat(), "stamps": stamps, "loops": []}


def prepare(name, source, root, output):
    if name in EVALUATION:
        data = flight(source, name)
        stamps = data["stamps"]
        prism = trajectory(source, "/leica/pose/relative")
        valid = covered(prism[:, 0], stamps)
        xyz = interpolate(prism, stamps[valid])
    else:
        with np.load(source) as archive:
            data = dict(archive)
        stamps = data["stamps"]
        valid, xyz, _ = reference(root, name, stamps)
    if not np.all(np.diff(stamps) > 0) or len(xyz) < 3 or not np.isfinite(xyz).all():
        raise ValueError("invalid keyframes or reference")
    output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(output / f"{name}.npz", **data)
    np.savez_compressed(output / f"{name}-ref.npz", stamps=stamps, valid=valid, xyz=xyz)
    print(name, len(stamps), len(xyz), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=ROUTES)
    parser.add_argument("source", type=Path, help="VIRAL bag or transfer_data keyframes")
    parser.add_argument("output", type=Path)
    parser.add_argument("--root", type=Path, help="KITTI or Maths reference root")
    args = parser.parse_args()
    prepare(args.name, args.source, args.root, args.output)
