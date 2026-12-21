"""Restore keyframe points at archived odometry poses without retraining the trajectory."""

import argparse
from pathlib import Path

import numpy as np

from slam.temporal_study import ARCHIVE, inputs
from slam.transfer_data import KITTI_ROUTES, SCANS


def rebuild(root, name, output):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from kiss_icp.pybind import kiss_icp_pybind as backend

    voxel, low, high, stride, _, _ = SCANS[name]
    config = KISSConfig()
    config.mapping.voxel_size = voxel
    config.data.min_range, config.data.max_range = low, high
    config.data.deskew = False
    tracker = KissICP(config)
    folder = root / "dataset/sequences" / name[-2:]
    times = np.loadtxt(folder / "times.txt")
    graph = inputs(name)
    if len(times) != graph["scans"] or not np.array_equal(times[::stride], graph["stamps"]):
        raise ValueError("unexpected frame times")
    with np.load(ARCHIVE / f"{name}.npz") as frozen:
        result = {"poses": frozen["poses"], "stamps": frozen["stamps"], "count": len(times)}
        for i in range(0, len(times), stride):
            raw = np.fromfile(folder / f"velodyne/{i:06d}.bin", dtype="<f4").reshape(-1, 4)
            corrected = backend._correct_kitti_scan(backend._Vector3dVector(raw[:, :3].astype(float)))
            points = tracker.preprocessor.preprocess(np.asarray(corrected), np.empty(0), np.eye(4))
            scan = np.array(tracker.voxelize(points)[0], dtype=np.float32)
            key = f"scan{i // stride}"
            if key in frozen and not np.array_equal(scan, frozen[key]):
                raise ValueError(f"{name} {key} differs from archived points")
            result[key] = scan
    np.savez(output / f"{name}.npz", **result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--routes", nargs="+", choices=KITTI_ROUTES, default=KITTI_ROUTES)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for name in args.routes:
        rebuild(args.root, name, args.output)
        print(name, "restored", flush=True)
