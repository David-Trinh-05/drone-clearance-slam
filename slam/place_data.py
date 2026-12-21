"""Make reusable Scan Context features and separate evaluation references from KITTI."""

import argparse
from pathlib import Path

import numpy as np

from slam.place_index import encode
from slam.transfer_data import reference

ROUTES = ("06", "05", "07", "00", "08", "09")
ARCHIVE = Path("results/slam/place")


def sample(root, route, folder):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP
    from kiss_icp.pybind import kiss_icp_pybind as backend

    config = KISSConfig()
    config.mapping.voxel_size = 0.6
    config.data.min_range, config.data.max_range = 2.0, 80.0
    config.data.deskew = False
    tracker = KissICP(config)
    src = root / "dataset/sequences" / route
    times = np.loadtxt(src / "times.txt")
    scans = {}
    for k in range(0, len(times), 10):
        raw = np.fromfile(src / f"velodyne/{k:06d}.bin", dtype="<f4").reshape(-1, 4)
        corrected = backend._correct_kitti_scan(backend._Vector3dVector(raw[:, :3].astype(float)))
        points = tracker.preprocessor.preprocess(np.asarray(corrected), np.empty(0), np.eye(4))
        scans[f"scan{k // 10}"] = np.array(tracker.voxelize(points)[0], dtype=np.float32)
    folder.mkdir(exist_ok=True, parents=True)
    np.savez_compressed(folder / f"{route}.npz", stamps=times[::10], **scans)


def prepare(root, route, scans, output):
    output.mkdir(exist_ok=True, parents=True)
    with np.load(scans / f"{route}.npz") as f:
        stamps = f["stamps"]
        pairs = [encode(f[f"scan{i}"]) for i in range(len(stamps))]
    images, histograms = map(np.stack, zip(*pairs))
    np.savez_compressed(output / f"{route}-features.npz", stamps=stamps, images=images, histograms=histograms)
    if not np.array_equal(np.loadtxt(root / "dataset/sequences" / route / "times.txt")[::10], stamps):
        raise ValueError("mismatched scans")
    valid, xyz, rot = reference(root, "kitti" + route, stamps)
    if not valid.all():
        raise ValueError("incomplete reference")
    np.savez_compressed(output / f"{route}-reference.npz", stamps=stamps, xyz=xyz, quat=rot.as_quat())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("scans", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--sample", action="store_true")
    parser.add_argument("--routes", nargs="+", choices=ROUTES, default=ROUTES)
    args = parser.parse_args()
    for r in args.routes:
        if args.sample:
            sample(args.root, r, args.scans)
        prepare(args.root, r, args.scans, args.output)
        print(r, "ready", flush=True)
