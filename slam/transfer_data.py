"""Prepare external keyframes from raw scans. Pose references are loaded separately."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

# sequence -> voxel size, min/max range, frame stride, loop radius, minimum travel
SETTINGS = {
    "kitti06": (0.6, 2.0, 80.0, 10, 8.0, 100.0),
    "math": (0.45, 0.8, 40.0, 10, 4.0, 25.0),
    "room": (0.055, 0.3, 5.0, 15, 1.0, 3.0),
}
# Keep the original P5.2 study grid separate from the held-out routes.
KITTI_TEST = ("kitti05", "kitti07")
KITTI_ROUTES = (*KITTI_TEST, "kitti00")
SCANS = {**SETTINGS, **{name: SETTINGS["kitti06"] for name in KITTI_ROUTES}}
OPTICAL_TO_FLU = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


def scans(root, name):
    if name == "math":
        from rosbags.rosbag1 import Reader
        from rosbags.typesys import Stores, get_typestore

        store = get_typestore(Stores.ROS1_NOETIC)
        with Reader(root / "math.bag") as reader:
            channels = [c for c in reader.connections if c.topic == "/os_cloud_node/points"]
            for c, _, data in reader.messages(connections=channels):
                msg = store.deserialize_ros1(data, c.msgtype)
                if (
                    msg.header.frame_id != "os_sensor"
                    or msg.is_bigendian
                    or msg.row_step != msg.point_step * msg.width
                ):
                    raise ValueError("unexpected Ouster frame or layout")
                offsets = {f.name: f.offset for f in msg.fields}
                layout = np.dtype(
                    {
                        "names": list("xyzt"),
                        "formats": ["<f4"] * 3 + ["<u4"],
                        "offsets": [offsets[k] for k in "xyzt"],
                        "itemsize": msg.point_step,
                    }
                )
                cloud = np.frombuffer(msg.data, dtype=layout)
                cloud = cloud.reshape(msg.height, msg.width)[::4, ::2].ravel()
                xyz = np.column_stack([cloud[k] for k in "xyz"]).astype(float)
                times = cloud["t"].astype(float)
                stamp = msg.header.stamp
                yield stamp.sec + stamp.nanosec * 1e-9, xyz, (times - times.min()) / np.ptp(times)
    elif name in ("kitti06", *KITTI_ROUTES):
        from kiss_icp.pybind import kiss_icp_pybind as backend

        folder = root / "dataset/sequences" / name[-2:]
        for i, t in enumerate(np.loadtxt(folder / "times.txt")):
            points = np.fromfile(folder / f"velodyne/{i:06d}.bin", dtype="<f4").reshape(-1, 4)
            xyz = backend._correct_kitti_scan(backend._Vector3dVector(points[:, :3].astype(float)))
            yield t, np.asarray(xyz), np.empty(0)
    elif name == "room":
        from PIL import Image

        folder = root / "rgbd_dataset_freiburg1_room"
        v, u = np.mgrid[0:480:4, 0:640:4]
        rays = np.stack([(u - 318.6) / 517.3, (v - 255.3) / 516.5, np.ones_like(u)], axis=-1)
        for t, file in np.loadtxt(folder / "depth.txt", dtype=str):
            with Image.open(folder / file) as depth:
                z = np.asarray(depth)[::4, ::4] / 5000.0
            yield float(t), (rays * z[..., None])[z > 0] @ OPTICAL_TO_FLU.T, np.empty(0)
    else:
        raise ValueError(name)


def track(root, name, cache):
    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP

    voxel, low, high, stride, _, _ = SCANS[name]
    config = KISSConfig()
    config.mapping.voxel_size = voxel
    config.data.min_range, config.data.max_range = low, high
    config.data.deskew = name == "math"
    config.registration.max_num_threads = 4 if name in KITTI_ROUTES else 1
    config.registration.max_num_iterations = 60
    if name == "math":
        config.registration.max_num_iterations = 20
        config.registration.convergence_criterion = 0.001
        config.mapping.max_points_per_voxel = 8
    tracker = KissICP(config)
    poses, stamps, clouds = [], [], {}
    for i, (stamp, xyz, times) in enumerate(scans(root, name)):
        if not np.isfinite(times).all():
            raise ValueError("invalid scan times")
        _, points = tracker.register_frame(xyz, times)
        if i % stride == 0:
            clouds[f"scan{len(poses)}"] = np.array(points, dtype=np.float32)
            poses.append(tracker.last_pose.copy())
            stamps.append(stamp)
        if i % 100 == 0:
            print(name, i, tracker.last_pose[:3, 3].round(2), flush=True)
    if len(poses) < 2 or np.any(np.diff(stamps) <= 0) or not np.isfinite(poses).all():
        raise ValueError("invalid tracking output")
    np.savez(cache, poses=poses, stamps=stamps, count=i + 1, **clouds)


def reference(root, name, stamps):
    """Return measured poses of the same sensor that supplied each scan."""
    if name in ("kitti06", "kitti08", "kitti09", *KITTI_ROUTES):
        folder = root / "dataset/sequences" / name[-2:]
        times = np.loadtxt(folder / "times.txt")
        tr = np.eye(4)
        row = next(s for s in (folder / "calib.txt").read_text().splitlines() if s.startswith("Tr:"))
        tr[:3] = np.fromstring(row[3:], sep=" ").reshape(3, 4)
        gt = np.tile(np.eye(4), (len(times), 1, 1))
        gt[:, :3] = np.loadtxt(root / "dataset/poses" / f"{name[-2:]}.txt").reshape(-1, 3, 4)
        gt = np.linalg.inv(tr) @ gt @ tr
        pos, rot = gt[:, :3, 3], Rotation.from_matrix(gt[:, :3, :3])
    elif name == "math":
        gt = np.loadtxt(root / "math.csv", delimiter=",")
        times = gt[:, 0] + gt[:, 1] * 1e-9
        rot = Rotation.from_quat(gt[:, 5:])
        pos = gt[:, 2:5] + rot.apply([-0.059, 0.0, 0.051])
    elif name == "room":
        gt = np.loadtxt(root / "rgbd_dataset_freiburg1_room/groundtruth.txt")
        times, pos = gt[:, 0], gt[:, 1:4]
        rot = Rotation.from_quat(gt[:, 4:]) * Rotation.from_matrix(OPTICAL_TO_FLU.T)
    else:
        raise ValueError(name)
    j = np.searchsorted(times, stamps).clip(1, len(times) - 1)
    valid = (stamps >= times[0]) & (stamps <= times[-1]) & (times[j] - times[j - 1] <= 0.25)
    t = stamps[valid]
    xyz = np.column_stack([np.interp(t, times, a) for a in pos.T])
    return valid, xyz, Slerp(times, rot)(t)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("sequence", choices=SCANS)
    parser.add_argument("cache", type=Path)
    args = parser.parse_args()
    track(args.root, args.sequence, args.cache)
