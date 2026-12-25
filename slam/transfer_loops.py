"""Construct frozen xyz+yaw constraints from independently matched keyframe scans."""

import argparse
import itertools
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from slam.graph import Edge, relative
from slam.transfer_data import SCANS


def yaw(rotations):
    m = rotations.as_matrix()
    return np.arctan2(m[..., 1, 0], m[..., 0, 0])


def rigid(source, target):
    x, y = source.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((source - x).T @ (target - y))
    result = np.eye(4)
    result[:3, :3] = vt.T @ np.diag([1.0, 1.0, np.linalg.det(vt.T @ u.T)]) @ u.T
    result[:3, 3] = y - result[:3, :3] @ x
    return result


def icp(reference, query, seed, voxel, *, reciprocal=False):
    tree = cKDTree(reference)
    transform = seed.copy()
    for step in range(24):
        aligned = query @ transform[:3, :3].T + transform[:3, 3]
        dist, idx = tree.query(aligned)
        keep = dist < voxel * (3 if step < 6 else 1.5)
        if reciprocal:
            reverse = cKDTree(aligned).query(reference)[1]
            keep &= reverse[idx] == np.arange(len(query))
        if np.count_nonzero(keep) < 80:
            return None
        delta = rigid(aligned[keep], reference[idx[keep]])
        transform = delta @ transform
        if np.linalg.norm(delta - np.eye(4)) < 1e-5:
            break
    aligned = query @ transform[:3, :3].T + transform[:3, 3]
    forward = tree.query(aligned)[0]
    backward = cKDTree(aligned).query(reference)[0]
    overlap = min(np.mean(forward < voxel * 1.5), np.mean(backward < voxel * 1.5))
    if overlap < 0.40:
        return None
    return transform, float(overlap)


def project(transform, left_tilt, right_tilt):
    """Convert the relative sensor pose into the two level frames."""
    rotation = left_tilt * Rotation.from_matrix(transform[:3, :3]) * right_tilt.inv()
    return np.r_[left_tilt.apply(transform[:3, 3]), yaw(rotation)]


def graph(name, cache):
    voxel, _, _, _, radius, travel = SCANS[name]
    poses, times = cache["poses"], cache["stamps"]
    xyz = poses[:, :3, 3]
    attitudes = Rotation.from_matrix(poses[:, :3, :3])
    heading = yaw(attitudes)
    tilt = Rotation.from_euler("z", -heading) * attitudes
    raw = np.c_[xyz, heading]
    path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    candidates = []
    for j in range(1, len(poses)):
        distances = np.linalg.norm(xyz[:j] - xyz[j], axis=1)
        eligible = np.flatnonzero(
            (distances < radius) & (times[j] - times[:j] >= 8.0) & (path[j] - path[:j] >= travel)
        )
        if len(eligible):
            i = int(eligible[np.argmin(distances[eligible])])
            candidates.append((float(distances[i]), i, j))
    loops = []
    attempts = 0
    for distance, i, j in sorted(candidates):
        if any(abs(times[j] - times[e["end"]]) < 4.0 for e in loops):
            continue
        attempts += 1
        result = icp(
            cache[f"scan{i}"].astype(float),
            cache[f"scan{j}"].astype(float),
            np.linalg.inv(poses[i]) @ poses[j],
            voxel,
        )
        if result is None:
            continue
        transform, overlap = result
        z = project(transform, tilt[i], tilt[j])
        loops.append(
            {"start": i, "end": j, "transform": z.tolist(), "overlap": overlap, "distance": distance}
        )
        if len(loops) == 4:
            break
    return {
        "name": name,
        "scans": int(cache["count"]),
        "candidates": len(candidates),
        "attempts": attempts,
        "stamps": times.tolist(),
        "odom": raw.tolist(),
        "tilt": tilt.as_quat().tolist(),
        "loops": loops,
    }


def factors(data, drift):
    raw = np.asarray(data["odom"]).copy()
    time = np.asarray(data["stamps"])
    raw += ((time - time[0]) / (time[-1] - time[0]))[:, None] * drift * [0.5, 0.25, 0.05, 0.02]
    edges = [
        Edge(i, i + 1, relative(a, b), np.array([0.06, 0.06, 0.058, 0.03]))
        for i, (a, b) in enumerate(itertools.pairwise(raw))
    ]
    edges.extend(
        Edge(e["start"], e["end"], np.array(e["transform"]), np.array([0.045, 0.045, 0.05, 0.035]), True)
        for e in data["loops"]
    )
    return raw, edges


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=SCANS)
    parser.add_argument("cache", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with np.load(args.cache) as cache:
        data = graph(args.name, cache)
    args.output.write_text(json.dumps(data, allow_nan=False, indent=2) + "\n")
    print(args.name, data["scans"], len(data["odom"]), data["candidates"], data["attempts"], data["loops"])
