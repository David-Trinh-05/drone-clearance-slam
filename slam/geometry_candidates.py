"""Evaluate nearby ICP proposals and deliberately retrieved distant lookalikes."""

import argparse
from pathlib import Path

import numpy as np

from slam.geometric_gate import AdjacentScans
from slam.geometry_study import Scorer, graph
from slam.robust_report import write
from slam.transfer_data import KITTI_TEST, SCANS
from slam.transfer_loops import icp, project


def descriptor(points):
    """Yaw-invariant distribution of returns by horizontal radius and height."""
    bins = (np.arange(0.0, 42.0, 2.0), [-np.inf, -1.0, 0.0, 1.0, 2.0, np.inf])
    counts, _, _ = np.histogram2d(np.hypot(points[:, 0], points[:, 1]), points[:, 2], bins=bins)
    return counts.ravel() / max(np.linalg.norm(counts), 1.0)


def proposals(data, gate):
    _, _, _, _, radius, travel = SCANS[data["name"]]
    xyz = gate.raw[:, :3]
    times = np.asarray(data["stamps"])
    path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    features = np.vstack([descriptor(gate.center(i).points) for i in range(len(times))])
    for j in range(1, len(times)):
        distances = np.linalg.norm(xyz[:j] - xyz[j], axis=1)
        past = (times[j] - times[:j] >= 8.0) & (path[j] - path[:j] >= travel)
        close = np.flatnonzero(past & (distances < radius))
        far = np.flatnonzero(past & (distances >= 30.0))
        if close.size:
            i = int(close[np.argmin(distances[close])])
            yield "near", i, j, distances[i], features[i] @ features[j]
        if j % 4 == 0 and far.size:
            i = int(far[np.argmax(features[far] @ features[j])])
            yield "distant", i, j, distances[i], features[i] @ features[j]


def candidates(data, cache):
    gate = AdjacentScans(data, cache)
    poses = cache["poses"]
    for kind, i, j, distance, similarity in proposals(data, gate):
        seed = np.linalg.inv(poses[i]) @ poses[j]
        if kind == "distant":
            seed[:3, 3] = 0.0
        result = icp(
            cache[f"scan{i}"].astype(float), cache[f"scan{j}"].astype(float), seed, SCANS[data["name"]][0]
        )
        row = {
            "sequence": data["name"],
            "kind": kind,
            "start": i,
            "end": j,
            "distance_m": distance,
            "cosine": similarity,
            "icp": int(result is not None),
            "icp_overlap": "",
            "reason": "icp",
            "verified": 0,
            "context_overlap": "",
            "correction_m": "",
            "correction_deg": "",
            "x": "",
            "y": "",
            "z": "",
            "yaw": "",
            "error_m": "",
            "error_deg": "",
            "accurate": "",
        }
        if result is not None:
            transform, support = result
            z = project(transform, gate.tilt[i], gate.tilt[j])
            decision = gate.check(i, j, z)
            row.update(
                icp_overlap=support,
                reason=decision.reason,
                verified=int(decision.accepted),
                context_overlap=decision.overlap,
                correction_m=decision.correction_m,
                correction_deg=decision.correction_deg,
                x=z[0],
                y=z[1],
                z=z[2],
                yaw=z[3],
            )
        yield row


def audit(root, scans):
    for name in KITTI_TEST:
        data = graph(name)
        with np.load(scans / f"{name}.npz") as cache:
            records = list(candidates(data, cache))
        scorer = Scorer(root, data)
        for row in records:
            if row["icp"]:
                z = np.array([row[k] for k in ("x", "y", "z", "yaw")])
                row.update(scorer.measurement(row["start"], row["end"], z))
            yield row
        print(name, len(records), "proposals", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("scans", type=Path, help="full cached KITTI keyframes, including all scans")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write(args.output, audit(args.root, args.scans))
