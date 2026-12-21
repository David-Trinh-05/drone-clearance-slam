"""Post-hoc check for matched upright surfaces. Separate from the frozen gate."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from slam.geometric_gate import AdjacentScans
from slam.geometry_study import graph, identity, trials
from slam.graph import rotate
from slam.robust_report import rows, write
from slam.transfer_data import KITTI_TEST
from slam.transfer_loops import factors


def upright(surface):
    if len(surface.points) < 100:
        return np.empty((0, 3)), np.empty((0, 3))
    normals, valid = surface.planes
    keep = valid & (np.abs(normals[:, 2]) <= 0.5)
    return surface.points[keep], normals[keep]


def fraction(src, ns, dst, nd):
    distance, index = cKDTree(dst).query(src, distance_upper_bound=0.9)
    good = distance < 0.9
    cosine = np.sum(ns[good] * nd[index[good]], axis=1)
    return np.count_nonzero(np.abs(cosine) >= np.cos(np.pi / 6)) / len(src)


def support(gate, i, j, z):
    if i == 0 or j + 1 >= len(gate.raw):
        return {"left": 0, "right": 0, "wall_overlap": 0.0, "wall_pass": 0}
    a, na = upright(gate.neighbours(i))
    b, nb = upright(gate.neighbours(j))
    match = 0.0
    if min(len(a), len(b)) >= 80:
        b = rotate(b, z[3]) + z[:3]
        nb = rotate(nb, z[3])
        match = min(fraction(a, na, b, nb), fraction(b, nb, a, na))
    return {"left": len(a), "right": len(b), "wall_overlap": match, "wall_pass": int(match >= 0.4)}


def study(scans, folder):
    for name in KITTI_TEST:
        data = graph(name)
        with np.load(scans / f"{name}.npz") as cache:
            gate = AdjacentScans(data, cache)
            for row in rows(folder / "candidates.csv"):
                if row["sequence"] != name or row["icp"] != "1":
                    continue
                i, j = int(row["start"]), int(row["end"])
                z = np.array([float(row[k]) for k in ("x", "y", "z", "yaw")])
                yield {
                    "sequence": name,
                    "kind": row["kind"],
                    "edge": f"{i}-{j}",
                    "bias_m": 0.0,
                    "angle_deg": 0,
                    "yaw_deg": 0,
                    "accurate": row["accurate"],
                    "verified": row["verified"],
                    **support(gate, i, j, z),
                }
            _, edges = factors(data, 0)
            records = iter(rows(folder / f"{name}-checks.csv"))
            for idx, size, bearing, degrees, trial in trials(edges):
                for k, e in enumerate(trial):
                    if e.loop and (idx < 0 or idx == k):
                        r = next(records)
                        key = identity(e, size, bearing, degrees)
                        if any(str(v) != r[f] for f, v in key.items()):
                            raise ValueError("trial order mismatch")
                        yield {
                            "sequence": name,
                            "kind": "grid",
                            **key,
                            "accurate": r["accurate"],
                            "verified": r["verified"],
                            **support(gate, e.start, e.end, e.transform),
                        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scans", type=Path)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    write(args.folder / "structure.csv", study(args.scans, args.folder))
