"""Test global pose seeds on top-ranked and accepted Scan Context matches."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy.signal import fftconvolve
from scipy.spatial.transform import Rotation

from slam.place_data import ARCHIVE, ROUTES
from slam.place_study import error_deg, truth
from slam.robust_report import rows, write
from slam.transfer_loops import icp, yaw

SEEDS = ("identity", "yaw", "grid")
STEP = 0.5
WINDOW = 20


def transform(degrees, xy=(0, 0)):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler("z", degrees, degrees=True).as_matrix()
    t[:2, 3] = xy
    return t


def footprint(points):
    # Binary non-ground evidence. Origin is in the middle of a 160 m square.
    bins = np.zeros((320, 320))
    valid = (points[:, 2] >= -0.8) & (points[:, 2] <= 3.2)
    xy = np.floor(points[valid, :2] / STEP).astype(int) + 160
    xy = xy[np.all((xy >= 0) & (xy < 320), axis=1)]
    bins[xy[:, 0], xy[:, 1]] = 1.0
    return bins


def grid_seed(left, right, degrees, *, surfaces=None):
    a = footprint(left)
    best = None
    for delta in (0, -6, 6):
        t = transform(degrees + delta)
        b = footprint(right @ t[:3, :3].T)
        corr = fftconvolve(a, b[::-1, ::-1], mode="full")
        mid = len(a) - 1
        region = slice(mid - WINDOW, mid + WINDOW + 1)
        score = np.rint(corr[region, region])
        if surfaces is not None:
            surfaces.append(score)
        ij = np.argwhere(score == score.max()) - WINDOW
        xy = ij[np.argmin((ij**2).sum(axis=1))]
        key = (score.max(), -abs(delta), -int(xy @ xy))
        if best is None or key > best[0]:
            best = (key, transform(degrees + delta, xy * STEP))
    return best[1]


def register(job):
    left, right, degrees = job
    seeds = [np.eye(4), transform(degrees), grid_seed(left, right, degrees)]
    return [(t, icp(left, right, t, 0.6)) for t in seeds]


def score(fitted, expected):
    d = np.linalg.norm(fitted[:3, 3] - expected[:3, 3])
    a = error_deg(*np.degrees(yaw(Rotation.from_matrix(np.stack([fitted[:3, :3], expected[:3, :3]])))))
    return {"error_m": d, "error_deg": a, "accurate": int(d <= 0.50 and a <= 3.0)}


def jobs_for(route, records):
    return [r for r in records if r["route"] == route and r["method"] == "context" and r["accepted"] == "1"]


def run(folder, features, scans, workers):
    records = rows(folder / "queries.csv")
    with ProcessPoolExecutor(workers) as pool:
        for route in ROUTES:
            selected = jobs_for(route, records)
            if not selected:
                continue
            with np.load(scans / f"{route}.npz") as cache:
                times = cache["stamps"]
                with np.load(features / f"{route}-features.npz") as f:
                    if not np.array_equal(times, f["stamps"]):
                        raise ValueError("timestamp mismatch")
                jobs = [
                    (
                        cache["scan" + r["best"]].astype(float),
                        cache["scan" + r["query"]].astype(float),
                        float(r["yaw_deg"]),
                    )
                    for r in selected
                ]
            outputs = list(pool.map(register, jobs))
            xyz, rot = truth(features, route, times)
            for r, fits in zip(selected, outputs, strict=True):
                i, j = int(r["best"]), int(r["query"])
                expected = np.eye(4)
                expected[:3, 3] = rot[i].inv().apply(xyz[j] - xyz[i])
                expected[:3, :3] = (rot[i].inv() * rot[j]).as_matrix()
                for name, (seed, fit) in zip(SEEDS, fits, strict=True):
                    result = {
                        "route": route,
                        "query": j,
                        "best": i,
                        "place_correct": int(r["first_hit"] == "1"),
                        "seed": name,
                        "x": seed[0, 3],
                        "y": seed[1, 3],
                        "yaw_deg": np.degrees(np.arctan2(seed[1, 0], seed[0, 0])),
                        "passed_icp": int(fit is not None),
                        "overlap": "",
                        "error_m": "",
                        "error_deg": "",
                        "accurate": "",
                    }
                    if fit is not None:
                        result.update(overlap=fit[1], **score(fit[0], expected))
                    yield result
            print(route, len(outputs), "accepted queries", flush=True)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("scans", type=Path)
    p.add_argument("--features", type=Path, default=ARCHIVE)
    p.add_argument("--workers", type=int, default=2)
    args = p.parse_args()
    write(args.folder / "registration.csv", run(args.folder, args.features, args.scans, args.workers))
