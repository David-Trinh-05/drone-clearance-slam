"""Freeze real LiDAR matches once, then vary drift, solver and loop uncertainty."""
import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from odometry.evaluate import trajectory, evaluate
from slam.graph import Edge, relative, wrap, optimize
from slam.native_graph import solve, apply_se3
from slam.replay import replay, corrected_trajectory


def freeze(sensors, estimate, file):
    source = replay(sensors, estimate)
    if len(source.frames) < 2:
        raise ValueError("insufficient keyframes")
    data = dict(time_bounds=estimate[[0, -1], 0].tolist(),
                stamps=[f.stamp for f in source.frames], odom=[f.odom.tolist() for f in source.frames],
                edges=[dict(start=e.start, end=e.end, transform=e.transform.tolist(),
                            sigma=e.sigma.tolist(), loop=e.loop) for e in source.edges],
                candidates=source.events)
    file.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def condition(data, estimate, scale):
    stamps = np.array(data["stamps"]) * 1e-9
    start, stop = estimate[0, 0], estimate[-1, 0]

    def drift(t):
        return ((t-start)/(stop-start))[:, None] * scale * [.50, .25, .05, .02]

    raw = np.array(data["odom"]) + drift(stamps)
    raw[:, 3] = wrap(raw[:, 3])
    modified = estimate.copy()
    change = drift(estimate[:, 0])
    modified[:, 1:4] += change[:, :3]
    angles = Rotation.from_quat(estimate[:, 4:])
    modified[:, 4:] = (Rotation.from_euler("z", change[:, 3]) * angles).as_quat()
    attitudes = (Rotation.from_euler("z", drift(stamps)[:, 3])
                 * Slerp(estimate[:, 0], angles)(np.clip(stamps, start, stop)))
    frames = [SimpleNamespace(stamp=t, odom=pose) for t, pose in zip(data["stamps"], raw)]
    edges = []
    for row in data["edges"]:
        i, j = row["start"], row["end"]
        z = np.array(row["transform"]) if row["loop"] else relative(raw[i], raw[j])
        edges.append(Edge(i, j, z, np.array(row["sigma"]), row["loop"]))
    return modified, frames, stamps, raw, attitudes, edges


def study(data, estimate, reference, repeats):
    for scale in (0, .25, .5, .75, 1, 1.5, 2):
        samples, frames, stamps, raw, attitudes, edges = condition(data, estimate, scale)
        loops = sum(e.loop for e in edges)

        def score(poses, method, mode, kernel, multiplier, timing=None):
            if mode == "se3":
                corrected = apply_se3(samples, stamps, raw, attitudes, poses)
            else:
                corrected = corrected_trajectory(samples, SimpleNamespace(poses=poses, frames=frames))
            metrics = evaluate(corrected, reference)
            row = dict(drift=scale, frames=len(raw), loops=0 if method == "raw" else loops,
                       method=method, mode=mode, kernel=kernel, loop_sigma=multiplier,
                       matches=metrics["matched_samples"], pairs=metrics["displacement_pairs"],
                       **{k: round(metrics[k], 8) for k in
                          ("ate_rmse_m", "ate_p95_m", "displacement_rmse_1s_m")},
                       trials="", wall_p50_ms="", wall_p95_ms="", wall_p99_ms="", cpu_mean_ms="", peak_kib="")
            if timing is not None:
                row.update(trials=len(timing), wall_p50_ms=np.percentile(timing[:, 0], 50),
                           wall_p95_ms=np.percentile(timing[:, 0], 95),
                           wall_p99_ms=np.percentile(timing[:, 0], 99),
                           cpu_mean_ms=np.mean(timing[:, 1]), peak_kib=int(max(timing[:, 2])))
            return row

        yield score(raw, "raw", "yaw", "none", 0)
        yield score(optimize(raw, edges), "scipy", "yaw", "cauchy", 1)
        for method, mode in (("batch", "yaw"), ("isam2", "yaw"), ("batch", "se3"), ("isam2", "se3")):
            grid = [(1, "cauchy")]
            if method == "batch" and mode == "yaw":
                grid = [(w, k) for w in (.5, 1, 2, 4) for k in ("gaussian", "huber", "cauchy")]
            for w, kernel in grid:
                factors = [replace(e, sigma=w*e.sigma) if e.loop else e for e in edges]
                profile = scale == 0 and w == 1 and kernel == "cauchy"
                poses, timing = solve(raw, factors, attitudes=attitudes if mode == "se3" else None,
                                      method=method, kernel=kernel, repeats=repeats if profile else 1)
                yield score(poses, method, mode, kernel, w, timing if profile else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("odometry", type=Path)
    parser.add_argument("graph", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--sensors", type=Path, help="regenerate the frozen graph from ROS 2 data")
    parser.add_argument("--repeats", type=int, default=100)
    args = parser.parse_args()
    estimate = np.loadtxt(args.odometry, delimiter=",", skiprows=1)
    if args.sensors:
        freeze(args.sensors, estimate, args.graph)
    data = json.loads(args.graph.read_text())
    np.testing.assert_allclose(estimate[:, 0][[0, -1]], data["time_bounds"], rtol=0, atol=1e-6)
    reference = trajectory(args.bag, "/leica/pose/relative")
    rows = list(study(data, estimate, reference, args.repeats))
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
