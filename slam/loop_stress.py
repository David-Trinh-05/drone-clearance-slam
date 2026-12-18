"""Offline single-loop fault injection on frozen four-state graphs."""
import argparse
import csv
from dataclasses import replace
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.stats import chi2

from slam.graph import compose, wrap
from slam.native_graph import solve

LIMIT = chi2.ppf(0.99, df=4)
AMPLITUDES = (.25, .5, 1., 2.)
BEARINGS = range(0, 360, 45)
METHODS = ("gaussian", "cauchy", "gate+cauchy")


def propagate(chain):
    """Relative xyz+yaw and first-order covariance in the chain's start frame."""
    pose = np.zeros(4)
    cov = np.zeros((4, 4))
    for edge in chain:
        after = compose(pose, edge.transform)
        dx, dy = after[:2] - pose[:2]
        f = np.eye(4)
        f[:2, 3] = [-dy, dx]
        g = np.eye(4)
        c, s = np.cos(pose[3]), np.sin(pose[3])
        g[:2, :2] = [[c, -s], [s, c]]
        cov = f @ cov @ f.T + (g * edge.sigma**2) @ g.T
        pose = after
    return pose, cov


def innovation(prediction, loop):
    pose, cov = prediction
    residual = pose - loop.transform
    residual[3] = wrap(residual[3])
    total = cov + np.diag(loop.sigma**2)
    return float(residual @ np.linalg.solve(total, residual))


def cases(edges):
    """A clean control followed by one local horizontal translation bias per case."""
    yield -1, 0., 0, edges
    for i, loop in enumerate(edges):
        if not loop.loop:
            continue
        for size in AMPLITUDES:
            for degrees in BEARINGS:
                angle = np.deg2rad(degrees)
                bias = size * np.array([np.cos(angle), np.sin(angle), 0., 0.])
                changed = edges.copy()
                changed[i] = replace(loop, transform=loop.transform + bias)
                yield i, size, degrees, changed


def predictions(edges, nodes):
    chain = sorted((e for e in edges if not e.loop), key=lambda e: e.start)
    if [(e.start, e.end) for e in chain] != [(i, i+1) for i in range(nodes-1)]:
        raise ValueError("expected one complete consecutive odometry chain")
    result = {}
    for i, edge in enumerate(edges):
        if edge.loop:
            if not 0 <= edge.start < edge.end < nodes:
                raise ValueError("invalid loop endpoints")
            result[i] = propagate(chain[edge.start:edge.end])
    return result


def study(data, estimate, reference):
    from odometry.evaluate import evaluate
    from slam.graph_study import condition
    from slam.replay import corrected_trajectory

    np.testing.assert_allclose(estimate[[0, -1], 0], data["time_bounds"], rtol=0, atol=1e-6)
    for drift in (0, 1):
        samples, frames, _, raw, _, edges = condition(data, estimate, drift)
        baseline = evaluate(samples, reference)
        predicted = predictions(edges, len(raw))
        for target, size, degrees, factors in cases(edges):
            scores = {i: innovation(p, factors[i]) for i, p in predicted.items()}
            rejected = {i for i, score in scores.items() if score > LIMIT}
            for method in METHODS:
                drop = rejected if method == "gate+cauchy" else set()
                used = [e for i, e in enumerate(factors) if i not in drop]
                poses, _ = solve(raw, used, kernel=method.split("+")[-1])
                corrected = corrected_trajectory(samples, SimpleNamespace(poses=poses, frames=frames))
                metrics = evaluate(corrected, reference)
                if metrics["matched_samples"] != baseline["matched_samples"]:
                    raise ValueError("changed reference coverage")
                yield dict(drift=drift, edge="clean" if target < 0 else
                           f"{edges[target].start}-{edges[target].end}",
                           bias_m=size, angle_deg=degrees, method=method,
                           score=round(scores[target], 7) if target >= 0 else "",
                           removed=len(drop), removed_target=int(target in drop),
                           matches=metrics["matched_samples"], pairs=metrics["displacement_pairs"],
                           raw_m=round(baseline["ate_rmse_m"], 8),
                           **{k: round(metrics[k], 8) for k in
                              ("ate_rmse_m", "ate_p95_m", "displacement_rmse_1s_m")})


def main():
    from odometry.evaluate import trajectory

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequence", choices=["eee_02", "eee_03"])
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    seq = args.sequence
    estimate = np.loadtxt(f"results/odometry/{seq}.csv", delimiter=",", skiprows=1)
    data = json.loads(Path(f"results/slam/solver/{seq}.json").read_text())
    reference = trajectory(args.bag, "/leica/pose/relative")
    rows = list(study(data, estimate, reference))
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
