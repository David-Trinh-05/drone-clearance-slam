"""Cross-sequence backend study. The solver and loop builder never see reference poses."""

import argparse
import csv
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import relative, wrap
from slam.loop_stress import cases, innovation, predictions
from slam.native_graph import solve
from slam.transfer_data import SETTINGS, reference
from slam.transfer_loops import factors

KERNELS = ("gaussian", "cauchy", "dcs", "switch")
SEQUENCES = ("eee_02", "eee_03", *SETTINGS)


def pose_metrics(times, xyz, attitudes, truth, rotations):
    """Position ATE after rigid alignment and nearest one-second relative transforms."""
    if not np.all(np.diff(times) > 0) or len(times) < 3:
        raise ValueError("insufficient or disordered samples")
    x, y = xyz - xyz.mean(0), truth - truth.mean(0)
    u, _, vt = np.linalg.svd(x.T @ y)
    align = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vt)]) @ vt
    ate = np.linalg.norm(x @ align - y, axis=1)
    target = times + 1.0
    hi = np.searchsorted(times, target).clip(1, len(times) - 1)
    closest = np.where(abs(times[hi - 1] - target) <= abs(times[hi] - target), hi - 1, hi)
    i = np.flatnonzero(abs(times[closest] - target) <= 0.15)
    if not len(i):
        raise ValueError("no one-second pose pairs")
    j = closest[i]

    def motion(positions, orientation):
        inv = orientation[i].inv()
        return inv.apply(positions[j] - positions[i]), inv * orientation[j]

    pred, rot = motion(xyz, attitudes)
    gt, expected = motion(truth, rotations)
    angle = np.rad2deg((expected.inv() * rot).magnitude())
    return {
        "matches": len(ate),
        "pairs": len(i),
        "ate_rmse_m": np.sqrt(np.mean(ate**2)),
        "ate_p95_m": np.percentile(ate, 95),
        "rpe_m": np.sqrt(np.mean(np.sum((pred - gt) ** 2, axis=1))),
        "rpe_deg": np.sqrt(np.mean(angle**2)),
        "displacement_m": "",
    }


def external(root, name, drift):
    data = json.loads((root / f"{name}.json").read_text())
    if data["name"] != name:
        raise ValueError("wrong recording")
    times = np.array(data["stamps"])
    keep, xyz, rotations = reference(root, name, times)
    tilt = Rotation.from_quat(data["tilt"])[keep]
    raw, edges = factors(data, drift)

    def score(poses):
        att = Rotation.from_euler("z", poses[keep, 3]) * tilt
        return pose_metrics(times[keep], poses[keep, :3], att, xyz, rotations)

    return raw, edges, score


def viral(root, name, drift):
    from odometry.evaluate import evaluate
    from slam.graph_study import condition
    from slam.replay import corrected_trajectory

    estimate = np.loadtxt(f"results/odometry/{name}.csv", delimiter=",", skiprows=1)
    data = json.loads(Path(f"results/slam/solver/{name}.json").read_text())
    gt = np.load(root / f"{name}.npy")
    samples, frames, _, raw, _, edges = condition(data, estimate, drift)

    def score(poses):
        graph = SimpleNamespace(poses=poses, frames=frames)
        r = evaluate(corrected_trajectory(samples, graph), gt)
        return {
            "matches": r["matched_samples"],
            "pairs": r["displacement_pairs"],
            "ate_rmse_m": r["ate_rmse_m"],
            "ate_p95_m": r["ate_p95_m"],
            "rpe_m": "",
            "rpe_deg": "",
            "displacement_m": r["displacement_rmse_1s_m"],
        }

    return raw, edges, score


def loop_weights(poses, edges, kernel, switches):
    result = {}
    switch = iter(switches)
    for k, e in enumerate(edges):
        if not e.loop:
            continue
        r = relative(poses[e.start], poses[e.end]) - e.transform
        r[3] = wrap(r[3])
        q = np.sum((r / e.sigma) ** 2)
        if kernel == "switch":
            w = next(switch) ** 2
        elif kernel == "dcs":
            w = min(1.0, 32.0 / (16.0 + q)) ** 2
        elif kernel == "cauchy":
            w = 16.0 / (16.0 + q)
        else:
            w = 1.0
        result[k] = w
    return result


def study(root, name):
    for drift in (0, 1):
        raw, edges, score = (external if name in SETTINGS else viral)(root, name, drift)
        predicted = predictions(edges, len(raw))
        if not predicted:
            raise ValueError("no loops for fault study")
        baseline = score(raw)
        clean = {}
        for index, (target, size, bearing, changed) in enumerate(cases(edges)):
            # Rotate call order across the grid to reduce systematic timing bias.
            shift = index % len(KERNELS)
            for kernel in KERNELS[shift:] + KERNELS[:shift]:
                out, timings, switches = solve(
                    raw, changed, method="batch-qr", kernel=kernel, return_switches=True
                )
                metrics = score(out)
                weights = loop_weights(out, changed, kernel, switches)
                if target < 0:
                    clean[kernel] = metrics["ate_rmse_m"]
                if any(metrics[k] != baseline[k] for k in ("matches", "pairs")):
                    raise ValueError("different reference support")
                row = dict(
                    drift=drift,
                    edge="clean" if target < 0 else f"{changed[target].start}-{changed[target].end}",
                    bias_m=size,
                    angle_deg=bearing,
                    kernel=kernel,
                    frames=len(raw),
                    loops=len(weights),
                    raw_m=baseline["ate_rmse_m"],
                    **metrics,
                    delta_m=metrics["ate_rmse_m"] - clean[kernel],
                    innovation=innovation(predicted[target], changed[target]) if target >= 0 else "",
                    weight=weights.get(target, ""),
                    min_weight=min(weights.values()),
                    wall_ms=timings[0, 0],
                    cpu_ms=timings[0, 1],
                )
                if any(not np.isfinite(x) for x in row.values() if not isinstance(x, str)):
                    raise ValueError("nonfinite output")
                yield {
                    k: round(float(v), 9) if isinstance(v, (np.floating, float)) else v
                    for k, v in row.items()
                }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("sequence", choices=SEQUENCES)
    parser.add_argument("output", type=Path)
    parser.add_argument("--bag", type=Path, help="cache original NTU Leica topic for this run")
    args = parser.parse_args()
    if args.output.resolve() == (args.root / "math.csv").resolve():
        parser.error("choose an output separate from the Maths reference")
    if args.bag and args.sequence in SETTINGS:
        parser.error("--bag applies only to NTU VIRAL")
    if args.bag:
        from odometry.evaluate import trajectory

        np.save(args.root / f"{args.sequence}.npy", trajectory(args.bag, "/leica/pose/relative"))
    rows = list(study(args.root, args.sequence))
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    print(args.sequence, len(rows), "solves")


if __name__ == "__main__":
    main()
