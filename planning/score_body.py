"""Score an X500 attitude trace or audit the archived Week 5–6 entrance hold."""
import argparse
import gzip
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from planning.clearance import BODY_SPHERE_RADIUS, Boxes, VoxelSurface, correction, measure, sweep

PROJECT = Path(__file__).resolve().parents[1]


def warehouse_reference():
    definitions = json.loads(subprocess.check_output(["node", PROJECT / "sim/cli.cjs", "geometry"]))
    centers = [box["center"] for box in definitions] + [[5, 0, -2]]
    half_extents = [[side / 2 for side in box["size"]] for box in definitions] + [[100, 100, 2]]
    return Boxes(centers, half_extents)


def replay_entrance(folder, calibration):
    with gzip.open(folder / "short-development-plans.jsonl.gz", "rt") as records:
        last = [json.loads(line) for line in records][-1]
    start = np.asarray(last["start_enu"])
    end = start + [0.7, -start[1], 1.5 - start[2]]
    yaw = Rotation.from_euler("z", [np.pi / 2] * 2).as_quat()
    bodies, pad = sweep([start, end], yaw)
    spheres, sphere_pad = sweep([start, end], yaw, np.zeros((1, 3)))
    data = np.load(folder / "short-development-map.npz")
    resolution = float(data["resolution"])
    centers = data["origin"] + (np.argwhere(data["evidence"] >= 2) + 0.5) * resolution
    surface = VoxelSurface(centers, resolution)
    world = warehouse_reference()
    estimate = measure(surface, bodies, pad)
    return dict(snapshot="weeks 5–6 short-development final map", poses="nominal north-facing attitude",
                start_enu=start.tolist(), goal_enu=end.tolist(),
                sphere_map_clearance_m=measure(surface, spheres, sphere_pad, np.array([BODY_SPHERE_RADIUS])).lower,
                body_map_clearance_m=estimate.lower,
                body_geometric_clearance_m=measure(world, bodies, pad).lower,
                surface_support=estimate.support,
                adaptive_fresh_margin_m=correction(calibration, estimate.support, 0.0),
                age_assumption="fresh for counterfactual scoring")


def load_trace(path):
    with (gzip.open(path, "rt") if path.suffix == ".gz" else path.open()) as f:
        rows = np.asarray(json.load(f))
    if rows.ndim != 2 or rows.shape[1] != 8 or len(rows) < 2 or not np.isfinite(rows).all():
        raise ValueError("Expected at least two [stamp_ns,x,y,z,qx,qy,qz,qw] samples")
    if not (np.diff(rows[:, 0]) > 0).all():
        raise ValueError("Expected increasing timestamps")
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    command = parser.add_subparsers(dest="mode", required=True)
    score = command.add_parser("trace")
    score.add_argument("trace", type=Path)
    replay = command.add_parser("audit-entrance")
    replay.add_argument("calibration", type=Path)
    args = parser.parse_args()
    if args.mode == "trace":
        rows = load_trace(args.trace)
        sampled, pad = sweep(rows[:, 1:4], rows[:, 4:])
        result = measure(warehouse_reference(), sampled, pad)
        report = dict(samples=len(rows), lower_m=result.lower, upper_m=result.upper,
                      max_logged_gap_s=float(np.diff(rows[:, 0]).max() * 1e-9))
    else:
        report = replay_entrance(PROJECT / "results/planning", json.loads(args.calibration.read_text()))
    print(json.dumps(report, indent=2))
