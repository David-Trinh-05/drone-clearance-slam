"""Replay frozen KITTI test graphs with the calibration learned from 06."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.loop_stress import cases
from slam.native_graph import solve
from slam.robust_report import write
from slam.robust_study import loop_weights, pose_metrics
from slam.transfer_data import KITTI_TEST, reference
from slam.transfer_loops import factors
from slam.yaw_model import ARCHIVE, MODELS, TRAIN, rates, reweight, sigmas, yaw_errors

KERNELS = ("switch", "dcs")


def model():
    params = json.loads((ARCHIVE / "model.json").read_text())
    if (
        params["sequence"] != "kitti06"
        or params["graph_sha256"] != hashlib.sha256(TRAIN.read_bytes()).hexdigest()
    ):
        raise ValueError("wrong training graph")
    return params


def inputs(root, name):
    if name not in KITTI_TEST:
        raise ValueError("use a held-out KITTI sequence")
    data = json.loads((root / f"{name}.json").read_text())
    if data["name"] != name:
        raise ValueError("wrong sequence")
    stamps = np.array(data["stamps"])
    keep, xyz, rotations = reference(root, name, stamps)
    if not keep.all():
        raise ValueError("test reference does not cover the full graph")
    tilt = Rotation.from_quat(data["tilt"])

    def score(poses):
        attitude = Rotation.from_euler("z", poses[:, 3]) * tilt
        metrics = pose_metrics(stamps, poses[:, :3], attitude, xyz, rotations)
        del metrics["displacement_m"]
        return metrics

    return data, yaw_errors(data, rotations), score


def edge_rows(data, errors, params):
    speed = rates(np.array(data["odom"]), np.array(data["stamps"]))
    if errors.shape != speed.shape or not np.isfinite(errors).all():
        raise ValueError("invalid reference residuals")
    for i, (rate, error) in enumerate(zip(speed, errors, strict=True)):
        yield {
            "start": i,
            "end": i + 1,
            "rate_dps": rate,
            "group": "turn" if rate >= params["rate_dps"] else "low",
            "error_rad": error,
        }


def study(data, params, score):
    for drift in (0, 1):
        raw, base = factors(data, drift)
        speed = rates(raw, np.array(data["stamps"]))
        initial = score(raw)
        for method in MODELS:
            edges = reweight(base, sigmas(params, method, speed))
            for target, size, bearing, trial in cases(edges):
                label = "clean" if target < 0 else f"{trial[target].start}-{trial[target].end}"
                for kernel in KERNELS:
                    out, _, switches = solve(
                        raw, trial, kernel=kernel, method="batch-qr", return_switches=True
                    )
                    metrics = score(out)
                    if not np.isfinite(list(metrics.values())).all():
                        raise ValueError("nonfinite score")
                    weights = loop_weights(out, trial, kernel, switches)
                    yield {
                        "drift": drift,
                        "kernel": kernel,
                        "model": method,
                        "edge": label,
                        "bias_m": size,
                        "angle_deg": bearing,
                        "raw_m": initial["ate_rmse_m"],
                        **metrics,
                        "weight": weights.get(target, ""),
                    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="KITTI root with test graph JSONs and dataset/")
    parser.add_argument("sequence", choices=KITTI_TEST)
    parser.add_argument("output", type=Path, help="directory for CSV results")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    config = model()
    graph, errors, scorer = inputs(args.root, args.sequence)
    write(args.output / f"{args.sequence}-edges.csv", edge_rows(graph, errors, config))
    result = list(study(graph, config, scorer))
    write(args.output / f"{args.sequence}.csv", result)
    print(args.sequence, len(graph["odom"]), "keyframes", len(graph["loops"]), "loops", len(result), "solves")
