"""Fit a pooled and a motion-conditioned odometry yaw scale on KITTI 06 only."""

import argparse
import hashlib
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import wrap
from slam.transfer_data import reference
from slam.transfer_loops import yaw

TRAIN = Path("results/slam/robust/kitti06.json")
ARCHIVE = Path("results/slam/calibration")
MODELS = ("original", "tight", "pooled", "motion")
RATE_DPS = 5.0
PRIOR_COUNT = 10
FLOOR = 1e-5


def rates(raw, stamps):
    dt = np.diff(stamps)
    if (
        len(raw) < 2
        or len(stamps) != len(raw)
        or not np.isfinite(raw).all()
        or not np.isfinite(dt).all()
        or np.any(dt <= 0)
    ):
        raise ValueError("invalid odometry or timestamps")
    return np.abs(np.rad2deg(wrap(np.diff(raw[:, 3])))) / dt


def yaw_errors(data, rotations):
    """Use the same tilt projection as the four-state ICP factors."""
    tilt = Rotation.from_quat(data["tilt"])
    angles = np.array(data["odom"])[:, 3]
    if len(rotations) != len(angles) or len(tilt) != len(angles):
        raise ValueError("reference must cover every keyframe")
    between = rotations[:-1].inv() * rotations[1:]
    projected = tilt[:-1] * between * tilt[1:].inv()
    return wrap(np.diff(angles) - yaw(projected))


def fit(errors, speed):
    errors = np.asarray(errors, dtype=float)
    speed = np.asarray(speed, dtype=float)
    if (
        errors.ndim != 1
        or not errors.size
        or speed.shape != errors.shape
        or not np.isfinite(errors).all()
        or not np.isfinite(speed).all()
        or np.any(speed < 0)
    ):
        raise ValueError("invalid calibration sample")
    squared = errors**2
    pooled = np.mean(squared)
    params = {
        "rate_dps": RATE_DPS,
        "prior_count": PRIOR_COUNT,
        "samples": len(speed),
        "pooled_rad": max(FLOOR, float(np.sqrt(pooled))),
    }
    for name, mask in (("low", speed < RATE_DPS), ("turn", speed >= RATE_DPS)):
        count = int(mask.sum())
        var = (squared[mask].sum() + PRIOR_COUNT * pooled) / (count + PRIOR_COUNT)
        params[name + "_count"] = count
        params[name + "_rad"] = max(FLOOR, float(np.sqrt(var)))
    return params


def calibrate(root):
    data = json.loads(TRAIN.read_text())
    if data["name"] != "kitti06":
        raise ValueError("calibration is restricted to KITTI 06")
    stamps = np.array(data["stamps"])
    keep, _, rotations = reference(root, "kitti06", stamps)
    if not keep.all():
        raise ValueError("incomplete calibration reference")
    params = fit(yaw_errors(data, rotations), rates(np.array(data["odom"]), stamps))
    return {
        "sequence": data["name"],
        "graph_sha256": hashlib.sha256(TRAIN.read_bytes()).hexdigest(),
        **params,
    }


def sigmas(params, method, speed):
    if method == "motion":
        return np.where(speed >= params["rate_dps"], params["turn_rad"], params["low_rad"])
    if method not in MODELS:
        raise ValueError("unknown noise model")
    return np.full(len(speed), {"original": 0.03, "tight": 0.003, "pooled": params["pooled_rad"]}[method])


def reweight(edges, scales):
    if (
        len(scales) != sum(not e.loop for e in edges)
        or not np.isfinite(scales).all()
        or np.any(np.asarray(scales) <= 0)
    ):
        raise ValueError("expected one positive yaw sigma per odometry edge")
    return [e if e.loop else replace(e, sigma=np.r_[e.sigma[:3], scales[e.start]]) for e in edges]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="KITTI root containing dataset/")
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.write_text(json.dumps(calibrate(args.root), indent=2, allow_nan=False) + "\n")
