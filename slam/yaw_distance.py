"""Secondary yaw calibration diagnostic at longer distances on original odometry."""

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.graph import wrap
from slam.robust_report import write
from slam.transfer_data import KITTI_TEST, reference
from slam.transfer_loops import yaw
from slam.yaw_model import MODELS, rates, sigmas
from slam.yaw_report import calibration
from slam.yaw_study import model


def segments(xyz, length):
    """Pair each start with the first reference keyframe at least length metres ahead."""
    if length <= 0 or not np.isfinite(xyz).all():
        raise ValueError("invalid path or length")
    path = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xyz, axis=0), axis=1))]
    end = np.searchsorted(path, path + length)
    start = np.flatnonzero(end < len(path))
    return start, end[start], path[end[start]] - path[start]


def distance_rows(root):
    params = model()
    for name in KITTI_TEST:
        data = json.loads((root / f"{name}.json").read_text())
        stamps = np.array(data["stamps"])
        raw = np.array(data["odom"])
        speed = rates(raw, stamps)
        tilt = Rotation.from_quat(data["tilt"])
        keep, xyz, rotations = reference(root, name, stamps)
        if not keep.all() or data["name"] != name:
            raise ValueError("expected the complete test sequence")
        for length in (100, 200, 400, 800):
            i, j, distances = segments(xyz, length)
            if not len(i):
                continue
            expected = tilt[i] * (rotations[i].inv() * rotations[j]) * tilt[j].inv()
            error = wrap(raw[j, 3] - raw[i, 3] - yaw(expected))
            for method in MODELS:
                variance = np.r_[0.0, np.cumsum(sigmas(params, method, speed) ** 2)]
                scales = np.sqrt(variance[j] - variance[i])
                yield {
                    "sequence": name,
                    "minimum_m": length,
                    "mean_length_m": np.mean(distances),
                    "model": method,
                    **calibration(error, scales),
                }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write(args.output, distance_rows(args.root))
