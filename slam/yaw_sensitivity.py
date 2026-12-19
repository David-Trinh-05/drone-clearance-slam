"""Post-hoc KITTI 06 sensitivity to odometry yaw noise, keeping translations fixed."""

import argparse
from dataclasses import replace
from pathlib import Path

import numpy as np

from slam.loop_stress import cases, innovation, predictions
from slam.native_graph import solve
from slam.robust_report import write
from slam.robust_study import external, loop_weights


def sweep(root):
    raw, edges, score = external(root, "kitti06", 0)
    for scale in (1.0, 0.5, 0.25, 0.1):
        changed = [e if e.loop else replace(e, sigma=e.sigma * [1.0, 1.0, 1.0, scale]) for e in edges]
        predicted = predictions(changed, len(raw))
        for i, size, angle, trial in cases(changed):
            if size not in (0.0, 2.0):
                continue
            out, _, switches = solve(raw, trial, kernel="switch", method="batch-qr", return_switches=True)
            if i < 0:
                clean = out
            yield {
                "yaw_scale": scale,
                "edge": "clean" if i < 0 else f"{trial[i].start}-{trial[i].end}",
                "angle_deg": angle,
                "bias_m": size,
                "ate_rmse_m": score(out)["ate_rmse_m"],
                "innovation": innovation(predicted[i], trial[i]) if i >= 0 else "",
                "weight": loop_weights(out, trial, "switch", switches).get(i, ""),
                "max_shift_m": np.linalg.norm(out[:, :3] - clean[:, :3], axis=1).max(),
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write(args.output, sweep(args.root))
