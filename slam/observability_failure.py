"""Post-hoc deletion audit of the two new insertions on the unperturbed nya_01 chain."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.activation import DELAY, stream
from slam.activation_emission import solve_releases
from slam.bounded import bounded, pairs
from slam.cross_data import HOLDOUT
from slam.cross_study import position_errors
from slam.observability import vertical_support
from slam.observability_front import ARCHIVE
from slam.observability_study import measurements
from slam.robust_report import write
from slam.transfer_loops import rigid


def audit(folder=ARCHIVE):
    track, data, weights = measurements(HOLDOUT, folder)
    t, poses = data["stamps"], data["odom"]
    events = list(stream(t, poses, data["loops"]))
    peers = list(vertical_support(events, weights))
    accepted = [e.proposal for e, j in zip(events, peers, strict=True) if j >= 0]
    if any(j >= 0 for j in pairs(events)) or [p.j for p in accepted] != [219, 221]:
        raise ValueError("this diagnostic requires the published nya_01 insertions")

    def prism(path):
        attitudes = Rotation.from_euler("z", path[:, 3]) * Rotation.from_quat(data["tilt"])
        return path[:, :3] + attitudes.apply(PRISM_IN_BODY)

    # Align once on the identical pre-correction segment. Never feed this fit to the graph.
    before = np.arange(len(t)) < accepted[0].j + DELAY
    valid = track["valid"]
    truth = np.full((len(t), 3), np.nan)
    truth[valid] = track["xyz"]
    train = before & valid
    after = ~before & valid
    fit = rigid(truth[train], prism(poses)[train])
    reference = truth @ fit[:3, :3].T + fit[:3, 3]
    # Keep proposals fixed. Removing an edge does not retroactively remove its supporting vote.
    with ThreadPoolExecutor(1) as pool:
        for queries in ((), (219,), (221,), (219, 221)):
            mask = np.array([e.proposal.j in queries for e in events])
            updates = solve_releases(data, poses, data["loops"], mask, pool, loop_weights=weights)
            output, _ = bounded(poses, updates)
            np.testing.assert_array_equal(output[before], poses[before])
            errors = position_errors(HOLDOUT, output, data, track)
            residual = (prism(output) - reference)[after]
            yield {
                "queries": " ".join(map(str, queries)) or "none",
                "rmse_m": np.sqrt(np.mean(errors**2)),
                "fit_frames": int(train.sum()),
                "after_frames": int(after.sum()),
                "after_rmse_m": np.sqrt(np.mean(np.sum(residual**2, axis=1))),
                "after_z_rmse_m": np.sqrt(np.mean(residual[:, 2] ** 2)),
                "after_mean_z_m": np.mean(residual[:, 2]),
            }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    write(args.output / "failure.csv", audit())
