"""Probe registration stability and local curvature on three recorded NYA matches."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.bounded_study import ARCHIVE as BOUNDED
from slam.bounded_study import load
from slam.cross_data import HOLDOUT
from slam.graph import relative
from slam.height_check import estimate, patches
from slam.height_front import ARCHIVE, EXAMPLES
from slam.observability import curvature, spectrum
from slam.place_registration import STEP, WINDOW, grid_seed
from slam.robust_report import rows, write
from slam.transfer_loops import icp, project, rigid


def proxy(track, odom, tilt):
    """Reference positions in the odometry frame with estimated lever arm removed."""
    offset = (Rotation.from_euler("z", odom[:, 3]) * tilt).apply(PRISM_IN_BODY)
    tr = rigid(track["xyz"], (odom[:, :3] + offset)[track["valid"]])
    positions = np.full_like(offset, np.nan)
    positions[track["valid"]] = track["xyz"] @ tr[:3, :3].T + tr[:3, 3]
    return positions - offset


def diagnose(folder):
    track, data = load(HOLDOUT, BOUNDED)
    tilt = Rotation.from_quat(data["tilt"])
    reference = proxy(track, data["odom"], tilt)
    records = {(int(r["i"]), int(r["j"])): r for r in rows(BOUNDED / f"{HOLDOUT}.csv")}
    with np.load(folder / "examples.npz") as f:
        clouds = dict(f)
    for i, j in EXAMPLES:
        row = records[i, j]
        target = np.array([float(row[k]) for k in ("x", "y", "z", "yaw")])
        a, b = [clouds[f"resampled{k}"].astype(float) for k in (i, j)]
        left, right = tilt[i].apply(a), tilt[j].apply(b)
        samples = [patches(tilt[k].apply(clouds[f"reserve{k}"])) for k in (i, j)]
        pose = relative(data["odom"][i], data["odom"][j])
        vote = estimate(*samples, pose[:2], pose[3])
        grids = []
        base = grid_seed(a, b, float(row["degrees"]), surfaces=grids)
        # Inspect separated XY peaks over the original three heading hypotheses.
        surface = np.max(grids, axis=0)
        xy = (np.indices(surface.shape).transpose(1, 2, 0) - WINDOW) * STEP
        far = np.linalg.norm(xy - base[:2, 3], axis=2) >= 2
        alternate = surface[far].max()
        for reciprocal in (False, True):
            for shift in (0, -0.50, -0.25, 0.25, 0.50):
                seed = base.copy()
                seed[2, 3] += shift
                fit = icp(a, b, seed, 0.6, reciprocal=reciprocal)
                info = {
                    "i": i,
                    "j": j,
                    "reciprocal": int(reciprocal),
                    "seed_z": shift,
                    "proxy_z": reference[j, 2] - reference[i, 2],
                    "odom_z": pose[2],
                    "vote_z": vote.height,
                    "support": vote.support,
                    "runner": vote.runner,
                    "best_cells": int(surface.max()),
                    "alternative_cells": int(alternate),
                }
                if fit is None:
                    if shift == 0 and not reciprocal:
                        raise ValueError("recorded fit lost")
                    yield {
                        **info,
                        **dict.fromkeys(
                            ("icp_z", "overlap", "nonmutual", "near_tie", "gain8", "gain12", "gain20"), ""
                        ),
                    }
                    continue
                tr, overlap = fit
                z = project(tr, tilt[i], tilt[j])
                if shift == 0 and not reciprocal and not np.allclose(target, z, atol=1e-8, rtol=0):
                    raise ValueError("recorded fit changed")
                moved = b @ tr[:3, :3].T + tr[:3, 3]
                distances, ids = cKDTree(a).query(moved, k=2)
                near = distances[:, 0] < 0.9
                reverse = cKDTree(moved).query(a)[1]
                nonmutual = reverse[ids[:, 0]] != np.arange(len(b))
                tied = distances[:, 1] - distances[:, 0] <= 0.05
                gains = {
                    f"gain{k}": spectrum(curvature(left, right, z, k=k)[0])[2][2, 2] for k in (8, 12, 20)
                }
                yield {
                    **info,
                    "icp_z": z[2],
                    "overlap": overlap,
                    "nonmutual": nonmutual[near].mean(),
                    "near_tie": tied[near].mean(),
                    **gains,
                }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    write(args.output, diagnose(args.front))
