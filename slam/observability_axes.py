"""Post-hoc error components in the estimator's level frame, from immutable logged poses."""

import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from odometry.evaluate import PRISM_IN_BODY
from slam.bounded_study import ARCHIVE as BOUNDED
from slam.bounded_study import load
from slam.observability_front import AXES
from slam.robust_report import rows, write
from slam.transfer_loops import rigid


def components(records, track, data):
    if [int(r["k"]) for r in records] != list(range(len(track["stamps"]))):
        raise ValueError("incomplete trajectory")
    poses = np.array([[float(r[k]) for k in AXES] for r in records])
    rotation = Rotation.from_euler("z", poses[:, 3]) * Rotation.from_quat(data["tilt"])
    prism = (poses[:, :3] + rotation.apply(PRISM_IN_BODY))[track["valid"]]
    truth = track["xyz"]
    # Transform Leica into the estimate's frame so the z axis matches the injection.
    transform = rigid(truth, prism)
    residual = prism - (truth @ transform[:3, :3].T + transform[:3, 3])
    logged = [float(r["error_m"]) for r in records if r["error_m"]]
    if not np.allclose(np.linalg.norm(residual, axis=1), logged, atol=1e-7, rtol=0):
        raise ValueError("inconsistent position residuals")
    mse = (residual**2).mean(axis=0)
    return {"xy_rmse_m": np.sqrt(mse[:2].sum()), "z_rmse_m": np.sqrt(mse[2]), "rmse_m": np.sqrt(mse.sum())}


def audit(folder):
    groups = defaultdict(list)
    for r in rows(folder / "trace.csv"):
        groups[r["name"], r["case"], r["policy"]].append(r)
    result = []
    for (name, case, policy), records in groups.items():
        track, data = load(name, BOUNDED)
        result.append({"name": name, "case": case, "policy": policy, **components(records, track, data)})
    write(folder / "components.csv", result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    audit(parser.parse_args().folder)
