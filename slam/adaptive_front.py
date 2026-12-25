"""Build dispersion statistics for the existing height votes and one new flight."""

import argparse
from pathlib import Path

from scipy.spatial.transform import Rotation

from slam.bounded_study import ARCHIVE as BOUNDED
from slam.bounded_study import load
from slam.cross_data import ADAPTIVE_TEST, EVALUATION, VALIDATION
from slam.deskew import prepare
from slam.height_check import patches
from slam.height_front import ARCHIVE as HEIGHT
from slam.height_front import votes
from slam.observability_front import build as geometry
from slam.robust_report import rows, write

ARCHIVE = Path("results/slam/adaptive")


def generate(name, sweeps, output):
    output.mkdir(exist_ok=True, parents=True)
    if name == ADAPTIVE_TEST:
        geometry(name, sweeps, output / "geometry", output)
    front = {ADAPTIVE_TEST: output, VALIDATION: HEIGHT}.get(name, BOUNDED)
    track, data = load(name, front)
    clouds, _ = prepare(name, sweeps, track, reserve=True)
    tilt = Rotation.from_quat(data["tilt"])
    keys = sorted({k for loop in data["loops"] for k in (loop["start"], loop["end"])})
    samples = {k: patches(tilt[k].apply(clouds["reserve"][f"scan{k}"])) for k in keys}
    path = output / f"{name}-votes.csv"
    write(path, votes(data, samples, dispersion=True))
    if name != ADAPTIVE_TEST:
        for old, new in zip(rows(HEIGHT / path.name), rows(path), strict=True):
            if any(new[k] != value for k, value in old.items()):
                raise ValueError(f"changed historical vote {old}")
    print(name, len(keys), "frames", len(rows(path)), "votes", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=EVALUATION)
    parser.add_argument("sweeps", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    generate(args.name, args.sweeps, args.output)
