"""Compute reserved-return votes before replay. No Leica coordinates enter the vote."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.activation import DELAY
from slam.bounded_study import ARCHIVE as BOUNDED
from slam.bounded_study import chain, load
from slam.cross_data import ALL_FLIGHTS, HOLDOUT, VALIDATION
from slam.deskew import prepare
from slam.graph import relative
from slam.height_check import estimate, patches
from slam.observability_front import build as geometry
from slam.observability_study import CASES
from slam.robust_report import write

ARCHIVE = Path("results/slam/height")
EXAMPLES = ((123, 213), (140, 219), (144, 221))


def profile(data, case):
    if case == "down":
        return 2 * data["odom"] - chain(data, "vertical")
    return chain(data, case)


def votes(data, samples, *, dispersion=False):
    for case in CASES:
        poses = profile(data, case)
        for loop in data["loops"]:
            i, j = loop["start"], loop["end"]
            if j + DELAY >= len(poses):
                continue
            pose = relative(poses[i], poses[j])
            vote = estimate(samples[i], samples[j], pose[:2], pose[3], dispersion=dispersion)
            record = {
                "case": case,
                "i": i,
                "j": j,
                "height": "" if vote.height is None else repr(vote.height),
                "pairs": vote.pairs,
                "support": vote.support,
                "runner": vote.runner,
            }
            if dispersion:
                record.update(mad=repr(vote.mad), jackknife=repr(vote.jackknife), sectors=vote.sectors)
            yield record


def build(name, sweeps, output):
    output.mkdir(exist_ok=True, parents=True)
    if name == VALIDATION:
        geometry(name, sweeps, output / "geometry", output)
    track, data = load(name, output if name == VALIDATION else BOUNDED)
    clouds, _ = prepare(name, sweeps, track, reserve=True)
    tilt = Rotation.from_quat(data["tilt"])
    keys = sorted({k for loop in data["loops"] for k in (loop["start"], loop["end"])})
    samples = {k: patches(tilt[k].apply(clouds["reserve"][f"scan{k}"])) for k in keys}
    if name == HOLDOUT:
        example = {
            f"{key}{k}": clouds[key][f"scan{k}"]
            for pair in EXAMPLES
            for k in pair
            for key in ("resampled", "reserve")
        }
        np.savez_compressed(output / "examples.npz", **example)
    write(output / f"{name}-votes.csv", votes(data, samples))
    print(name, len(keys), "frames used", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=ALL_FLIGHTS)
    parser.add_argument("sweeps", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    build(args.name, args.sweeps, args.output)
