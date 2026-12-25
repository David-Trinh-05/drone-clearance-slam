"""Build the held-out, motion-compensated proposals from one NTU VIRAL bag."""

import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from slam.cross_data import ADAPTIVE_TEST, HOLDOUT, VALIDATION, prepare
from slam.cross_front import run
from slam.deskew import prepare as compensate
from slam.deskew_data import capture
from slam.robust_report import write


def build(bag, output, workers, name=HOLDOUT, sweep_dir=None):
    output.mkdir(exist_ok=False, parents=True)
    with TemporaryDirectory(dir=output) as tmp:
        cache = Path(tmp)
        sweeps = sweep_dir if sweep_dir is not None else cache / "sweeps"
        prepare(name, bag, None, cache)
        capture(name, bag, sweeps, tracks=cache)
        path = cache / f"{name}.npz"
        with np.load(path) as archive:
            clouds, frames = compensate(name, sweeps, archive)
        write(output / f"{name}-frames.csv", frames)
        np.savez(path, **clouds["resampled"])
        del clouds
        run(name, cache, output, workers)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--name", choices=(HOLDOUT, VALIDATION, ADAPTIVE_TEST), default=HOLDOUT)
    parser.add_argument("--sweeps", type=Path)
    args = parser.parse_args()
    build(args.bag, args.output, args.workers, args.name, args.sweeps)
