"""Compute per-loop directional evidence on the archived deskewed matches."""

import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.bounded_study import ARCHIVE as BOUNDED
from slam.bounded_study import load
from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import HOLDOUT, VIRAL
from slam.deskew import prepare
from slam.deskew_data import capture
from slam.observability import curvature, spectrum
from slam.robust_report import write

ARCHIVE = Path("results/slam/observability")
AXES = ("x", "y", "z", "yaw")


def build(name, sweeps, output, front=BOUNDED):
    output.mkdir(exist_ok=True, parents=True)
    track, data = load(name, front)
    clouds, _ = prepare(name, sweeps, track)
    tilt = Rotation.from_quat(data["tilt"])
    scans = [tilt[k].apply(clouds["resampled"][f"scan{k}"]) for k in range(len(track["stamps"]))]
    del clouds
    matrices, records, examples = [], [], {}
    for k, loop in enumerate(data["loops"]):
        i, j = loop["start"], loop["end"]
        h, count = curvature(scans[i], scans[j], loop["transform"])
        values, vectors, w = spectrum(h)
        matrices.append(h)
        weak = vectors[:, 0]
        weak *= np.sign(weak[np.argmax(np.abs(weak))])
        records.append(
            {
                "i": i,
                "j": j,
                "matches": count,
                **{f"lambda{a}": v for a, v in enumerate(values)},
                **dict(zip(("weak_" + a for a in AXES), weak)),
                **dict(zip(("gain_" + a for a in AXES), w.diagonal())),
            }
        )
        if k == 0:
            examples = {"anchor": scans[i], "query": scans[j]}
    np.savez_compressed(
        output / f"{name}.npz",
        h=np.asarray(matrices).reshape(-1, 4, 4),
        ids=np.asarray([[r["i"], r["j"]] for r in records], dtype=int).reshape(-1, 2),
        **examples,
    )
    write(output / f"{name}.csv", records)
    print(name, len(records), "loops", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", choices=VIRAL)
    parser.add_argument("sweeps", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--bag", type=Path)
    args = parser.parse_args()
    if args.bag:
        capture(args.name, args.bag, args.sweeps, tracks=BOUNDED if args.name == HOLDOUT else CROSS)
    build(args.name, args.sweeps, args.output)
