"""Run evo_rpe twice per fixture and compare the saved result payloads."""

import argparse
import hashlib
import io
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from zipfile import ZipFile

import numpy as np

FIXTURES = [
    "tum data/fr2_desk_groundtruth.txt data/fr2_desk_ORB.txt",
    "kitti data/KITTI_00_gt.txt data/KITTI_00_ORB.txt",
    "euroc data/V102_groundtruth.csv data/V102.txt",
    "bag data/ROS_example.bag groundtruth S-PTAM",
]


def run(tree, fixture, directory):
    env = dict(
        os.environ,
        HOME=str(directory),
        PYTHONPATH=str(tree),
        MPLBACKEND="Agg",
        OPENBLAS_NUM_THREADS="1",
        OMP_NUM_THREADS="1",
    )
    output = directory / "result.zip"
    cmd = [
        str(Path(sys.executable).with_name("evo_rpe")),
        *fixture.split(),
        "-c",
        "cfg/ape_rpe/all_pairs_meters.json",
        "--save_results",
        str(output),
    ]
    subprocess.run(
        cmd, env=env, cwd=tree / "test", check=True, stdout=subprocess.DEVNULL
    )
    with ZipFile(output) as archive:
        return {
            k: archive.read(k)
            for k in archive.namelist()
            if k.endswith(".npy") or k == "stats.json"
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("original", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    trees = [args.original.resolve(), args.candidate.resolve()]
    for tree, patched in zip(trees, (False, True)):
        text = (tree / "evo/core/filters.py").read_text()
        if ("def _nearest_path_pairs(" in text) != patched:
            raise ValueError(f"Unexpected source tree {tree}")
    report = {}
    for fixture in FIXTURES:
        results = []
        for tree in trees:
            with tempfile.TemporaryDirectory() as tmp:
                results.append(run(tree, fixture, Path(tmp)))
        before, after = results
        if before != after:
            raise AssertionError(f"Result mismatch for {fixture}")
        errors = before["error_array.npy"]
        report[fixture.split()[0]] = {
            "pairs": len(np.load(io.BytesIO(errors), allow_pickle=False)),
            "rmse_m": json.loads(before["stats.json"])["rmse"],
            "error_array_sha256": hashlib.sha256(errors).hexdigest(),
            "identical_files": sorted(before),
        }
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
