"""Measure geometric verification before optimizing the frozen KITTI graphs."""

import argparse
import json
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from slam.geometric_gate import AdjacentScans, overlap
from slam.graph import wrap
from slam.loop_stress import cases
from slam.native_graph import solve
from slam.robust_report import write
from slam.robust_study import pose_metrics
from slam.transfer_data import KITTI_TEST, reference
from slam.transfer_loops import factors, project
from slam.yaw_model import ARCHIVE as GRAPHS
from slam.yaw_model import rates, reweight, sigmas
from slam.yaw_study import KERNELS, model

ARCHIVE = Path("results/slam/geometry")
POLICIES = ("unchanged", "overlap", "adjacent")


def graph(name):
    if name not in KITTI_TEST:
        raise ValueError("expected a test sequence")
    data = json.loads((GRAPHS / f"{name}.json").read_text())
    if data["name"] != name:
        raise ValueError("wrong recording")
    return data


def compact(cache, data, output):
    """Save center and probe scans for the replay and one audited distractor."""
    indices = {k + d for e in data["loops"] for k in (e["start"], e["end"]) for d in (-1, 0, 1)}
    if data["name"] == "kitti07":
        indices.update(k + d for k in (66, 92) for d in (-1, 0, 1))
    selected = {f"scan{i}": cache[f"scan{i}"] for i in sorted(indices) if 0 <= i < len(data["odom"])}
    np.savez_compressed(output, poses=cache["poses"], stamps=cache["stamps"], **selected)


def trials(edges):
    for idx, size, angle, trial in cases(edges):
        yield idx, size, angle, 0, trial
    for i, edge in enumerate(edges):
        if edge.loop:
            for degrees in (-10, -5, -2, 2, 5, 10):
                trial = edges.copy()
                z = edge.transform.copy()
                z[3] = wrap(z[3] + np.deg2rad(degrees))
                trial[i] = replace(edge, transform=z)
                yield i, 0.0, 0, degrees, trial


def identity(edge, size, bearing, degrees):
    return {
        "edge": f"{edge.start}-{edge.end}" if edge else "clean",
        "bias_m": size,
        "angle_deg": bearing,
        "yaw_deg": degrees,
    }


def geometry(gate, edge):
    i, j = edge.start, edge.end
    center = overlap(gate.center(i), gate.center(j), edge.transform)
    accepted, decisions = gate.filter_edges([edge])
    return {
        "center": center,
        "center_pass": int(center >= 0.4),
        **asdict(decisions[0]),
        "verified": int(bool(accepted)),
    }


def measures(gate, edges):
    """Evaluate each original or altered measurement once, with no references."""
    for idx, size, angle, degrees, trial in trials(edges):
        for k, e in enumerate(trial):
            if e.loop and (idx == -1 or k == idx):
                yield {**identity(e, size, angle, degrees), **geometry(gate, e)}


class Scorer:
    def __init__(self, root, data):
        self.stamps = np.asarray(data["stamps"])
        self.tilt = Rotation.from_quat(data["tilt"])
        keep, self.xyz, self.rot = reference(root, data["name"], self.stamps)
        if not keep.all():
            raise ValueError("incomplete reference")

    def measurement(self, i, j, z):
        ref = np.eye(4)
        ref[:3, :3] = (self.rot[i].inv() * self.rot[j]).as_matrix()
        ref[:3, 3] = self.rot[i].inv().apply(self.xyz[j] - self.xyz[i])
        delta = project(ref, self.tilt[i], self.tilt[j]) - z
        distance = np.linalg.norm(delta[:3])
        angle = abs(np.rad2deg(wrap(delta[3])))
        return {"error_m": distance, "error_deg": angle, "accurate": int(distance <= 0.50 and angle <= 3.0)}

    def trajectory(self, poses):
        rot = Rotation.from_euler("z", poses[:, 3]) * self.tilt
        metrics = pose_metrics(self.stamps, poses[:, :3], rot, self.xyz, self.rot)
        del metrics["displacement_m"]
        return metrics


def verified_trials(edges, records):
    """A changed edge inherits only its own check. All other loops retain their clean decisions."""
    original = {}
    iterator = iter(records)
    for idx, size, angle, degrees, trial in trials(edges):
        decisions = original.copy()
        for k, e in enumerate(trial):
            if e.loop and (idx < 0 or k == idx):
                row = next(iterator)
                key = identity(e, size, angle, degrees)
                if any(str(row[field]) != str(value) for field, value in key.items()):
                    raise ValueError("mismatched measurement")
                decisions[k] = row
        if idx < 0:
            original = decisions
        for policy, column in zip(POLICIES, (None, "center_pass", "verified"), strict=True):
            selected = [
                e for k, e in enumerate(trial) if not e.loop or not column or int(decisions[k][column])
            ]
            yield (
                {
                    **identity(None if idx < 0 else trial[idx], size, angle, degrees),
                    "policy": policy,
                    "loops": sum(e.loop for e in selected),
                },
                selected,
            )
    if next(iterator, None) is not None:
        raise ValueError("unused gate decisions")


def study(data, scorer, records):
    raw, edges = factors(data, 0)
    adjusted = reweight(edges, sigmas(model(), "motion", rates(raw, data["stamps"])))
    for case, selected in verified_trials(adjusted, records):
        for kernel in KERNELS:
            out, _ = solve(raw, selected, kernel=kernel, method="batch-qr")
            metrics = scorer.trajectory(out)
            if not np.isfinite(list(metrics.values())).all():
                raise ValueError("invalid trajectory")
            yield {**case, "kernel": kernel, **metrics}


def run(root, name, scans, folder):
    data = graph(name)
    _, edges = factors(data, 0)
    with np.load(scans / f"{name}.npz") as cache:
        records = list(measures(AdjacentScans(data, cache), edges))
    scorer = Scorer(root, data)
    # Attach reference labels only after all independent decisions have been made.
    measured = (
        edge
        for idx, _, _, _, trial in trials(edges)
        for k, edge in enumerate(trial)
        if edge.loop and (idx < 0 or k == idx)
    )
    for row, e in zip(records, measured, strict=True):
        row.update(scorer.measurement(e.start, e.end, e.transform))
    write(folder / f"{name}-checks.csv", records)
    print(name, len(records), "measurements", flush=True)
    outputs = list(study(data, scorer, records))
    write(folder / f"{name}-solves.csv", outputs)
    print(name, len(outputs), "solves", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path, help="KITTI root containing dataset/")
    parser.add_argument("output", type=Path)
    parser.add_argument("--scans", type=Path, default=ARCHIVE)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    for sequence in KITTI_TEST:
        run(args.root, sequence, args.scans, args.output)
