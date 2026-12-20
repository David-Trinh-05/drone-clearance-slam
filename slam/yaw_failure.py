"""Explain the worst KITTI 07 motion-model fault with an independent cost calculation."""

import argparse
import json
from pathlib import Path

import numpy as np

from slam.graph import relative, wrap
from slam.loop_stress import cases
from slam.native_graph import solve
from slam.robust_report import write
from slam.transfer_loops import factors
from slam.yaw_model import ARCHIVE, rates, reweight, sigmas
from slam.yaw_study import model


def components(raw, poses, edges, s):
    """Recompute 0.5 times the sum of squared whitened residuals for a one-loop graph."""
    if sum(e.loop for e in edges) != 1:
        raise ValueError("expected exactly one loop")
    anchor = np.sum(((poses[0] - raw[0]) / 1e-6) ** 2) / 2
    trans, yaw = 0.0, 0.0
    for edge in edges:
        delta = relative(poses[edge.start], poses[edge.end]) - edge.transform
        delta[3] = wrap(delta[3])
        cost = 0.5 * (delta / edge.sigma) ** 2
        if edge.loop:
            loop = s**2 * np.sum(cost)
        else:
            trans += cost[:3].sum()
            yaw += cost[3]
    prior = 0.5 * ((1 - s) / 0.25) ** 2
    return {
        "anchor": anchor,
        "chain_xyz": trans,
        "chain_yaw": yaw,
        "loop": loop,
        "prior": prior,
        "total": anchor + trans + yaw + loop + prior,
    }


def audit(data):
    raw, base = factors(data, 0)
    edges = reweight(base, sigmas(model(), "motion", rates(raw, data["stamps"])))
    if [(e.start, e.end) for e in edges if e.loop] != [(2, 107)]:
        raise ValueError("this audit needs the published 07 graph")
    for index, size, angle, trial in cases(edges):
        if size not in (0.0, 2.0):
            continue
        poses, _, switches = solve(raw, trial, method="batch-qr", kernel="switch", return_switches=True)
        if index < 0:
            clean = poses
        displacement = np.linalg.norm(poses[:, :3] - clean[:, :3], axis=1)
        s = switches[0]
        yield {
            "bias_m": size,
            "angle_deg": angle,
            "weight": s * s,
            "peak_shift_m": np.max(displacement),
            "peak_node": int(np.argmax(displacement)),
            **components(raw, poses, trial, s),
        }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, nargs="?", default=ARCHIVE)
    args = parser.parse_args()
    graph = json.loads((args.folder / "kitti07.json").read_text())
    write(args.folder / "failure.csv", audit(graph))
