"""Post-hoc replay of positions emitted before any later loop can revise them."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_study import POLICIES, inputs, perturb, selections
from slam.cross_data import FLIGHTS
from slam.cross_study import position_errors
from slam.graph import compose, relative, wrap
from slam.native_graph import solve
from slam.robust_report import write
from slam.transfer_loops import factors
from slam.yaw_model import rates, reweight, sigmas
from slam.yaw_study import model


def updates(data, poses, policy, pool):
    """Solve only on releases. Each job receives the chain up to its release, never later edges."""
    stamps = data["stamps"]
    loops = [r for r in data["loops"] if r["end"] + DELAY < len(stamps)]
    events = list(stream(stamps, poses, loops))
    mask = selections(events)[policy]
    return solve_releases(data, poses, loops, mask, pool)


def solve_releases(data, poses, loops, mask, pool, loop_weights=None):
    """Run a prefix solve at each selected release for an arbitrary admission mask."""
    stamps = data["stamps"]
    if len(loops) != len(mask):
        raise ValueError("one decision required per loop")
    raw, edges = factors({"stamps": stamps, "odom": poses, "loops": loops}, 0)
    edges = reweight(edges, sigmas(model(), "motion", rates(data["odom"], stamps)))
    links = edges[len(raw) - 1 :]

    selected = np.flatnonzero(mask)
    active = [links[k] for k in selected]
    if loop_weights is not None and np.shape(loop_weights) != (len(loops), 4, 4):
        raise ValueError("one weight per candidate required")
    weights = None if loop_weights is None else np.asarray(loop_weights)[selected]

    def solve_at(index):
        k = selected[index]
        last = loops[k]["end"] + DELAY
        fitted, _ = solve(
            raw[: last + 1],
            edges[:last] + active[: index + 1],
            kernel="switch",
            method="batch-qr",
            loop_weights=None if weights is None else weights[: index + 1],
        )
        return last, fitted[-1]

    return dict(pool.map(solve_at, range(len(selected))))


def emit(poses, revisions):
    """Propagate new odometry increments, keeping old outputs immutable."""
    output = poses.copy()
    jumps = np.zeros((len(poses), 2))
    changed = False
    for k in range(1, len(poses)):
        if changed:
            output[k] = compose(output[k - 1], relative(poses[k - 1], poses[k]))
        if k in revisions:
            delta = revisions[k] - output[k]
            jumps[k] = np.linalg.norm(delta[:3]), abs(np.degrees(wrap(delta[3])))
            output[k] = revisions[k]
            changed = True
    return output, jumps


def replay(name, case, policy, track, data, pool):
    poses = perturb(data, case)
    revisions = updates(data, poses, policy, pool)
    output, jumps = emit(poses, revisions)
    errors = position_errors(name, output, data, track)
    meta = {"name": name, "case": case, "policy": policy}
    summary = {
        **meta,
        "solves": len(revisions),
        "scored": len(errors),
        "scored_after_first": int(track["valid"][min(revisions, default=len(poses)) :].sum()),
        "rmse_m": np.sqrt(np.mean(errors**2)),
        "max_step_m": jumps[:, 0].max(),
        "max_step_deg": jumps[:, 1].max(),
    }
    trace = []
    it = iter(errors)
    for k, t in enumerate(data["stamps"]):
        trace.append(
            {
                **meta,
                "k": k,
                "t_s": t - data["stamps"][0],
                "inserted": int(k in revisions),
                "step_m": jumps[k, 0],
                "step_deg": jumps[k, 1],
                "error_m": next(it) if track["valid"][k] else "",
            }
        )
    return summary, trace


def study(output, workers):
    output.mkdir(parents=True, exist_ok=True)
    scores, log = [], []
    with ThreadPoolExecutor(workers) as pool:
        for name in FLIGHTS:
            track, data = inputs(name, "search")
            for case in ("recorded", "unit"):
                for policy in POLICIES:
                    stats, trace = replay(name, case, policy, track, data, pool)
                    scores.append(stats)
                    log.extend(trace)
                    print(stats, flush=True)
    write(output / "emitted.csv", scores)
    write(output / "trace.csv", log)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    study(args.output, args.workers)
