"""Replay the frozen two-proposal gate and isolate its output limiter."""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_emission import emit, solve_releases
from slam.activation_study import CASES, inputs, perturb
from slam.bounded import STEP_M, STEP_RAD, bounded, pairs
from slam.cross_data import ADAPTIVE_TEST, HOLDOUT, VALIDATION, VIRAL, graph
from slam.cross_front import AXES
from slam.cross_study import position_errors
from slam.robust_report import rows, write

ARCHIVE = Path("results/slam/bounded")
PROFILES = (*CASES, "vertical")


def load(name, front):
    if name not in (HOLDOUT, VALIDATION, ADAPTIVE_TEST):
        return inputs(name, "search")
    with np.load(front / f"{name}.npz") as f:
        track = dict(f)
    data = graph(track)
    data["loops"] = [
        {"start": int(r["i"]), "end": int(r["j"]), "transform": [float(r[k]) for k in AXES]}
        for r in rows(front / f"{name}.csv")
        if int(r["motion"])
    ]
    return track, data


def chain(data, case):
    if case != "vertical":
        return perturb(data, case)
    t = data["stamps"]
    poses = data["odom"].copy()
    poses[:, 2] += 0.5 * (t - t[0]) / (t[-1] - t[0])
    return poses


def replay(name, case, track, data, pool):
    t = data["stamps"]
    poses = chain(data, case)
    loops = [r for r in data["loops"] if r["end"] + DELAY < len(t)]
    events = list(stream(t, poses, loops))
    support = np.array(list(pairs(events)), dtype=int)
    masks = {
        "never": np.zeros(len(events), bool),
        "always": np.ones(len(events), bool),
        "consensus": np.array([e.accepted for e in events], bool),
        "pair": support >= 0,
    }
    scores, trace = [], []
    by_release = {e.proposal.j + DELAY: k for k, e in enumerate(events)}
    for gate, mask in masks.items():
        revisions = solve_releases(data, poses, loops, mask, pool)
        for mode, fn in (("immediate", emit), ("bounded", bounded)):
            if gate == "never" and mode == "bounded":
                continue
            output, steps = fn(poses, revisions)
            err = position_errors(name, output, data, track)
            meta = {"name": name, "case": case, "gate": gate, "mode": mode}
            scores.append(
                {
                    **meta,
                    "available": len(loops),
                    "inserted": len(revisions),
                    "first_s": t[min(revisions)] - t[0] if revisions else "",
                    "scored": len(err),
                    "scored_after_first": int(track["valid"][min(revisions, default=len(t)) :].sum()),
                    "rmse_m": np.sqrt(np.mean(err**2)),
                    "p95_m": np.percentile(err, 95),
                    "max_step_m": steps[:, 0].max(),
                    "max_step_deg": steps[:, 1].max(),
                    "total_step_m": steps[:, 0].sum(),
                }
            )
            if case not in ("recorded", "unit"):
                continue
            errors = iter(err)
            for k, stamp in enumerate(t):
                idx = by_release.get(k)
                trace.append(
                    {
                        **meta,
                        "k": k,
                        "t_s": stamp - t[0],
                        "anchor": events[idx].proposal.i if idx is not None else "",
                        "query": k - DELAY if idx is not None else "",
                        "support": support[idx] if gate == "pair" and k in revisions else "",
                        "inserted": int(k in revisions),
                        "step_m": steps[k, 0],
                        "step_deg": steps[k, 1],
                        "error_m": next(errors) if track["valid"][k] else "",
                        **dict(zip(AXES, output[k])),
                    }
                )
    return scores, trace


def verdict(scores):
    def get(case, gate, mode="immediate"):
        [row] = [
            r for r in scores if (r["name"], r["case"], r["gate"], r["mode"]) == (HOLDOUT, case, gate, mode)
        ]
        return row

    def first(row):
        return float(row["first_s"]) if row["first_s"] != "" else np.inf

    recorded, unit = [get(c, "pair", "bounded") for c in ("recorded", "unit")]
    old = get("unit", "consensus")
    checks = {
        "recorded_within_1cm": float(recorded["rmse_m"]) <= float(get("recorded", "never")["rmse_m"]) + 0.01,
        "unit_earlier": first(unit) < first(old),
        "unit_beats_consensus": float(unit["rmse_m"]) < float(old["rmse_m"]),
        "unit_beats_odometry": float(unit["rmse_m"]) < float(get("unit", "never")["rmse_m"]),
        "within_limits": all(
            float(r["max_step_m"]) <= STEP_M + 1e-9
            and float(r["max_step_deg"]) <= np.degrees(STEP_RAD) + 1e-9
            for r in (recorded, unit)
        ),
    }
    return {
        "flight": HOLDOUT,
        "passed": all(checks.values()),
        "checks": checks,
        "secondary_unit_beats_always": float(unit["rmse_m"]) < float(get("unit", "always")["rmse_m"]),
    }


def study(output, front, workers, flights=VIRAL):
    output.mkdir(parents=True, exist_ok=False)
    scores, trace = [], []
    with ThreadPoolExecutor(workers) as pool:
        for name in flights:
            track, data = load(name, front)
            for case in PROFILES:
                stats, samples = replay(name, case, track, data, pool)
                scores.extend(stats)
                trace.extend(samples)
                print(name, case, *(round(r["rmse_m"] * 100, 2) for r in stats), flush=True)
    write(output / "scores.csv", scores)
    write(output / "trace.csv", trace)
    if HOLDOUT in flights:
        decision = verdict(scores)
        (output / "decision.json").write_text(json.dumps(decision, indent=2, allow_nan=False) + "\n")
        print(decision, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    study(args.output, args.front, args.workers)
