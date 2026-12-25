"""Separate vertical admission from directional graph weighting on emitted poses."""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_emission import solve_releases
from slam.bounded import STEP_M, STEP_RAD, bounded, pairs
from slam.bounded_study import ARCHIVE as BOUNDED
from slam.bounded_study import PROFILES, chain, load
from slam.cross_data import VIRAL
from slam.cross_study import position_errors
from slam.observability import spectrum, vertical_support
from slam.observability_front import ARCHIVE, AXES
from slam.robust_report import write

CASES = (*PROFILES, "down")
POLICIES = ("pair", "pair_full", "extended", "scalar", "diagonal", "full")


def measurements(name, folder=ARCHIVE, front=BOUNDED):
    track, data = load(name, front)
    with np.load(folder / f"{name}.npz") as source:
        ids = np.asarray([[r["start"], r["end"]] for r in data["loops"]], dtype=int).reshape(-1, 2)
        h = source["h"]
        if not np.array_equal(ids, source["ids"]) or h.shape != (len(ids), 4, 4):
            raise ValueError("curvatures do not match graph edges")
    return track, data, np.asarray([spectrum(m)[2] for m in h]).reshape(-1, 4, 4)


def runs(horizontal, vertical, weights):
    pair = horizontal >= 0
    extended = pair | (vertical >= 0)
    identity = np.eye(4)
    scalar = np.trace(weights, axis1=1, axis2=2)[:, None, None] / 4
    return {
        "pair": (pair, None),
        "pair_full": (pair, weights),
        "extended": (extended, None),
        "scalar": (extended, scalar * identity),
        "diagonal": (extended, weights * identity),
        "full": (extended, weights),
    }


def replay(name, case, track, data, weights, pool):
    t = data["stamps"]
    if case == "down":
        poses = 2 * data["odom"] - chain(data, "vertical")
    else:
        poses = chain(data, case)
    released = np.array([r["end"] + DELAY < len(t) for r in data["loops"]], dtype=bool)
    loops = [r for r, keep in zip(data["loops"], released, strict=True) if keep]
    weights = weights[released]
    events = list(stream(t, poses, loops))
    xy = np.array(list(pairs(events)), dtype=int)
    z = np.array(list(vertical_support(events, weights)), dtype=int)
    stats, log, trace = [], [], []
    base = {"name": name, "case": case}
    for row, a, b, w in zip(events, xy, z, weights, strict=True):
        p = row.proposal
        log.append(
            {
                **base,
                "i": p.i,
                "j": p.j,
                "release_s": p.release_s - t[0],
                "age_s": p.query_s - p.anchor_s,
                "xy_m": np.linalg.norm(p.correction[:2]),
                "z_m": p.correction[2],
                "yaw_deg": np.degrees(p.correction[3]),
                "gain_z": w[2, 2],
                "pair_support": a if a >= 0 else "",
                "z_support": b if b >= 0 else "",
            }
        )
    for policy, (mask, w) in runs(xy, z, weights).items():
        updates = solve_releases(data, poses, loops, mask, pool, loop_weights=w)
        output, steps = bounded(poses, updates)
        errors = position_errors(name, output, data, track)
        meta = {**base, "policy": policy}
        stats.append(
            {
                **meta,
                "inserted": len(updates),
                "extra": int(np.sum(mask & (xy < 0))),
                "first_s": t[min(updates)] - t[0] if updates else "",
                "scored": len(errors),
                "rmse_m": np.sqrt(np.mean(errors**2)),
                "p95_m": np.percentile(errors, 95),
                "max_step_m": steps[:, 0].max(),
                "max_step_deg": steps[:, 1].max(),
            }
        )
        if case in ("vertical", "down", "recorded", "unit") and policy in ("pair", "extended", "full"):
            residuals = iter(errors)
            for k, stamp in enumerate(t):
                trace.append(
                    {
                        **meta,
                        "k": k,
                        "t_s": stamp - t[0],
                        "inserted": int(k in updates),
                        "step_m": steps[k, 0],
                        "step_deg": steps[k, 1],
                        "error_m": next(residuals) if track["valid"][k] else "",
                        **dict(zip(AXES, output[k])),
                    }
                )
    return stats, log, trace


def verdict(scores, names=VIRAL):
    flights = {}
    for name in names:
        subset = [r for r in scores if r["name"] == name]
        table = {(r["case"], r["policy"]): r for r in subset}
        if len(table) != len(subset) or set(table) != {(c, p) for c in CASES for p in POLICIES}:
            raise ValueError("incomplete or duplicate comparison")

        def error(case, policy, table=table):
            return float(table[case, policy]["rmse_m"])

        full = error("vertical", "full")
        checks = {
            "new_vertical_loop": int(table["vertical", "full"]["extra"]) > 0,
            "improved_vertical": full < error("vertical", "pair"),
            "recorded_within_1cm": error("recorded", "full") <= error("recorded", "pair") + 0.01,
            "unit_within_1cm": error("unit", "full") <= error("unit", "pair") + 0.01,
            "step_limits": all(
                float(r["max_step_m"]) <= STEP_M + 1e-9
                and float(r["max_step_deg"]) <= np.degrees(STEP_RAD) + 1e-9
                for r in subset
                if r["policy"] == "full"
            ),
        }
        flights[name] = {
            "checks": checks,
            "passed": all(checks.values()),
            "directional_gain": full < min(error("vertical", "extended"), error("vertical", "scalar")),
        }
    return {
        "passed": all(f["passed"] for f in flights.values()),
        "directional_gain": all(f["directional_gain"] for f in flights.values()),
        "flights": flights,
    }


def study(folder, output, workers, names=VIRAL):
    output.mkdir(parents=True, exist_ok=False)
    scores, events, trace = [], [], []
    with ThreadPoolExecutor(workers) as pool:
        for name in names:
            track, data, weights = measurements(name, folder)
            for case in CASES:
                stats, log, frames = replay(name, case, track, data, weights, pool)
                scores.extend(stats)
                events.extend(log)
                trace.extend(frames)
                print(name, case, *(round(s["rmse_m"] * 100, 3) for s in stats), flush=True)
    write(output / "scores.csv", scores)
    write(output / "events.csv", events)
    write(output / "trace.csv", trace)
    decision = verdict(scores, names)
    (output / "decision.json").write_text(json.dumps(decision, indent=2, allow_nan=False) + "\n")
    print(decision, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    study(args.front, args.output, args.workers)
