"""Replay a frozen height check against the pair and directional policies."""

import argparse
import json
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_emission import solve_releases
from slam.bounded import STEP_M, STEP_RAD, bounded, pairs
from slam.cross_data import ALL_FLIGHTS, HOLDOUT, VALIDATION
from slam.cross_study import position_errors
from slam.height_check import Vote
from slam.height_front import ARCHIVE, EXAMPLES, profile
from slam.observability import vertical_support
from slam.observability_study import CASES, measurements
from slam.robust_report import rows, write

POLICIES = ("pair", "pair_full", "full", "current", "verified")


def read_votes(path, loops, *, dispersion=False):
    records = iter(rows(path))
    result = {}
    for case in CASES:
        result[case] = []
        for loop in loops:
            r = next(records, None)
            if not r or (r["case"], int(r["i"]), int(r["j"])) != (case, loop["start"], loop["end"]):
                raise ValueError("missing or misaligned height vote")
            v = Vote(
                float(r["height"]) if r["height"] else None,
                int(r["pairs"]),
                int(r["support"]),
                int(r["runner"]),
                float(r["mad"]) if dispersion else 0.0,
                float(r["jackknife"]) if dispersion else 0.0,
                int(r["sectors"]) if dispersion else 0,
            )
            if (
                not (0 <= v.runner <= v.support <= v.pairs)
                or (v.height is None) != (v.pairs == 0)
                or (v.height is not None and not np.isfinite(v.height))
            ):
                raise ValueError("invalid vote")
            result[case].append(v)
    if next(records, None) is not None:
        raise ValueError("trailing votes")
    return result


def selections(events, weights, verified):
    horizontal = np.asarray(list(pairs(events)), dtype=int)
    original = np.asarray(list(vertical_support(events, weights)), dtype=int)
    checked = np.asarray(list(vertical_support(events, weights, verified)), dtype=int)
    pair = horizontal >= 0
    masks = {
        "pair": pair,
        "pair_full": pair,
        "full": pair | (original >= 0),
        "current": pair | ((original >= 0) & verified),
        "verified": pair | (checked >= 0),
    }
    return masks, horizontal, original, checked


def replay(name, case, track, data, loops, weights, votes, pool):
    t = data["stamps"]
    poses = profile(data, case)
    events = list(stream(t, poses, loops))
    accepted = np.array([v.accepts(r["transform"][2]) for v, r in zip(votes, loops, strict=True)], dtype=bool)
    masks, xy, z, checked = selections(events, weights, accepted)
    log = []
    for k, (loop, v) in enumerate(zip(loops, votes, strict=True)):
        j = loop["end"]
        log.append(
            {
                "name": name,
                "case": case,
                "i": loop["start"],
                "j": j,
                "release": j + DELAY,
                "icp_m": loop["transform"][2],
                "height_m": v.height,
                "support": v.support,
                "runner": v.runner,
                "reliable": int(v.reliable),
                "accepted": int(accepted[k]),
                "xy_peer": xy[k],
                "z_peer": z[k],
                "checked_peer": checked[k],
                "inserted": int(masks["verified"][k]),
            }
        )
    scores, trace, cache = [], [], {}
    for policy, mask in masks.items():
        key = (policy == "pair", mask.tobytes())
        if key not in cache:
            updates = solve_releases(
                data, poses, loops, mask, pool, loop_weights=None if policy == "pair" else weights
            )
            output, steps = bounded(poses, updates)
            errors = position_errors(name, output, data, track)
            cache[key] = updates, steps, errors
        updates, steps, errors = cache[key]
        meta = {"name": name, "case": case, "policy": policy}
        scores.append(
            dict(
                **meta,
                inserted=len(updates),
                extra=int(np.sum(mask & ~masks["pair"])),
                first_s=t[min(updates)] - t[0] if updates else "",
                scored=len(errors),
                rmse_m=np.sqrt(np.mean(errors**2)),
                p95_m=np.percentile(errors, 95),
                max_step_m=steps[:, 0].max(),
                max_step_deg=steps[:, 1].max(),
            )
        )
        if case in ("recorded", "vertical", "down", "unit") and policy in ("pair", "full", "verified"):
            residuals = iter(errors)
            for k, stamp in enumerate(t):
                trace.append(
                    dict(
                        **meta,
                        k=k,
                        t_s=stamp - t[0],
                        inserted=int(k in updates),
                        error_m=next(residuals) if track["valid"][k] else "",
                    )
                )
    return scores, log, trace


def verdict(scores, events, names=ALL_FLIGHTS):
    flights = {}
    for name in names:
        subset = [r for r in scores if r["name"] == name]
        table = {(r["case"], r["policy"]): r for r in subset}
        if len(table) != len(subset) or set(table) != {(c, p) for c in CASES for p in POLICIES}:
            raise ValueError("incomplete evaluation")

        def delta(case, table=table):
            return float(table[case, "verified"]["rmse_m"]) - float(table[case, "pair"]["rmse_m"])

        extra = int(table["vertical", "verified"]["extra"])
        checks = {
            "recorded_within_1cm": delta("recorded") <= 0.01,
            "unit_within_1cm": delta("unit") <= 0.01,
            "added_vertical": extra > 0,
            "improved_vertical": delta("vertical") < 0,
            "step_limits": all(
                float(r["max_step_m"]) <= STEP_M + 1e-9
                and float(r["max_step_deg"]) <= np.degrees(STEP_RAD) + 1e-9
                for r in subset
                if r["policy"] == "verified"
            ),
        }
        if name == HOLDOUT:
            failures = [
                r
                for r in events
                if r["name"] == name
                and r["case"] == "recorded"
                and (int(r["i"]), int(r["j"])) in EXAMPLES[1:]
            ]
            if len({int(r["j"]) for r in failures}) != 2 or len(failures) != 2:
                raise ValueError("missing regression cases")
            checks["removed_both"] = all(not int(r["inserted"]) for r in failures)
        flights[name] = {
            "checks": checks,
            "passed": all(checks.values()),
            "vertical_inconclusive": extra == 0,
        }
    return {
        "flights": flights,
        "passed": set(names) == set(ALL_FLIGHTS) and all(f["passed"] for f in flights.values()),
    }


def study(folder, output, workers, names=ALL_FLIGHTS):
    output.mkdir(exist_ok=False, parents=True)
    scores, events, trace = [], [], []
    with ThreadPoolExecutor(workers) as pool:
        for name in names:
            track, data, w = (
                measurements(name, folder / "geometry", folder) if name == VALIDATION else measurements(name)
            )
            released = np.asarray([r["end"] + DELAY < len(data["stamps"]) for r in data["loops"]], dtype=bool)
            loops = [r for r, ok in zip(data["loops"], released, strict=True) if ok]
            votes = read_votes(folder / f"{name}-votes.csv", loops)
            for case in CASES:
                stats, log, frames = replay(name, case, track, data, loops, w[released], votes[case], pool)
                scores.extend(stats)
                events.extend(log)
                trace.extend(frames)
                print(name, case, *(f"{r['rmse_m'] * 100:.2f}/{r['extra']}" for r in stats), flush=True)
    write(output / "scores.csv", scores)
    write(output / "events.csv", events)
    write(output / "trace.csv", trace)
    (output / "decision.json").write_text(json.dumps(verdict(scores, events, names), indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    study(args.front, args.output, args.workers)
