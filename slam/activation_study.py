"""Compare causal loop admission on archived proposals with batch graph scoring."""

import argparse
import json
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.cross_data import ARCHIVE as CROSS
from slam.cross_data import FLIGHTS, graph
from slam.cross_front import AXES
from slam.cross_study import position_errors
from slam.density_study import load, trial
from slam.robust_report import rows, write
from slam.transfer_loops import factors
from slam.yaw_model import rates, reweight, sigmas
from slam.yaw_study import model

ARCHIVE = Path("results/slam/activation")
UNIT = np.array([0.5, 0.25, 0.05, 0.02])
CASES = ("recorded", "unit", "half", "double", "reverse", "lateral", "late")
POLICIES = ("never", "always", "single", "consensus")


def inputs(name, source):
    if name in FLIGHTS:
        return load(name, source)[:2]
    if (name, source) != ("kitti00", "search"):
        raise ValueError("unknown input")
    with np.load(CROSS / f"{name}.npz") as f:
        track = dict(f)
    data = graph(track)
    data["loops"] = [
        {"start": int(r["i"]), "end": int(r["j"]), "transform": [float(r[k]) for k in AXES]}
        for r in rows(CROSS / f"{name}.csv")
        if int(r["motion"])
    ]
    return track, data


def perturb(data, case):
    if case not in CASES:
        raise ValueError("unknown perturbation")
    times = data["stamps"]
    u = (times - times[0]) / (times[-1] - times[0])
    if case == "late":
        u = np.maximum(0, 2 * u - 1)
    vector = UNIT.copy()
    if case == "lateral":
        vector[:2] = [-UNIT[1], UNIT[0]]
    gain = {"recorded": 0, "half": 0.5, "double": 2, "reverse": -1}.get(case, 1)
    return data["odom"] + u[:, None] * gain * vector


def event_log(meta, events, base):
    for d in events:
        p = d.proposal
        yield {
            **meta,
            "i": p.i,
            "j": p.j,
            "release": p.j + DELAY,
            "query_s": p.query_s - base,
            "release_s": p.release_s - base,
            "dx": p.correction[0],
            "dy": p.correction[1],
            "dz": p.correction[2],
            "yaw_deg": np.degrees(p.correction[3]),
            "norm_m": p.distance,
            "single": int(p.reason == "eligible"),
            "consensus": int(d.accepted),
            "reason": d.reason,
            "support_a": d.support[0] if d.support else "",
            "support_b": d.support[1] if d.support else "",
        }


def selections(events):
    return {
        "never": np.zeros(len(events), bool),
        "always": np.ones(len(events), bool),
        "single": np.array([e.proposal.reason == "eligible" for e in events], bool),
        "consensus": np.array([e.accepted for e in events], bool),
    }


def solve_prefix(track, data, poses, n, controls):
    stamps = data["stamps"][:n]
    loops = [r for r in data["loops"] if r["end"] + DELAY < n]
    events = list(stream(stamps, poses[:n], loops))
    masks = selections(events)
    if controls:
        size = int(masks["consensus"].sum())
        for seed in range(32):
            mask = np.zeros(len(loops), bool)
            mask[np.random.default_rng(seed).choice(len(loops), size, replace=False)] = True
            masks[f"random{seed}"] = mask
    prefix = {"stamps": stamps, "odom": poses[:n], "tilt": data["tilt"][:n], "loops": loops}
    raw, edges = factors(prefix, 0)
    speed = rates(data["odom"][:n], stamps)
    edges = reweight(edges, sigmas(model(), "motion", speed))
    # All loop choices are final before applying the scoring mask.
    valid = track["valid"][:n]
    reference = {"valid": valid, "xyz": track["xyz"][: valid.sum()]}
    return events, masks, raw, edges, prefix, reference


def evaluate(meta, track, data, poses, percent, controls):
    n = (len(poses) * percent + 99) // 100
    events, masks, raw, edges, prefix, reference = solve_prefix(track, data, poses, n, controls)
    out = []
    for policy, mask in masks.items():
        fitted, switches = trial(raw, edges, mask.astype(float))
        err = position_errors(meta["name"], fitted, prefix, reference)
        active = np.flatnonzero(mask)
        random = policy.startswith("random")
        out.append(
            {
                **meta,
                "percent": percent,
                "frames": n,
                "scored": len(err),
                "policy": "random" if random else policy,
                "seed": int(policy[6:]) if random else "",
                "available": len(mask),
                "inserted": len(active),
                "switch_sum": switches @ switches,
                "first_s": events[active[0]].proposal.release_s - data["stamps"][0]
                if len(active) and not random
                else "",
                "rmse_m": float(np.sqrt(np.mean(err**2))),
                "p95_m": np.percentile(err, 95),
            }
        )
    return events, out


def summarize(meta, records):
    vals = {k: next(float(r["rmse_m"]) for r in records if r["policy"] == k) for k in POLICIES}
    random = [float(r["rmse_m"]) for r in records if r["policy"] == "random"]
    never, always, adaptive = vals["never"], vals["always"], vals["consensus"]
    consensus = next(r for r in records if r["policy"] == "consensus")
    return {
        **meta,
        **vals,
        "available": consensus["available"],
        "inserted": consensus["inserted"],
        "first_s": consensus["first_s"],
        "excess_m": adaptive - min(never, always),
        "recovery": (never - adaptive) / (never - always) if never > always else "",
        "random_median_m": float(np.median(random)) if random else "",
        "random_better": sum(x < adaptive for x in random) if random else "",
    }


def verdict(summary):
    flights = {}
    for name in FLIGHTS:
        original, unit = [
            next(r for r in summary if (r["name"], r["source"], r["case"]) == (name, "search", c))
            for c in CASES[:2]
        ]
        flights[name] = {
            "no_regression": original["consensus"] <= original["never"],
            "unit_gain": bool(unit["inserted"] and unit["recovery"] != "" and unit["recovery"] >= 0.5),
        }
    return {"passed": all(all(d.values()) for d in flights.values()), "flights": flights}


def study(output):
    output.mkdir(exist_ok=True, parents=True)
    scores, history, summary = [], [], []
    for name in (*FLIGHTS, "kitti00"):
        for source in ("search", "fixed") if name in FLIGHTS else ("search",):
            track, data = inputs(name, source)
            for case in CASES if name in FLIGHTS else ("recorded",):
                meta = {"name": name, "source": source, "case": case}
                poses = perturb(data, case)
                primary = name in FLIGHTS and source == "search" and case in CASES[:2]
                events, result = evaluate(meta, track, data, poses, 100, primary)
                if len(events) != len(data["loops"]):
                    raise ValueError("missing verification horizon")
                scores.extend(result)
                summary.append(summarize(meta, result))
                history.extend(event_log(meta, events, data["stamps"][0]))
                if primary:
                    print(summary[-1], flush=True)
                    for percent in (25, 50, 75):
                        earlier, partial = evaluate(meta, track, data, poses, percent, False)
                        if earlier != events[: len(earlier)]:
                            raise ValueError("noncausal decisions")
                        scores.extend(partial)
    write(output / "scores.csv", scores)
    write(output / "events.csv", history)
    write(output / "comparison.csv", summary)
    decision = verdict(summary)
    (output / "decision.json").write_text(json.dumps(decision, indent=2, allow_nan=False) + "\n")
    print(decision, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    study(parser.parse_args().output)
