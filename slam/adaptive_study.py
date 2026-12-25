"""Replay the adaptive gate, measurement and weight ablations on frozen proposals."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from slam.activation import DELAY, stream
from slam.activation_emission import solve_releases
from slam.adaptive import adjusted, assess
from slam.adaptive_front import ARCHIVE
from slam.bounded import bounded
from slam.cross_data import ADAPTIVE_TEST, EVALUATION, VALIDATION
from slam.cross_study import position_errors
from slam.height_front import ARCHIVE as HEIGHT
from slam.height_front import profile
from slam.height_study import read_votes, selections
from slam.observability_study import CASES, measurements
from slam.robust_report import write

MODES = {"gate": (False, False), "blend": (True, False), "weight": (False, True), "adaptive": (True, True)}
POLICIES = ("pair", "full", "verified", "current", *MODES)


def inputs(name, folder):
    source = {VALIDATION: HEIGHT, ADAPTIVE_TEST: folder}.get(name)
    track, data, w = measurements(name, source / "geometry", source) if source else measurements(name)
    ready = np.array([r["end"] + DELAY < len(data["stamps"]) for r in data["loops"]], bool)
    loops = [r for r, ok in zip(data["loops"], ready, strict=True) if ok]
    votes = read_votes(folder / f"{name}-votes.csv", loops, dispersion=True)
    return track, data, loops, w[ready], votes


def decisions(poses, t, loops, w, votes):
    events = list(stream(t, poses, loops))
    z = [r["transform"][2] for r in loops]
    fixed = np.array([v.accepts(value) for v, value in zip(votes, z, strict=True)], bool)
    masks, xy, old, checked = selections(events, w, fixed)
    checks = [assess(v, value, weight[2, 2]) for v, value, weight in zip(votes, z, w, strict=True)]
    extra = (xy < 0) & (old >= 0) & np.asarray([x.accepted for x in checks], bool)
    masks.update(dict.fromkeys(MODES, masks["pair"] | extra))
    return masks, extra, checks, xy, old, checked


def replay(name, case, track, data, loops, w, votes, pool):
    poses = profile(data, case)
    t = data["stamps"]
    masks, extra, checks, xy, old, checked = decisions(poses, t, loops, w, votes)
    meta = {"name": name, "case": case}
    log = []
    release = np.asarray([r["end"] + DELAY for r in loops], dtype=int)
    for k, (r, v, c) in enumerate(zip(loops, votes, checks, strict=True)):
        z = r["transform"][2]
        log.append(
            {
                **meta,
                "i": r["start"],
                "j": r["end"],
                "release_s": t[release[k]] - t[0],
                "xy_peer": xy[k],
                "old_peer": old[k],
                "verified_peer": checked[k],
                "icp_m": z,
                "vote_m": v.height,
                "sigma_m": c.scale if v.reliable else "",
                "limit_m": c.threshold if v.reliable else "",
                "gap_m": abs(z - v.height) if v.height is not None else "",
                "accepted": int(c.accepted),
                "extra": int(extra[k]),
                "inserted": int(masks["adaptive"][k]),
                "share": c.share if extra[k] else "",
                "used_z_m": c.mean if extra[k] else z if xy[k] >= 0 else "",
                "gain": c.gain if extra[k] else 1 if xy[k] >= 0 else "",
            }
        )
    scores, trace, cache = [], [], {}
    for policy in POLICIES:
        selected = masks[policy]
        blend, scale = MODES.get(policy, (False, False))
        use_blend = blend and extra.any()
        use_scale = scale and any(used and c.gain < 1 for used, c in zip(extra, checks, strict=True))
        # Reuse the solve only for identical transform, information and edge choices.
        key = (policy == "pair", selected.tobytes(), use_blend, use_scale)
        if key not in cache:
            edges, weights = loops, None if policy == "pair" else w
            if use_blend or use_scale:
                edges, weights = adjusted(loops, w, checks, extra, blend=use_blend, scale=use_scale)
            updates = solve_releases(data, poses, edges, selected, pool, loop_weights=weights)
            output, steps = bounded(poses, updates)
            errors = position_errors(name, output, data, track)
            cache[key] = updates, steps, errors
        updates, steps, errors = cache[key]
        first = release[selected & ~masks["pair"]]
        info = {**meta, "policy": policy}
        scores.append(
            {
                **info,
                "inserted": len(updates),
                "extra": len(first),
                "first_s": t[min(updates)] - t[0] if updates else "",
                "first_z_s": t[first[0]] - t[0] if len(first) else "",
                "duration_s": t[-1] - t[0],
                "scored": len(errors),
                "rmse_m": np.sqrt(np.mean(errors**2)),
                "p95_m": np.percentile(errors, 95),
                "max_step_m": steps[:, 0].max(),
                "max_step_deg": steps[:, 1].max(),
            }
        )
        if policy in ("pair", "verified", "adaptive") and case in ("recorded", "vertical", "down", "unit"):
            e = iter(errors)
            for k, stamp in enumerate(t):
                trace.append(
                    {
                        **info,
                        "k": k,
                        "t_s": stamp - t[0],
                        "inserted": int(k in updates),
                        "error_m": next(e) if track["valid"][k] else "",
                        "step_m": steps[k, 0],
                        "step_deg": steps[k, 1],
                    }
                )
    return scores, log, trace


def study(folder, output, workers, names=EVALUATION):
    output.mkdir(parents=True, exist_ok=False)
    scores, events, trace = [], [], []
    with ThreadPoolExecutor(workers) as pool:
        for name in names:
            track, data, loops, w, votes = inputs(name, folder)
            for case in CASES:
                stats, log, frames = replay(name, case, track, data, loops, w, votes[case], pool)
                scores.extend(stats)
                events.extend(log)
                trace.extend(frames)
                print(name, case, *(f"{r['rmse_m'] * 100:.3f}/{r['extra']}" for r in stats), flush=True)
    write(output / "scores.csv", scores)
    write(output / "events.csv", events)
    write(output / "trace.csv", trace)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--front", type=Path, default=ARCHIVE)
    parser.add_argument("--workers", type=int, default=4)
    parser.add_argument("--names", nargs="+", choices=EVALUATION, default=EVALUATION)
    args = parser.parse_args()
    study(args.front, args.output, args.workers, args.names)
