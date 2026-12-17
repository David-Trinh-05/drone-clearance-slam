"""Offline timing of routes on recorded FAST-LIO2 warehouse occupancy maps."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import subprocess

import numpy as np
from scipy.spatial.transform import Rotation

from planning.clearance import (BODY_SPHERE_RADIUS, MISSION_CLEARANCE, VoxelSurface,
                                measure, sweep)
from planning.voxel import Occupancy, plan

DATA = Path(__file__).resolve().parents[1] / "results/planning"
LIMITS = dict(speed=0.38, acceleration=0.6, jerk=1.2)
RADIUS = BODY_SPHERE_RADIUS + MISSION_CLEARANCE


def load(name):
    paths = [DATA / f"{name}-map.npz", DATA / f"{name}-plans.jsonl.gz"]
    with np.load(paths[0]) as stored:
        grid = Occupancy(stored["origin"], stored["evidence"].shape, float(stored["resolution"]))
        grid.evidence[:] = stored["evidence"]
    with gzip.open(paths[1]) as stream:
        rows = [json.loads(line) for line in stream]
    goals = []
    for r in rows:
        if not goals or goals[-1] != r["goal_enu"]:
            goals.append(r["goal_enu"])
    return (grid.snapshot(), np.array(rows[0]["start_enu"]), np.array(goals),
            {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in paths})


def route(field, start, goals):
    """Keep all goals. Never time a partial route as a complete mission."""
    points, expanded = [start], 0
    for goal in goals:
        leg = plan(field, points[-1], goal, RADIUS, budget=30000)
        if leg is None or not leg.reaches_goal:
            return None
        expanded += leg.expanded
        i = 0
        while i < len(leg.path)-1:
            j = next((k for k in range(len(leg.path)-1, i, -1)
                      if field.segment_is_clear(points[-1], leg.path[k], RADIUS)), None)
            if j is None:
                return None
            if np.linalg.norm(leg.path[j] - points[-1]) > 1e-9:
                points.append(leg.path[j])
            i = j
    if len(points) < 2:
        return None
    # Level flight, constant yaw. Retiming preserves every segment's geometry.
    rotations = Rotation.from_euler("z", np.full(len(points), np.pi/2)).as_quat()
    body, pad = sweep(points, rotations)
    surface = VoxelSurface(None, field.grid.resolution, tree=field.obstacles)
    clearance = measure(surface, body, pad)
    if clearance.lower < MISSION_CLEARANCE:
        return None
    return dict(points=np.asarray(points).tolist(), expanded=expanded,
                clearance_lower_m=clearance.lower, clearance_upper_m=clearance.upper)


def audit(length, motion):
    """Integrate each constant jerk phase and check all velocity extrema."""
    phases = np.asarray(motion["phases"], dtype=float)
    if phases.shape != (7, 2) or not np.isfinite(phases).all() or not length > 0:
        raise ValueError("invalid motion")
    s = v = a = t = 0.
    for dt, jerk in phases:
        if dt < 0 or abs(jerk) > LIMITS["jerk"]:
            raise ValueError("phase violates duration or jerk limit")
        candidates = [0., dt]
        if jerk and 0 < -a/jerk < dt:
            candidates.append(-a/jerk)
        for u in candidates:
            speed = v + a*u + jerk*u*u/2
            if not -1e-9 <= speed <= LIMITS["speed"] + 1e-9:
                raise ValueError("speed limit or reversal")
        s += v*dt + a*dt**2/2 + jerk*dt**3/6
        v += a*dt + jerk*dt**2/2
        a += jerk*dt
        t += dt
        if abs(a) > LIMITS["acceleration"] + 1e-9:
            raise ValueError("acceleration limit")
    if not np.allclose([s, v, a, t], [length, 0, 0, motion["duration"]], atol=1e-8, rtol=0):
        raise ValueError("inconsistent distance, terminal state or duration")
    return float(t)


def timed(result, executable=None, saved=None):
    if result is None:
        return dict(status="no_complete_route")
    lengths = np.linalg.norm(np.diff(result["points"], axis=0), axis=1)
    if executable:
        request = dict(distances=lengths.tolist(), **LIMITS)
        response = subprocess.check_output([executable], input=json.dumps(request),
                                           text=True, timeout=15)
        motions = [{k: r[k] for k in ("duration", "phases")} for r in json.loads(response)]
    else:
        motions = saved["motions"]
    total = sum(audit(length, motion) for length, motion in zip(lengths, motions, strict=True))
    # Peak derivatives of the rest-to-rest blend 10u^3 - 15u^4 + 6u^5.
    quintic = np.maximum.reduce([1.875 * lengths / LIMITS["speed"],
                                 np.sqrt(10 / np.sqrt(3) * lengths / LIMITS["acceleration"]),
                                 np.cbrt(60 * lengths / LIMITS["jerk"])])
    return dict(**result, status="timed", length_m=float(lengths.sum()), motions=motions,
                duration_s=total, quintic_s=float(quintic.sum()))


def study(executable=None, saved=None):
    output = dict(frame="clearance_odom", limits=LIMITS, hashes={}, routes={})
    for name in ("wide", "short-development"):
        field, start, goals, hashes = load(name)
        output["hashes"].update(hashes)
        requests = {name: goals}
        if name == "wide":
            requests["diagonal"] = goals[1:2]
        for key, targets in requests.items():
            path = route(field, start, targets)
            old = saved["routes"][key] if saved else None
            result = timed(path, executable, old)
            result["goals"] = targets.tolist()
            result["direct_first_leg_clear"] = field.segment_is_clear(start, targets[0], RADIUS)
            output["routes"][key] = result
    return output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--scurve", type=Path, help="ArcTempo release scurve binary")
    mode.add_argument("--verify", action="store_true", help="rebuild geometry and audit saved phases")
    parser.add_argument("--out", type=Path, default=Path("results_local/retiming.json"))
    args = parser.parse_args()
    if args.verify:
        saved = json.loads((DATA / "retiming.json").read_text())
        result = study(saved=saved)
        for k in ("hashes", "frame", "limits"):
            np.testing.assert_equal(result[k], saved[k])
        for name, route_data in result["routes"].items():
            expected = saved["routes"][name]
            assert route_data.keys() == expected.keys()
            for k, value in route_data.items():
                if k in ("status", "motions", "direct_first_leg_clear"):
                    np.testing.assert_equal(value, expected[k])
                else:
                    np.testing.assert_allclose(value, expected[k], atol=1e-8, rtol=0)
    else:
        result = study(args.scurve.resolve())
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    for name, r in result["routes"].items():
        print(name, {k:v for k,v in r.items() if k not in ("motions", "points")})
